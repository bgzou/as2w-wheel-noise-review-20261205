// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 starr6688

#include "as2w_run_log.hpp"

#include <algorithm>
#include <cstdarg>
#include <ctime>
#include <filesystem>
#include <stdexcept>
#include <thread>
#include <utility>

#if defined(_WIN32)
#include <io.h>
#else
#include <unistd.h>
#endif

namespace as2w {
namespace {

using as2w_interface::kJointCount;

constexpr std::size_t kLineBuf = 8192;

// 一行文本：把若干格式化片段拼进缓冲，最后一次 fwrite（比逐项 fprintf 快，且整行原子写入）
class Line {
public:
    explicit Line(std::FILE* file) : file_(file) { buf_[0] = '\0'; }
    void add(const char* fmt, ...) {
        va_list ap;
        va_start(ap, fmt);
        const int k = std::vsnprintf(buf_ + n_, sizeof(buf_) - n_, fmt, ap);
        va_end(ap);
        if (k > 0) n_ += static_cast<std::size_t>(k);
        if (n_ >= sizeof(buf_) - 1) n_ = sizeof(buf_) - 1;  // 超长截断，不留未终止的缓冲
    }
    void flush() const { std::fwrite(buf_, 1, n_, file_); }

private:
    std::FILE* file_;
    char buf_[kLineBuf];
    std::size_t n_ = 0;
};

std::FILE* openCsv(const std::string& path, const std::string& header) {
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) throw std::runtime_error("cannot open log file: " + path);
    // 设备上的 musl 按请求给 256 KB 缓冲；glibc 在 buf 为空时忽略 size，实际只有 8 KB。
    // 数据何时落盘不再取决于这个缓冲的大小（见周期落盘线程）
    std::setvbuf(f, nullptr, _IOFBF, 256 * 1024);
    if (!header.empty()) {
        std::fputs(header.c_str(), f);
        std::fputc('\n', f);
    }
    std::fflush(f);  // 表头立刻交给内核：会话一开始文件就是可解析的
    return f;
}

// 把文件此刻已写出的内容落到存储介质。fflush 只把用户态缓冲交给内核页缓存，断电时页缓存里的
// 最后几秒会丢（实机上断电后 CSV 尾部出现成片 NUL 就是这个原因），所以要再 fdatasync。
// 失败没有可行的补救（日志不是控制路径），由调用周期重试
void syncToDisk(std::FILE* f) {
    std::fflush(f);
#if defined(_WIN32)
    ::_commit(::_fileno(f));
#else
    ::fdatasync(::fileno(f));
#endif
}

std::string header16(const std::string& prefix) {
    std::string s;
    for (std::size_t i = 0; i < kJointCount; ++i) s += "," + prefix + std::to_string(i);
    return s;
}

std::string timestamp() {
    const std::time_t now = std::time(nullptr);
    const std::tm* tm = std::localtime(&now);
    char buf[32] = {};
    if (tm) std::strftime(buf, sizeof(buf), "%Y%m%d-%H%M%S", tm);
    return buf;
}

}  // namespace

RunLog::RunLog(Config config) : config_(std::move(config)), t0_(std::chrono::steady_clock::now()) {
    // 配置非法在这里拒绝：构造先于任何 DDS 实体与运动
    if (config_.state_stride < 1) throw std::invalid_argument("RunLog: state_stride must be >= 1");
    if (config_.flush_interval_ms < 0) throw std::invalid_argument("RunLog: flush_interval_ms must be >= 0");
    if (config_.dir.empty()) return;
    path_ = config_.dir + "/" + timestamp();
    try {
        std::filesystem::create_directories(path_);
        cmd_ = openCsv(path_ + "/lowcmd.csv", "t_ms,mode_machine" + header16("q") + header16("dq") +
                                                   header16("kp") + header16("kd") + header16("tau"));
        state_ = openCsv(path_ + "/lowstate.csv",
                         "t_ms,tick,mode_machine,qw,qx,qy,qz,buttons" + header16("q") +
                             header16("dq") + header16("tau") + ",motorstate_or,warning_or");
        policy_ = openCsv(path_ + "/policy.csv",
                          "t_ms,skill,phase,sent,lx,rx,ly" + header16("q") + header16("kp") +
                              header16("kd"));
        events_ = openCsv(path_ + "/events.log", "");
        if (config_.flush_interval_ms > 0) flusher_ = std::thread(&RunLog::flusherLoop, this);
    } catch (...) {
        for (std::FILE* f : {cmd_, state_, policy_, events_}) {
            if (f) std::fclose(f);
        }
        cmd_ = state_ = policy_ = events_ = nullptr;
        throw;
    }
}

RunLog::~RunLog() {
    stop_flusher_.store(true);
    if (flusher_.joinable()) flusher_.join();
    for (std::FILE* f : {cmd_, state_, policy_, events_}) {
        if (f) std::fclose(f);
    }
}

void RunLog::flusherLoop() {
    const auto interval = std::chrono::milliseconds(config_.flush_interval_ms);
    auto next = std::chrono::steady_clock::now() + interval;
    while (!stop_flusher_.load()) {
        std::this_thread::sleep_until(next);
        if (stop_flusher_.load()) break;
        next += interval;
        for (std::FILE* f : {cmd_, state_, policy_, events_}) {
            if (f) syncToDisk(f);
        }
    }
}

long RunLog::ms() const {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0_)
        .count();
}

void RunLog::lowcmd(const as2w_interface::LowCmd& cmd) {
    if (!cmd_) return;
    Line line(cmd_);
    line.add("%ld,%u", ms(), static_cast<unsigned>(cmd.mode_machine));
    for (std::size_t pass = 0; pass < 5; ++pass) {
        for (std::size_t i = 0; i < kJointCount; ++i) {
            const auto& m = cmd.motor_cmd[static_cast<std::size_t>(config_.mapping[i].slot)];
            const float v = pass == 0   ? m.q
                            : pass == 1 ? m.dq
                            : pass == 2 ? m.kp
                            : pass == 3 ? m.kd
                                        : m.tau;
            line.add(pass >= 2 ? ",%.1f" : ",%.4f", v);
        }
    }
    line.add("\n");
    line.flush();
}

void RunLog::lowstate(const as2w_interface::LowState& state) {
    if (!state_) return;
    if (state_frames_.fetch_add(1) % static_cast<long>(config_.state_stride) != 0) return;
    const auto& q = state.imu_state.quaternion;
    const unsigned buttons = static_cast<unsigned>(state.wireless_remote[2]) |
                             (static_cast<unsigned>(state.wireless_remote[3]) << 8);
    std::uint32_t motorstate_or = 0, warning_or = 0;
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto& m = state.motor_state[static_cast<std::size_t>(config_.mapping[i].slot)];
        motorstate_or |= m.motorstate;
        warning_or |= m.reserve[3];
    }
    Line line(state_);
    line.add("%ld,%u,%u,%.5f,%.5f,%.5f,%.5f,%u", ms(), static_cast<unsigned>(state.tick),
             static_cast<unsigned>(state.mode_machine), q[0], q[1], q[2], q[3], buttons);
    for (std::size_t pass = 0; pass < 3; ++pass) {
        for (std::size_t i = 0; i < kJointCount; ++i) {
            const auto& m = state.motor_state[static_cast<std::size_t>(config_.mapping[i].slot)];
            line.add(",%.4f", pass == 0 ? m.q : pass == 1 ? m.dq : m.tau_est);
        }
    }
    line.add(",0x%x,0x%x\n", static_cast<unsigned>(motorstate_or), static_cast<unsigned>(warning_or));
    line.flush();
}

void RunLog::policy(const char* skill, const char* phase, bool sent,
                    const std::array<float, 3>& sticks, const as2w_interface::JointTargets& targets) {
    if (!policy_) return;
    Line line(policy_);
    line.add("%ld,%s,%s,%d,%.3f,%.3f,%.3f", ms(), skill, phase, sent ? 1 : 0, sticks[0], sticks[1],
             sticks[2]);
    for (std::size_t i = 0; i < kJointCount; ++i) line.add(",%.4f", targets[i].q);
    for (std::size_t i = 0; i < kJointCount; ++i) line.add(",%.1f", targets[i].kp);
    for (std::size_t i = 0; i < kJointCount; ++i) line.add(",%.1f", targets[i].kd);
    line.add("\n");
    line.flush();
}

void RunLog::event(const std::string& text) {
    if (!events_) return;
    std::lock_guard<std::mutex> lock(event_mutex_);
    std::fprintf(events_, "%ld %s\n", ms(), text.c_str());
    std::fflush(events_);
}

}  // namespace as2w
