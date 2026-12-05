// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 starr6688
//
// as2w_run_log：一场会话的运行数据落盘（对应 A 工程的 debug_lowcmd.csv / debug_policy.csv 与会话日志）。
//
//   <dir>/<时间戳>/lowcmd.csv    写线程实际发布的每一帧 LowCmd（500 Hz，16 个映射槽位，本仓库关节序）
//   <dir>/<时间戳>/lowstate.csv  每 state_stride 帧收到的 LowState 记一行（缺省 10 → 100 Hz；1 = 全速率约 1 kHz）
//   <dir>/<时间戳>/policy.csv    状态机每拍（50 Hz）：技能、相位、是否放行、杆量、目标
//   <dir>/<时间戳>/events.log    带时间戳的事件行（状态迁移、按键、安全、保护位）
//
// dir 为空 = 不落盘，所有接口为空操作。任何文件打不开都在构造时抛异常，先于任何运动。
// 各文件各自一个 FILE，写入靠 stdio 的锁；一行一次 fwrite，不同线程写同一文件也不会串行。
// 落盘：events.log 逐行 fflush；四个文件另由后台线程每 flush_interval_ms 毫秒 fflush + fdatasync 一次，
// 断电最多丢一个周期的数据。同步放在独立线程：闪存上 fdatasync 可能要几十毫秒，不能卡 500 Hz 写线程
// 和 DDS 接收线程。

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "as2w_interface/as2w_robot_interface.hpp"
#include "as2w_interface/mapping.hpp"

namespace as2w {

class RunLog {
public:
    struct Config {
        std::string dir;          // 会话目录的上级；空 = 不落盘
        int state_stride = 10;    // 每收到多少帧 LowState 记一行（1 kHz 流 → 100 Hz）；1 = 全速率
        as2w_interface::Mapping mapping = as2w_interface::makeR152MeasuredMapping();
        int flush_interval_ms = 1000;  // 四个文件每隔多少毫秒落盘一次；0 = 只靠 stdio 缓冲，析构时才写完
    };

    explicit RunLog(Config config);
    ~RunLog();
    RunLog(const RunLog&) = delete;
    RunLog& operator=(const RunLog&) = delete;

    bool enabled() const { return events_ != nullptr; }
    // 本场会话目录（未启用时为空）
    const std::string& path() const { return path_; }
    // 自打开以来的毫秒数
    long ms() const;

    void lowcmd(const as2w_interface::LowCmd& cmd);
    void lowstate(const as2w_interface::LowState& state);
    // skill 为当前技能名（Idle 态传 "Passive"）；sent = 安全裁决是否放行本拍目标
    void policy(const char* skill, const char* phase, bool sent, const std::array<float, 3>& sticks,
                const as2w_interface::JointTargets& targets);
    void event(const std::string& line);

private:
    Config config_;
    std::string path_;
    std::chrono::steady_clock::time_point t0_{};
    std::FILE* cmd_ = nullptr;
    std::FILE* state_ = nullptr;
    std::FILE* policy_ = nullptr;
    std::FILE* events_ = nullptr;
    std::mutex event_mutex_;
    std::atomic<long> state_frames_{0};
    // 周期落盘线程：flush_interval_ms > 0 且落盘已启用时在构造里启动，析构里先停再关文件
    void flusherLoop();
    std::thread flusher_;
    std::atomic<bool> stop_flusher_{false};
};

// 给真实传输层套一层记录：发布的 LowCmd 与收到的 LowState 先落盘再转发，其余原样透传
class LoggingTransport : public as2w_interface::FrameTransport {
public:
    LoggingTransport(std::unique_ptr<FrameTransport> inner, RunLog& log)
        : inner_(std::move(inner)), log_(log) {}

    void subscribeLowState(LowStateHandler handler) override {
        inner_->subscribeLowState([this, handler](const as2w_interface::LowState& s) {
            log_.lowstate(s);
            handler(s);
        });
    }

    void subscribeMainBoard(MainBoardHandler handler) override {
        inner_->subscribeMainBoard(std::move(handler));
    }

    void publishLowCmd(const as2w_interface::LowCmd& cmd) override {
        inner_->publishLowCmd(cmd);
        log_.lowcmd(cmd);
    }

private:
    std::unique_ptr<FrameTransport> inner_;
    RunLog& log_;
};

}  // namespace as2w
