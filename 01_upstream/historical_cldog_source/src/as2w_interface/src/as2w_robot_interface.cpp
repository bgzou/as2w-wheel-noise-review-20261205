// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 starr6688
//
// 写线程骨架逐行对齐 A 工程 as2w_publish.cpp:3348-3407（writer 线程 +
// WakeSequence）；失效语义对齐 STARTUP FAULT 分支；紧急通道与停发为
// 融合方案 A2/A7 的原生实现。

#include "as2w_interface/as2w_robot_interface.hpp"

#include <algorithm>
#include <cmath>

// DDS 传输工厂指针定义（所有构建都编译此文件，确保符号存在）。
// DDS_TRANSPORT 构建中，cyclonedds_transport.cpp 的静态初始化器会覆盖此 null。
// 非 DDS 构建中，dds_transport_stub.cpp 保持此值为 null。
namespace as2w_interface {

DdsTransportFactoryFn g_dds_transport_factory = nullptr;

}  // namespace as2w_interface

namespace as2w_interface {

As2wRobotInterface::As2wRobotInterface(Mapping mapping,
                                       std::unique_ptr<FrameTransport> transport,
                                       Config config)
    : mapping_(std::move(mapping)), transport_(std::move(transport)), config_(config) {
    // 订阅在构造期建立（handshake 需要能等到首帧；start() 只启动写线程）。
    // 回调内先整帧校验（对齐 A 工程 :2910-2912 回调内 valid_startup_state），
    // CRC 失效帧不入快照（不参与 age 判定）
    transport_->subscribeLowState([this](const LowState& frame) {
        if (lowStateFrameValid(frame, mapping_)) {
            snapshot_.store(frame);
        }
    });
}

As2wRobotInterface::As2wRobotInterface(Mapping mapping,
                                       std::unique_ptr<FrameTransport> transport)
    : As2wRobotInterface(std::move(mapping), std::move(transport), Config{}) {}

As2wRobotInterface::~As2wRobotInterface() {
    // 析构顺序纪律：先停写线程（退出前发 Passive 帧）→ 再销毁传输层
    shutdown();
}

bool As2wRobotInterface::handshake(std::chrono::milliseconds timeout,
                                    std::string* reason) {
    // Prompt 1 语义：阻塞等首帧；帧级校验（CRC + 有限值）失败同样拒绝
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto sample = snapshot_.load();
        if (sample.valid) {
            if (lowStateFrameValid(sample.frame, mapping_)) {
                return true;
            }
            if (reason) *reason = "首帧 CRC/数值校验失败";
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (reason) *reason = "等待 LowState 超时";
    return false;
}

void As2wRobotInterface::start() {
    if (running_.exchange(true)) return;  // 重复调用无效果
    writer_fault_.store(false);
    error_.store(InterfaceError::None);
    wake_phase_.store(WakePhase::Neutral);
    writer_ = std::thread(&As2wRobotInterface::writerLoop, this);
}

void As2wRobotInterface::shutdown() {
    if (!running_.exchange(false)) {
        if (writer_.joinable()) writer_.join();
        return;
    }
    if (writer_.joinable()) writer_.join();
    // 退出路径安全：最后一帧 Passive（q 跟踪实测位置）。写线程因 LowState 断流 / 唤醒故障
    // 已经停发时不补发——没有新鲜状态帧可依据，且 1127 停发后不再有任何帧
    if (writer_fault_.load() && error_.load() != InterfaceError::NotStarted) return;
    const auto sample = snapshot_.load();
    if (sample.valid && transport_) {
        LowCmd cmd = buildPassive(sample.frame, mapping_, config_.passive_kd);
        finalizeFrame(cmd);
        transport_->publishLowCmd(cmd);
    }
}

void As2wRobotInterface::setTargets(const JointTargets& targets) {
    std::lock_guard<std::mutex> lock(targets_mutex_);
    targets_ = targets;
    passive_mode_.store(false);
}

void As2wRobotInterface::setPassive() {
    passive_mode_.store(true);
}

void As2wRobotInterface::setStopping(bool stopping) {
    stopping_.store(stopping);
}

void As2wRobotInterface::applyAction(const std::array<float, kJointCount>& p,
                                     const std::array<float, kJointCount>& v,
                                     const std::array<float, kJointCount>& kp,
                                     const std::array<float, kJointCount>& kd) {
    JointTargets targets{};
    for (std::size_t i = 0; i < kJointCount; ++i) {
        targets[i].q = p[i];
        targets[i].dq = v[i];
        targets[i].kp = kp[i];
        targets[i].kd = kd[i];
        targets[i].tau = 0.0f;
    }
    setTargets(targets);
}

void As2wRobotInterface::emergencyPassive(float kd) {
    emergency_kd_.store(kd);
    emergency_passive_.store(true);  // 写线程下一拍无条件切阻尼帧
}

void As2wRobotInterface::emergencyStop() {
    emergency_stop_.store(true);  // A7：写线程停发
}

As2wRobotInterface::SensorReading As2wRobotInterface::readSensors() {
    const auto sample = snapshot_.load();
    SensorReading reading;
    if (!sample.valid) return reading;  // age 保持 -1
    reading.joints = decodeJointSensors(sample.frame, mapping_);
    reading.imu = sample.frame.imu_state;
    reading.age_seconds =
        std::chrono::duration<float>(std::chrono::steady_clock::now() -
                                     sample.received)
            .count();
    return reading;
}

bool As2wRobotInterface::allFoc(const LowState& frame) const {
    // A 工程语义：16 个映射槽位电机反馈 mode==1（FOC）
    for (std::size_t i = 0; i < kJointCount; ++i) {
        if (frame.motor_state[mapping_[i].slot].mode != 1) return false;
    }
    return true;
}

void As2wRobotInterface::publishFrame(const LowCmd& cmd) {
    LowCmd out = cmd;
    finalizeFrame(out);  // A1：CRC 在每次发送前完成
    transport_->publishLowCmd(out);
}

void As2wRobotInterface::setFault(InterfaceError err) {
    writer_fault_.store(true);
    error_.store(err);
    // 故障即停发（A 工程 STARTUP FAULT → stop publisher 语义）；恢复需重新 start()
}

void As2wRobotInterface::writerLoop() {
    // 500Hz 写线程（A1/A 工程 :3348-3361 骨架）：
    //  每 2ms——取快照 → 失效检查（20ms）→ Wake 状态机 →
    //  紧急优先（A2）→ 正常目标组帧 → 发送
    auto next = std::chrono::steady_clock::now();
    const auto started = next;
    auto mode_one_since = std::chrono::steady_clock::time_point{};
    auto ramp_started = std::chrono::steady_clock::time_point{};
    auto emergency_started = std::chrono::steady_clock::time_point{};
    bool emergency_latched = false;

    while (running_.load()) {
        next += config_.send_period;
        std::this_thread::sleep_until(next);

        // ---- 0. 停发指令（A7：STOP = 停止发布） ----
        if (emergency_stop_.load()) {
            // 停发非故障：仅标记非运行态，写线程退出即不再发布
            error_.store(InterfaceError::NotStarted);
            return;
        }

        // ---- 1. 快照与失效看门狗（A 工程 MaxStateAge=20ms；停止态放宽到 100ms） ----
        const auto sample = snapshot_.load();
        const auto now = std::chrono::steady_clock::now();
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - sample.received);
        const bool valid = sample.valid && lowStateFrameValid(sample.frame, mapping_);
        const auto motion_limit = config_.max_state_age;
        const auto limit = stopping_.load() ? std::max(motion_limit, config_.stopping_state_age) : motion_limit;
        if (!valid || age > limit) {
            setFault(InterfaceError::StaleLowState);
            return;  // 停发（A 工程：stale/invalid → stop publisher）
        }
        if (age > motion_limit) {
            // 停止态的短断流：本拍不发（与 A 工程"tolerating"期间 continue 一致），下一拍再看
            continue;
        }

        // ---- 2. Wake 状态机（A 工程 WakeSequence:960-995） ----
        const bool all_foc = allFoc(sample.frame);
        if (wake_phase_.load() == WakePhase::Neutral) {
            if (all_foc) {
                if (mode_one_since == std::chrono::steady_clock::time_point{})
                    mode_one_since = now;
            } else {
                mode_one_since = std::chrono::steady_clock::time_point{};
            }
            if (now - started > config_.wake_mode_timeout) {
                setFault(InterfaceError::WakeFault);  // FOC 确认超时
                return;
            } else if (now - started >= config_.wake_neutral_min &&
                       mode_one_since != std::chrono::steady_clock::time_point{} &&
                       now - mode_one_since >= config_.wake_mode_ack) {
                wake_phase_.store(WakePhase::Ramp);
                ramp_started = now;
            }
        } else if (wake_phase_.load() == WakePhase::Ramp) {
            if (!all_foc) {
                setFault(InterfaceError::WakeFault);  // FOC 反馈丢失
                return;
            } else if (now - ramp_started >= config_.wake_ramp) {
                wake_phase_.store(WakePhase::Ready);
            }
        }

        // ---- 3. 帧选择：紧急 > 唤醒 > 正常目标 ----
        if (emergency_passive_.load()) {
            // A2 紧急通道：任何唤醒阶段都立即切阻尼帧
            if (!emergency_latched) {
                emergency_latched = true;
                emergency_started = now;
            }
            if (now - emergency_started > config_.emergency_hold) {
                // A 工程语义：紧急阻尼保持 3s 后自动停机
                emergency_passive_.store(false);
                error_.store(InterfaceError::NotStarted);
                return;
            }
            publishFrame(buildPassive(sample.frame, mapping_, emergency_kd_.load()));
            continue;
        }
        emergency_latched = false;

        if (wake_phase_.load() == WakePhase::Neutral) {
            publishFrame(buildZeroTorque(sample.frame, mapping_));
        } else if (wake_phase_.load() == WakePhase::Ramp) {
            // kd 从 0 线性爬到 passive_kd（A 工程 ramp_kd:989-994）
            const float frac = std::clamp(
                std::chrono::duration<float>(now - ramp_started).count() /
                    std::chrono::duration<float>(config_.wake_ramp).count(),
                0.0f, 1.0f);
            publishFrame(
                buildPassive(sample.frame, mapping_, config_.passive_kd * frac));
        } else if (passive_mode_.load()) {
            // Ready 但没有技能在跑：被动阻尼帧
            publishFrame(buildPassive(sample.frame, mapping_, config_.passive_kd));
        } else {
            // Ready：正常目标（A1：组帧在发送时完成，mode_machine 用当拍快照）
            JointTargets targets{};
            {
                std::lock_guard<std::mutex> lock(targets_mutex_);
                targets = targets_;
            }
            publishFrame(buildTargets(sample.frame, mapping_, targets));
        }
    }
}

}  // namespace as2w_interface
