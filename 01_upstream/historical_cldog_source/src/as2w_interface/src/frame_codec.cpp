// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 starr6688
//
// 实现语义逐行转写自 A 工程 as2w_publish.cpp（fill_zero_torque:877-891、
// fill_passive:894-898、fill_targets:918-941、finish:943-946、
// valid_startup_state:948-957、decodeEncoders:policy.cpp:201-209）。

#include "as2w_interface/frame_codec.hpp"

#include <cmath>

#include "as2w_interface/as2w_crc32.hpp"

namespace as2w_interface {

LowCmd buildZeroTorque(const LowState& state, const Mapping& mapping) {
    // A 工程语义：整帧清零 → mode_pr=0 → mode_machine 镜像 → 16 轴 mode=0x01、
    // q 跟踪实测位置、其余全零（q 跟踪是固件越界检查的要求，勿改为 0）
    LowCmd cmd{};
    cmd.mode_pr = 0;
    cmd.mode_machine = state.mode_machine;
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto& axis = mapping[i];
        const auto& motor = state.motor_state[axis.slot];
        auto& out = cmd.motor_cmd[axis.slot];
        out.mode = 0x01;
        out.q = motor.q;
        out.dq = 0.0f;
        out.kp = 0.0f;
        out.kd = 0.0f;
        out.tau = 0.0f;
    }
    return cmd;
}

LowCmd buildPassive(const LowState& state, const Mapping& mapping, float kd) {
    // A 工程语义：零力矩帧 + 仅 kd（阻尼）
    LowCmd cmd = buildZeroTorque(state, mapping);
    for (std::size_t i = 0; i < kJointCount; ++i) {
        cmd.motor_cmd[mapping[i].slot].kd = kd;
    }
    return cmd;
}

LowCmd buildTargets(const LowState& state, const Mapping& mapping,
                    const JointTargets& targets) {
    // A 工程语义：mode_pr=0、mode_machine 镜像最新状态帧、16 轴 mode=0x01；
    // 腿（或显式 kp≠0 的轴）位置模式：q = sign*q_joint + zero、dq=0；
    // 其余（kp=0，即行走构型的轮）速度模式：dq = sign*dq_joint、q=0。
    LowCmd cmd{};
    cmd.mode_pr = 0;
    cmd.mode_machine = state.mode_machine;
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto& axis = mapping[i];
        const auto& target = targets[i];
        auto& out = cmd.motor_cmd[axis.slot];
        out.mode = 0x01;
        out.kp = target.kp;
        out.kd = target.kd;
        out.tau = target.tau;
        if (i < kLegJointCount || target.kp != 0.0f) {
            out.q = axis.sign * target.q + axis.zero;
            out.dq = 0.0f;
        } else {
            out.q = 0.0f;
            out.dq = axis.sign * target.dq;
        }
    }
    return cmd;
}

void finalizeFrame(LowCmd& cmd) {
    // A 工程语义：CRC 覆盖除帧尾 crc 字本身之外的全部整字
    cmd.crc = as2wCrc32(reinterpret_cast<const std::uint32_t*>(&cmd),
                        static_cast<std::uint32_t>((sizeof(LowCmd) >> 2) - 1));
}

JointSensors decodeJointSensors(const LowState& state, const Mapping& mapping) {
    // A 工程语义：q_joint = sign*(q_slot - zero)；dq 同符号；tau 直通
    JointSensors sensors{};
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto& axis = mapping[i];
        const auto& motor = state.motor_state[axis.slot];
        sensors.q[i] = axis.sign * (motor.q - axis.zero);
        sensors.dq[i] = axis.sign * motor.dq;
        sensors.tau[i] = motor.tau_est;
    }
    return sensors;
}

bool lowStateFrameValid(const LowState& state, const Mapping& mapping) {
    // A 工程语义：16 映射槽位有限值 + 整帧 CRC 校验
    const std::uint32_t expect = as2wCrc32(
        reinterpret_cast<const std::uint32_t*>(&state),
        static_cast<std::uint32_t>((sizeof(LowState) >> 2) - 1));
    if (state.crc != expect) return false;
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const auto& motor = state.motor_state[mapping[i].slot];
        if (!std::isfinite(motor.q) || !std::isfinite(motor.dq) ||
            !std::isfinite(motor.tau_est)) {
            return false;
        }
    }
    return true;
}

}  // namespace as2w_interface
