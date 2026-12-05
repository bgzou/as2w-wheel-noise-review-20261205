// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 starr6688

#include "core/skill_backend.hpp"

#include <algorithm>
#include <stdexcept>

namespace as2w {

using as2w_interface::JointTargets;

void As2wPolicyBackend::registerSkillDef(const As2wSkillDef& def) {
    defs_[def.name] = def;
    runtimes_[def.name];  // 默认构造（全零）
}

void As2wPolicyBackend::reset(const std::string& skill) {
    auto& rt = runtimes_[skill];
    rt.reset();  // A3：清 effective_action / wheel_reference / was_zero / tick / 落地锁存
    glide_history_[skill].clear();  // glide：历史由下一帧观测重新初始化
    glide_wrapper_.erase(skill);    // glide：指令包装器随 arm 复位
    last_obs_.erase(skill);
    last_raw_.erase(skill);
}

void As2wPolicyBackend::resetWithEntry(const std::string& skill,
                                       const as2w_interface::JointTargets& entry) {
    reset(skill);
    const auto it = defs_.find(skill);
    if (it == defs_.end() || !it->second.seed_history_from_entry) return;
    const auto& def = it->second;
    if (def.leg_bias.size() != 12 || def.pol2cfg.size() != 16) return;
    // 1127 land seed_history：腿 (入场 q - bias) / 0.25、轮 入场 dq / 5，裁 ±100；前轮钳位留给首帧 wrap
    auto& rt = runtimes_[skill];
    for (int p = 0; p < 16; ++p) {
        const auto cfg = static_cast<std::size_t>(def.pol2cfg[static_cast<std::size_t>(p)]);
        const float value = p < 12 ? (entry[cfg].q - def.leg_bias[static_cast<std::size_t>(p)]) / 0.25f
                                   : entry[cfg].dq / 5.0f;
        rt.effective_action[static_cast<std::size_t>(p)] = std::clamp(value, -100.0f, 100.0f);
    }
}

ObsRuntime* As2wPolicyBackend::runtime(const std::string& skill) {
    auto it = runtimes_.find(skill);
    return it == runtimes_.end() ? nullptr : &it->second;
}

const std::vector<float> As2wPolicyBackend::kEmptyVector;

const std::vector<float>& As2wPolicyBackend::lastObs(const std::string& skill) const {
    const auto it = last_obs_.find(skill);
    return it == last_obs_.end() ? kEmptyVector : it->second;
}

const std::vector<float>& As2wPolicyBackend::lastRawAction(const std::string& skill) const {
    const auto it = last_raw_.find(skill);
    return it == last_raw_.end() ? kEmptyVector : it->second;
}

JointTargets As2wPolicyBackend::step(
    const std::string& skill,
    const as2w_interface::JointSensors& sensors_unused,
    const std::array<float, 3>& command) {
    (void)sensors_unused;  // 传感器从 source_ 读取（含四元数，JointSensors 不含）

    const auto it = defs_.find(skill);
    if (it == defs_.end()) throw std::runtime_error("unknown skill: " + skill);
    const auto& def = it->second;
    auto& rt = runtimes_[skill];

    // 1. 传感器
    const ObsSensors sensors = source_->read();

    const bool has_pol2cfg = def.pol2cfg.size() == 16;
    const auto cfg_of = [&def, has_pol2cfg](int p) {
        return static_cast<std::size_t>(has_pol2cfg
                                            ? def.pol2cfg[static_cast<std::size_t>(p)]
                                            : p);
    };

    // 2. 观测构建（t15 65 / rise63+b14000+land 53 / glide 50 / flatstep 57）
    std::vector<float> obs;
    // glide 多输入：history + command 作为额外输入
    std::vector<std::vector<float>> multi_inputs;  // 空则走单输入路径
    // glide：喂给策略的指令（经交付的指令包装器）；其余技能等于 command
    std::array<float, 3> policy_command = command;
    if (def.obs_size == 65) {
        obs = buildT15Obs(sensors, command, def.joint_defaults, rt);
    } else if (def.obs_size == 53) {
        // land：落地锁存在帧首按本帧重力更新（连续 landed_dwell_frames 帧），本帧 wrap 即用
        // （1127 land_controller.cpp step：landed[t] 先于 wrap() 更新）
        if (def.front_raw_clip >= 0.0f) {
            const float gravity_z = projectedGravity(sensors.quat_wxyz)[2];
            rt.landed_streak = gravity_z <= def.landed_gravity_z ? rt.landed_streak + 1 : 0;
            if (rt.landed_streak >= def.landed_dwell_frames) rt.landed = true;
        }
        // rise63 / b14000 / land 共用 53 维布局；差异在动作后处理（屏蔽 / 前轮钳位 / 偏置）
        obs = buildRise63Obs(sensors, command, def.joint_defaults, rt, def.pol2cfg);
    } else if (def.obs_size == 57) {
        obs = buildFlatstepObs(sensors, command, def.joint_defaults, rt, def.pol2cfg);
    } else if (def.obs_size == 50) {
        // glide：50 维 + 10×50 历史 + 3 维指令（多输入 ONNX）
        auto& glide_hist = glide_history_[skill];
        const bool first = rt.tick == 0;
        // 观测参考姿态：glide 的 PoseReference 与 PD 目标 PdReference 不同
        std::array<float, 16> pose_reference = def.joint_defaults;
        if (def.obs_q_reference.size() == 16) {
            for (int i = 0; i < 16; ++i) {
                pose_reference[static_cast<std::size_t>(i)] =
                    def.obs_q_reference[static_cast<std::size_t>(i)];
            }
        }
        std::vector<float> prev_issued(rt.effective_action.begin(), rt.effective_action.end());
        auto g = buildGlideObs(sensors, pose_reference, prev_issued, def.task_in_body_wxyz,
                               def.pol2cfg, glide_hist, first);
        obs = g.obs;
        if (def.glide_wrapper) {
            // 首帧：航向参考 = 入场航向、意图直通；之后每帧过包装器（1127 step 的 history_ready_ 分支）
            auto& wrapper = glide_wrapper_[skill];
            if (first) {
                wrapper.reset(g.yaw);
            } else {
                wrapper.wrap(static_cast<int>(rt.tick), g.yaw, g.yaw_rate, command,
                             policy_command);
            }
        }
        multi_inputs.push_back(g.obs);            // input[0]: observation
        multi_inputs.push_back(g.history_flat);   // input[1]: history 10×50
        multi_inputs.push_back({policy_command[0], policy_command[1], policy_command[2]});
    } else if (def.obs_size == 0) {
        // Transition 技能：无观测构建（非 ONNX 后端处理）
        obs = {};
    } else {
        throw std::runtime_error("unsupported obs_size: " +
                                 std::to_string(def.obs_size));
    }
    ++rt.tick;

    // 3. 推理（ONNX 或哑模型——runner 未注册该策略时返回零动作）
    const bool has_model = runner_->has(skill);
    const std::vector<float> output = !has_model
                                           ? std::vector<float>(def.action_size, 0.0f)
                                           : (multi_inputs.empty() ? runner_->infer(skill, obs)
                                                                   : runner_->inferMulti(skill, multi_inputs));
    last_obs_[skill] = obs;
    if (has_model && !multi_inputs.empty()) {
        // glide 的 ONNX 两个输出：issued（后处理用，第一输出）与 raw（原始动作，诊断 / 对齐测试）
        last_raw_[skill] = runner_->getOutput(skill, 1);
    } else {
        last_raw_[skill] = output;
    }

    // 4. 动作后处理
    JointTargets targets{};

    if (def.obs_size == 65) {
        // t15：12 腿线性律 + 轮控后处理器覆写
        std::array<float, 14> action14{};
        for (int i = 0; i < 14 && i < static_cast<int>(output.size()); ++i) {
            action14[i] = output[i];
        }
        // t15 合同：无 clip、无限位（PhysX 内强制；硬件兜底是 FieldGuard）

        // 腿：default + 0.35 * action[:12]，PD 55/2（stiff 候选 85/3.2 另行构建）
        for (int i = 0; i < 12; ++i) {
            targets[i].q = def.joint_defaults[i] + 0.35f * action14[i];
            targets[i].dq = 0.0f;
            targets[i].kp = 55.0f;
            targets[i].kd = 2.0f;
            targets[i].tau = 0.0f;
        }

        // 轮：LayeredWheelController 覆写通道 12/13 → 四轮速度目标
        if (def.has_wheel_post_processor) {
            float u_common, u_yaw;
            const auto wheel_targets = t15WheelTargets(action14, command[0],
                                                        command[2],
                                                        sensors.gyro[2],
                                                        u_common, u_yaw);
            for (int i = 0; i < 4; ++i) {
                targets[12 + i].q = 0.0f;
                targets[12 + i].dq = wheel_targets[i];
                targets[12 + i].kp = 0.0f;   // 速度模式
                targets[12 + i].kd = 2.0f;
                targets[12 + i].tau = 0.0f;
            }
        }

        // 写回 effective_action（下帧 obs[42:58] 使用——A3 语义）
        rt.effective_action = t15SemanticExpand(action14);

    } else if (def.obs_size == 53) {
        // rise63 / b14000 / land：全线性律，原始动作先裁 ±100。
        // b14000 与 land 的合同序是按腿 FR,FL,RR,RL：动作在策略序里处理，再经 pol2cfg 落到配置轴；
        // 上帧动作也按策略序存（obs[37:53]）。
        std::array<float, 16> action16{};
        const int n_out = static_cast<int>(output.size());
        for (int i = 0; i < 16 && i < n_out; ++i) {
            action16[i] = std::clamp(output[i], -100.0f, 100.0f);
        }
        // land：四轮承载前（锁存前）两个前轮原始动作钳到 ±front_raw_clip
        if (def.front_raw_clip >= 0.0f && !rt.landed) {
            action16[12] = std::clamp(action16[12], -def.front_raw_clip, def.front_raw_clip);
            action16[13] = std::clamp(action16[13], -def.front_raw_clip, def.front_raw_clip);
        }
        // b14000：前轮动作（策略轴 12/13）在裁剪之后、进历史与目标之前置零
        for (int idx : def.masked_action_indices) {
            if (idx >= 0 && idx < 16) action16[idx] = 0.0f;
        }
        for (int i = 0; i < 16; ++i) {
            rt.effective_action[static_cast<std::size_t>(i)] = action16[static_cast<std::size_t>(i)];
        }

        const bool contract = def.leg_bias.size() == 12 && has_pol2cfg;
        for (int i = 0; i < 12; ++i) {
            // 腿：1127 合同为 SupportBias/Bias[p] + 0.25 × wrapped[p]（配置轴 pol2cfg[p]）；
            // 旧 rise63（无偏置表）沿用配置序直映
            const auto slot = contract ? cfg_of(i) : static_cast<std::size_t>(i);
            const float bias = contract ? def.leg_bias[static_cast<std::size_t>(i)]
                                        : def.joint_defaults[slot];
            targets[slot].q = bias + 0.25f * action16[static_cast<std::size_t>(i)];
            targets[slot].dq = 0.0f;
            targets[slot].kp = 40.0f;
            targets[slot].kd = 1.0f;
            targets[slot].tau = 0.0f;
        }
        // 轮：5.0 × wrapped，clip ±98.47（PD 0/1，速度模式）
        for (int i = 0; i < 4; ++i) {
            const auto slot = contract ? cfg_of(12 + i) : static_cast<std::size_t>(12 + i);
            const float wrapped = action16[static_cast<std::size_t>(12 + i)];
            targets[slot].q = 0.0f;
            targets[slot].dq = std::clamp(5.0f * wrapped, -98.47f, 98.47f);
            targets[slot].kp = 0.0f;
            targets[slot].kd = 1.0f;
            targets[slot].tau = 0.0f;
        }

    } else if (def.obs_size == 57) {
        // flatstep：逐轴缩放（hip 0.125, thigh/calf 0.25），无 clip。动作是策略序，按
        // Pol2Cfg 回写配置序（1127 flatstep_controller：policy axis i lands on Pol2Cfg[i]）
        const auto cfg_of_flat = [&def](int i) {
            return static_cast<std::size_t>(def.pol2cfg.empty() ? i : def.pol2cfg[static_cast<std::size_t>(i)]);
        };
        std::array<float, 16> action16{};
        const int n_out = static_cast<int>(output.size());
        for (int i = 0; i < 16; ++i) {
            // 交付裁剪 ±100（Isaac 同值，等效不裁），裁后值进历史与目标
            action16[i] = i < n_out ? std::clamp(output[static_cast<std::size_t>(i)], -100.0f, 100.0f)
                                    : 0.0f;
        }
        for (int i = 0; i < 12; ++i) {
            const auto cfg = cfg_of_flat(i);
            const float scale = def.leg_scale_per_axis.empty()
                                    ? flatstepLegScale(i)
                                    : def.leg_scale_per_axis[static_cast<std::size_t>(i)];
            targets[cfg].q = def.joint_defaults[cfg] + scale * action16[i];
            targets[cfg].dq = 0.0f;
            targets[cfg].kp = 55.0f;
            targets[cfg].kd = 2.0f;
            targets[cfg].tau = 0.0f;
        }
        for (int i = 12; i < 16; ++i) {
            const auto cfg = cfg_of_flat(i);
            targets[cfg].q = 0.0f;
            targets[cfg].dq = 5.0f * action16[i];
            targets[cfg].kp = 0.0f;
            targets[cfg].kd = 2.0f;
            targets[cfg].tau = 0.0f;
        }
        for (int i = 0; i < 16; ++i) {
            rt.effective_action[static_cast<std::size_t>(i)] = action16[i];
        }

    } else if (def.obs_size == 50) {
        // glide：第一输出 issued → 轮 ±20 钳位 → 屏蔽轴置零 → 上帧动作历史（策略序）。
        // 屏蔽轴（合同）：前腿 0-5、后 hip 6/9、前轮 12/13；策略驱动：后大腿/小腿 7/8/10/11、后轮 14/15。
        // 全部腿都是 PD 目标 PdReference + 0.25 × issued（屏蔽轴 issued = 0，即固定 PD 保持）
        const int n_out = static_cast<int>(output.size());
        for (int p = 0; p < 16; ++p) {
            float applied = p < n_out ? output[static_cast<std::size_t>(p)] : 0.0f;
            if (p >= 12) applied = std::clamp(applied, -20.0f, 20.0f);
            if (std::find(def.masked_action_indices.begin(), def.masked_action_indices.end(), p) !=
                def.masked_action_indices.end()) {
                applied = 0.0f;
            }
            rt.effective_action[static_cast<std::size_t>(p)] = applied;
            const auto slot = cfg_of(p);
            if (p < 12) {
                targets[slot].q = def.joint_defaults[slot] + 0.25f * applied;
                targets[slot].dq = 0.0f;
                targets[slot].kp = 25.0f;
                targets[slot].kd = 0.8f;
            } else {
                // 轮：issued × 1.0，clip ±98.47（PD 0/0.5，速度模式）
                targets[slot].q = 0.0f;
                targets[slot].dq = std::clamp(applied, -98.47f, 98.47f);
                targets[slot].kp = 0.0f;
                targets[slot].kd = 0.5f;
            }
            targets[slot].tau = 0.0f;
        }
    }

    // 1127 发布端对轮阻尼的覆盖（起身 / 滑行：策略合同给 kd 1，发布端改 0.5）
    if (def.wheel_kd_override >= 0.0f) {
        for (int i = 12; i < 16; ++i) targets[i].kd = def.wheel_kd_override;
    }

    return targets;
}

}  // namespace as2w
