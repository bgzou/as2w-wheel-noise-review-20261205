// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2025-2026 starr6688

#include "as2w_interface/mapping.hpp"

#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace as2w_interface {

Mapping loadMappingFromFile(const std::string& path) {
    // 逐行 "name slot sign offset"，装载与校验语义对齐 A 工程
    // as2w_publish.cpp:829-856（重复名/槽位/越界/非 ±1 一律拒绝）
    std::ifstream file(path);
    if (!file) throw std::runtime_error("无法打开映射文件: " + path);

    std::map<std::string, MotorBinding> rows;
    std::string name;
    while (file >> name) {
        MotorBinding axis{};
        if (!(file >> axis.slot >> axis.sign >> axis.zero) ||
            axis.slot >= kMotorSlotCount || std::abs(axis.sign) != 1.0f ||
            !std::isfinite(axis.zero)) {
            throw std::runtime_error("映射行非法或不完整: " + name);
        }
        if (!rows.emplace(name, axis).second) {
            throw std::runtime_error("映射文件存在重复关节: " + name);
        }
    }

    Mapping map{};
    std::set<std::size_t> used;
    for (std::size_t i = 0; i < map.size(); ++i) {
        const auto it = rows.find(kJointNames[i]);
        if (it == rows.end()) {
            throw std::runtime_error("映射文件缺少关节: " + std::string(kJointNames[i]));
        }
        if (!used.insert(it->second.slot).second) {
            throw std::runtime_error("映射文件存在重复槽位");
        }
        map[i] = it->second;
    }
    if (rows.size() != map.size()) {
        throw std::runtime_error("映射文件存在多余行");
    }
    return map;
}

Mapping makeR152MeasuredMapping() {
    // 2026-11-25 定案基线：r152_measured.map（槽位按配置序，符号全 +1，零位全 0）
    static const std::array<std::size_t, kJointCount> kSlots{
        3, 0, 9, 6, 4, 1, 10, 7, 5, 2, 11, 8, 13, 12, 15, 14};
    Mapping map{};
    for (std::size_t i = 0; i < kJointCount; ++i) {
        map[i].slot = kSlots[i];
        map[i].sign = 1.0f;
        map[i].zero = 0.0f;
    }
    return map;
}

Mapping makeMapping(const std::vector<int>& slots, const std::vector<double>& signs,
                    const std::vector<double>& zeros) {
    // robot.yaml 风格构造：三列长度必须都是 16，逐项校验
    if (slots.size() != kJointCount || signs.size() != kJointCount ||
        zeros.size() != kJointCount) {
        throw std::runtime_error("映射三列长度必须为 16");
    }
    Mapping map{};
    std::set<std::size_t> used;
    for (std::size_t i = 0; i < kJointCount; ++i) {
        if (slots[i] < 0 || static_cast<std::size_t>(slots[i]) >= kMotorSlotCount) {
            throw std::runtime_error("槽位越界: " + std::to_string(slots[i]));
        }
        if (std::abs(signs[i]) != 1.0 || !std::isfinite(zeros[i])) {
            throw std::runtime_error("sign 必须为 ±1 且 zero 必须有限");
        }
        if (!used.insert(static_cast<std::size_t>(slots[i])).second) {
            throw std::runtime_error("槽位重复: " + std::to_string(slots[i]));
        }
        map[i].slot = static_cast<std::size_t>(slots[i]);
        map[i].sign = static_cast<float>(signs[i]);
        map[i].zero = static_cast<float>(zeros[i]);
    }
    return map;
}

}  // namespace as2w_interface
