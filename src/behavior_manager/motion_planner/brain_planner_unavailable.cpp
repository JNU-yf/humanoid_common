/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file brain_planner_unavailable.cpp
 * @brief 未启用大脑模块的构建里，大脑规划器的占位类型
 *
 * 机型配置里的规划器列表对所有构建相同。类型名照常登记，列出大脑规划器的策略仍能加载，
 * 启动这个规划器时才报告原因。
 */

#include <memory>
#include <stdexcept>

#include "motion_planner/motion_planner.h"

namespace behavior_manager {
namespace motion_planner {
namespace {

const PlannerType kUnavailable{
    Category::REALTIME,
    Kind::MODEL,
    [](const PlannerContext &) -> std::unique_ptr<Planner> {
        throw std::runtime_error("this build has no brain planners, configure it with -DHUMANOID_ENABLE_BRAIN=ON");
    },
    motion_reference::LegacySchema,
};

const PlannerTypeRegistration brain_type("brain", kUnavailable);
const PlannerTypeRegistration legacy_type("latent_stream", kUnavailable);

}  // namespace
}  // namespace motion_planner
}  // namespace behavior_manager
