/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file perceptive_policy_adapter.h
 * @brief Bind a depth stream or encoded features into the configured RL observation.
 */
#ifndef PERCEPTIVE_POLICY_ADAPTER_H
#define PERCEPTIVE_POLICY_ADAPTER_H

#include "policy_adapter.h"
namespace behavior_manager::policy_adapter {
std::unique_ptr<PolicyAdapter> CreatePerceptivePolicyAdapter(const Config &,
    const rl_policy::PolicyExecutorConfig &, std::unique_ptr<PolicyAdapter> behavior);
}

#endif // PERCEPTIVE_POLICY_ADAPTER_H
