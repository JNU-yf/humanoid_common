#!/usr/bin/env bash
# humanoid_common functional 用例：公共模块、policy_adapter 和 driver_runtime 跑通核心流程。
# 二进制内部已对维度/字段做断言（不一致即非 0 退出），此处再校验退出码 + 成功标志。
# 由 robot-test 调用，CWD = 模块根，二进制经 staging/bin 在 PATH 中。
set -uo pipefail

EX=example
failed=()

check() {  # $1=binary  $2=success-sentinel  $3=optional config
  local bin="$1" sentinel="$2" out rc
  shift 2
  if [[ $# -gt 0 && ! -f "$1" ]]; then
    echo "[FAIL] 配置缺失: $1"; failed+=("$bin(missing config)"); return
  fi
  out=$(timeout 30 "$bin" "$@" 2>&1) || {
    rc=$?
    echo "[FAIL] $bin 退出码 $rc"; tail -8 <<<"$out"; failed+=("$bin(exit=$rc)"); return
  }
  if ! grep -q "$sentinel" <<<"$out"; then
    echo "[FAIL] $bin 未见成功标志「$sentinel」"; tail -8 <<<"$out"; failed+=("$bin(missing sentinel)"); return
  fi
  echo "[OK] $bin"
}

check test_robot_base         "测试完成"       "$EX/robot_base/config_example.yaml"
check test_behavior           "测试完成"       "$EX/behavior_manager/config_example.yaml"
check test_transport_executor "全部测试完成"   "$EX/transport_executor/config_example.yaml"
check test_policy_adapter     "动态维度测试完成"
check test_driver_runtime     "测试完成"       "$EX/driver_runtime/config_example.yaml"
check test_runtime_timing     "runtime timing helpers: PASS"

if (( ${#failed[@]} )); then echo "humanoid-common functional: FAILED: ${failed[*]}"; exit 1; fi
echo "humanoid-common functional: PASS"
