# 2026-12-17 21:31 趟启动回零失败（g_eh_first_reason=3）：删掉使能后 0x35 零速门

## 现场（tmp/dap-20261217-213105.jsonl + DAP 实读 RAM）
- 53.225 s 按启动 → 55.931 s 出发 TRACK → 59.897 s `g_eh_first_reason 0→3` → 62.863 s `g_zone2_fault=1`(HEALTH) 停车；未到原料区，`g_extension_home_reference_deg=0` 从未建立。
- DAP 实读：`g_eh_first_phase=9`（保位确认态）、`g_eh_first_step=8`、`g_eh_first_command=0x3a flags=1`、`g_extension_home_elapsed_ms=4930`、
  `g_eh_first_detail=[3,3509,1,0,0,13,0,3,0,101]` → 保位超时 3509ms（=VEHICLE_EXTENSION_HOLD_TIMEOUT_MS 3500）、samples=0、delta=0mdeg、speed=13rpm。
- XHS 回放（seq72–101）：回零结束后 phase7/8 交替轮询 `0x3a`/`0x35`；`0x35` 速度字节在 0x0b~0x78（11~120 rpm）与 0 间跳变，从未形成确认；3.5 s 到期 → `eh_fail(3)` → 启动组 fail(11) → zone2 HEALTH(1)。
- 结论：卡在“STOP→ENABLE 之后要求 0x35 精确零速”（phase8）。这是之前 17:54 删掉回零后预 STOP 零速等待时特意保留的最后一道零速门；驱动使能后保位会偶发小抖动读数，导致偶发超时。

## 改动
`CHASSIS/USER/extension_home_only.inc` phase 8：删除 `0x35` 零速查询/回跳，直接 `eh_phase=9U`。
保留保护：phase7 `0x3a` 使能且无 fault 位；phase9 `0x36` 位置稳定判据（delta ≤ VEHICLE_EXTENSION_HOLD_POSITION_TOL_DEG=3.0°，samples=1）；保位总超时 3.5 s；总超时 11 s；STOP 的 E2 重试 20×50ms；回零结束 `0x3b` 检查。若轴真的在动，0x36 位置漂移超 3° 仍会 `eh_fail(5)` 停。

## 验证
- MATLAB R2020a 文本守卫 15 项 PASS（仅文本，无动态仿真/实车验收）。
- Keil 重建 `Vehicle_Integrated`：0 错误 0 警告，Code=302932。
- 加载镜像 sha256 `de33d0b461b9c69e2832473e603a309185d3dc6f7b38846577a0cb174d0e624c`（321,652 B）；AXF `b46d1dc7…`。
- 未烧录、未实车、未推 GitHub。
