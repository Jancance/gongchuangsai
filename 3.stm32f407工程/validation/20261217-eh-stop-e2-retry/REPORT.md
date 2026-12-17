# 2026-12-17 修回零后 STOP 遇 E2 误判（原因4）→ 有界重试

## 18:10 那趟的原因（DAP 回放 `g_x_home_samples` 全部 52 条）
- 监听 `tmp/dap-20261217-180916.jsonl`：启动 tick52005；tick55485 `g_eh_first_reason=4`；tick60893 `g_zone2_fault=1(HEALTH)`。
- DAP 实读：`g_eh_first_reason=4, command=0xfe, exchange=1, flags=226(0xE2), step=5, phase=9, elapsed=1720ms`；`g_group_extension_cause=4`；`g_startup_axes_cause=11`（startup_group.inc:198）；`g_eh_first_detail=[3,101,0,0,0,0,0,3,0,38]`。
- XHS 回放：seq21-34 `0x3b` 轮询返回 `0x07`（正在回零，eh_seen=1）→ seq35 `0x3b` 返回 `0x03`（回零结束）→ seq36 `0x36` 读位置 → seq37 `0x3a` 返回 `0x02`（按手册：Prf_TF=1 位置到达、**Ens_TF=0 未使能**）→ seq38 `0xfe(STOP)` 返回 `0xE2`（手册：参数/条件不满足；本例为驱动回零刚结束的短暂拒绝）→ `eh_control()` 只认 `Data[1]==02` → `eh_fail(4)`。
- 证据：随后 abort/stop 循环（seq39-52）里同样的 `0xfe` 在 tick 55455（约 0.15-0.2 s 后）返回 `0x02` 成功；说明不是真故障，而是**回零完了约 150ms 内驱动还不接 STOP**。上一版把“到位后等 0x35 零速”的两处等待删掉后，STOP 发得比原来早（旧流程的等待恰好多等了几十~几百 ms），就撞上了这个瞬时 E2。

## 修改（仅 `CHASSIS/USER/extension_home_only.inc`，承接 ec48ed93 的 phase0→2 / phase3→5）
- 新增 `static eh_stop_retry`（Begin 清零）。
- `case 5U`（STOP）：`eh_control(stop,4U)` 失败时，若 `eh_last_exchange==1 && eh_last_flags==0xE2` 且 `eh_stop_retry<20`，就 `eh_stop_retry++; return;` 下一拍（50ms/次，最多 ~1s）重试；其他失败或 20 次后仍 E2 仍 `eh_fail(4U)`。STOP 成功后 `eh_stop_retry=0` → phase6 ENABLE，其余（0x3a/0x35/0x36/3.5s hold 超时/11s/2.5s 超时）全部未动。
- `vehicle_parameters.h` 本轮未再改：中间环 YAW 181.7f、X 0.0f。

## 验证
- Keil ARMCC 5.06u7 重建 `Vehicle_Integrated`：0 Error(s), 0 Warning(s)；Code=302732 RO=18308 RW=7004 ZI=187084；加载镜像 sha256 `2af044ba6f03eff21a4a7c23894a631f8a170d05d3682dca2f196842bea74122`（321,444 B）；AXF 文件 sha256 `879b056e75e2aec8197a993bffce08ee46c072fff72636aaa0eae6a1874bdf8e`；`keil-integrated.log`、`source.diff`。
- 未跑 MATLAB（用户要求直接改）；未烧录、未实车、未推 GitHub。
- 若下一趟仍失败：若出现 phase8 的 0x35 零速 hold 3.5s 超时，或 STOP 重试 20 次耗尽，再看 DAP 新数据决定；若 0x35 持续非零但轴位置稳定，可再讨论用位置保持判据替代。
