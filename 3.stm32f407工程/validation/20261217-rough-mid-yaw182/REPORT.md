# 2026-12-17 粗加工中间环放置 YAW 182°（E，替代 183°，未烧录）

- 背景：`5c668720` 已把 `VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG` 中间环设为 183.0f（+3°）。用户现场试后口述「3° 太多，改成逆时针 2° 就行」→ 183.0f → **182.0f**。
- 改动：`3.stm32f407工程/USER/vehicle_parameters.h:256`
  `VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG {220.7733948f,183.0f,141.7386353f}` → `{220.7733948f,182.0f,141.7386353f}`；其他两环、storage 表、深度等均未动。
- 验证：按用户 17:44 明确要求「不用仿真那些了直接改就行」，本轮**未跑 MATLAB**（上一轮 183° 的 MATLAB 文本检查见 `../20261217-rough-mid-yaw183/`）。Keil ARMCC 5.06u7 重建 `Vehicle_Integrated`：**0 Error(s), 0 Warning(s)**；Code=302768 RO=18312 RW=7000 ZI=187080；log `keil-integrated.log`。本次构建加载镜像 sha256 `4ebc9155199b8f455f139daed6a745efad0bc269474e52c5348e6cd1164247e7`（321,484 B），AXF 文件 sha256 `549e321148bcb3756be5ff64b8dde6ad73b9130b5296e5da194f25a551657d65`。
- 备注（183° 版实车监听 `tmp/dap-20261217-174031.jsonl`）：板载镜像 67d5e4ce…（=183° 版）；约 tick 108384 启动，跑至 legs=3、stage3 在粗加工放置流程（item/phase 17–21）中，tick 174120 出现 `g_zone2_fault=8`、`g_stage3_fault=8`（stage3_state 5→9，来源为 `g_it_cause`），约 3 s 后板子重启回 IDLE 待机。该 fault 未在本轮排查（用户现场称「ok了」）；如非人为复位需另行查。
- 未做：182° 版未烧录、未实车；未推 GitHub（仅本地提交）。
- 需求：核 R RUN-01/04、PWR-01、MECH-01/02；E 粗加工放置角参数；官方 Q 不变。
