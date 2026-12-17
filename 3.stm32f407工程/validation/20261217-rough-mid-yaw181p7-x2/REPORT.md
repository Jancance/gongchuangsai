# 2026-12-17 粗加工中间环 YAW 181.7° + X 目标 2.0mm（E，直接改参数）

- 用户 17:51 指示：在 182° 基础上「多逆时针 1.7°」并把「X 轴电机再多 2mm」，且明确「直接改参数」（不跑仿真）。
- 改动 `3.stm32f407工程/USER/vehicle_parameters.h`：
  - L256 `VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG {220.7733948f,182.0f,141.7386353f}` → `{220.7733948f,181.7f,141.7386353f}`（中间环 yaw 181.7f）
  - L257 `VEHICLE_STAGE3_STANDALONE_RING_X_MM {6.7747145f,0.0f,5.1800671f}` → `{6.7747145f,2.0f,5.1800671f}`（中间环 X/伸缩目标 0 → +2.0mm）
  - 其他两环、storage 表、深度、速度/保护阈值未动。
- 生效路径：`g_stage3_target_x[]` 初值即该宏（`stage3_cycle.inc:17`），`S3_LockConfig` 赋 `s3_x[i]=g_stage3_target_x[i]`（:466）；`S3_Config` 范围检查 0..170mm 通过（2.0）。
- 行为变化提示：中间环 x 由 0 变 2.0mm 后，`stage3_cycle.inc:1297/1309` 的「x==0 且伸缩在家」快捷分支不再对中间环生效，改走正常 SPF_EXT 到 2mm 的动作；这是“多伸 2mm”的预期路径。三靶示教（:434/437）仍会在运行期覆盖 `g_stage3_target_yaw/x[]`。
- 构建：Keil ARMCC 5.06u7 重建 `Vehicle_Integrated` **0 Error(s), 0 Warning(s)**；Code=302768 RO=18312 RW=7000 ZI=187080；加载镜像 sha256 `e7ff2fde3887576ddfbf8404a846fcfb50e09171616bddb0ad8df473ca6fe6a5`（321,488 B），AXF 文件 sha256 `7469ef0fdfc7a8071d6ce453255fa985bd27c61b3ade5a5194cf088ba6836caf`。log `keil-integrated.log`。
- 未做：未烧录、未实车、未跑 MATLAB（按用户要求直接改）；未推 GitHub。
- 核 R RUN-01/04、PWR-01、MECH-01/02；E 粗加工放置角/X参数；官方 Q 不变。回滚：181.7→180.0、2.0→0.0。
