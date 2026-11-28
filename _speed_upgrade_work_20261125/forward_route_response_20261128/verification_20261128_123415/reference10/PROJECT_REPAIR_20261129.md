# reference10 Keil 工程修复记录（2026-11-29）

## 原因

截图中的文件 `_speed_upgrade_work_20261125/forward_route_response_20261128/verification_20261128_123415/reference10/project/gongxun-f407.uvprojx` 只有 35,777 字节、909 行，末尾停在 `<FileName>app_serial_runtime.c</FileName><FileType>1</FileType><File>`，XML 解析报 `no element found: line 909, column 5`。这是工程文件被截断，不是 Keil 版本、工程路径或前进控制参数错误。

损坏原件已保留为 `gongxun-f407.uvprojx.truncated-original-20261129`。reference10 与 candidate20 的 608 个源码/工程类文件逐一 SHA 比较，仅工程 XML 不同。

## 修复

从完整的 candidate20 工程 XML 恢复 reference10 工程结构，并把 Integrated、Offline 两个 target 的 `APP_FORWARD_RESPONSE_TRIAL` 都从 2 改为 1。其余编译定义及源码保持同一快照。修复后的工程 XML 114,778 字节，可正常解析。

## 验证

- Keil MDK 5.38 / ARMCC 5.06u7 重建 `Vehicle_Integrated`：0 错误、4 条警告。4 条为基线清单已有的 `source_prepare.inc(229)` 及三个 `lift_ruler_adapter.c` configuration-excluded unreachable 警告。
- 重建 AXF 与交付 `delivery/reference10.axf` 的完整文件 SHA 不同（重建文件含不同的 ELF 调试/构建元数据）；`fromelf --bin` 抽取后的加载映像均为 60,044 字节且 SHA-256 完全相同：`499d6e9338246de0cf8b7fe49c39c20ac003d8f9609d8f07317c1c5cb5effc73`。
- 未运行 MATLAB（仅恢复工程 XML；源码、宏值与控制行为未变），未下载、未复位、未发送串口命令、未动车。

需求：R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；E `LOC-02/07`、`MOT-02/04`、`RUN-06`、`CAL-02/03`；Q `FIELD-05/OBS-03/QR-04`仍待官方答疑。
