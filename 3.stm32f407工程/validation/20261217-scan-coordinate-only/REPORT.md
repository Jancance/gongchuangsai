# 2026-12-17 扫码点仅坐标调整与路径改动撤回

本记录覆盖 `../20261217-scan-middle/REPORT.md` 中的扫码路径修改与对应构建结论；该旧报告的“精确过点”测试针对已撤回候选，不能用于当前版本。中靶补偿仍保留。当前主工程入口为 `D:/Desktop/工创赛/3.stm32f407工程/gongxun-f407.uvprojx`，HEAD 52cab296，本任务未提交、推送、接板、烧录、触发运动或修改其他工作树。

## 已完成的最小修改

| 本任务触及的产品文件 | 修改前（上一候选）→当前 | 相对本轮前 before/ 基线 |
| --- | --- | --- |
| CHASSIS/USER/zone2_nav_path.c | 逐块反向撤回 PrepareQr 的四个差异块，恢复 blocked 条件选择、side_to_north、原对角分支及其速度条件；撤销新增160mm引导点和保留暂存点的改写 | 全文件逐字节一致；未整文件回退 |
| CHASSIS/USER/vehicle_tuning.h | 恢复原宏顺序与派生方向：FORWARD_CM=20，SCAN_X=(START1_X+START2_X)/2，SCAN_Y=START1_Y+FORWARD_CM*10 | 仅 FORWARD_CM 从15变20，故X仍1200、Y从300变350；关联数值注释同步 |
| CHASSIS/USER/zone2_nav_path.h | 移除本轮新增 vehicle_tuning.h include；QR_Y从宏引用恢复为数值350 | 仅 ZONE2_QR_Y_MM 从300变350 |

原 A*、插点、平滑、分支、障碍处理、控制算法、保护、扫码时序、重试与超时均未新增或修改。`baseline-navigation.diff` 和 `verify.py` 的字节断言确认导航相对本轮前只存在上述坐标参数及数值注释差异。无新算法或仿真指标，本次用基线字节比较与主工程重编核验，不沿用旧候选过点结果。

## 原有分支的实际含义

`PrepareQr` 原选择 `blocked ? FIELD_SCAN_Y_MM : ZONE2_QR_Y_MM` 已恢复。cell7占用时走前者、否则走后者；两者本次均为350，因此不会在此选择另一个扫码Y。`Station(2)` 仍取 FIELD_SCAN_X/Y，即(1200,350)。

原对角捷径、侧向拼接、折返停车以及几何失败后回退保持。原对角分支条件为 startup、scan.y等于QR_Y、离站首格中心X等于scan.x、离站下一参考点Y更大且至少三个入站点，随后还检查暂存点在半格Y、侧方点X不同且Y介于暂存Y与300之间。满足时依旧删除该暂存节点并置 side_to_north；没有为保证压点关闭此分支。原 qr_stop 仍由入出向量反向共线判定；其他连续通过与原平滑仍在，因此坐标参数设为350不代表实车必停或曲线精确经过该点。

扫码重试仍保存 route.reference.points[qr_edge]，qr_returning 时仍跳过普通 Station 覆盖；本任务未改变其条件和逻辑。原有局部拼接可能选择其他引导点或回退形状，不能把这些路线点都称为扫码目标改变。

## 保留范围与视觉核查

对上一任务 source_manifest.json 六个产品/工程文件的进入时哈希均先核验匹配。中靶 stage3_cycle.inc、integration10_complete.inc 与已有脏改 gongxun-f407.uvprojx 前后哈希不变，见 audit.json。用户原有 rough_console.py 与 ServoAdjust.uvprojx 改动保留。

上一任务 REPORT.md 声明不改Pi，audit.json仅列五个STM32产品文件且 hardware_accessed=false；本次开始和结束的 Git 已跟踪文件状态亦无Pi/视觉文件新增修改。未发现需要撤销的本轮Pi/视觉误改，本次只读核查，未操作Pi或视觉文件。上述为本地差异和既有记录证据，Git状态不能单独证明远端设备文件从未写入。

## 验证与哈希

2026-12-17T08:30:44Z 生成最新 `keil-integrated-rebuild.log`：实际主工程 Vehicle_Integrated 完整重编，0 Error(s)、0 Warning(s)，Code=303004、RO=18308、RW=7000、ZI=187116，耗时5秒。编译前后字节断言通过，git diff --check（cr-at-eol）通过。当前AXF为本次重编产物；旧 scan-middle/image 中镜像不是当前产物。

| 文件 | 当前SHA256 |
| --- | --- |
| zone2_nav_path.c（与本轮前基线相同） | 4682e08958766c1b13aeb7e43307758ccb9114d7a6ec62a1747ee0f1a874b3bb |
| zone2_nav_path.h | f45485a039d85d8e5b80f5a24c274dc4ba03983bc56f51876f93e39a1ca2a87e |
| vehicle_tuning.h | 5977f5202bdf0707649332585b563d5cb60692244938466f4652bab515fedba6 |
| Objects/Vehicle_Integrated/Vehicle_Integrated.axf | 26cc7908da8cff429d3e1434cfc3dd9fb45abab6e32dc8539142b47b56204d0a |
| keil-integrated-rebuild.log | 73f1b5e34d6a3b495ea1e87d8c7d4ecb63876fb064474fafcf1b5d21f82122e6 |

各文件本轮前/上一候选/当前三方完整哈希在 audit.json。旧中靶补偿的MATLAB与软件证据仍指旧报告，其源码本任务未变；本次无硬件或实车验收。交接文档由协调者汇总，不重复修改。

核对 R：FIELD-01/02/06、QR-01/07、RUN-01/02/03；E：FIELD-03、LOC-02/03/05/06/07、RUN-05/06。本次坐标属于E，R不变，FIELD-05和QR-04等官方Q继续待技术答疑确认。未闭环：真实扫码效果和停位、原路线车道净空、原中靶补偿实测以及既有故障8/伸缩零位偏差；没有新增保护或为修切角再改路线。
