# 行为树子树接口

以下 ID 对应 [子树 XML 目录](../../config/mission/subtree)。父树通过 `SubTreePlus` 映射需要共享的黑板键。表中的 `SUCCESS`、`FAILURE` 是行为树返回状态，`result` 是部分子树额外写入的字符串。基础节点的端口见[节点接口](nodes.md)。

## 坐标导航与区域覆盖

本表输入和坐标输出均为 `double`。经纬度、罗盘航向使用度，高度、位移和间距使用米。

| 子树 | 输入 | 输出与执行结果 |
|---|---|---|
| NavGeoTree | `Longitude, Latitude`：目标经度、纬度 | 调用 Geo2Local，转换成功后写入本地平面坐标 `local_x, local_y` 并返回成功。当前 XML 中的 NavRaw 已注释，调用时传入的 `Hight` 不参与执行。 |
| NavHeadingTree | `base_Longitude, base_Latitude`：基点经纬度；`headingYaw`：罗盘航向；`target_n, target_e`：相对航向向前、向右的位移；`home_raw_z, target_hight`：参考 Z 和高度增量 | 计算 `local_x, local_y` 及 `local_z = home_raw_z + target_hight`，再调用 NavRaw 飞向该点。转换或导航失败即返回失败。 |
| BoustrophedonTree | `base_Longitude, base_Latitude`：起点经纬度；`lenth_n, lenth_e`：矩形两边长度；`heading_yaw`：扫描方向；`coverage_step`：扫描间距；`home_raw_z, target_hight`：参考 Z 和巡航高度增量 | 生成往复式航点序列，在同一高度逐点执行 NavRaw。全部航点完成后返回成功，生成、取点或导航失败即终止。无专用结果键。 |
| PolygonCoverageTree | `Longitude1`～`Longitude4` 与 `Latitude1`～`Latitude4`：四个顶点的经纬度，按编号配对；`coverage_step`：扫描间距；`work_hight`：作业高度 | 生成覆盖航线，逐点将经纬度和高度传给 NavGeoTree。当前子树成功表示航点已生成并逐个完成坐标转换，实际飞行未启用。无专用结果键。 |

## 单航段检测、恢复与回访

下表中的“航段输入”均为 `double`，单位为米。调用前须完成起飞并采集固定基点。`bp_x_raw, bp_y_raw, bp_z_raw` 为基点的原始本地坐标，`nav_n, nav_t, nav_a` 依次为沿配置方向、向左、向上的位移。配置方向取自 `nav/azimuth_angle`。

“断点”包含 `breakpoint_valid`（bool，有效标志）及 `breakpoint_x, breakpoint_y, breakpoint_z`（double，中止导航时的原始本地坐标，米）。`tracking_duration` 为 double，单位为秒，0 表示只对准一次。`result, detected_target_id, guidance_message, last_id` 均为字符串。

| 子树 | 输入 | 输出与执行结果 |
|---|---|---|
| GuidanceRecoveryTree | 断点、`detected_target_id`（待对准目标 ID）、`tracking_duration` | 返回断点，执行 Guidance 并写入 `guidance_message`，随后发送地理位姿并再次返回断点。断点无效、导航或对准失败均返回失败；发送位姿失败仍执行最后一次导航。 |
| RollbackTargetTree | `tracking_duration`；可选 `last_id_param`（string，保存末位目标 ID 的 ROS 参数名）；读取共享任务黑板的目标记录 | 按执行开始时距无人机的三维距离由近到远回访待处理目标，可指定一个目标最后访问。逐个飞回记录位置并执行 Guidance；重新识别失败且消息为 `QR_NOT_VISIBLE` 时跳过该目标。无待处理目标或遍历结束时 `result=complete`，导航或其他伺服错误使其以 `failed` 退出。`detected_target_id`、`guidance_message`、`last_id` 分别为当前回访 ID、伺服结果、配置的末位 ID。 |

## README 中的调用示例与历史说明

以下内容保留了原 README 的示例。当前目录中没有 RollbackTargetTree、GuidanceRecoveryTree 和 PolygonCoverageTree 的 XML 文件。NavGeoTree 的高度接口也已变化，原示例和上方表格中的 `Hight` 已不适用。当前 [NavGeoTree.xml](../../config/mission/subtree/NavGeoTree.xml) 使用 `home_raw_z` 和 `target_hight` 计算高度并调用 NavRaw。

### 地图导航 NavMapTree

地图导航使用 `NavMapTree`。主树引入 `subtree/NavMapTree.xml`，将 `Takeoff` 的起飞点和航向输出映射到子树。地图坐标以起飞点为原点，X 向前、Y 向左、Z 向上，单位为米。`Map2Local` 使用爬升前记录的 local 航向（弧度）旋转水平位移，加上起飞点的 local 坐标，再由 `NavRaw` 执行导航。

```xml
<WaitArm />
<Takeoff target_alt="4" home_raw_x="{hx}" home_raw_y="{hy}" home_raw_z="{hz}" takeoff_yaw_raw="{yaw}" />
<SubTreePlus ID="NavMapTree" map_x="10" map_y="0" map_z="4"
             home_raw_x="{hx}" home_raw_y="{hy}" home_raw_z="{hz}" takeoff_yaw_raw="{yaw}" />
```

### 遍历引导子树

- `RollbackTargetTree.xml`：遍历结束后按距离从近到远返回记录点并伺服，跳过已完成目标。

`TargetCheck` 对同一 ID 的有效检测消息逐条累计，将无人机原始本地位置 x/y/z 的算术平均写入 `target_local_poses`，累计次数写入 `target_local_pose_sample_counts`。同一消息不会因重复 tick 被重复计数，跨航段继续累计；不同 ID 独立统计。姿态和时间戳沿用最新有效样本，`target_pose` 输出与黑板中的平均位姿一致。过期、未定位、非有限位置及已完成目标的样本不参与平均；`record="false"` 仍只检查可见性。若要重置记录，应同时清空位姿和累计次数。这是观察位置的平均，不是目标坐标估计，单次观测仍只能保留该位置。

`ListRecordedTargets` 默认启用 `sort_by_distance="true"`：以执行节点时无人机的原始本地位置为固定起点，按到各记录点的三维直线距离升序输出 ID，等距时按 ID 排列。一次生成整个列表，不在每次伺服后重新排序，也不保证全程最短路径。设置为 `false` 可恢复按 ID 排序。距离排序需要有效定位及同一坐标系的有效记录，否则节点失败；没有待处理目标时直接成功。

区域原点偏移、边长和航带间距在主任务 XML 中配置，方向使用 `nav/azimuth_angle`。子树不负责起飞、返航或降落，这些步骤由主任务编排。

导航中断后的 Guidance 使用 FoundCheck 成功时输出的 `target_id`，通过子树黑板传递并锁定，不再固定跟踪 ID 0。返回断点期间新出现的 ID 不会改写该目标。Guidance 启动日志显示目标 ID、跟踪时长和总超时；目标始终不可见时，达到总超时返回 `TIMEOUT`。

### 经纬度导航子树 NavGeoTree

任务 XML 可通过 `<include path="subtree/NavGeoTree.xml" />` 引入子树，再在任务序列中调用：

```xml
<SubTreePlus ID="NavGeoTree" Longitude="{target_lon}" Latitude="{target_lat}" Hight="{target_z}" />
```

经纬度使用 WGS84 十进制度。Geo2Local 以当前全球定位和原始 local 位置为参考，将目标投影到 MAVROS local 系（x 向东、y 向北），随后 NavRaw 飞向该点。`Hight` 为原始 local 系的目标 z 坐标，单位为米。

运行单航点仿真任务：`roslaunch maxt_pkg sim_navgeotree.launch`。仿真已启动时可追加 `sim:=false` 复用当前环境。任务起飞至 6 米，调用 NavGeoTree 飞往 `config/mission/sim_navgeotree.xml` 中的仿真航点，到达后返航并降落。

### 四角区域覆盖

在任务 XML 中包含 `subtree/PolygonCoverageTree.xml`，通过 `SubTreePlus` 调用
`PolygonCoverageTree`。输入 `Longitude1/Latitude1` 至 `Longitude4/Latitude4`
为凸四边形的四个角点（度），可乱序输入。`coverage_step` 为最大航带宽度（米），
`work_hight` 为 MAVROS 本地坐标系中的目标 Z（米）。调用前应已起飞且定位有效。
`PolygonCoverageWpG` 将南北跨度均分为向上取整的航带数，沿东西方向往返。

运行覆盖仿真任务可执行 `roslaunch maxt_pkg sim_polygon_coverage.launch`。
示例任务在 `config/mission/sim_polygon_coverage.xml` 中设置四个角点，以 6 米高度和
3 米覆盖间距执行遍历，完成后返航并降落。仿真已启动时可追加 `sim:=false` 复用当前环境。
例如跨度 5 米、覆盖宽度 2 米时，生成 3 条航带，实际间距约 1.67 米。
规划器以第一角点为投影原点，按米计算航带，再输出 WGS84 经纬度航点。子树逐点调用 `NavGeoTree`，由其完成坐标转换并使用 `NavRaw` 导航。

### 固定航向导航 NavHeadingTree

在任务 XML 的根元素内引入 `<include path="subtree/NavHeadingTree.xml"/>`。父树显式传入起飞节点记录的 `home_raw_z`，例如：

```xml
<WaitArm />
<Takeoff target_alt="2" home_raw_z="{home_raw_z}" />
<SubTreePlus ID="NavHeadingTree" base_Longitude="{longitude}" base_Latitude="{latitude}"
             headingYaw="0" target_n="5" target_e="1" target_hight="2" home_raw_z="{home_raw_z}" />
```

`Heading2Local` 将经纬度基准点转换到 MAVROS local ENU。水平位移以配置的机头方向为基准，`target_n` 向前为正，`target_e` 向右为正，单位为米。`headingYaw` 是该方向的罗盘航向角，正北为 0°，顺时针至正东为 90°。示例目标位于基准点以北 5 米、以东 1 米。该角度用于计算目标位置，机头朝向沿用 NavRaw 的控制方式。

`HightRef2Local` 输出 `z = home_alt + target_hight`。子树将起飞点的 `home_raw_z` 传给 `home_alt`。`target_hight` 表示相对起飞点的高度（米），示例中的 2 表示起飞点上方 2 米。

运行固定航向仿真任务：

```bash
roslaunch maxt_pkg sim_navheading.launch
```

在 `sim_navheading.xml` 开头的 `SetBlackboard` 节点中统一设置任务参数。当前起飞高度和目标高度均为起飞点上方 6 米，航向为正东，目标位于仿真基准点以东 5 米，到达后返航降落。

### 矩形牛耕遍历 BoustrophedonTree

任务 XML 可用 `<include path="subtree/BoustrophedonTree.xml" />` 引入子树。例如：

```xml
<SubTreePlus ID="BoustrophedonTree" base_Longitude="{base_Longitude}" base_Latitude="{base_Latitude}"
             lenth_n="30" lenth_e="18" coverage_step="6" heading_yaw="0"
             home_raw_z="{home_raw_z}" target_hight="6.0" />
```

基准经纬度指定矩形角点。子树沿南北方向往返、向东西方向换带，并在 `HightRef2Local` 算出的 MAVROS local 高度巡航。示例将 `Takeoff` 输出的 `home_raw_z` 作为高度基准，巡航高度设为起飞点上方 6 米。边长和航带间距以米计，负边长表示反方向。上述配置产生 3 条航带、6 个航点。

单独使用 `TraversePathGenerator` 时，可设置 `heading_yaw`（罗盘角，单位度，默认 0，顺时针为正）。此时 `lenth_n` 沿指定航向，`lenth_e` 沿其右侧，输出为相对于 local 原点的绝对 XY 坐标。

### 二维码巡检航段 PatrolNavTree

任务 XML 可通过 `<include path="subtree/PatrolNavTree.xml"/>` 引入巡检航段。
启动识别后，向 `PatrolNavTree` 传入 MAVROS 原始本地坐标 `target_x/y/z`（米）。
航行时 `QrCenterReciver` 按二维码 ID 累计收到消息时的飞机水平位置；航段结束时停止采集。
同一任务的多个航段共享样本，执行 `<QrInfo/>` 可在 INFO 日志查看各 ID 的平均位置和样本数。

### 单个二维码回访与视觉对准

巡检完成后可调用 `TargetServoTree`。父树需 include `subtree/TargetServoTree.xml`（路径相对父树文件调整），并传入二维码字符串 ID 和 MAVROS 原始局部坐标系的绝对 Z（米）。例如：

```xml
<SubTreePlus ID="TargetServoTree" target_id="QR002" target_z="{return_z}" />
```

`TargetSelect` 从同一任务的 `QrCenterReciver` 记录中按 ID 查找，输出观测时飞机位置的平均 XY（`TargetQr_x`、`TargetQr_y`，double，米）。调用期间需保持二维码识别开启，并启用 qr_center 的 `run_guidance`。找到记录后，子树依次执行 NavRaw 回访、Guidance 对准同一码、SendGeoPose 上报对准时飞机的 GPS 定位。若缺少该码记录、导航失败或对准失败，子树返回 FAILURE，跳过上报。

## GeoWPTraverseTree

[GeoWPTraverseTree](../../config/mission/subtree/GeoWPTraverseTree.xml) 接收 `waypoints`（RegionWaypoints，每项依次为经度、纬度，单位为度）、`waypoint_count`（int）、`home_raw_z` 和 `target_hight`（double，单位为米）。HightRef2Local 在循环前计算巡航高度。每轮 Repeat 由 GetRegionWaypoint 取点，Geo2Local 根据当前定位转换为本地 x、y，NavRaw 到达后再处理下一点。任一步失败即停止遍历并返回失败。

## RubbonMissionTree

[任务主树](../../config/mission/test/RubbonMission.xml)完成连接检查、自动解锁和起飞，直接调用 ReHeading 将罗盘航向调整至 `heading_yaw`（默认 85°）。相对高度 `work_alt` 默认为 6 米。

[RubbonMissionTree](../../config/mission/subtree/RubbonMissionTree.xml) 接收 `home_raw_z`（起飞点本地 Z）和 `target_hight`（相对高度），均为 double，单位为米。子树读取 ROS 字符串参数 `/TargetString`，加载 `config/waypoint_list.yaml`，按 `BHMFQT` 依次对应文件中的第 1 至 6 个航点。暗号 `QHB` 依次选择第 5、2、1 个航点，允许重复。将 `MissionWPs` 和 `MissionWPnum` 直接传给 GeoWPTraverseTree。

调整航向或子树失败时，主树仍尝试返航，返航成功后调用 TouchDown，保留原任务失败结果。返航失败时主树返回失败，不执行 TouchDown。

两个入口都要求显式传入 `TargetString`。**启动前请替换 YAML 示例坐标并核对场地范围。任务会自动解锁，暗号和航点在起飞后读取。**

- 仿真入口为 `launch/sim/sim_rubbon_mission.launch`，例如 `roslaunch maxt_pkg sim_rubbon_mission.launch TargetString:=QHB`。
- 试飞入口为 `launch/test/rubbon_mission.launch`，默认使用已运行的 MAVROS。传入 `run_mavros:=true` 可由启动文件启动 MAVROS。`run_uav` 默认为 false，它控制配套模块，无法阻止任务树自动解锁。
