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
| NavgeoDetectTree | 航段输入 | 同时执行方位导航和目标检测。到达时返回成功且 `result=complete`；先在 `/aruco_center/content` 检出目标时，中止导航并返回成功，写入 `result=found` 和 `detected_target_id`。调用方用断点有效标志判断能否恢复。失败时 `result=failed`。 |
| GuidanceRecoveryTree | 断点、`detected_target_id`（待对准目标 ID）、`tracking_duration` | 返回断点，执行 Guidance 并写入 `guidance_message`，随后发送地理位姿并再次返回断点。断点无效、导航或对准失败均返回失败；发送位姿失败仍执行最后一次导航。 |
| TraverseDetectTree | 航段输入、`tracking_duration` | 调用 NavgeoDetectTree。发现目标即执行 GuidanceRecoveryTree，恢复成功后重新执行同一航段，直到到达并写入 `result=complete`；检测导航或恢复失败则以 `result=failed` 退出。可映射 `guidance_message` 读取伺服结果。每次重新检测都会清空 `detected_target_id`，航段结束时该键可能为空。 |
| TraverseRecoreTree | 航段输入 | 飞行中持续从 `/qr_center/content` 检测目标，记录观测后继续当前航段。`detected_target_id` 为本段最近记录的 ID，未检出时为空。平均观测位置保存在共享任务黑板 `target_local_poses`，可跨航段累积。到达时 `result=complete`，失败时为 `failed`。 |
| RollbackTargetTree | `tracking_duration`；可选 `last_id_param`（string，保存末位目标 ID 的 ROS 参数名）；读取共享任务黑板的目标记录及已处理集合 `processed_qr` | 按执行开始时距无人机的三维距离由近到远回访待处理目标，可指定一个目标最后访问。逐个飞回记录位置并执行 Guidance；重新识别失败且消息为 `QR_NOT_VISIBLE` 时跳过该目标。无待处理目标或遍历结束时 `result=complete`，导航或其他伺服错误使其以 `failed` 退出。`detected_target_id`、`guidance_message`、`last_id` 分别为当前回访 ID、伺服结果、配置的末位 ID。 |
