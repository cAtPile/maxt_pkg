# BT 节点列表

本表收录[节点注册表](../../src/bt_core/bt_registry.cpp)中的自定义节点。点击节点名可查看实现。输入和输出均为行为树端口，等号后的值为声明的默认值。距离和高度单位为米，时长为秒，经纬度和转角为度。

导航节点的 `breakpoint_x`、`breakpoint_y`、`breakpoint_z` 表示导航中止时的原始本地位置。使用断点前应检查 `breakpoint_valid`。

## 飞行控制与导航

| 节点 | 输入（Input） | 输出（Output） | 功能概述 |
| --- | --- | --- | --- |
| [ConnectCheck](../../src/maxt_nodes/connect_check.cpp) | `map_x` (double = `0.0`)<br>`map_y` (double = `0.0`)<br>`fact_x` (double = `0.0`)<br>`fact_y` (double = `0.0`) | 无 | 等待飞控连接，使用地图和 SLAM 参考点初始化导航坐标。 |
| [Takeoff](../../src/maxt_nodes/takeoff.cpp) | `target_alt` (double = `0.5`) | `home_x` (double)<br>`home_y` (double)<br>`home_z` (double)<br>`return_z` (double) | 记录校准坐标系中的起飞点并爬升指定高度。返航高度 return_z 等于 home_z 加 target_alt。 |
| [Nav](../../src/maxt_nodes/nav/nav.cpp) | `x` (double)<br>`y` (double)<br>`z` (double)<br>`timeout` (double = `60.0`) | `breakpoint_x` (double)<br>`breakpoint_y` (double)<br>`breakpoint_z` (double)<br>`breakpoint_valid` (bool) | 飞往校准导航坐标系中的三维目标点。 |
| [NavRaw](../../src/maxt_nodes/nav/nav_raw.cpp) | `x` (double)<br>`y` (double)<br>`z` (double)<br>`timeout` (double = `60.0`) | `breakpoint_x` (double)<br>`breakpoint_y` (double)<br>`breakpoint_z` (double)<br>`breakpoint_valid` (bool) | 飞往 MAVROS 原始本地坐标系中的三维目标点，可用于返回断点或观察点。 |
| [NavGeo](../../src/maxt_nodes/nav/nav_geo.cpp) | `latitude` (double)<br>`longitude` (double)<br>`timeout` (double = `60.0`) | `breakpoint_x` (double)<br>`breakpoint_y` (double)<br>`breakpoint_z` (double)<br>`breakpoint_valid` (bool) | 保持启动时的本地高度，飞往指定经纬度并执行末端航向对齐。 |
| [NavAzimuth](../../src/maxt_nodes/nav/nav_azimuth.cpp) | `nav_n` (double)<br>`nav_t` (double)<br>`nav_a` (double)<br>`bp_x_raw` (double)<br>`bp_y_raw` (double)<br>`bp_z_raw` (double)<br>`timeout` (double = `60.0`) | `breakpoint_x` (double)<br>`breakpoint_y` (double)<br>`breakpoint_z` (double)<br>`breakpoint_valid` (bool) | 以原始本地基点为原点，按配置航向计算目标并导航。nav_n、nav_t、nav_a 分别为沿航向、向左和向上的位移。 |
| [NavAvoide](../../src/maxt_nodes/nav/nav_avoide.cpp) | `x` (double)<br>`y` (double)<br>`z` (double)<br>`timeout` (double = `60.0`)<br>`tolerance` (double = `0.1`) | 无 | 通过避障规划器飞往 MAVROS 本地坐标目标，按终点距离容差判断到达。 |
| [ReHeading](../../src/maxt_nodes/re_heading.cpp) | `timeout` (double = `60.0`) | 无 | 在当前位置调整机头，使航向对齐 nav/azimuth_angle。 |
| [Hover](../../src/maxt_nodes/hover.cpp) | `hover_duration` (double = `1.0`) | 无 | 在当前位置悬停指定时长。 |
| [Round](../../src/maxt_nodes/round.cpp) | `center_x` (double)<br>`center_y` (double)<br>`center_z` (double)<br>`radius` (double = `0.0`)<br>`angular_speed` (double = `30.0`)<br>`total_angle` (double = `360.0`)<br>`tolerance` (double = `0.3`)<br>`timeout` (double = `60.0`)<br>`ramp_time` (double = `2.0`) | 无 | 绕指定圆心飞行给定角度。半径为 0 时按当前位置计算，角速度单位为度/秒。 |
| [TouchDown](../../src/maxt_nodes/touch_down.cpp) | 无 | 无 | 控制无人机下降，确认着陆后上锁。 |

## 基点、位姿与航点

| 节点 | 输入（Input） | 输出（Output） | 功能概述 |
| --- | --- | --- | --- |
| [BasePointAzimuthFix](../../src/maxt_nodes/base_point_azimuth_fix.cpp) | 无 | `bp_x_raw` (double)<br>`bp_y_raw` (double)<br>`bp_z_raw` (double) | 采集当前位置在原始本地坐标系中的 XYZ，供后续按航向导航使用。 |
| [CapturePose](../../src/maxt_nodes/capture_pose_node.cpp) | `height_offset` (double = `0.0`) | `x` (double)<br>`y` (double)<br>`z` (double) | 读取有效的校准位置，输出 XYZ，其中 Z 加上 height_offset。 |
| [TraversePathGenerator](../../src/maxt_nodes/traverse_path_generator.cpp) | `origin_x` (double)<br>`origin_y` (double)<br>`length_x` (double)<br>`length_y` (double)<br>`coverage_step` (double) | `waypoints` (RegionWaypoints)<br>`waypoint_count` (int) | 根据矩形原点、两边长度和覆盖间距生成有序的二维遍历航点及其数量。 |
| [GetRegionWaypoint](../../src/maxt_nodes/get_region_waypoint.cpp) | `waypoints` (RegionWaypoints)<br>`index` (int) | `x` (double)<br>`y` (double)<br>`next_index` (int) | 按索引读取一个二维航点，并输出下一索引。 |

## 目标检测与处理

| 节点 | 输入（Input） | 输出（Output） | 功能概述 |
| --- | --- | --- | --- |
| [FoundCheck](../../src/maxt_nodes/found_check.cpp) | `topic` (string = `/aruco_center/content`)<br>`record` (bool = `true`) | `target_id` (string) | 检查最近的检测消息，有有效目标时返回成功并输出 ID，否则返回失败。record 为 true 时跳过已处理 ID。 |
| [TargetCheck](../../src/maxt_nodes/target_check.cpp) | `topic` (string = `/aruco_center/content`)<br>`record` (bool = `true`) | `target_id` (string)<br>`target_pose` (geometry_msgs::PoseStamped) | 持续读取检测并更新目标 ID 和观察位姿，保持 RUNNING。record 为 true 时跳过已处理目标并记录平均观察位置，为 false 时输出最近一次原始位姿。 |
| [ListRecordedTargets](../../src/maxt_nodes/list_recorded_targets.cpp) | `sort_by_distance` (bool = `true`) | `target_ids` (`vector<string>`)<br>`target_count` (int) | 从任务黑板列出已记录且待处理的目标，可按观察点距无人机的距离从近到远排序。 |
| [GetRecordedTarget](../../src/maxt_nodes/recorded_targets.cpp) | `target_ids` (`vector<string>`)<br>`index` (int) | `next_index` (int)<br>`target_id` (string)<br>`x` (double)<br>`y` (double)<br>`z` (double) | 按索引取得目标 ID，从任务黑板读取该目标的原始本地观察点 XYZ，并输出下一索引。 |
| [Guidance](../../src/maxt_nodes/guidance.cpp) | `target_id` (string)<br>`timeout` (double = `30.0`)<br>`tracking_duration` (double = `0.0`) | `message` (string) | 对指定目标执行视觉伺服。tracking_duration 为 0 时对齐一次，大于 0 时持续跟踪指定秒数。 |
| [SendGeoPose](../../src/maxt_nodes/send_geo_pose_node.cpp) | 无 | 无 | 将最近的有效 GPS 定位发布到 /QRCode_pose/Global_pose。 |

## 辅助动作

| 节点 | 输入（Input） | 输出（Output） | 功能概述 |
| --- | --- | --- | --- |
| [PlayAudio](../../src/maxt_nodes/play_audio.cpp) | `filename` (string) | 无 | 请求播放 filename 指定的 WAV 文件。 |
| [WaitStep](../../src/maxt_nodes/waitstep.cpp) | `wait_duration` (double = `1.0`) | 无 | 按 ROS 时间等待指定时长。 |
