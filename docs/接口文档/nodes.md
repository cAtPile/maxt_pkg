# 行为树节点接口

节点名和端口名可直接用于行为树 XML。下表中，未单独标注类型的端口均为 `double`，位置、距离和高度以米计，时长以秒计，经纬度以度计。`string` 表示 `std::string`，“—”表示该方向没有 BT 端口。类型按节点基类区分为同步动作、有状态动作和条件。

节点通过 `<mavkit/time.hpp>` 获取时间。`mavkit::time::now()` 返回 ROS 时间，启用仿真时间时跟随 `/clock`。`wallNow()` 返回系统时间，`steadyNow()` 返回单调时间。后两者均不随仿真暂停。

节点通过 `<mavkit/params.hpp>` 读取 ROS 参数。`mavkit::params` 统一管理参数路径、默认值和标量类型转换。`NavRaw` 构造时读取位置容差，启动时读取保持超时。`ConnectCheck`、`Guidance`、`Takeoff`、`TouchDown` 和 `ReHeading` 每次启动时读取配置。`TargetList` 和 `ParamDeliver` 每次执行时重新读取。

`SimSendMsg`、`SendGeoPose`、`ReportPath`、`QrCenterReciver` 和 `QrDetectorCheck` 通过 `<mavkit/mission_topics.hpp>` 收发任务数据。mavkit 负责话题名、队列长度、锁存设置和 ROS 消息转换。`GeoPublisher` 分别缓存 GPS 和局部位置，节点发送时要求两者均有效且在最近 2 秒内收到。

`NavAvoide` 通过 `<mavkit/planner_topics.hpp>` 中的 `PlannerTopics` 发布目标、接收 `PlannerCommand` 并转发里程计和点云。每次启动后，须已转发里程计与点云，且目标订阅端和指令发布端均已连接，才可发送目标。节点在 tick 内轮询独立队列，停止时取消订阅并清空队列。

`ReHeading` 和 `NavAvoide` 使用 `<mavkit/transforms.hpp>` 中的 `mavkit::transforms`。`yawOf` 提取航向角（弧度），`fromYaw` 构造四元数。`rotateVector` 将机体线速度旋转到局部坐标系，四元数无效时跳过该帧。`FrameTransformer::transformCloud` 按点云时间戳查询目标坐标系变换，`NavAvoide` 等待最多 30 毫秒，失败时限频告警并跳过该帧。

`Guidance` 通过 `<mavkit/guidance_client.hpp>` 中的 `mavkit::GuidanceClient` 非阻塞检查连接、发送和取消目标、接收反馈、查询状态及结果。节点使用纯 C++ 类型 `mavkit::GuidanceGoal` 和 `mavkit::GuidanceFeedback`，客户端内部复用 `ActionClient` 并转换 ROS 消息。反馈沿用已有回调线程，节点在 tick 中推进状态。

## 飞行控制

| 节点 | 类型 | 功能 | 输入 | 输出 |
|---|---|---|---|---|
| ConnectCheck | 有状态动作 | 等待飞控连接，超时返回失败 | — | — |
| MapAlignment | 同步动作 | 使用对应参考向量标定航向偏移 | `map_x, map_y` 地图参考点；`fact_x, fact_y` 对应的 SLAM 参考点 | — |
| AutoArm | 有状态动作 | 自动请求解锁并确认 OFFBOARD | — | — |
| WaitArm | 有状态动作 | 等待外部解锁并确认 OFFBOARD | — | — |
| Takeoff | 有状态动作 | 已解锁且处于 OFFBOARD 时爬升到指定相对高度 | `target_alt` 起飞高度增量 | `takeoff_yaw_raw` 爬升前采样的本地偏航角（弧度）；`home_raw_x, home_raw_y, home_raw_z` 起飞点原始本地坐标；`takeoff_target_z_raw, return_z` 起飞点 Z 加高度增量 |
| Hover | 有状态动作 | 在当前位置定时悬停 | `hover_duration` 悬停时长 | — |
| Px4Hold | 有状态动作 | 请求并确认 PX4 Hold 模式 | — | — |
| WaitStep | 有状态动作 | 等待指定时长 | `wait_duration` 等待时长 | — |
| ReHeading | 有状态动作 | 保持位置并调整航向 | `azimuth_angle` 必填绝对罗盘航向（度，北为 0°，顺时针为正），`timeout` 超时时长 | — |
| Round | 有状态动作 | 绕指定圆心飞行 | `center_x, center_y, center_z` 圆心；`radius` 半径（0 为自动）；`angular_speed` 角速度（度/秒）；`total_angle` 转角（度）；`tolerance` 到达容差；`timeout` 超时；`ramp_time` 加减速时长 | — |
| TouchDown | 有状态动作 | 保持水平位置下降，确认着陆后锁桨 | — | — |

## 导航与坐标转换

下表的“断点”代表四个输出端口：`breakpoint_x, breakpoint_y, breakpoint_z`（double）为导航断点坐标，`breakpoint_valid`（bool）表示该断点是否有效。

| 节点 | 类型 | 功能 | 输入 | 输出 |
|---|---|---|---|---|
| Map2Local | 同步动作 | 将相对起飞点的前、左、上坐标转换为原始 local 坐标 | `map_x/y/z`、`home_raw_x/y/z`、`takeoff_yaw_raw`（弧度） | `local_x/y/z` |
| NavRaw | 有状态动作 | 导航至原始本地坐标点 | `x, y, z` 目标坐标；`timeout` 从轨迹开始计时，默认 60 秒，超时失败；`accept_hold_timeout` 默认 true，设为 false 时末端对齐超时也返回失败 | 断点 |
| BasePointAzimuthFix | 同步动作 | 采集方位导航基点 | — | `bp_x_raw, bp_y_raw, bp_z_raw` 基点原始本地坐标 |
| CapturePose | 有状态动作 | 采集当前位置并叠加高度偏移 | `height_offset` 高度增量 | `x, y, z` 采集坐标，Z 已加偏移 |
| Geo2Local | 同步动作 | 将经纬度转换为本地平面坐标 | `longitude, latitude` 经度、纬度 | `x, y` 本地目标坐标 |
| Heading2Local | 同步动作 | 根据地理基点、航向和位移计算本地目标 | `base_Longitude, base_Latitude` 基点经纬度；`headingYaw` 罗盘航向（度）；`target_n, target_e` 向前、向右位移 | `x, y` 本地目标坐标 |
| HightRef2Local | 同步动作 | 将相对高度换算为目标 Z | `home_alt` 参考高度；`target_hight` 高度增量 | `z` 两者之和 |

## 航点与任务协作

`RegionWaypoints` 是按访问顺序排列的 XY 航点数组，C++ 类型为 `std::vector<std::array<double, 2>>`。

| 节点 | 类型 | 功能 | 输入 | 输出 |
|---|---|---|---|---|
| ParamDeliver | 同步动作 | 读取 ROS 参数并写入当前黑板 | `launch_param`（string）ROS 参数名 | `blackboard_param`（bool、int、double 或 string）参数值 |
| LogReport | 同步动作 | 通过 ROS 日志模拟上报 | `input`（string）日志正文 | — |
| LoadWaypoints | 同步动作 | 按 YAML 书写顺序加载航点 | — | `waypoints`（RegionWaypoints）经纬度列表 |
| Transformer | 同步动作 | 按暗号选取并排列航点 | `TargetString`（string）暗号、`WPlib`（RegionWaypoints）航点库 | `MissionWPs`（RegionWaypoints）任务航点、`MissionWPnum`（int）航点数 |
| TraversePathGenerator | 同步动作 | 生成矩形区域遍历航线 | `origin_x, origin_y` 起点；`lenth_n, lenth_e` 两方向边长；`heading_yaw` 罗盘航向（度）；`coverage_step` 扫描间距 | `waypoints`（RegionWaypoints）航点序列；`waypoint_count`（int）航点数 |
| PolygonCoverageWpG | 同步动作 | 根据四个地理顶点生成覆盖航线 | `Longitude1`～`Longitude4`、`Latitude1`～`Latitude4` 对应顶点经纬度；`coverage_step` 扫描间距；`work_hight` 作业高度 | `waypoints`（RegionWaypoints）航点序列；`waypoint_count`（int）航点数；`z` 作业高度 |
| GetRegionWaypoint | 同步动作 | 按索引读取一个航点 | `waypoints`（RegionWaypoints）航点序列；`index`（int）当前索引 | `x, y` 航点坐标；`next_index`（int）下一索引 |
| FoundCheck | 条件 | 检查检测话题是否有有效目标 ID | `topic`（string）检测话题；`record`（bool）是否记录 | `target_id`（string）检测到的 ID |
| TargetCheck | 有状态动作 | 获取目标 ID 及检测位置 | `topic`（string）检测话题；`record`（bool）是否记录观测 | `target_id`（string）目标 ID；`target_pose`（geometry_msgs::PoseStamped）记录时取平均观测位置，否则取最近原始位姿 |
| ListRecordedTargets | 同步动作 | 列出已记录目标并安排访问顺序 | `sort_by_distance`（bool）是否按距离排序；`last_id_param`（string）指定末位目标 ID 的 ROS 参数名 | `target_ids`（std::vector<std::string>）有序 ID 列表；`target_count`（int）数量；`last_id`（string）配置的末位 ID |
| GetRecordedTarget | 同步动作 | 按索引查找已记录的目标位置 | `target_ids`（std::vector<std::string>）ID 列表；`index`（int）当前索引 | `target_id`（string）所选 ID；`x, y, z` 记录位置；`next_index`（int）下一索引 |
| Guidance | 有状态动作 | 对准或持续跟踪指定目标 | `target_id`（string）目标 ID；`timeout` 超时；`tracking_duration` 跟踪时长（0 为单次对准） | `message`（string）完成原因或服务端结果 |
| UgvCowork | 有状态动作 | 向地面车发送目标并等待到达 | `action_name`（string）动作服务名；`follow_drone`（bool）是否随无人机更新目标；`timeout` 超时；`update_period` 最小更新间隔；`target_tolerance` 触发更新的水平位移；`settle_time` 接受到达前最终目标需保持的时长 | `message`（string）完成原因 |
| SendGeoPose | 同步动作 | 通过 ROS 发布地理位姿 | — | — |

### ParamDeliver

在任务节点的 launch `<node>` 内声明私有参数，例如 `<param name="waypoint_group" type="int" value="2" />`。行为树中使用以下节点读取参数。

```xml
<ParamDeliver launch_param="waypoint_group" blackboard_param="{group_id}" />
```

输出端口映射到黑板键 `group_id`，后续节点通过 `{group_id}` 读取。相对参数名从任务节点的私有命名空间解析，全局参数使用以 `/` 开头的绝对名称。launch 的 `<arg>` 需要先通过 `<param>` 写入 ROS 参数服务器。

每次执行重新读取，保留 `bool`、`int`、`double` 或 `string` 类型。请让参数类型与下游端口一致。写入成功返回 `SUCCESS`，端口为空、参数缺失、类型不支持或写入失败时返回 `FAILURE`。

### LogReport

每次执行时读取黑板键 `message` 中的字符串，通过 `ROS_INFO` 原样输出并返回 `SUCCESS`。读取失败时返回 `FAILURE`。

```xml
<LogReport input="{message}" />
```

### LoadWaypoints

每次执行通过 `mavkit::getPackagePath("maxt_pkg")` 定位包目录，读取包内 `config/waypoint_list.yaml`，按文件书写顺序输出全部航点，不按名称或编号排序。每项为 `[longitude, latitude]`（经度、纬度，单位为度）。`GetRegionWaypoint` 读取时，`x` 对应经度，`y` 对应纬度，不能直接作为本地坐标使用。

```xml
<LoadWaypoints waypoints="{waypoints}" />
```

写入成功返回 `SUCCESS`。文件读取或解析失败、顶层不是非空映射、经纬度缺失或无法转换为数字、输出写入失败时返回 `FAILURE`。

### Transformer

按 `TargetString` 从左到右选取航点，保留重复项。大写字母 `B、H、M、F、Q、T` 依次对应航点库第 1 至 6 项。暗号写在 YAML 注释中，调整文件顺序时需同步更新 `transformer_node.cpp` 中的 `codes`。

```xml
<LoadWaypoints waypoints="{WPlib}" />
<Transformer TargetString="QHB" WPlib="{WPlib}" MissionWPs="{MissionWPs}" MissionWPnum="{MissionWPnum}" />
```

示例按第 5、2、1 项输出，数量为 3。输出仍为经纬度，接入本地坐标遍历子树前需转换坐标。成功写入两个输出后返回 `SUCCESS`。输入读取失败、暗号为空、字符无对应航点或写入失败时返回 `FAILURE`。

## 二维码回访节点

### TargetList

同步动作节点，无输入端口。读取 ROS 参数 `/qr_center/target_id` 和 `/qr_center/report_id`，按配置顺序去重，只保留有巡检坐标记录的编号，再输出 `target_ids`（`std::vector<std::string>`，二维码编号列表）和 `target_num`（`int`，列表长度）。两个输出端口均需绑定黑板变量。缺少配置时返回 FAILURE。

列表为空时输出零并返回 SUCCESS，TargetServoTree 跳过伺服循环。

### TargetSelect

每轮读取无人机当前原始局部 XY，在双向端口 `target_ids` 的剩余编号中选择水平距离最近的一项。距离相同时优先选择配置顺序靠前的编号。输出 `target_id` 和巡检均值坐标 `TargetQr_x/y`（米），并将剩余列表写回同一端口。子树先执行 NavRaw 和 Guidance。伺服成功后执行 SendGeoPose；回访未见当前码（`QR_NOT_VISIBLE`）时跳过坐标上报并继续下一个编号。导航、其他伺服错误或上报失败会结束循环。
