# 任务看板位姿接口

在机载端加载 catkin 工作空间后启动节点，将示例 IP 和端口替换为地面站后端地址。

```bash
rosrun maxt_pkg route_http_bridge.py _endpoint_url:=http://192.168.1.10:8000/api/mission_table/pose
```

节点订阅 `/mavros/local_position/pose`（geometry_msgs/PoseStamped），默认以 20 Hz 检查更新。可通过私有参数 `rate_hz` 修改频率，`timeout_s` 设置网络超时（默认 2 秒）。发送失败后，下个周期重试当时最新的位姿。

地面站后端应实现 `PUT /api/mission_table/pose`，接收 Content-Type 为 application/json 的请求，更新当前位姿并返回 2xx，例如 204。单机请求示例：

```json
{"stamp":{"secs":10,"nsecs":500000000},"frame_id":"map","position":{"x":1.0,"y":2.0,"z":3.0},"orientation":{"x":0.0,"y":0.0,"z":0.0,"w":1.0},"global_position":{"latitude":31.2304,"longitude":121.4737,"stamp":{"secs":10,"nsecs":400000000}}}
```

顶层 `stamp` 和 `frame_id` 来自本地位姿消息头。`position` 为该坐标系中的局部位置（米），`orientation` 为姿态四元数。

每次上传本地位姿时，转发器同时报告飞机的 `global_position`。该字段取自最近收到的 `/mavros/global_position/global`（`sensor_msgs/NavSatFix`）消息。`latitude` 为纬度，`longitude` 为经度，单位均为度。`global_position.stamp` 来自定位消息头，可与本地位姿的时间戳不同。

尚未收到定位、最新消息的状态低于 `STATUS_FIX`、经纬度超出有效范围（纬度 −90 至 90 度，经度 −180 至 180 度）或为非数值（NaN），以及距转发器收到最新定位已超过 2 秒时，请求均携带 `"global_position": null`。地面站仍可使用同一请求中的本地位姿。

## 规划航点接口

区域巡航子树在生成航线后调用 ReportPath。该节点校验 waypoint_count 与数组长度一致，并将有序航点发布到 /mission_table/path（geometry_msgs/PoseArray，保留最新一条）。转发器将最新规划发送到与位姿接口同目录的 `PUT /api/mission_table/path`。仿真 launch 参数 `path_endpoint_url` 或节点私有参数 `~path_endpoint_url` 可覆盖目标地址。

请求使用 application/json。地面站以整组替换当前规划，并返回 2xx。stamp 是航线上报的 ROS 时间；x、y 是规划器输入坐标系中的局部坐标，单位为米。顺序即巡航顺序。生成器仅提供二维坐标。上传失败后转发器重试最新规划。

```json
{"stamp":{"secs":10,"nsecs":0},"waypoint_count":2,"waypoints":[{"x":1.0,"y":2.0},{"x":4.0,"y":2.0}]}
```

## 飞行扫描回访点

每次有效二维码采样后，机载端将所有已发现 ID 的最新位置发布到 `/mission_table/qr_scan_records`（maxt_pkg/QrScanSnapshot，保留最新一条）。桥接节点默认以 20 Hz 检查更新，向位姿接口同目录的 `PUT /api/mission_table/qr_scan_records` 发送最新快照。可通过私有参数 `~scan_endpoint_url` 覆盖地址。地面站收到快照后整组替换回访点，返回 2xx。

`stamp` 和 `frame_id` 来自本次采样的本地位姿。每个 ID 的 x、y 是识别到该码时飞机本地位置的累计均值（米），count 是累计采样次数。

```json
{"stamp":{"secs":10,"nsecs":0},"frame_id":"map","points":[{"id":"QR001","x":1.2,"y":3.4,"count":5}]}
```

## 二维码精确目标位置

视觉对准成功后，SendGeoPose 发布 `/QRCode_pose/servo_result`（maxt_pkg/QrServoResult）。`qr_id` 标识二维码，`fix` 保留 GPS 消息，新增的 `local_position`（geometry_msgs/PointStamped）取自最近一次 /mavros/local_position/pose，保留原坐标系和采样时间。XYZ 表示对准时飞机的位置，Z 是飞机在局部坐标系中的高度。GPS 和局部位置独立采样，两者都须有效且在最近 2 秒内收到。

转发器向 `PUT /api/mission_table/precise_targets` 发送 application/json，可通过私有参数 `~target_endpoint_url` 覆盖地址。points 包含桥接进程启动以来收到的每个二维码 ID 的最近一次对准结果。坐标单位为米。上传失败时重试最新快照，服务端整组替换并返回 204。

```json
{"points":[{"id":"QR001","frame_id":"map","stamp":{"secs":10,"nsecs":0},"x":1.25,"y":3.42,"z":2.08}]}
```

地面站页面通过同路径 GET 读取快照，在“二维码对准位置”中显示 ID、坐标系和 XYZ。首次收到快照前，GET 返回 JSON null。更新消息定义后，所有使用 QrServoResult 的 ROS 工作空间都需要重新构建并重启相关节点。

### 位姿上报中的飞控与 GPS 状态

位姿 JSON 包含以下可空字段。 `armed` 为解锁布尔值，`mode` 为飞控报告的模式字符串。飞控断连或状态超过 5 秒时均为 null。

`gps_fix_type` 为 MAVLink GPS_FIX_TYPE 整数，`pdop` 为无量纲数。桥接从 `/mavros/gpsstatus/gps1/raw` 读取主 GPS 数据，按 sqrt(HDOP² + VDOP²) 推算 PDOP。低于 3D Fix 或任一 DOP 未知时 PDOP 为 null。超过 2 秒无 GPS 消息时两项均为 null。GPS 接收机状态独立于飞控模式。

`kill_switch` 表示飞控收到的急停开关位置，true 显示 KILL，false 显示 DisKILL。数据来自本项目 PX4 的 MANUAL_CONTROL 流，经 MAVROS 发布到 `/mavros/manual_control/control`。开关未映射、处于中位、飞控连接状态无效或超过 2 秒未收到开关消息时上报 null。该字段仅反映开关位置，无法确认电机已停转。

### 仿真经纬度发送

`SimSendMsg` 每次执行向 `/QRCode_pose/servo_result` 发布一条 `maxt_pkg/QrServoResult`，可在飞机静止且没有 MAVROS 定位回调时使用。四个输入均为必填。经纬度以度为单位，GPS 海拔为 NaN。局部位置支持 `坐标系;x;y;z` 字面量（单位为米）或黑板中的 `mavkit::mission::LocalPosition`（字段为 `frame_id`、`x`、`y`、`z`、`stamp_ns`、`sequence`）。时间戳为零时使用发送时间。

```xml
<SimSendMsg qr_id="QR01" longitude="120.1" latitude="30.2" local_position="map;1;2;3"/>
```
