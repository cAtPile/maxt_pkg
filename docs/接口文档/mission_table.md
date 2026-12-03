# 任务看板位姿接口

在机载端加载 catkin 工作空间后启动节点，将示例 IP 和端口替换为地面站后端地址。

```bash
rosrun maxt_pkg route_http_bridge.py _endpoint_url:=http://192.168.1.10:8000/api/mission_table/pose
```

节点订阅 `/mavros/local_position/pose`（geometry_msgs/PoseStamped），默认以 2 Hz 检查更新。可通过私有参数 `rate_hz` 修改频率，`timeout_s` 设置网络超时（默认 2 秒）。发送失败后，下个周期重试当时最新的位姿。

地面站后端应实现 `PUT /api/mission_table/pose`，接收 Content-Type 为 application/json 的请求，更新当前位姿并返回 2xx，例如 204。单机请求示例：

```json
{"stamp":{"secs":10,"nsecs":500000000},"frame_id":"map","position":{"x":1.0,"y":2.0,"z":3.0},"orientation":{"x":0.0,"y":0.0,"z":0.0,"w":1.0}}
```

stamp 和 frame_id 来自原始 ROS 消息头。position 为该坐标系中的局部位置（米），orientation 为姿态四元数。

## 规划航点接口

区域巡航子树在生成航线后调用 ReportPath。该节点校验 waypoint_count 与数组长度一致，并将有序航点发布到 /mission_table/path（geometry_msgs/PoseArray，保留最新一条）。转发器将最新规划发送到与位姿接口同目录的 `PUT /api/mission_table/path`。仿真 launch 参数 `path_endpoint_url` 或节点私有参数 `~path_endpoint_url` 可覆盖目标地址。

请求使用 application/json。地面站以整组替换当前规划，并返回 2xx。stamp 是航线上报的 ROS 时间；x、y 是规划器输入坐标系中的局部坐标，单位为米。顺序即巡航顺序。生成器仅提供二维坐标。上传失败后转发器重试最新规划。

```json
{"stamp":{"secs":10,"nsecs":0},"waypoint_count":2,"waypoints":[{"x":1.0,"y":2.0},{"x":4.0,"y":2.0}]}
```
