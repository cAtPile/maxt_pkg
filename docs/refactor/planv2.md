
### 2. 仍存在的直接耦合

| 耦合类型 | 涉及节点 | 耦合程度 |
|---|---|---|
| TF 坐标变换 | NavAvoide | 高 |
| TF2 数学运算 | ReHeading、NavAvoide | 低 |
| ROS 消息类型 | SimSendMsg、SendGeoPose、ReportPath、QrCenterReciver、QrDetectorCheck、NavAvoide | 中 |
| ROS 包路径查询 | LoadWaypoints | 低 |
| 残留 ros/ros.h 引用 | Transformer、GetRegionWaypoint、LoadWaypoints | 低 |