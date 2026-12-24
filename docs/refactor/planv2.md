
| BT 节点 | ROS 依赖 | 用途 |
|---|---|---|
| NavAvoide | roscpp、tf2、ROS 消息 | 避障规划通信、坐标转换 |
| Guidance | actionlib | Action 客户端 |
| SendGeoPose | roscpp、ROS 消息 | 位姿及 GPS 通信 |
| SimSendMsg | roscpp、geometry_msgs | 仿真消息发送及 BT 端口类型 |
| ReportPath | roscpp、geometry_msgs | 航迹发布 |
| QrCenterReciver | roscpp、std_msgs | 二维码信息订阅 |
| QrDetectorCheck | roscpp、std_msgs | 二维码检测控制 |
| LoadWaypoints | ros::package | 获取配置文件路径 |
| ReHeading | tf2 | 四元数转欧拉角 |

1. 通信组件，将 Topic 发布、订阅封装至 mavkit。
2. Action 组件，将 Guidance 的 actionlib 调用封装至 mavkit。
3. 数据类型，消除 BT 端口和节点内部的 ROS 消息类型。
4. 坐标转换，消除节点对 tf2 的直接依赖。
5. 路径管理，封装 ros::package::getPath。
6. 头文件清理，移除无用的 ROS 引用