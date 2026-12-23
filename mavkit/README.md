# MavKit

MavKit 管理飞控状态、目标设定、轨迹与到达判断。模块使用 C++17，依赖 ROS1、MAVROS 消息、Eigen3、GeographicLib 和同级目录的 t_logger。独立构建无需编译行为树、Gazebo 插件或 maxt_pkg 自定义消息。

## 独立构建

在仓库根目录执行以下命令。

```bash
source /opt/ros/noetic/setup.bash
cmake -S mavkit -B /tmp/mavkit-build -DPYTHON_EXECUTABLE=/usr/bin/python3
cmake --build /tmp/mavkit-build --target mavkit -j2
```

## 集成

父项目可预先提供 t_logger 目标。若未提供，MavKit 会加载同级 t_logger 目录。

```cmake
add_subdirectory(mavkit)
target_link_libraries(my_node PRIVATE mavkit::mavkit)
```

```cpp
#include <mavkit/maxt_mav.hpp>

mavkit::Pose readPose(const mavkit::MavKit& mav) {
    return mav.GetRawPose();
}
```

单独使用位置和速度类型时，只需包含 `<mavkit/mav_types.hpp>` 并提供 Eigen3。

构造函数接受可选的 `MavKit::AudioCallbacks`。未提供回调时跳过音频播放。主包的 MaxtCore 注入播放和语音回调，负责连接应用的音频服务。
