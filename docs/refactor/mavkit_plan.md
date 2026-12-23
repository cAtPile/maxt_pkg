
目前的 MavKit 已经封装了大部分 ROS 通信，但尚未实现 ROS 数据类型和 ROS 运行环境的解耦。

如果你的目标是继续使用 MavKit，并且未来迁移 ROS2 时尽量不修改 BT 层，那么完全可以保留 MavKit 这个类，逐步清理它的接口，无须额外引入 IMavKit。

## 一、当前直接暴露 ROS 的接口

主要集中在 maxt_mav.hpp。

### 1. 初始化接口

| 接口 | ROS 依赖 | 建议 |
|---|---|---|
| MavKit() | ros::NodeHandle& | 移至适配层初始化 |
| mavInit() | ros::NodeHandle& | 移至适配层初始化 |

当前：

MavKit(ros::NodeHandle& nh);
bool mavInit(ros::NodeHandle& nh);

这意味着创建 MavKit 必须了解 ROS1 的节点体系。

建议由 adaptor_r1 或 adaptor_r2 负责提供底层通信实现，BT 只持有已经初始化好的 MavKit&。

### 2. 位姿与速度查询接口

这是目前影响范围最广的一类。

| 接口 | 当前返回类型 | 建议返回类型 |
|---|---|---|
| GetRawPose() | geometry_msgs::PoseStamped | Pose |
| GetRawHomePose() | geometry_msgs::PoseStamped | Pose |
| GetHomeOffsetPose() | geometry_msgs::PoseStamped | Pose |
| GetHomeCalibratePose() | geometry_msgs::PoseStamped | Pose |
| GetCalibratePose() | geometry_msgs::PoseStamped | Pose |
| getHomePose() | geometry_msgs::PoseStamped | Pose |
| getCurrentTwist() | geometry_msgs::TwistStamped | Twist |
| GetGlobalPose() | mavros_msgs::GlobalPositionTarget | GlobalPose |

当前 BT 中大量存在这样的访问：

auto pose = mav_.GetRawPose();

double z = pose.pose.position.z;

甚至还需要判断 ROS 消息时间戳：

pose.header.stamp.isZero()

建议直接复用项目已经依赖的 Eigen，定义轻量数据结构。

struct Pose {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

struct Twist {
    Eigen::Vector3d linear = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular = Eigen::Vector3d::Zero();
};

struct GlobalPose {
    double latitude;
    double longitude;
    double altitude;
};

如果业务需要时间戳或坐标系信息，可以增加 t_time 的时间类型和 std::string frame_id。

BT 层就可以直接使用：

auto pose = mav_.GetRawPose();

double z = pose.position.z();

### 3. 控制目标接口

这是我认为最需要优先处理的部分。

| 接口 | 暴露的 ROS 类型 |
|---|---|
| setRawTarget() | mavros_msgs::PositionTarget |
| SetGlobalRawTarget() | mavros_msgs::GlobalPositionTarget |
| setPIDYawTarget() | geometry_msgs::Point |
| setGlobalPIDTarget() | ros::Time、间接依赖 MAVROS 的 GlobalNavCurve |

当前：

void setRawTarget(
    const mavros_msgs::PositionTarget& target,
    bool apply_default_yaw = true);

这个接口虽然封装了发布操作，但是 BT 仍然需要构造 MAVROS 消息。

例如 takeoff.cpp:118：

hold_target_ = mavros_msgs::PositionTarget();

hold_target_.coordinate_frame =
    mavros_msgs::PositionTarget::FRAME_LOCAL_NED;

hold_target_.type_mask =
    mavros_msgs::PositionTarget::IGNORE_VX |
    mavros_msgs::PositionTarget::IGNORE_VY |
    mavros_msgs::PositionTarget::IGNORE_VZ |
    mavros_msgs::PositionTarget::IGNORE_AFX |
    mavros_msgs::PositionTarget::IGNORE_AFY |
    mavros_msgs::PositionTarget::IGNORE_AFZ |
    mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

这里 BT 已经需要了解：

- MAVROS 消息结构
- MAVROS 坐标系枚举
- MAVLink 的 type_mask 规则
- 位置、速度、加速度的控制组合
- yaw 和 yaw_rate 的启用规则

建议定义项目自己的控制目标类型：

struct LocalTarget {
    std::optional<double> x, y, z;
    std::optional<double> vx, vy, vz;
    std::optional<double> ax, ay, az;
    std::optional<double> yaw;
    std::optional<double> yaw_rate;
};

例如起飞时保持 XY，控制 Z 轴速度：

LocalTarget target;

target.x = current.position.x();
target.y = current.position.y();
target.vz = takeoff_speed;
target.yaw = current_yaw;

mav_.setRawTarget(target);

由适配层负责转换为 mavros_msgs::PositionTarget，生成对应的 type_mask、时间戳和坐标系字段。

这里采用逐轴 optional，是为了保留你当前起飞、降落等节点的位置与速度混合控制能力。坐标系、单位和默认航向策略也需要在接口中明确约定。

### 4. 到达判断接口

| 接口 | 当前依赖 | 建议 |
|---|---|---|
| ReachPoseCheck() | geometry_msgs::PoseStamped | const Pose& |
| ReachGlobalCheck() | mavros_msgs::GlobalPositionTarget | const GlobalPose& |

调整后：

bool ReachPoseCheck(const Pose& pose) const;

bool ReachGlobalCheck(
    const GlobalPose& target,
    double altitude_raw) const;

这类接口非常容易处理，原有判断逻辑基本可以保留。

### 5. 时间接口

目前直接暴露 ROS 时间的公开接口：

void setGlobalPIDTarget(
    const GlobalNavCurve& curve,
    const std::array<double, 6>& yaw_coefficients,
    double yaw_duration,
    const ros::Time& start);

建议接入之前讨论的 t_time：

void setGlobalPIDTarget(
    const GlobalNavCurve& curve,
    const std::array<double, 6>& yaw_coefficients,
    double yaw_duration,
    const t_time::TimePoint& start);

这里的 TimePoint 是建议的类型名称，具体以你的 t_time 接口为准。

如果轨迹启动时间完全由 MavKit 决定，也可以直接取消 start 参数，由 MavKit 内部获取当前任务时间。

———

## 二、隐藏的 ROS 依赖

除了公开函数签名，还有一些容易被忽略的依赖。

### 1. GlobalNavCurve

global_nav_curve.hpp 当前直接依赖：

#include <mavros_msgs/GlobalPositionTarget.h>

包括：

void setTarget(
    const mavros_msgs::GlobalPositionTarget& start,
    const mavros_msgs::GlobalPositionTarget& target,
    ...);

mavros_msgs::GlobalPositionTarget sample(double t) const;

即使 MavKit 的公开接口已经改成：

void setGlobalPIDTarget(const GlobalNavCurve& curve, ...);

BT 依然会通过 GlobalNavCurve 间接依赖 MAVROS。

建议将轨迹计算的数据结构独立出来，使用 GlobalPose 和 GlobalTarget。

### 2. pose_tools

maxt_mav.hpp:35 中还有一个独立工具函数：

geometry_msgs::PoseStamped offsetHome(
    const geometry_msgs::PoseStamped& pose,
    const geometry_msgs::PoseStamped& home);

这属于纯坐标计算，适合直接改成：

Pose offsetHome(const Pose& pose, const Pose& home);

### 3. private 成员导致的编译依赖

即使所有 public 接口都已经清理干净，目前的 MavKit 头文件仍然包含：

ros::NodeHandle nh_;

ros::Subscriber state_sub_;
ros::Publisher setpoint_pub_;
ros::ServiceClient arming_client_;
ros::Timer heartbeat_timer_;

mavros_msgs::State current_state_;
geometry_msgs::PoseStamped current_pose_;

ros::Time curve_start_;
ros::Time pid_last_time_;

这意味着 BT 只要执行：

#include <maxt_pkg/mavkit/maxt_mav.hpp>

就必须具备 ROS1 的编译环境。

这也是为什么仅修改 public 方法参数还不足以完成解耦。

建议使用 PImpl 隐藏实现：

class MavKit {
public:
    ~MavKit();

    Pose GetRawPose() const;
    Twist getCurrentTwist() const;

    void setRawTarget(const LocalTarget& target);

    bool isArmed() const;
    bool isConnected() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

将 ROS 相关成员放入实现文件，并在实现文件中定义析构函数。

这样仍然保留原来的 MavKit 类，也不需要引入虚函数接口体系。

———

## 三、当前已经比较纯净的接口

以下接口从函数签名来看已经满足 ROS 解耦需求，可以继续保留。

| 分类 | 接口 |
|---|---|
| 飞控状态 | isConnected() |
| 飞控状态 | isArmed() |
| 飞控状态 | isLand() |
| 飞行模式 | getMode() |
| 解锁控制 | requestArm() |
| 模式切换 | requestMode() |
| 位置控制 | setTargetPose() |
| 曲线控制 | setQuinticCurveTarget() |
| PID 控制 | setPIDTarget() |
| 控制模式 | setSetpointMode() |
| 航向控制 | setDefaultYaw() |
| 航向获取 | get_current_yaw() |
| 到达判断 | isReached() |
| 高度判断 | ReachAltitudeCheck() |
| 数据有效性 | hasFreshNavigationData() |
| 全球定位 | hasGlobalPose() |
| 坐标校准 | mavCalibrate() |
| 语音功能 | sayAudio()、playAudio() |

例如：

void setPIDTarget(
    const Eigen::Vector3d& position,
    bool raw_local = false);

这种接口已经很适合你的迁移目标。

内部使用 ROS1 还是 ROS2，对调用方没有直接影响。

———

## 四、MavKit 封装之后，BT 仍然存在的 ROS 依赖

以当前项目的实际代码为例。

| 文件 | 仍然存在的依赖 | 建议归属 |
|---|---|---|
| takeoff.cpp | ros::NodeHandle 参数读取 | t_config |
| takeoff.cpp | ros::SteadyTime | std::chrono::steady_clock |
| takeoff.cpp | header.stamp.isZero() | MavKit 数据有效性判断 |
| takeoff.cpp | PositionTarget、type_mask | MavKit 适配层 |
| re_heading.cpp | tf2 四元数转换 | Eigen 或 MavKit |
| re_heading.cpp | ros::Time::now() | t_time |
| re_heading.cpp | MAVROS 控制消息 | MavKit 适配层 |
| nav_avoide.cpp | header.frame_id | 独立位姿数据结构 |

例如当前已经有：

mav_.hasFreshNavigationData()

其内部在 get_pose.cpp:72 已经判断了时间戳、连接状态、位置速度有效性以及四元数有效性。

所以 BT 在一些场景下可以直接复用这个接口。对于只要求位置有效、暂时不要求速度有效的阶段，可以补充 hasValidPose()，避免改变现有起飞条件。

———

## 五、推荐的最终组织方式

结合你目前已有的 t_time、t_config、t_logger，我建议保持轻量化。

maxt_pkg/
├── include/maxt_pkg/
│   ├── mavkit/
│   │   ├── maxt_mav.hpp
│   │   └── mav_types.hpp
│   │
│   ├── global_nav_curve.hpp
│   ├── quintic_curve.hpp
│   └── pid_controller.hpp
│
├── src/
│   ├── mavkit/
│   │   ├── get_pose.cpp
│   │   ├── reach_check.cpp
│   │   ├── pid.cpp
│   │   └── set.cpp
│   │
│   ├── adaptor_r1/
│   │   ├── mavkit_ros1.cpp
│   │   ├── mav_convert.cpp
│   │   └── time_ros1.cpp
│   │
│   ├── adaptor_r2/
│   │   ├── mavkit_ros2.cpp
│   │   ├── mav_convert.cpp
│   │   └── time_ros2.cpp
│   │
│   └── maxt_nodes/
│
├── t_time/
├── t_config/
└── t_logger/

依赖关系：

                BT Nodes
                    │
       ┌────────────┼────────────┐
       │            │            │
    MavKit        t_time      t_config
       │            │            │
  mav_types         │         yaml-cpp
       │            │
       ├────────────┤
       │            │
  adaptor_r1    adaptor_r2
       │            │
  ROS1/MAVROS   ROS2/MAVROS

ROS1 和 ROS2 适配实现可以在编译时选择。

## 六、建议的改造优先级

| 优先级 | 改造内容 | 收益 |
|---|---|---|
| P0 | 定义独立的 Pose、Twist、GlobalPose | 消除大量 BT 消息类型依赖 |
| P0 | 定义 LocalTarget、GlobalTarget | 消除 MAVROS 控制消息和掩码依赖 |
| P0 | 清理 GlobalNavCurve 的 ROS 类型 | 消除算法层 ROS 依赖 |
| P1 | 时间统一接入 t_time 和 std::chrono | 消除 ROS 时间依赖 |
| P1 | 使用 PImpl 隐藏 ROS 成员 | 消除头文件编译依赖 |
| P1 | 初始化和通信移入 adaptor_r1 | 建立 ROS2 替换边界 |
| P2 | 实现 adaptor_r2 | 正式迁移 ROS2 |

我的建议是保留 MavKit，新增一个 mav_types.hpp，再配合 PImpl 和适配层即可。

没有必要为了 ROS2 迁移额外建设一套庞大的接口继承体系。最终可以用一个非常明确的标准来验收解耦效果：

> 在没有安装 ROS1 和 ROS2 的环境中，MavKit 的公开头文件、BT 业务节点以及轨迹计算代码都能够独立编译。