MavKit 统一对外接口 + 内部模块化实现 + 任务层纯业务逻辑 的架构。

保留你现在的 mav_ 实例注入方式，让 maxt_nodes 中的行为树节点只关心任务执行流程，所有 ROS 相关操作都由 MavKit 内部处理。

## 一、整体架构设计

┌─任务逻辑层 maxt_nodes────┐
│                          │
│ ┌──────────────────┐     │
│ │ ConnectCheck     │     │
│ │                  ├─────┼──┐
│ └──────────────────┘     │  │
│                          │  │
│                          │  │
│ ┌──────────────────┐     │  │
│ │ Takeoff          │     │  │
│ │                  ├─────┼──╪─┐
│ └──────────────────┘     │  │ │
│                          │  │ │
│                          │  │ │
│ ┌──────────────────┐     │  │ │
│ │ Guidance         │     │  │ │
│ │                  ├─────┼──╪─╪─┐
│ └──────────────────┘     │  │ │ │
│                          │  │ │ │
│                          │  │ │ │
│ ┌──────────────────┐     │  │ │ │
│ │ TouchDown        │     │  │ │ │
│ │                  ├─────┼──╪─╪─╪─┐
│ └──────────────────┘     │  │ │ │ │
│                          │  │ │ │ │
└──────────────────────────┘  │ │ │ │
                              │ │ │ │
                              │ │ │ │
┌─统一接口层───────────────┐  │ │ │ │
│                          │  │ │ │ │
│ ┌──────────────────┐     │  │ │ │ │
│ │ MavKit           │     │  │ │ │ │
│ │                  ├◄────┼──┘ │ │ │
│ │                  ├◄────┼────┘ │ │
│ │                  ├◄────┼──────┘ │
│ │                  ├◄────┼────────┘
│ │                  ├─────┼──────────┐
│ │                  ├─────┼──────────╪─┐
│ │                  ├─────┼──────────╪─╪─┐
│ │                  ├─────┼──────────╪─╪─╪─┐
│ │                  ├─────┼──────────╪─╪─╪─╪─┐
│ │                  ├─────┼──────────╪─╪─╪─╪─╪─┐
│ └──────────────────┘     │          │ │ │ │ │ │
│                          │          │ │ │ │ │ │
└──────────────────────────┘          │ │ │ │ │ │
                                      │ │ │ │ │ │
                                      │ │ │ │ │ │
┌─MavKit 内部能力模块──────┐          │ │ │ │ │ │
│                          │          │ │ │ │ │ │
│ ┌──────────────────┐     │          │ │ │ │ │ │
│ │ Param 参数管理   │     │          │ │ │ │ │ │
│ │                  ├◄────┼──────────┘ │ │ │ │ │
│ │                  ├─────┼────────────╪─╪─╪─╪─╪─┐
│ └──────────────────┘     │            │ │ │ │ │ │
│                          │            │ │ │ │ │ │
│                          │            │ │ │ │ │ │
│ ┌──────────────────┐     │            │ │ │ │ │ │
│ │ Logger 日志管理  │     │            │ │ │ │ │ │
│ │                  ├◄────┼────────────┘ │ │ │ │ │
│ │                  ├─────┼──────────────╪─╪─╪─╪─╪─┐
│ └──────────────────┘     │              │ │ │ │ │ │
│                          │              │ │ │ │ │ │
│                          │              │ │ │ │ │ │
│ ┌──────────────────┐     │              │ │ │ │ │ │
│ │ Clock 时间管理   │     │              │ │ │ │ │ │
│ │                  ├◄────┼──────────────┘ │ │ │ │ │
│ │                  ├─────┼────────────────╪─╪─╪─╪─╪─┐
│ └──────────────────┘     │                │ │ │ │ │ │
│                          │                │ │ │ │ │ │
│                          │                │ │ │ │ │ │
│ ┌──────────────────┐     │                │ │ │ │ │ │
│ │ State 状态管理   │     │                │ │ │ │ │ │
│ │                  ├◄────┼────────────────┘ │ │ │ │ │
│ │                  ├─────┼──────────────────╪─╪─╪─╪─╪─┐
│ └──────────────────┘     │                  │ │ │ │ │ │
│                          │                  │ │ │ │ │ │
│                          │                  │ │ │ │ │ │
│ ┌──────────────────┐     │                  │ │ │ │ │ │
│ │ Control 飞行控制 │     │                  │ │ │ │ │ │
│ │                  ├◄────┼──────────────────┘ │ │ │ │ │
│ │                  ├─────┼────────────────────╪─╪─╪─╪─╪─┐
│ └──────────────────┘     │                    │ │ │ │ │ │
│                          │                    │ │ │ │ │ │
│                          │                    │ │ │ │ │ │
│ ┌──────────────────┐     │                    │ │ │ │ │ │
│ │ Audio 音频管理   │     │                    │ │ │ │ │ │
│ │                  ├◄────┼────────────────────┘ │ │ │ │ │
│ │                  ├─────┼──────────────────────╪─╪─╪─╪─╪─┐
│ └──────────────────┘     │                      │ │ │ │ │ │
│                          │                      │ │ │ │ │ │
└──────────────────────────┘                      │ │ │ │ │ │
                                                  │ │ │ │ │ │
                                                  │ │ │ │ │ │
┌─ROS 适配层───────────────┐                      │ │ │ │ │ │
│                          │                      │ │ │ │ │ │
│ ┌──────────────────┐     │                      │ │ │ │ │ │
│ │ ROS Parameter    │     │                      │ │ │ │ │ │
│ │                  ├◄────┼──────────────────────┘ │ │ │ │ │
│ └──────────────────┘     │                        │ │ │ │ │
│                          │                        │ │ │ │ │
│                          │                        │ │ │ │ │
│ ┌──────────────────┐     │                        │ │ │ │ │
│ │ ROS Console      │     │                        │ │ │ │ │
│ │                  ├◄────┼────────────────────────┘ │ │ │ │
│ └──────────────────┘     │                          │ │ │ │
│                          │                          │ │ │ │
│                          │                          │ │ │ │
│ ┌──────────────────┐     │                          │ │ │ │
│ │ ROS Time         │     │                          │ │ │ │
│ │                  ├◄────┼──────────────────────────┘ │ │ │
│ └──────────────────┘     │                            │ │ │
│                          │                            │ │ │
│                          │                            │ │ │
│ ┌──────────────────┐     │                            │ │ │
│ │ MAVROS           │     │                            │ │ │
│ │                  ├◄────┼────────────────────────────┘ │ │
│ │                  ├◄────┼──────────────────────────────┘ │
│ └──────────────────┘     │                                │
│                          │                                │
│                          │                                │
│ ┌──────────────────┐     │                                │
│ │ ROS Service      │     │                                │
│ │                  ├◄────┼────────────────────────────────┘
│ └──────────────────┘     │
│                          │
└──────────────────────────┘

各层职责如下。

| 层级 | 职责 | 允许依赖 |
|---|---|---|
| 任务逻辑层 | 任务流程、执行条件、成功失败判断 | BehaviorTree、MavKit、标准 C++ |
| MavKit 接口层 | 向任务层提供统一能力 | 标准 C++、自定义数据类型 |
| MavKit 实现层 | 参数、日志、时间、状态、控制等能力的具体实现 | ROS、MAVROS、Eigen 等 |
| ROS 适配层 | Topic、Service、消息转换、底层通信 | ROS 相关组件 |

最终希望达到的效果是，打开任意一个 maxt_nodes 下的任务文件，都看不到以下内容。

ros::NodeHandle
ros::Time
ros::WallTime
ros::Duration
ROS_INFO
ROS_WARN
ROS_ERROR
geometry_msgs::
mavros_msgs::

———

## 二、当前 ConnectCheck 的耦合分析

目前的 connect_check.cpp 存在以下几类可以下沉的操作。

| 当前代码 | 所属能力 | 建议接口 |
|---|---|---|
| ros::NodeHandle params("~connect_check") | 参数管理 | mav_.params() |
| params.param(...) | 参数读取 | mav_.params().get(...) |
| ros::WallTime::now() | 时间管理 | mav_.clock().wallNow() |
| (...).toSec() | 时间计算 | mav_.clock().elapsed(...) |
| ROS_INFO(...) | 日志 | mav_.log().info(...) |
| ROS_ERROR(...) | 日志 | mav_.log().error(...) |
| ROS_WARN(...) | 日志 | mav_.log().warn(...) |
| ROS_INFO_THROTTLE(...) | 节流日志 | mav_.log().infoThrottle(...) |
| pose.pose.orientation | ROS 消息解析 | mav_.tryGetCalibrateYaw(...) |
| 四元数检查、归一化、Yaw 计算 | 姿态处理 | MavKit 内部实现 |
| mav_.isConnected() | 连接状态 | 保持现状 |
| mav_.playAudio() | 音频播放 | 保持现状 |

其中还有一个容易忽略的问题，在 connect_check_node.hpp 中也存在 ROS 依赖。

ros::WallTime start_time_;

所以解耦需要同时覆盖 .cpp 和 .hpp。

———

## 三、MavKit 接口组织方案

这里有三种设计方案。

### 方案 A：全部作为 MavKit 成员函数

mav_.getParam("connect_check/timeout", 60.0);

mav_.logInfo("Waiting...");
mav_.logError("Timeout!");
mav_.logWarn("Halted!");

mav_.wallNow();
mav_.elapsed(start_time_);

mav_.isConnected();
mav_.playAudio("cn-ready.wav");

优点是调用直接，改造成本低。

缺点是随着功能增加，MavKit 会变成一个非常庞大的类。你现在的 maxt_mav.hpp 已经包含飞行控制、PID、轨迹、状态、音频等多种职责，继续增加接口会提高维护成本。

### 方案 B：MavKit 内部模块化（推荐）

mav_.params().get("connect_check/timeout", 60.0);

mav_.log().info("Waiting...");
mav_.log().error("Timeout!");
mav_.log().warn("Halted!");

mav_.clock().wallNow();
mav_.clock().elapsed(start_time_);

mav_.isConnected();
mav_.playAudio("cn-ready.wav");

通过一个 mav_ 实例访问所有能力，各模块独立维护。

┌────────────────────────────┐
│ MavKit                     │
│ ──────                     │
│ +params() ParamManager     │
│ +log() Logger              │
│ +clock() Clock             │
│ +isConnected() bool        │
│ +tryGetCalibrateYaw() bool │
│ +mavCalibrate()            │
│ +playAudio()               │
│                            ├◆────┐
│                            ├◆────╪─┐
│                            ├◆────╪─╪─┐
└────────────────────────────┘     │ │ │
                                   │ │ │
                                   │ │ │
┌────────────────────────────┐     │ │ │
│ ParamManager               │     │ │ │
│ ────────────               │     │ │ │
│ +get()                     │     │ │ │
│ +has()                     │     │ │ │
│ +require()                 │     │ │ │
│                            ├─────┘ │ │
└────────────────────────────┘       │ │
                                     │ │
                                     │ │
┌────────────────────────────┐       │ │
│ Logger                     │       │ │
│ ──────                     │       │ │
│ +debug()                   │       │ │
│ +info()                    │       │ │
│ +warn()                    │       │ │
│ +error()                   │       │ │
│ +infoThrottle()            │       │ │
│ +warnThrottle()            │       │ │
│                            ├───────┘ │
└────────────────────────────┘         │
                                       │
                                       │
┌────────────────────────────┐         │
│ Clock                      │         │
│ ─────                      │         │
│ +now()                     │         │
│ +wallNow()                 │         │
│ +elapsed()                 │         │
│ +expired()                 │         │
│                            ├─────────┘
└────────────────────────────┘

这是我最推荐的方案，能够兼容你现在的架构，也不会让任务节点的构造函数变得复杂。

### 方案 C：独立 Runtime 上下文

进一步将运行环境和无人机能力分离。

runtime_.params().get(...);
runtime_.log().info(...);
runtime_.clock().now();

mav_.isConnected();
mav_.playAudio(...);

这种设计适合未来需要支持多种机器人、多种中间件的项目。

不过根据你希望任务层直接调用 mavkit 实例的要求，目前方案 B 更合适。内部依然可以采用 Runtime 组织这些公共能力，对外只暴露 mav_。

———

## 四、具体模块设计

### 4.1 ParamManager 参数管理

建议统一由 MavKit 管理 ROS 私有命名空间。

目前：

ros::NodeHandle params("~connect_check");
params.param("timeout", timeout_, 60.0);

设计后：

timeout_ = mav_.params().get("connect_check/timeout", 60.0);

底层自动解析到原来的 ROS 私有参数路径，现有 YAML 和 launch 文件可以保持不变。

建议支持以下接口。

// 带默认值读取
double timeout = mav_.params().get("connect_check/timeout", 60.0);

int count = mav_.params().get("takeoff/retry_count", 3);

bool enable = mav_.params().get("guidance/enable", true);

// 判断参数是否存在
mav_.params().has("connect_check/timeout");

对于参数较多的任务，可以增加分组能力。

auto params = mav_.params().group("takeoff");

height_  = params.get("height", 1.5);
timeout_ = params.get("timeout", 30.0);
speed_   = params.get("speed", 0.5);

参数管理模块负责怎么读取，任务层负责读取什么参数、默认值是多少、什么时候读取。

例如 ConnectCheck 目前每次 onStart() 都会重新读取参数，这个行为建议保留，避免初次迁移就引入全局缓存，改变运行时参数更新行为。

### 4.2 Logger 日志管理

建议提供以下接口。

mav_.log().debug("...");
mav_.log().info("...");
mav_.log().warn("...");
mav_.log().error("...");
mav_.log().fatal("...");

支持格式化输出。

mav_.log().info("Takeoff height: {:.2f}", height_);

支持节流输出。

mav_.log().infoThrottle(
    "connect_check.wait_connection",
    1.0,
    "Waiting for drone connection..."
);

这里尤其需要注意 ROS_INFO_THROTTLE 的封装方式。

如果简单地将所有节流日志封装到一个函数内部，多个任务的日志可能共用同一个节流计时状态，导致日志相互抑制。

建议使用独立的日志标识 key 管理节流状态。

| 日志标识 | 节流周期 |
|---|---:|
| connect_check.wait_connection | 1s |
| connect_check.wait_pose | 1s |
| takeoff.wait_height | 1s |
| guidance.wait_target | 0.5s |

还可以进一步支持模块化日志。

auto logger = mav_.log().named("ConnectCheck");

logger.info("Waiting for drone connection...");
logger.error("Connection timeout!");

最终输出：

[INFO]  [ConnectCheck] Waiting for drone connection...
[ERROR] [ConnectCheck] Connection timeout!

这样任务层也不需要手动拼接模块名称。

### 4.3 Clock 时间管理

时间模块是这次设计中需要特别注意的部分。

你现在项目中同时使用了 ros::Time 和 ros::WallTime。

例如：

| 文件 | 当前时间类型 |
|---|---|
| connect_check.cpp | ros::WallTime |
| qr_detector_check.cpp | ros::WallTime |
| disarm_wait.cpp | ros::Time |
| guidance.cpp | ros::Time |
| re_heading.cpp | ros::Time |

这两种时间具有不同的语义，建议在 MavKit 中明确区分。

| MavKit 接口 | 时间含义 | 典型用途 |
|---|---|---|
| clock().now() | ROS 逻辑时间 | 仿真、轨迹、消息时间 |
| clock().wallNow() | 系统墙上时间 | 保留现有 WallTime 行为 |
| clock().steadyNow() | 单调时间 | 实际经过时间、超时判断 |
| clock().elapsed(start) | 已经过秒数 | 耗时计算 |
| clock().expired(...) | 是否超时 | 任务超时判断 |

对外使用 MavKit 自定义时间类型，或者标准库的 std::chrono 类型，避免暴露 ROS 类型。

基础调用形式：

start_time_ = mav_.clock().wallNow();

if (mav_.clock().elapsed(start_time_) > timeout_) {
    return BT::NodeStatus::FAILURE;
}

我更推荐在此基础上增加一个轻量级的超时计时器 Deadline。

deadline_ = mav_.clock().wallDeadline(timeout_);

任务运行时：

if (deadline_.expired()) {
    return BT::NodeStatus::FAILURE;
}

这样任务层完全不需要关心时间戳、时间差、秒数转换。

后续对于纯粹的连接等待超时，可以考虑采用单调时间，避免系统时间调整影响超时判断。首次迁移建议保留原有 WallTime 语义。

### 4.4 状态与姿态处理

这个部分虽然不是你主要提出的参数、日志、时间问题，但同样值得一起处理。

当前节点中：

const auto pose = mav_.GetCalibratePose();
const auto& orientation = pose.pose.orientation;

Eigen::Quaterniond q(
    orientation.w,
    orientation.x,
    orientation.y,
    orientation.z
);

const double norm = q.norm();

if (!std::isfinite(norm) || norm < 1e-6) {
    ...
}

q.normalize();

const double yaw = std::atan2(...);

这部分包含了 ROS 消息结构解析、四元数有效性判断和姿态转换。

建议在 MavKit 中提供：

bool tryGetCalibrateYaw(double& yaw) const;

任务层调用：

double yaw;

if (!mav_.tryGetCalibrateYaw(yaw)) {
    return BT::NodeStatus::RUNNING;
}

如果项目采用 C++17，也可以使用：

std::optional<double> getCalibrateYaw() const;

需要注意，你目前已经存在 get_current_yaw()，但它直接读取 current_pose_，而 GetCalibratePose() 中还有 calib_.untransPose(out) 操作。两者的坐标系语义需要保持区分，不能直接替换。

甚至可以进一步封装成一个语义更明确的能力。

bool tryAlignTaskXAxisToHeading();

它负责获取有效姿态，并将任务坐标系的 +X 方向对齐到当前机头水平朝向。

任务层决定何时执行标定，MavKit 负责具体的标定计算。

———

## 五、最终 ConnectCheck 期望效果

以下仅为设计示意，不涉及实际代码修改。

### connect_check_node.hpp

class ConnectCheckNode : public MavActionNode {
public:
    ConnectCheckNode(
        const std::string& name,
        const BT::NodeConfiguration& config,
        MavKit& mav
    );

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    Deadline deadline_;
};

### connect_check.cpp

BT::NodeStatus ConnectCheckNode::onStart() {
    const double timeout =
        mav_.params().get("connect_check/timeout", 60.0);

    deadline_ = mav_.clock().wallDeadline(timeout);

    mav_.log().info("ConnectCheck: Waiting for drone connection...");

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ConnectCheckNode::onRunning() {
    // 连接超时
    if (deadline_.expired()) {
        mav_.log().error("ConnectCheck: Connection timeout!");
        return BT::NodeStatus::FAILURE;
    }

    // 等待飞控连接
    if (!mav_.isConnected()) {
        mav_.log().infoThrottle(
            "connect_check.wait_connection",
            1.0,
            "Waiting for drone connection..."
        );

        return BT::NodeStatus::RUNNING;
    }

    // 等待有效姿态，并完成任务坐标系标定
    if (!mav_.tryAlignTaskXAxisToHeading()) {
        mav_.log().infoThrottle(
            "connect_check.wait_pose",
            1.0,
            "Waiting for valid local pose..."
        );

        return BT::NodeStatus::RUNNING;
    }

    mav_.log().info("ConnectCheck: Drone connected.");
    mav_.playAudio("cn-ready.wav");

    return BT::NodeStatus::SUCCESS;
}

void ConnectCheckNode::onHalted() {
    mav_.log().warn("ConnectCheck: Halted during connection check!");
}

此时整个节点只表达以下任务流程。

┌──────────────────────┐
│ 任务启动             │
│                      ├────────────────┐
└──────────────────────┘                │
                                        │
                                        │
┌──────────────────────┐                │
│ 读取超时参数         │                │
│                      ├◄───────────────┘
│                      ├──────────────────┐
└──────────────────────┘                  │
                                          │
                                          │
┌──────────────────────┐                  │
│ 启动计时器           │                  │
│                      ├◄─────────────────┘
│                      ├────────────────────┐
└──────────────────────┘                    │
                                            │
                                            │
┌──────────────────────┐                    │
│ ◇ 是否超时           │                    │
│                      ├◄───────────────────┘
│                      ├──是──────────────────┐
│                      ├──否──────────────────╪─┐
│                      ├◄─────────────────────╪─╪───────────┐
└──────────────────────┘                      │ │           │
                                              │ │           │
                                              │ │           │
┌──────────────────────┐                      │ │           │
│ FAILURE              │                      │ │           │
│                      ├◄─────────────────────┘ │           │
└──────────────────────┘                        │           │
                                                │           │
                                                │           │
┌──────────────────────┐                        │           │
│ ◇ 是否连接           │                        │           │
│                      ├◄───────────────────────┘           │
│                      ├──否──────────────────────┐         │
│                      ├──是──────────────────────╪─┐       │
└──────────────────────┘                          │ │       │
                                                  │ │       │
                                                  │ │       │
┌──────────────────────┐                          │ │       │
│ RUNNING              │                          │ │       │
│                      ├◄─────────────────────────┘ │       │
│                      ├◄───────────────────────────╪─┐     │
│                      ├──下一次 Tick───────────────╪─╪─────┘
└──────────────────────┘                            │ │
                                                    │ │
                                                    │ │
┌──────────────────────┐                            │ │
│ ◇ 姿态有效并完成标定 │                            │ │
│                      ├◄───────────────────────────┘ │
│                      ├──否──────────────────────────┘
│                      ├──是────────────────────────────┐
└──────────────────────┘                                │
                                                        │
                                                        │
┌──────────────────────┐                                │
│ 播放提示音           │                                │
│                      ├◄───────────────────────────────┘
│                      ├──────────────────────────────────┐
└──────────────────────┘                                  │
                                                          │
                                                          │
┌──────────────────────┐                                  │
│ SUCCESS              │                                  │
│                      ├◄─────────────────────────────────┘
└──────────────────────┘

节点中已经没有 ROS API、ROS 消息、Eigen 四元数和三角函数。

———

## 六、建议的文件目录结构

基于你当前已有的 include/maxt_pkg/mavkit 和 src/mavkit 目录进行扩展。

maxt_pkg/
├── include/maxt_pkg/
│   ├── mavkit/
│   │   ├── maxt_mav.hpp          # MavKit 统一入口
│   │   ├── param_manager.hpp     # 参数管理接口
│   │   ├── logger.hpp            # 日志接口
│   │   ├── clock.hpp             # 时间接口
│   │   ├── deadline.hpp          # 超时计时器
│   │   └── types.hpp             # 通用数据类型
│   │
│   ├── maxt_nodes/
│   │   ├── connect_check_node.hpp
│   │   ├── takeoff_node.hpp
│   │   └── ...
│   │
│   └── maxt_nodes.hpp            # 行为树节点基类
│
├── src/
│   ├── mavkit/
│   │   ├── runtime/
│   │   │   ├── param_manager.cpp
│   │   │   ├── logger.cpp
│   │   │   ├── clock.cpp
│   │   │   └── deadline.cpp
│   │   │
│   │   ├── callback.cpp
│   │   ├── get_pose.cpp
│   │   ├── set.cpp
│   │   ├── timer.cpp
│   │   ├── reach_check.cpp
│   │   └── pid.cpp
│   │
│   └── maxt_nodes/
│       ├── connect_check.cpp
│       ├── takeoff.cpp
│       ├── guidance.cpp
│       └── ...

每个能力模块独立维护，MavKit 作为统一访问入口。

———

## 七、进一步实现编译层面的 ROS 解耦

这里有一个比较关键的架构问题。

你当前的依赖关系是：

connect_check_node.hpp
    └── maxt_nodes.hpp
            └── maxt_mav.hpp
                    ├── ros/ros.h
                    ├── geometry_msgs/PoseStamped.h
                    ├── mavros_msgs/State.h
                    ├── mavros_msgs/PositionTarget.h
                    └── ...

即使 connect_check.cpp 中所有 ROS 调用都已经删除，编译这个任务节点时仍然需要 ROS 头文件。

因此，我建议将解耦分为两个层次。

### 第一层：调用层解耦

任务节点只调用：

mav_.params()
mav_.log()
mav_.clock()
mav_.isConnected()

底层仍然可以依赖 ROS。

这一层改造成本低，能够直接达到你现在希望改善任务代码可读性的目的。

### 第二层：编译层解耦

后续引入纯 C++ 接口 IMavKit。

This Mermaid diagram uses features the terminal renderer doesn't support.
classDiagram
    class MavActionNode {
        #IMavKit& mav_
    }

    class IMavKit {
        <<interface>>
        +params()
        +log()
        +clock()
        +isConnected()
        +tryAlignTaskXAxisToHeading()
        +playAudio()
    }

    class MavKit {
        ROS 实际实现
    }

    class MockMavKit {
        单元测试实现
    }

    MavActionNode --> IMavKit
    IMavKit <|.. MavKit
    IMavKit <|.. MockMavKit

任务节点基类中只需要持有：

protected:
    IMavKit& mav_;

IMavKit 以及其返回的各模块接口均不包含 ROS 类型。

这样未来可以在没有 ROS Master、没有 MAVROS、没有无人机的情况下，直接测试任务逻辑。

例如模拟以下场景：

| 测试场景 | 期望结果 |
|---|---|
| 飞控未连接 | RUNNING |
| 超过 60 秒未连接 | FAILURE |
| 飞控连接但姿态无效 | RUNNING |
| 飞控连接且标定成功 | SUCCESS |
| 成功后提交一次音频 | 调用一次 |
| 任务中途被终止 | 执行 onHalted |

通过模拟时钟，还可以直接推进 60 秒，无需真实等待。

———

## 八、任务层与 MavKit 的职责边界

建议把下面这张表作为以后开发新节点的架构规范。

| 功能 | 任务逻辑层 | MavKit |
|---|:---:|:---:|
| 参数默认值 | ✓ |  |
| 参数读取时机 | ✓ |  |
| ROS 参数访问 |  | ✓ |
| 日志内容、日志级别 | ✓ |  |
| 日志输出及节流实现 |  | ✓ |
| 超时时长 | ✓ |  |
| 时间来源及时间差计算 |  | ✓ |
| 是否需要标定 | ✓ |  |
| 四元数解析与标定计算 |  | ✓ |
| 是否播放音频 | ✓ |  |
| 音频服务调用 |  | ✓ |
| ROS 消息转换 |  | ✓ |
| Topic 发布和订阅 |  | ✓ |
| Service 调用 |  | ✓ |
| 行为树状态返回 | ✓ |  |
| 任务执行顺序 | ✓ |  |
| ROS 回调线程及数据锁 |  | ✓ |

尤其建议保留现有 MavKit 类注释中的设计原则：

> 无阻塞、线程安全、不含 BT 逻辑。

新增的参数和日志模块也应注意执行开销。例如 ROS 参数查询可能产生同步通信，应避免在每次 onRunning() 中重复读取。

———

## 九、推荐的实施顺序

| 阶段 | 内容 | 改造成本 |
|---|---|---|
| 第一阶段 | 增加 params()、log()、clock() | 低 |
| 第二阶段 | 增加 Deadline、姿态解析与标定接口 | 低 |
| 第三阶段 | 使用 ConnectCheck 作为首个解耦示范节点 | 低 |
| 第四阶段 | 逐步迁移 Takeoff、Guidance、TouchDown 等节点 | 中 |
| 第五阶段 | 统一 ROS 消息与内部数据类型转换 | 中高 |
| 第六阶段 | 引入 IMavKit，实现编译隔离及独立单元测试 | 中高 |

我的最终建议是，现阶段采用方案 B，保留现有 MavKit 实例注入机制，增加三个基础模块。

mav_.params()    // 参数
mav_.log()       // 日志
mav_.clock()     // 时间

现有无人机能力接口继续沿用：

mav_.isConnected();
mav_.playAudio();
mav_.mavCalibrate();

后续再逐步完善状态数据抽象和编译层隔离。这样既能解决当前 ROS 耦合问题，也能控制整个项目的重构范围。