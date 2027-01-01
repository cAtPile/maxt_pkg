
我的判断是：当前项目最需要解决的是职责边界、控制权管理、状态一致性和异常处理。目录混乱是这些问题的外在表现。

这个项目已经有不错的基础，行为树负责流程编排、MavKit 封装飞控、XML 复用子树、仿真和实机共享启动模块。这些设计值得保留，建议渐进式重构，无需推倒重来。

# 一、当前项目的问题

先看实际规模。

| 项目 | 当前情况 |
|---|---:|
| C++ 头文件 | 45 |
| src 源文件 | 44 |
| 注册的行为树节点 | 31 |
| 从现有任务入口可达的自定义节点 | 25 |
| 直接注入 MavKit 的注册项 | 17 |
| 直接操作控制模式的源码文件 | 9 |
| 调用 setSetpointMode 的位置 | 29 |
| Launch 文件 | 21 |
| 行为树 XML | 18 |

这个规模完全可以通过一个 ROS 包、多个独立 C++ 库管理。

## 1. MavKit 的职责过于集中

这是整个项目最大的架构问题。

查看 maxt_mav.hpp，目前一个 MavKit 同时负责：

- MAVROS 话题订阅与发布
- 飞控模式切换、解锁与上锁
- 位姿、速度、GPS 状态维护
- Home 点管理
- 坐标标定与转换
- 五次多项式轨迹
- PID 控制
- 减速逻辑
- 到达判断
- 心跳定时器
- 语音播报
- ROS 参数读取

甚至同一个类的实现分散在两个目录：

src/
├── mavkit/
│   ├── callback.cpp
│   ├── get_pose.cpp
│   ├── pid.cpp
│   ├── reach_check.cpp
│   ├── set.cpp
│   └── timer.cpp
└── maxt_mav/
    ├── maxt_mav_cb.cpp
    ├── maxt_mav_con.cpp
    └── maxt_mav_request.cpp

虽然拆成了九个文件，但是它们依然共享同一个类、同一批成员变量、同一把 data_mtx_。

文件已经拆分，职责依然耦合。

例如修改 PID、增加视觉控制模式、修改坐标标定，都需要理解整个 MavKit 的内部状态。

## 2. 行为树节点承担了过多底层控制职责

以 nav_raw.cpp 为例：

mav_.setQuinticCurveTarget(Eigen::Vector3d(tx_, ty_, tz_), true);
T_ = mav_.getCurveTime();
mav_.setSetpointMode(SetpointMode::CURVE_CTRL);

随后又负责：

mav_.setPIDTarget(Eigen::Vector3d(tx_, ty_, tz_), true);
mav_.setSetpointMode(SetpointMode::PID_CTRL);

节点需要知道轨迹如何生成、何时切换 PID、如何判断到达、何时退出控制模式。

这导致：

- 修改导航算法需要修改行为树节点。
- 新增导航节点容易复制已有逻辑。
- 节点可能以错误的顺序调用控制接口。
- 定时器可能在两次接口调用之间读取中间状态。
- 不同节点切换时，控制权缺少统一管理。

理想情况下，行为树只需表达：

navigation.start(goal);
navigation.status();
navigation.cancel();

轨迹、PID、减速、控制模式切换全部交给导航和控制模块。

## 3. 数据类型缺少明确的物理语义

当前 region_waypoints.hpp 中：

using RegionWaypoints = std::vector<std::array<double, 2>>;

这个类型同时被用于：

- 经纬度航点
- 地图坐标航点
- MAVROS Local 航点

编译器无法判断 [0] 到底代表经度还是 X 坐标，也无法阻止不同坐标系之间的误用。

类似的问题还有：

setPIDTarget(position, true);
setQuinticCurveTarget(position, false);

阅读调用代码时，需要回到声明中确认布尔参数的含义。

建议逐渐引入具有明确语义的类型：

struct GeoPoint {
    double longitude_deg;
    double latitude_deg;
};

struct LocalPoint {
    double x;
    double y;
    double z;
};

struct MapPoint {
    double x;
    double y;
    double z;
};

坐标转换必须通过明确的转换函数完成，减少依赖开发者记忆的隐含约定。

## 4. 配置来源分散

目前参数存在于多个地方：

| 来源 | 示例 |
|---|---|
| YAML | nav.yaml |
| Launch | heartbeat_rate |
| XML 黑板 | work_alt |
| ROS 全局参数 | /TargetString |
| C++ 硬编码 | "BHMFQT" |
| C++ 默认值 | PID、速度、超时参数 |

例如 load_waypoints_node.cpp 按 YAML 书写顺序读取航点，而 transformer_node.cpp 使用硬编码：

static const std::string codes = "BHMFQT";

两者通过文件顺序隐式关联。仅仅调整 YAML 中航点的排列顺序，就可能改变暗号对应的实际目标。

建议直接通过航点 ID 建立映射。

waypoints:
  B:
    longitude: 104.62376695911765
    latitude: 29.37898654329085
  H:
    longitude: 104.62386812342811
    latitude: 29.37893101529085

using WaypointLibrary = std::map<char, GeoPoint>;

这样修改航点坐标、排列顺序或者新增航点都更加独立。

———

# 二、我建议的整体架构

建议采用分层架构 + 按功能划分模块 + 单向依赖。

┌─────────────────────────────────────────────────────┐
│                   Application                       │
│           初始化、资源管理、任务生命周期              │
├─────────────────────────────────────────────────────┤
│                   Behavior Tree                     │
│          XML、任务编排、条件判断、异常恢复             │
├─────────────────────────────────────────────────────┤
│                   Flight Services                   │
│        起降、导航、航向调整、视觉引导、巡检             │
├─────────────────────────────────────────────────────┤
│                    Control                          │
│         控制权管理、轨迹、PID、设点生成                │
├─────────────────────────────────────────────────────┤
│                    Drivers                          │
│       MAVROS、视觉、音频、规划器、地面站               │
└─────────────────────────────────────────────────────┘

    公共基础模块：数据类型、坐标变换、数学算法、时间

上层使用下层提供的接口，下层不感知具体任务。

其中最重要的约束是：

- 控制算法不依赖 BehaviorTree.CPP。
- 数学算法不依赖 ROS。
- MAVROS 通信模块不关心当前任务。
- 行为树不直接构造底层控制消息。
- 只有控制输出模块负责发布飞行设点。
- 语音、日志、地面站不参与核心控制计算。

# 三、推荐的目录结构

如果由我来整理这个分支，最终会形成下面的结构。

maxt_pkg/
├── CMakeLists.txt
├── package.xml
├── README.md
│
├── include/maxt_pkg/
│   ├── core/                       # 公共数据类型与接口
│   │   ├── types.hpp
│   │   ├── flight_state.hpp
│   │   ├── flight_command.hpp
│   │   └── result.hpp
│   │
│   ├── math/                       # 纯算法
│   │   ├── pid_controller.hpp
│   │   ├── quintic_curve.hpp
│   │   ├── min_snap.hpp
│   │   ├── coordinate_transform.hpp
│   │   └── survey_geometry.hpp
│   │
│   ├── drivers/                    # 外部系统接口
│   │   ├── mavros/
│   │   ├── audio/
│   │   ├── vision/
│   │   └── planner/
│   │
│   ├── control/                    # 飞行控制
│   │   ├── setpoint_controller.hpp
│   │   ├── trajectory_controller.hpp
│   │   ├── position_controller.hpp
│   │   └── reach_checker.hpp
│   │
│   ├── flight/                     # 飞行能力
│   │   ├── arm_manager.hpp
│   │   ├── takeoff.hpp
│   │   ├── landing.hpp
│   │   ├── navigation.hpp
│   │   ├── heading.hpp
│   │   └── guidance.hpp
│   │
│   ├── mission/                    # 任务领域逻辑
│   │   ├── waypoint_library.hpp
│   │   ├── coverage_planner.hpp
│   │   └── qr_records.hpp
│   │
│   ├── bt/                         # 行为树适配层
│   │   ├── registry/
│   │   ├── flight/
│   │   ├── navigation/
│   │   ├── perception/
│   │   ├── mission/
│   │   └── utility/
│   │
│   └── app/                        # 系统装配
│       ├── mission_runner.hpp
│       └── config_loader.hpp
│
├── src/                            # 与 include 对应
│   ├── core/
│   ├── math/
│   ├── drivers/
│   ├── control/
│   ├── flight/
│   ├── mission/
│   ├── bt/
│   └── app/
│
├── nodes/                          # ROS 可执行程序入口
├── script/
│   ├── perception/
│   ├── ground_station/
│   ├── simulation/
│   └── tools/
│
├── config/
│   ├── control/                    # 控制参数
│   ├── perception/                 # 感知参数
│   ├── scenarios/                  # 场景数据
│   └── missions/                   # 行为树
│       ├── main/
│       └── subtrees/
│
├── launch/
│   ├── modules/
│   ├── simulation/
│   ├── hardware/
│   └── debug/
│
├── simulation/
│   ├── plugins/
│   ├── worlds/
│   └── models/
│
├── msg/
├── srv/
├── action/
├── test/
│   ├── unit/
│   ├── integration/
│   └── missions/
└── docs/
    ├── architecture/
    ├── interfaces/
    ├── development/
    └── archive/

这里有些目录可以等到对应功能拆分时再创建，避免一次性搬动全部文件。

# 四、最核心的重构——拆解 MavKit

我建议优先把 MavKit 拆成以下几个职责独立的组件。

| 新模块 | 职责 | 对应现有代码 |
|---|---|---|
| MavrosAdapter | ROS 订阅、发布、服务调用 | maxt_mav_con.cpp、callback.cpp |
| FlightStateStore | 飞行状态快照与有效性 | get_pose.cpp、maxt_mav_cb.cpp |
| FrameTransform | Home、标定、坐标转换 | calibrate_tools.hpp |
| SetpointController | 控制模式和设点生命周期 | timer.cpp、set.cpp |
| TrajectoryController | 曲线生成、采样、减速 | maxt_mav_request.cpp 中的曲线逻辑 |
| PositionController | PID 控制 | pid.cpp |
| ReachChecker | 到达判断 | reach_check.cpp |
| AudioCaller | 语音服务 | 现有独立模块直接复用 |

### 第一阶段保留 MavKit 兼容接口

不要直接删除原来的 MavKit，否则十几个行为树节点都需要同时修改。

可以先把它改成组合这些组件的门面类。

class MavKit {
public:
    FlightSnapshot snapshot() const;

    CommandResult submit(const FlightCommand& command);

    // 迁移期间保留现有接口
    bool isArmed() const;
    geometry_msgs::PoseStamped GetRawPose() const;

private:
    MavrosAdapter mavros_;
    FlightStateStore state_;
    FrameTransform transform_;
    SetpointController controller_;
};

原来的行为树继续正常使用，内部逐个迁移。

等所有节点都迁移完，再评估是否还需要这个门面类。

## 统一状态读取

当前类似下面的代码：

auto pose = mav_.GetRawPose();
auto twist = mav_.getCurrentTwist();
bool armed = mav_.isArmed();
auto mode = mav_.getMode();

每个函数分别加锁，在异步回调环境中，四次读取可能来自不同更新时刻。

建议统一提供一次快照。

struct FlightSnapshot {
    LocalPoint position;
    Velocity velocity;

    double yaw;

    bool connected;
    bool armed;
    bool landed;

    std::string mode;

    ros::Time pose_stamp;
    ros::Time velocity_stamp;
};

使用：

const auto state = flight_state.snapshot();

一次性获取当前缓存中的状态，同时保留各数据源的时间戳，供业务层判断新鲜度和时间差。

这样 Takeoff、NavRaw、Guidance、TouchDown 都可以共享统一的状态来源。

## 统一控制命令提交

建议逐步淘汰这种分离的操作方式：

mav_.setRawTarget(target);
mav_.setSetpointMode(SetpointMode::RAW_CTRL);

改成一个完整操作：

controller.submit(RawTargetCommand{target});

或者提供更明确的业务接口：

controller.holdPosition(position);
controller.followTrajectory(trajectory);
controller.trackPosition(target);
controller.requestStop();

内部统一管理目标、模式、控制权和命令有效期，并明确返回命令是否被接受。

尤其是现在的减速过程中，部分控制模式请求会被直接忽略，调用方却不知道请求是否成功。见 set.cpp:99。

———

# 五、行为树节点应该变薄

我认为这是第二个最值得投入的方向。

现在的部分行为树节点本身就是一套完整的控制器，例如：

| 文件 | 行数 |
|---|---:|
| guidance.cpp | 246 |
| takeoff.cpp | 208 |
| nav_avoide.cpp | 176 |
| nav_raw.cpp | 158 |
| touch_down.cpp | 156 |

行数本身没有问题，关键在于里面同时存在消息构造、状态机、算法、参数读取和任务控制。

建议将每个复杂节点拆成两部分：

bt/navigation/nav_raw_node.cpp
    读取 BT 端口
    调用导航服务
    转换执行结果
    处理中断

flight/navigation.cpp
    导航状态机
    轨迹执行
    末端对齐
    到达判断
    超时处理

重构后的 NavRawNode 可以接近下面的形式。

BT::NodeStatus NavRawNode::onStart() {
    LocalPoint goal;

    if (!getInput("x", goal.x) ||
        !getInput("y", goal.y) ||
        !getInput("z", goal.z)) {
        return BT::NodeStatus::FAILURE;
    }

    return navigation_.start(goal)
        ? BT::NodeStatus::RUNNING
        : BT::NodeStatus::FAILURE;
}

BT::NodeStatus NavRawNode::onRunning() {
    switch (navigation_.status()) {
        case NavigationStatus::RUNNING:
            return BT::NodeStatus::RUNNING;

        case NavigationStatus::REACHED:
            return BT::NodeStatus::SUCCESS;

        default:
            return BT::NodeStatus::FAILURE;
    }
}

void NavRawNode::onHalted() {
    navigation_.cancel();
}

这是接口设计示意，实际迁移时需要保留原有超时、断点输出和任务恢复语义。

这样将来替换轨迹算法、调整 PID 或增加新的导航策略时，可以独立修改导航模块。

### 节点注册也按功能拆分

当前 bt_registry.cpp 已经集中注册了 31 个节点，可以进一步整理：

void MaxtCore::registerNodes() {
    registerFlightNodes(factory_, flight_);
    registerNavigationNodes(factory_, navigation_);
    registerPerceptionNodes(factory_, perception_);
    registerMissionNodes(factory_, mission_);
    registerUtilityNodes(factory_, audio_);
}

每个注册函数只依赖对应的功能组件。

例如 PlayAudioNode 应该直接依赖 AudioCaller，无需持有整个飞控对象。

———

# 六、重构之前，建议先解决几个稳定性问题

阅读过程中，我发现了几处比目录结构更值得优先处理的问题。

## P0：降落超时逻辑存在异常

位置：touch_down.cpp:47-55

if ((now - start_time_).toSec() > timeout_) {
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
    mav_.requestArm(false);
    disarm_request_time_ = now;
    phase_ = Phase::DISARM;
    return BT::NodeStatus::RUNNING;
}

这段代码位于状态机 switch 之前。

一旦超过总超时时间：

- 会绕过正常的接地确认逻辑请求上锁。
- 后续每个 tick 都会进入同一超时分支。
- 无法进入 DISARM 阶段判断是否已经完成。
- 节点可能永久返回 RUNNING。

建议将超时设计为一次明确的状态转移，区分接地确认、上锁确认和异常恢复，并设置有界的等待机制。仅凭超时不应判定已经接地。

## P0：返航未到达也可能进入降落

位置：nav_raw.cpp:120-127

if (hold_elapsed > hold_timeout_) {
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
    return BT::NodeStatus::SUCCESS;
}

这是目前明确配置的强制成功策略。

而多个主任务中存在：

<NavRaw name="ReturnHome" ... />
<TouchDown />

例如 GeobasedMission.xml:38。

这意味着即使末端位置误差仍然较大，超时后任务也可能继续进入降落。

我建议区分导航结果：

enum class NavigationResult {
    RUNNING,
    REACHED,
    TIMEOUT,
    ALIGNMENT_TIMEOUT,
    DATA_STALE,
    CANCELLED
};

巡检航点允许怎样降级、返航失败如何恢复，应由对应任务明确决定。修改时需要同步设计失败后的控制接管流程。

## P1：Hover 写入目标与发布模式不一致

位置：hover.cpp:19-24

mav_.setTargetPose(position.x, position.y, position.z);
mav_.setSetpointMode(SetpointMode::RAW_CTRL);

但是 timer.cpp:26-36 中：

- CONTROL 读取 target_pose_
- RAW_CTRL 读取 raw_target_

因此 Hover 写入的目标并没有被对应模式读取，有可能继续发布之前的目标。

当前默认任务没有使用 Hover，但这正好说明分离设置目标和模式容易出现错误。建议通过统一的原始本地坐标保持接口解决，同时保留正确的坐标语义。

## P1：等待减速可能没有超时

nav_raw.cpp:68-73 在等待减速完成期间直接返回 RUNNING，此时导航计时尚未开始。

而 timer.cpp:63-76 的减速结束条件依赖有效且新鲜的速度反馈。

速度数据持续失效时，可能一直等待。

建议为不同阶段设置独立期限，并记录明确的失败原因。

## P1：行为树执行与 ROS 回调边界不清晰

maxt_core.cpp 同时使用：

ros::AsyncSpinner(2);

以及主循环中的：

ros::spinOnce();

另外 nav_avoide.cpp 又在行为树 tick 中处理点云、TF、规划器指令回调。

建议划分执行职责：

| 执行单元 | 职责 |
|---|---|
| BT 主线程 | 执行任务逻辑 |
| 控制定时器及专用回调队列 | 更新控制器、发布设点 |
| 普通 ROS 回调 | 更新状态缓存 |
| 规划器回调队列 | 点云转换、轨迹接收 |
| 后台任务 | 语音、上报等耗时操作 |

同时避免在心跳共用锁内读取 ROS 参数和执行耗时操作。

———

# 七、整理配置与行为树

这里有一个非常适合作为第一步的重构。

我对比了：

- GeobasedMission.xml
- sim_GeobasedMission.xml

这两个文件的任务逻辑完全相同，仅有六个配置值不同。

因此可以整理成：

config/
├── missions/
│   ├── main/
│   │   ├── GeobasedMission.xml
│   │   ├── MapbasedMission.xml
│   │   └── RubbonMission.xml
│   └── subtrees/
│       ├── CoveragePatrolTree.xml
│       ├── PatrolNavTree.xml
│       └── TargetServoTree.xml
│
├── scenarios/
│   ├── simulation/
│   │   └── geobased.yaml
│   └── hardware/
│       └── geobased.yaml
│
└── control/
    ├── navigation.yaml
    ├── takeoff.yaml
    └── landing.yaml

明确约定：

- XML 决定任务怎么执行。
- 场景 YAML 决定任务在哪里执行、目标是什么。
- 控制 YAML 决定控制器参数。
- Launch 决定启动哪些组件。
- C++ 实现具体能力。

同时建立任务预检查。

目前 MapbasedMission.xml:7-12 仍有六处 填写 占位符，仿真和实机入口都默认指向它。此类配置错误应该在进入 WaitArm 前被发现。

———

# 八、构建系统也应该解耦

目前 CMakeLists.txt 将绝大部分核心代码编译成同一个 maxt_pkg 库。

建议先在一个 catkin 包内拆成多个 CMake target：

maxt_math
maxt_control
maxt_drivers
maxt_flight
maxt_mission
maxt_bt
maxt_runtime
maxt_moving_target_plugin

通过 target_link_libraries 明确依赖关系。

target_link_libraries(maxt_control
    PUBLIC maxt_math
)

target_link_libraries(maxt_flight
    PUBLIC maxt_control
)

target_link_libraries(maxt_bt
    PUBLIC maxt_flight maxt_mission
)

另外顺手解决：

- 同时指定 C++17 和 -std=c++14。
- Gazebo 作为强制构建依赖，考虑将仿真插件设为可选。
- 清理 CMake 中大量未使用的模板注释。
- 补充独立的测试目标。
- 将 Python 的 __pycache__、.pyc 纳入忽略规则，已有跟踪文件另行确认处理。

暂时不建议直接拆成七八个 ROS Package。先通过 C++ 库建立真实依赖边界，成熟后再考虑把接口、仿真和感知独立成包。

———

# 九、推荐的实际重构顺序

这是我认为最适合当前分支的执行路线。

| 阶段 | 工作内容 | 风险 |
|---|---|---|
| 0 | 固化现有 BT 端口、话题、配置和任务行为基线 | 低 |
| 1 | 为降落、返航、悬停、减速异常补充回归测试并分别修复 | 高，需独立验证 |
| 2 | 整理 CMake、文件命名、公共类型和注册表 | 低 |
| 3 | 提取坐标转换、轨迹、PID 等纯算法 | 低 |
| 4 | 拆分飞行状态缓存、音频、MAVROS 通信 | 中 |
| 5 | 统一控制命令和控制权管理 | 高 |
| 6 | 将导航、起降、视觉引导状态机从 BT 中提取 | 中高 |
| 7 | 统一任务配置、仿真与实机 XML | 中 |
| 8 | 整理历史模块、文档和仿真资源 | 低 |

每个阶段独立提交，保证可以单独回退。目录迁移和行为修改也分别提交。

重构过程中优先保持以下接口兼容：

- 现有行为树节点 ID
- BT 输入输出端口
- ROS Topic、Service、Action
- Launch 入口
- 已有坐标系及高度语义
- 现有任务的正常执行流程

———

# 十、我的最终建议

如果只选择三个最重要的重构目标，我会选择：

1. 拆解 MavKit，分离通信、状态、控制和算法。
2. 让行为树节点变薄，将具体飞行能力提取成独立、可测试的模块。
3. 统一控制权与异常处理，确保每个动作的开始、完成、超时和中断都有明确结果。

最终希望实现这样的开发体验：

| 想实现的功能 | 主要修改位置 |
|---|---|
| 更换 PID 算法 | math/ |
| 增加新的轨迹算法 | control/ |
| 修改起飞方式 | flight/takeoff |
| 新增视觉伺服 | flight/guidance、对应 BT 适配节点 |
| 更换飞控通信接口 | drivers/ |
| 新增比赛任务 | XML + 场景 YAML |
| 修改语音播报 | drivers/audio/ |
| 修改仿真场景 | simulation/ |

当修改一个功能时，只需要理解该功能所属的模块，这才是这次重构最重要的验收标准。

本次为只读架构审查。我已解析 21 个 Launch、18 个任务 XML，并验证了 10 个任务启动入口的配置加载和子树引用关系。未修改仓库文件，未编译或运行飞行仿真，上述运行风险来自源码分析，仍需通过独立测试和仿真验证。