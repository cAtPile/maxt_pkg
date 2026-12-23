# MAXT Logger 体系重构计划

我建议将 Logger 作为 MAXT 框架独立化的第一个基础模块，通过这次重构建立一套后续可以复用的解耦模式，为未来脱离 ROS1、迁移 ROS2、升级 BehaviorTree.CPP，甚至实现独立运行的 MAXT 框架打下基础。

本次重构的核心目标是让 MAXT 拥有自己的日志标准、日志接口、日志生命周期和日志数据。

ROS 和 BT 仅作为外部框架接入 MAXT。

———

## 一、当前项目分析

我检查了当前项目的代码，发现日志体系主要存在以下几种依赖。

### 1. ROS Logger

当前 include/、src/、nodes/ 中共有 118 处 ROS 日志宏匹配。

| 日志接口 | 数量 |
|---|---:|
| ROS_DEBUG | 1 |
| ROS_INFO | 40 |
| ROS_INFO_STREAM | 2 |
| ROS_INFO_THROTTLE | 4 |
| ROS_WARN | 21 |
| ROS_WARN_THROTTLE | 4 |
| ROS_ERROR | 38 |
| ROS_ERROR_STREAM | 4 |
| ROS_ERROR_THROTTLE | 2 |
| ROS_FATAL | 2 |
| 合计 | 118 |

主要分布在：

- maxt_core
- maxt_mav
- maxt_nodes
- nodes

其中 takeoff.cpp、touch_down.cpp、nav_raw.cpp 等业务节点都直接依赖 ROS Logger。

这意味着即使未来这些节点的业务逻辑已经脱离 ROS，日志接口仍然会产生编译依赖。

### 2. BehaviorTree.CPP Logger

当前在 maxt_core.hpp 中直接引入：

#include <behaviortree_cpp_v3/loggers/bt_cout_logger.h>

并持有：

std::unique_ptr<BT::StdCoutLogger> logger_;

在 maxt_core.cpp 中初始化：

logger_ = std::make_unique<BT::StdCoutLogger>(tree_);

目前行为树的状态变化日志完全由 BT 控制，包括格式、输出方式和状态描述。

### 3. 现有体系的问题

| 问题 | 影响 |
|---|---|
| 日志接口依赖 ROS | 业务模块难以独立编译 |
| 行为树日志依赖 BT | BT 版本升级会影响日志体系 |
| 两套日志格式 | 难以统一分析任务执行过程 |
| 节流机制依赖 ROS | 独立运行时需要重新实现 |
| 日志缺少统一的数据结构 | 不利于后续日志分析和可视化 |
| 日志生命周期由外部框架控制 | 难以自行管理一次飞行任务的完整记录 |

———

## 二、重构目标

建议将这次重构定义为：

MAXT Independent Logging System

暂定命名为 maxt_logger。

### 第一阶段必须实现

- [ ] 不依赖 ROS。
- [ ] 不依赖 BehaviorTree.CPP。
- [ ] 支持独立编译和运行。
- [ ] 统一日志等级。
- [ ] 统一日志输出格式。
- [ ] 支持模块分类。
- [ ] 支持线程安全。
- [ ] 支持日志节流。
- [ ] 支持终端输出。
- [ ] 支持文件记录。
- [ ] 支持行为树状态变化记录。
- [ ] 支持运行时日志等级配置。
- [ ] 保持现有业务逻辑和接口不变。

### 后续扩展目标

- [ ] 异步日志。
- [ ] 日志文件滚动与清理。
- [ ] 结构化日志。
- [ ] 飞行任务日志管理。
- [ ] 日志回放。
- [ ] TUI 日志接入。
- [ ] 远程日志传输。
- [ ] ROS1、ROS2 日志适配。

第一版建议控制复杂度，优先完成依赖解耦。

———

## 三、整体架构设计

### 3.1 当前架构

┌──────────────────┐
│ MaxtCore         │
│                  ├─────┐
│                  ├─────╪─────┐
└──────────────────┘     │     │
                         │     │
                         │     │
┌──────────────────┐     │     │
│ ROS Logger       │     │     │
│                  ├◄────┘     │
│                  ├◄──────┐   │
│                  ├◄──────╪─┐ │
│                  ├───────╪─╪─╪─┐
│                  ├───────╪─╪─╪─╪─┐
└──────────────────┘       │ │ │ │ │
                           │ │ │ │ │
                           │ │ │ │ │
┌──────────────────┐       │ │ │ │ │
│ MavKit           │       │ │ │ │ │
│                  ├───────┘ │ │ │ │
└──────────────────┘         │ │ │ │
                             │ │ │ │
                             │ │ │ │
┌──────────────────┐         │ │ │ │
│ MaxtNodes        │         │ │ │ │
│                  ├─────────┘ │ │ │
└──────────────────┘           │ │ │
                               │ │ │
                               │ │ │
┌──────────────────┐           │ │ │
│ BT StdCoutLogger │           │ │ │
│                  ├◄──────────┘ │ │
│                  ├─────────────╪─╪─┐
└──────────────────┘             │ │ │
                                 │ │ │
                                 │ │ │
┌──────────────────┐             │ │ │
│ ROS Console      │             │ │ │
│                  ├◄────────────┘ │ │
└──────────────────┘               │ │
                                   │ │
                                   │ │
┌──────────────────┐               │ │
│ rosout           │               │ │
│                  ├◄──────────────┘ │
└──────────────────┘                 │
                                     │
                                     │
┌──────────────────┐                 │
│ Standard Output  │                 │
│                  ├◄────────────────┘
└──────────────────┘

### 3.2 目标架构

  ┌───────────────────┐
  │ MaxtCore          │
  │                   ├────────────────┐
  └───────────────────┘                │
                                       │
                                       │
┌─MAXT Logger───────────────────────┐  │
│                                   │  │
│ ┌───────────────────┐             │  │
│ │ Logger API        │             │  │
│ │                   ├◄────────────┼──┘
│ │                   ├◄────────────┼────┐
│ │                   ├◄────────────┼────╪─┐
│ │                   ├◄────────────┼────╪─╪─┐
│ │                   ├─────┐       │    │ │ │
│ └───────────────────┘     │       │    │ │ │
│                           │       │    │ │ │
│                           │       │    │ │ │
│ ┌───────────────────┐     │       │    │ │ │
│ │ Logger Core       │     │       │    │ │ │
│ │                   ├◄────┘       │    │ │ │
│ │                   ├───────┐     │    │ │ │
│ └───────────────────┘       │     │    │ │ │
│                             │     │    │ │ │
│                             │     │    │ │ │
│ ┌───────────────────┐       │     │    │ │ │
│ │ Filter            │       │     │    │ │ │
│ │                   ├◄──────┘     │    │ │ │
│ │                   ├─────────┐   │    │ │ │
│ └───────────────────┘         │   │    │ │ │
│                               │   │    │ │ │
│                               │   │    │ │ │
│ ┌───────────────────┐         │   │    │ │ │
│ │ Formatter         │         │   │    │ │ │
│ │                   ├◄────────┘   │    │ │ │
│ │                   ├───────────┐ │    │ │ │
│ └───────────────────┘           │ │    │ │ │
│                                 │ │    │ │ │
│                                 │ │    │ │ │
│ ┌───────────────────┐           │ │    │ │ │
│ │ Sink Interface    │           │ │    │ │ │
│ │                   ├◄──────────┘ │    │ │ │
│ │                   ├─────────────┼────╪─╪─╪───┐
│ │                   ├─────────────┼────╪─╪─╪───╪─┐
│ │                   ├─┄┄┄┄┄┄┄┄┄┄┄┄┼┄┄┄┄╪┄╪┄╪┄┄┄╪┄╪┄┐
│ │                   ├─┄┄┄┄┄┄┄┄┄┄┄┄┼┄┄┄┄╪┄╪┄╪┄┄┄╪┄╪┄╪┄┐
│ │                   ├─┄┄┄┄┄┄┄┄┄┄┄┄┼┄┄┄┄╪┄╪┄╪┄┄┄╪┄╪┄╪┄╪┄┐
│ └───────────────────┘             │    │ │ │   │ │ ┆ ┆ ┆
│                                   │    │ │ │   │ │ ┆ ┆ ┆
└───────────────────────────────────┘    │ │ │   │ │ ┆ ┆ ┆
                                         │ │ │   │ │ ┆ ┆ ┆
                                         │ │ │   │ │ ┆ ┆ ┆
  ┌───────────────────┐                  │ │ │   │ │ ┆ ┆ ┆
  │ MavKit            │                  │ │ │   │ │ ┆ ┆ ┆
  │                   ├──────────────────┘ │ │   │ │ ┆ ┆ ┆
  └───────────────────┘                    │ │   │ │ ┆ ┆ ┆
                                           │ │   │ │ ┆ ┆ ┆
                                           │ │   │ │ ┆ ┆ ┆
  ┌───────────────────┐                    │ │   │ │ ┆ ┆ ┆
  │ MaxtNodes         │                    │ │   │ │ ┆ ┆ ┆
  │                   ├────────────────────┘ │   │ │ ┆ ┆ ┆
  └───────────────────┘                      │   │ │ ┆ ┆ ┆
                                             │   │ │ ┆ ┆ ┆
                                             │   │ │ ┆ ┆ ┆
  ┌───────────────────┐                      │   │ │ ┆ ┆ ┆
  │ BT Status Adapter │                      │   │ │ ┆ ┆ ┆
  │                   ├──────────────────────┘   │ │ ┆ ┆ ┆
  │                   ├◄───────────────────────┐ │ │ ┆ ┆ ┆
  └───────────────────┘                        │ │ │ ┆ ┆ ┆
                                               │ │ │ ┆ ┆ ┆
                                               │ │ │ ┆ ┆ ┆
  ┌───────────────────┐                        │ │ │ ┆ ┆ ┆
  │ BehaviorTree.CPP  │                        │ │ │ ┆ ┆ ┆
  │                   ├────────────────────────┘ │ │ ┆ ┆ ┆
  └───────────────────┘                          │ │ ┆ ┆ ┆
                                                 │ │ ┆ ┆ ┆
                                                 │ │ ┆ ┆ ┆
  ┌───────────────────┐                          │ │ ┆ ┆ ┆
  │ Console Sink      │                          │ │ ┆ ┆ ┆
  │                   ├◄─────────────────────────┘ │ ┆ ┆ ┆
  └───────────────────┘                            │ ┆ ┆ ┆
                                                   │ ┆ ┆ ┆
                                                   │ ┆ ┆ ┆
  ┌───────────────────┐                            │ ┆ ┆ ┆
  │ File Sink         │                            │ ┆ ┆ ┆
  │                   ├◄───────────────────────────┘ ┆ ┆ ┆
  └───────────────────┘                              ┆ ┆ ┆
                                                     ┆ ┆ ┆
                                                     ┆ ┆ ┆
  ┌───────────────────┐                              ┆ ┆ ┆
  │ ROS Sink          │                              ┆ ┆ ┆
  │                   ├◄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┘ ┆ ┆
  └───────────────────┘                                ┆ ┆
                                                       ┆ ┆
                                                       ┆ ┆
  ┌───────────────────┐                                ┆ ┆
  │ TUI Sink          │                                ┆ ┆
  │                   ├◄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┘ ┆
  └───────────────────┘                                  ┆
                                                         ┆
                                                         ┆
  ┌───────────────────┐                                  ┆
  │ Network Sink      │                                  ┆
  │                   ├◄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┘
  └───────────────────┘

这里需要明确三个概念。

| 模块 | 职责 |
|---|---|
| Logger | 提供统一的日志调用接口 |
| Sink | 决定日志输出到哪里 |
| Adapter | 将外部框架的事件转换为 MAXT 的日志数据 |

依赖方向必须始终指向 MAXT Logger 核心。

Logger 核心不需要知道 ROS、BT、MAVROS、Gazebo 的存在。

———

## 四、建议的目录结构

考虑到当前项目仍然是一个 catkin package，建议暂时不拆分仓库，在项目内部建立可以独立编译的模块。

maxt_pkg/
├── libs/
│   └── maxt_logger/
│       ├── CMakeLists.txt
│       ├── include/
│       │   └── maxt/
│       │       └── logger/
│       │           ├── logger.hpp
│       │           ├── log_level.hpp
│       │           ├── log_record.hpp
│       │           ├── log_config.hpp
│       │           ├── log_macros.hpp
│       │           ├── formatter.hpp
│       │           └── sinks/
│       │               ├── sink.hpp
│       │               ├── console_sink.hpp
│       │               └── file_sink.hpp
│       ├── src/
│       │   ├── logger.cpp
│       │   ├── formatter.cpp
│       │   ├── console_sink.cpp
│       │   └── file_sink.cpp
│       └── tests/
│           └── logger_test.cpp
│
├── include/maxt_pkg/
│   └── adapters/
│       └── bt_logger_adapter.hpp
│
├── src/
│   └── adapters/
│       └── bt_logger_adapter.cpp
│
├── config/
│   └── logger.yaml
│
└── docs/
    └── refactor/
        └── loggers/
            ├── README.md
            ├── architecture.md
            ├── interface.md
            └── migration.md

我注意到你已经建立了 docs/refactor/loggers/ 目录，可以直接作为本次重构的设计文档目录。

采用 libs/maxt_logger 的原因是后续可以直接将其提取为独立的 C++ 库。

理想情况下支持：

cd libs/maxt_logger

cmake -S . -B build
cmake --build build

即使机器上没有安装 ROS 和 BT，也能够正常编译。

———

## 五、Logger 核心设计

以下接口作为初步设计建议，具体命名和行为可以在开发前确定。

### 5.1 日志等级 LogLevel

namespace maxt::log {

enum class Level {
    TRACE,
    DEBUG,
    INFO,
    WARN,
    ERROR,
    FATAL,
    OFF
};

}

| 等级 | 用途 | MAXT 使用场景 |
|---|---|---|
| TRACE | 高频运行细节 | 控制循环、位置误差 |
| DEBUG | 调试信息 | 参数计算、中间变量 |
| INFO | 正常运行信息 | 起飞完成、任务开始 |
| WARN | 可恢复的异常 | 定位波动、请求重试 |
| ERROR | 功能执行失败 | 导航失败、服务调用失败 |
| FATAL | 严重错误 | 系统初始化失败 |
| OFF | 关闭日志 | 特殊运行环境 |

建议 FATAL 只负责记录严重错误和刷新日志。

是否退出程序、降落、返航，应由业务模块决定。Logger 不应该直接干涉飞行控制。

### 5.2 日志数据结构 LogRecord

建议所有日志首先转换为 MAXT 自己的数据结构。

namespace maxt::log {

struct LogRecord {
    std::chrono::system_clock::time_point timestamp;

    Level level;

    std::string module;
    std::string message;

    std::string file;
    std::string function;
    int line;

    std::thread::id thread_id;
};

}

这样未来无论日志输出到终端、文件、TUI 还是远程设备，都有统一的数据来源。

### 5.3 Logger 接口

namespace maxt::log {

class Logger {
public:
    static Logger& instance();

    void init(const LogConfig& config);

    void setLevel(Level level);

    bool enabled(Level level) const;

    void log(const LogRecord& record);

    void addSink(std::shared_ptr<Sink> sink);

    void flush();

    void shutdown();
};

}

第一版建议采用进程内统一的默认 Logger，减少对现有节点构造函数和接口的修改。

### 5.4 业务层接口

建议提供一套 MAXT 自己的日志宏。

MAXT_TRACE(...)
MAXT_DEBUG(...)
MAXT_INFO(...)
MAXT_WARN(...)
MAXT_ERROR(...)
MAXT_FATAL(...)

以及节流接口：

MAXT_INFO_THROTTLE(...)
MAXT_WARN_THROTTLE(...)
MAXT_ERROR_THROTTLE(...)

例如当前代码：

ROS_INFO("MaxtCore: System initialized successfully.");

重构后：

MAXT_INFO("MaxtCore", "System initialized successfully.");

当前代码：

ROS_ERROR("MaxtCore: Failed to load BT XML: %s", e.what());

重构后：

MAXT_ERROR("MaxtCore", "Failed to load BT XML: %s", e.what());

节流日志：

MAXT_WARN_THROTTLE(
    1.0,
    "Takeoff",
    "Waiting for UAV connection."
);

第一版可以保留现有 printf 风格的格式化接口，保证迁移成本可控。同时保留格式检查，并为已有的 STREAM 调用提供迁移方式。

宏主要负责捕获源码位置、日志等级和调用点信息，实际逻辑进入 C++ 实现。

———

## 六、针对 MAXT 的日志模块分类

考虑到 MAXT 的无人机任务执行特点，我建议日志除了等级之外，还必须具备模块属性。

例如：

[14:25:01.123] [INFO ] [MaxtCore] System initialized
[14:25:01.125] [INFO ] [MavKit] FCU connected
[14:25:02.001] [INFO ] [BT] Takeoff: IDLE -> RUNNING
[14:25:02.013] [INFO ] [Takeoff] Target altitude: 1.50 m
[14:25:03.012] [DEBUG] [Takeoff] Current altitude: 0.83 m
[14:25:04.235] [INFO ] [Takeoff] Target altitude reached
[14:25:04.236] [INFO ] [BT] Takeoff: RUNNING -> SUCCESS
[14:25:04.237] [INFO ] [BT] NavRaw: IDLE -> RUNNING

后续可以实现单独控制某个模块的日志等级。

logger:
  level: INFO

  modules:
    MaxtCore: INFO
    MavKit: WARN
    BT: INFO
    Takeoff: DEBUG
    NavRaw: DEBUG
    TouchDown: INFO

这样在调试导航算法时，可以只打开导航相关的 DEBUG 信息，避免其他模块产生大量干扰。

建议 YAML 解析放在应用配置层，Logger 核心只接收 LogConfig，避免引入额外的配置库依赖。

———

## 七、重点一：解耦 BT Logger

这是整个重构中比较关键的部分。

目前 BT::StdCoutLogger 同时承担了状态变化监听和终端输出两个职责。

建议将这两个职责拆开。

### 7.1 定义 MAXT 自己的行为树事件

namespace maxt {

enum class NodeStatus {
    IDLE,
    RUNNING,
    SUCCESS,
    FAILURE,
    SKIPPED,
    UNKNOWN
};

struct NodeStatusEvent {
    std::uint64_t uid;

    std::string node_name;
    std::string node_type;

    NodeStatus previous_status;
    NodeStatus current_status;

    std::chrono::system_clock::time_point timestamp;
};

}

这个数据结构属于 MAXT 自己的事件模型，可以放在 Logger 核心之外，避免通用日志库反向依赖行为树概念。

### 7.2 建立 BT Adapter

BehaviorTree.CPP v3
        │
        ▼
BTLoggerAdapterV3
        │
        ▼
NodeStatusEvent
        │
        ▼
MAXT Logger

未来升级 BT 时：

BehaviorTree.CPP v4
        │
        ▼
BTLoggerAdapterV4
        │
        ▼
NodeStatusEvent
        │
        ▼
MAXT Logger

只需要处理对应版本的状态订阅和转换。

Adapter 负责：

- 订阅 BT 节点状态变化。
- 获取节点名称及 UID。
- 转换 BT 状态类型。
- 生成 MAXT 状态事件。
- 将事件交给 MAXT 日志接口。
- 在行为树销毁前解除订阅。

建议直接使用 BT 提供的状态变化订阅能力，避免继续依赖其标准输出 Logger。

### 7.3 保持现有任务状态接口

当前 MaxtCore 已经实现了：

publishMissionState(...)

并发布 mission_status。

第一阶段保持该接口不变，避免影响现有任务监控和 TUI。

后续可以考虑让日志系统和任务状态发布系统共享同一套 MAXT 事件模型。

———

## 八、重点二：解耦 ROS 时间依赖

Logger 重构时非常容易遗漏时间依赖，尤其是 ROS_*_THROTTLE。

建议从一开始就区分不同的时间用途。

| 用途 | 时间来源 |
|---|---|
| 日志显示时间 | std::chrono::system_clock |
| 日志节流 | std::chrono::steady_clock |
| 事件耗时统计 | std::chrono::steady_clock |
| 仿真时间 | 外部可选注入 |
| ROS 时间 | ROS Adapter 提供 |

例如：

MAXT_WARN_THROTTLE(1.0, "MavKit", "FCU disconnected");

内部通过单调时钟实现，并按照调用位置独立节流。

需要注意，默认使用 steady_clock 后，Gazebo 暂停时日志节流仍会继续计时。这与基于 ROS 仿真时间的行为存在差异，需要作为明确的迁移决策。

我也注意到项目中已经有：

docs/refactor/TODO_ROS_TIME.md

建议 Logger 先完成自身的时间独立化，后续再与整个 MAXT 的时间体系重构衔接。

———

## 九、重点三：日志文件管理

考虑到 MAXT 是无人机项目，飞行结束后进行问题复盘非常重要。

建议按照每次程序启动建立独立日志目录。

logs/
└── 2026-12-22_14-25-01_1234/
    ├── maxt.log
    ├── bt.log
    ├── error.log
    └── metadata.json

| 文件 | 内容 |
|---|---|
| maxt.log | 完整运行日志 |
| bt.log | 行为树状态变化 |
| error.log | ERROR 和 FATAL |
| metadata.json | 任务名称、启动时间、版本等 |

第一版先实现 maxt.log 即可，其他文件通过后续增加 Sink 或过滤器实现。

对于无人机控制程序，还需要考虑：

- 日志目录创建失败。
- 磁盘空间不足。
- 多线程同时写入。
- 高频日志对控制周期的影响。
- 异常退出时日志丢失。
- 多进程日志文件冲突。

文件输出失败时应该允许退化到终端输出，不能因此阻止飞行控制模块正常运行。

———

## 十、技术选型建议

目前有三种实现路线。

| 方案 | 自主性 | 开发成本 | 外部依赖 | 扩展能力 |
|---|---|---|---|---|
| 完全使用 C++ 标准库自研 | 高 | 较高 | 无 | 高 |
| 自研接口 + spdlog 后端 | 高 | 较低 | spdlog | 高 |
| 直接使用 spdlog | 较低 | 低 | spdlog | 较高 |

针对你目前希望自行设计 Logger 体系的目标，我更推荐第一种方案。

第一版采用：

- C++17
- std::chrono
- std::mutex
- std::ofstream
- std::string
- std::atomic

暂时不引入第三方日志库。

通过 Sink 接口保留未来接入 spdlog 等后端的能力。

另外，当前项目的 CMakeLists.txt 同时存在：

set(CMAKE_CXX_STANDARD 17)

和：

add_compile_options(-std=c++14)

建议在建立独立 Logger 构建目标时明确使用 C++17，并检查最终编译参数，避免标准设置冲突。

———

## 十一、具体实施路线

建议分为七个阶段，每个阶段都可以单独提交、编译和验证。

### Phase 0：需求与接口设计

目标：确定 Logger 的使用方式。

- [ ] 确定命名空间。
- [ ] 确定日志等级。
- [ ] 确定日志宏。
- [ ] 确定格式化方式。
- [ ] 确定模块名称规范。
- [ ] 确定日志数据结构。
- [ ] 确定日志时间来源。
- [ ] 编写接口设计文档。
- [ ] 建立现有日志迁移清单。

不修改现有业务代码。

### Phase 1：实现独立 Logger Core

目标：脱离 ROS 和 BT 独立运行。

- [ ] 实现 LogLevel。
- [ ] 实现 LogRecord。
- [ ] 实现 LogConfig。
- [ ] 实现 Logger。
- [ ] 实现 Sink。
- [ ] 实现 ConsoleSink。
- [ ] 实现 Formatter。
- [ ] 实现基础日志宏。
- [ ] 建立独立 CMake 构建。

验收标准：

#include <maxt/logger/logger.hpp>

int main() {
    MAXT_INFO("Test", "Hello MAXT!");
    return 0;
}

在没有 ROS、BT 环境时可以编译运行。

### Phase 2：完善日志能力

目标：覆盖当前 ROS Logger 的使用需求。

- [ ] 日志等级过滤。
- [ ] 模块过滤。
- [ ] 日志节流。
- [ ] STREAM 接口兼容或迁移。
- [ ] 多线程安全。
- [ ] 文件输出。
- [ ] 日志刷新。
- [ ] 初始化与销毁管理。
- [ ] 配置加载。

当前 MaxtCore 使用了双线程 ros::AsyncSpinner，因此线程安全需要在迁移前完成。

### Phase 3：接入 MaxtCore

目标：在真实项目中验证 Logger。

首先只迁移：

src/maxt_core.cpp

完成：

- [ ] Logger 初始化。
- [ ] 替换 MaxtCore 的 ROS 日志宏。
- [ ] 配置日志输出目录。
- [ ] 验证初始化失败时的日志记录。
- [ ] 验证正常退出和析构日志。
- [ ] 确保 Logger 生命周期覆盖所有使用者。

暂时保留原有的 BT Logger，方便分步定位问题。

### Phase 4：解耦 BT Logger

目标：完全接管行为树日志输出。

- [ ] 定义 NodeStatusEvent。
- [ ] 实现 BTLoggerAdapterV3。
- [ ] 实现节点状态变化订阅。
- [ ] 实现状态类型转换。
- [ ] 验证并行节点、重复节点名称和中断行为。
- [ ] 对照原有 BT 日志验证事件完整性。
- [ ] 完成原 BT::StdCoutLogger 的替换。

验收标准：

[INFO] [BT] [UID:12] Takeoff: IDLE -> RUNNING
[INFO] [BT] [UID:12] Takeoff: RUNNING -> SUCCESS

BT 日志的等级、格式和输出方式全部由 MAXT 控制。

### Phase 5：迁移全部业务模块

目标：消除项目业务代码中的 ROS Logger 调用。

建议迁移顺序：

| 顺序 | 模块 | 原因 |
|---|---|---|
| 1 | maxt_core | 已完成接入验证 |
| 2 | maxt_mav | 验证底层通信和回调日志 |
| 3 | connect_check | 验证状态及重试日志 |
| 4 | takeoff | 验证完整飞行业务节点 |
| 5 | touch_down | 验证降落相关日志 |
| 6 | nav | 验证高频及节流日志 |
| 7 | 其他 BT 节点 | 批量迁移 |
| 8 | nodes/ | 独立进程迁移 |

每次只迁移一组模块，保持业务逻辑、行为树端口和 ROS 通信接口不变。

同时检查是否有外部工具依赖 /rosout。如需保留，可以通过可选的 ROS Sink 接入。

### Phase 6：性能验证与收尾

目标：确认 Logger 可以用于实际飞行任务。

- [ ] 检查剩余 ROS 日志宏。
- [ ] 检查 Logger 核心是否包含 ROS 或 BT 头文件。
- [ ] 验证独立编译。
- [ ] 验证 catkin 整体编译。
- [ ] 验证多线程日志完整性。
- [ ] 验证日志节流。
- [ ] 验证 Gazebo 仿真。
- [ ] 对比重构前后的 BT Tick 耗时。
- [ ] 检查高频日志对控制周期的影响。
- [ ] 验证文件写入失败时的行为。
- [ ] 更新接口文档和使用规范。

如果同步日志对控制循环产生明显影响，再引入有界异步队列，并明确队列满时的处理策略。

———

## 十二、预计工作量

按照当前项目规模，初步估算如下。

| 阶段 | 工作内容 | 预计时间 |
|---|---|---:|
| Phase 0 | 架构与接口设计 | 0.5 天 |
| Phase 1 | Logger Core | 1 天 |
| Phase 2 | 完善日志能力 | 1 天 |
| Phase 3 | MaxtCore 接入 | 0.5 天 |
| Phase 4 | BT Logger 解耦 | 1 天 |
| Phase 5 | 全项目迁移 | 1～2 天 |
| Phase 6 | 测试与性能验证 | 1 天 |
| 合计 |  | 6～7 个工作日 |

这是初步开发和验证估算，不包含实际试飞、完整的异步日志系统及可视化平台开发。

———

## 十三、最终验收标准

建议把以下内容作为本次重构完成的判断依据。

| 验收项 | 目标 |
|---|---|
| Logger 核心 ROS 依赖 | 0 |
| Logger 核心 BT 依赖 | 0 |
| 业务层 ROS 日志宏 | 0 |
| BT::StdCoutLogger | 0 |
| Logger 独立编译 | 通过 |
| 原有业务接口 | 保持一致 |
| 原有行为树 XML | 无需修改 |
| 多线程日志 | 无数据竞争、无行内容交错 |
| 行为树事件 | 无遗漏、无重复 |
| 日志文件 | 正常保存 |
| 飞行控制周期 | 满足原有实时性要求 |

这里的解耦范围是日志体系。整个 MAXT 项目仍然会因为通信、时间、行为树执行等功能依赖 ROS 和 BT。

———

## 十四、后续 MAXT 整体重构路线

我建议把这次 Logger 重构作为整个 MAXT 基础设施重构的起点。

┌────────────────────────────────┐
│ 01 MAXT Logger 日志体系        │
│                                ├─────┐
└────────────────────────────────┘     │
                                       │
                                       │
┌────────────────────────────────┐     │
│ 02 MAXT Time 时间体系          │     │
│                                ├◄────┘
│                                ├───────┐
└────────────────────────────────┘       │
                                         │
                                         │
┌────────────────────────────────┐       │
│ 03 MAXT Config 参数体系        │       │
│                                ├◄──────┘
│                                ├─────────┐
└────────────────────────────────┘         │
                                           │
                                           │
┌────────────────────────────────┐         │
│ 04 MAXT Event 事件体系         │         │
│                                ├◄────────┘
│                                ├───────────┐
└────────────────────────────────┘           │
                                             │
                                             │
┌────────────────────────────────┐           │
│ 05 MAXT Communication 通信体系 │           │
│                                ├◄──────────┘
│                                ├─────────────┐
└────────────────────────────────┘             │
                                               │
                                               │
┌────────────────────────────────┐             │
│ 06 MAXT MavKit 硬件抽象        │             │
│                                ├◄────────────┘
│                                ├───────────────┐
└────────────────────────────────┘               │
                                                 │
                                                 │
┌────────────────────────────────┐               │
│ 07 MAXT Behavior 行为节点抽象  │               │
│                                ├◄──────────────┘
│                                ├─────────────────┐
└────────────────────────────────┘                 │
                                                   │
                                                   │
┌────────────────────────────────┐                 │
│ 08 MAXT Runtime 独立运行框架   │                 │
│                                ├◄────────────────┘
└────────────────────────────────┘

最终希望形成这样的架构：

                MAXT Application
                        │
                MAXT Runtime
                        │
       ┌────────────────┼────────────────┐
       │                │                │
  MAXT Behavior     MAXT MavKit      MAXT Mission
       │                │                │
       └────────────────┼────────────────┘
                        │
             MAXT Infrastructure
       ┌────────┬───────┬────────┬───────┐
       Logger   Time   Config   Event   Comm
       └────────┴───────┴────────┴───────┘
                        │
                 External Adapters
       ┌────────┬───────┬────────┬───────┐
       ROS1     ROS2    BT v3    BT v4   MAVSDK
       └────────┴───────┴────────┴───────┘

每完成一个基础模块，就减少一部分外部框架对 MAXT 的影响。

———

## 十五、开发前需要确定的第一个问题

你希望未来 MAXT 的日志调用方式采用哪一种？

### 方案 A：宏函数风格

MAXT_INFO("Takeoff", "Target altitude: %.2f", altitude);
MAXT_WARN("MavKit", "FCU disconnected");

迁移成本最低，和当前 ROS 使用习惯接近。

### 方案 B：模块对象风格

auto logger = maxt::log::getLogger("Takeoff");

logger.info("Target altitude: {}", altitude);
logger.warn("FCU disconnected");

模块归属清晰，适合长期维护和模块独立配置。

### 方案 C：模块对象 + 宏函数混合风格（推荐）

在节点内部定义：

class Takeoff {
private:
    maxt::Logger logger_{"Takeoff"};
};

业务代码中：

logger_.info("Target altitude: {}", altitude);
logger_.warn("Waiting for FCU connection");
logger_.error("Takeoff failed");

对于没有所属对象的全局函数，仍然支持：

MAXT_INFO("System", "MAXT started");

方案 C 更适合 MAXT 后续向独立框架发展。需要注意，C++17 标准库没有原生的 {} 格式化能力，选择这种语法时还需要确定是否引入 fmt，或者自行设计格式化接口。

我建议先确定日志的使用方式，再围绕你期望的使用体验设计底层实现。 这会直接影响后续所有 MAXT 模块的编程规范。