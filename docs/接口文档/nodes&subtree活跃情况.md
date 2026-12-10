# 行为树节点与子树活跃情况

按仓库中的任务 launch 默认参数检查，3 个入口能定位任务 XML 并解析其子树路径，共可达 3 棵子树、18 个项目节点。注册表共列出 24 个节点 ID，其中 1 个仅在其他 XML 中出现，5 个没有任务或子树引用。

本报告按静态调用关系统计。检查从 `launch/mission_basement.launch` 的 `bt_xml_path` 开始，按 XML 所在目录解析 include，再沿行为树中的 SubTreePlus 递归追踪。统计排除 XML 注释和 BehaviorTree.CPP 内置节点。未启动飞行任务或采集 tick 日志，条件分支和循环的实际执行次数取决于任务输入。

## 任务入口

仿真巡检通过 `sim_mission.launch` 组合 `sim_env.launch` 和共享入口，可用 `run_fake_audio` 启动模拟音频。试飞巡检通过 `fly_mission.launch` 加载共享入口，`run_uav:=true` 强制启动全部硬件、检测、引导和地面站。避障仿真单独加载雷达环境和规划器，其 MAVROS 由雷达环境启动。

下表 XML 路径相对于 `config/mission/`，launch 路径相对于 `launch/`。共享入口 `mission_basement.launch` 要求调用方提供 XML。

| 任务 launch | 默认任务 XML | 默认路径检查 |
|---|---|---|
| `sim/sim_geobased_mission.launch` | `sim/sim_GeobasedMission.xml` | 入口及 include 路径存在 |
| `test/geobased_mission.launch` | `test/GeobasedMission.xml` | 入口及 include 路径存在 |
| `sim/sim_mapbased_mission.launch` | `test/MapbasedMission.xml` | 入口及 include 路径存在 |

## 子树

7 棵子树中，3 棵从任务入口可达，4 棵无引用。直接调用方只计入实际的 SubTreePlus 标签。入口可达性包含嵌套调用。

| 子树 ID | 状态 | 直接调用方 |
|---|---|---|
| `BoustrophedonTree` | 无引用 | — |
| `CoveragePatrolTree` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml` |
| `NavGeoTree` | 无引用 | — |
| `NavHeadingTree` | 无引用 | — |
| `NavMapTree` | 无引用 | — |
| `PatrolNavTree` | 入口可达 | `subtree/CoveragePatrolTree.xml`、`test/MapbasedMission.xml` |
| `TargetServoTree` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |

## 自定义节点

以 [节点注册表](../../src/bt_core/bt_registry.cpp) 中的 XML ID 为准。

| 注册 ID | 状态 | 直接使用该节点的 XML |
|---|---|---|
| `AutoArm` | 无引用 | — |
| `ConnectCheck` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |
| `Geo2Local` | 入口可达 | `subtree/BoustrophedonTree.xml`、`subtree/CoveragePatrolTree.xml`、`subtree/NavGeoTree.xml` |
| `GetRegionWaypoint` | 入口可达 | `subtree/BoustrophedonTree.xml`、`subtree/CoveragePatrolTree.xml`、`test/MapbasedMission.xml` |
| `Guidance` | 入口可达 | `subtree/TargetServoTree.xml` |
| `Heading2Local` | 仅其他 XML 引用 | `subtree/NavHeadingTree.xml` |
| `HightRef2Local` | 入口可达 | `subtree/BoustrophedonTree.xml`、`subtree/CoveragePatrolTree.xml`、`subtree/NavGeoTree.xml`、`subtree/NavHeadingTree.xml` |
| `Hover` | 无引用 | — |
| `MapAlignment` | 无引用 | — |
| `Map2Local` | 入口可达 | `subtree/NavMapTree.xml`、`test/MapbasedMission.xml` |
| `NavRaw` | 入口可达 | `sim/sim_GeobasedMission.xml`、`subtree/BoustrophedonTree.xml`、`subtree/NavGeoTree.xml`、`subtree/NavHeadingTree.xml`、`subtree/NavMapTree.xml`、`subtree/PatrolNavTree.xml`、`subtree/TargetServoTree.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |
| `PlayAudio` | 无引用 | — |
| `QrCenterReciver` | 入口可达 | `subtree/PatrolNavTree.xml` |
| `QrDetectorCheck` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |
| `QrInfo` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |
| `ReHeading` | 无引用 | — |
| `ReportPath` | 入口可达 | `subtree/CoveragePatrolTree.xml` |
| `SendGeoPose` | 入口可达 | `subtree/TargetServoTree.xml` |
| `Takeoff` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |
| `WaitArm` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |
| `TargetList` | 入口可达 | `subtree/TargetServoTree.xml` |
| `TargetSelect` | 入口可达 | `subtree/TargetServoTree.xml` |
| `TouchDown` | 入口可达 | `sim/sim_GeobasedMission.xml`、`test/GeobasedMission.xml`、`test/MapbasedMission.xml` |
| `TraversePathGenerator` | 入口可达 | `subtree/BoustrophedonTree.xml`、`subtree/CoveragePatrolTree.xml`、`test/MapbasedMission.xml` |

例如，地理坐标任务通过 `CoveragePatrolTree → PatrolNavTree` 巡航，再调用 `TargetServoTree` 回访。地图坐标任务直接调用巡航与回访子树。某次回访未发现二维码属于当次目标的运行结果，不影响这些节点的静态可达性。
