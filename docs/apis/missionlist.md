# 任务列表

两个任务的专用 launch 均通过 [mission.launch](../../launch/mission.launch) 加载主行为树。下表按默认任务配置列出主树及其直接引用的子树。

| 任务 | 主树名称 | launch 名称 | 任务概述 | 引用的子树 |
| --- | --- | --- | --- | --- |
| 区域遍历与目标回访 | [TraverseGuidanceMission](../../config/mission/traverse_guidance_mission.xml) | [sim_geo_treverse.launch](../../launch/sim_geo_treverse.launch) | 检查连接并起飞至 6 米，飞往指定经纬度，以到达位置为基点，按 6 米间距遍历 30 米 × 30 米区域并记录目标。遍历结束后，由近及远回访待处理目标的观察点，完成视觉对齐后返航降落。 | [TraverseRecoreTree](../../config/mission/subtree/TraverseRecoreTree.xml)（遍历时记录目标）、[RollbackTargetTree](../../config/mission/subtree/RollbackTargetTree.xml)（回访并对齐） |
| 单点避障导航 | [NavAvoideMission](../../config/mission/testAvoide/nav_avoide_mission.xml) | [sim_nav_avoide.launch](../../launch/sim_nav_avoide.launch) | 检查连接并起飞至 1 米，在 MAVROS 本地坐标系中避障飞往目标点 (9, 0, 1) 米。导航成功后降落；导航失败时尝试降落并返回任务失败。 | 无 |
