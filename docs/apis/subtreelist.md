# 子树列表

| 子树名称 | 功能概述 | 直接引用的子树 |
| --- | --- | --- |
| [TraverseRecoreTree](../../config/mission/subtree/TraverseRecoreTree.xml) | 飞往当前航点，途中持续检测目标。每次发现目标时更新其平均观察位置，并继续飞行。多个航段共用这些记录，供后续回访。 | 无 |
| [RollbackTargetTree](../../config/mission/subtree/RollbackTargetTree.xml) | 按各观察点到子树启动时无人机位置的距离，从近到远回访待处理目标，并对每个目标执行视觉伺服。没有待处理目标时直接成功。 | 无 |
| [TraverseDetectTree](../../config/mission/subtree/TraverseDetectTree.xml) | 在单个航段内边飞行边检测。发现目标后调用恢复子树执行视觉伺服，再从断点继续同一航段，直到抵达航点。导航或恢复失败时结束并报告失败。 | `NavgeoDetectTree`、`GuidanceRecoveryTree` |
| [NavgeoDetectTree](../../config/mission/subtree/NavgeoDetectTree.xml) | 并行执行单航段导航和目标检测。先发现目标时中止导航，记录断点并输出目标 ID 和 `found`；先抵达航点时输出 `complete`。 | 无 |
| [GuidanceRecoveryTree](../../config/mission/subtree/GuidanceRecoveryTree.xml) | 检查断点有效性，飞回断点并对指定目标执行视觉伺服。伺服成功后尝试发送地理位姿，即使发送失败也会再次飞回断点。 | 无 |
