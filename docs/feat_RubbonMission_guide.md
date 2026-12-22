# feat_RubbonMission_guide
鲁棒任务，面向结果编程，仅为保证演示顺利

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. RubbonMissionTree.xml
    步骤:
    1. ParamDeliverNode input:TargetString(输入的暗号)
    2. LoadWaypointsNode 导入航点 但是这是一个个无序的航点，具体执行需要翻译
    3. Transformer 暗号翻译和航点再组织
    4. WaypointsTraverseTree 按顺序飞行

2. 在/home/a/catkin_ws/src/maxt_pkg/config/mission/test/RubbonMission.xml中实现
    步骤:
    连接检查
    自动解锁
    起飞
    恢复航向
    执行 RubbonMissionTree
    回到起飞点降落

3. 建立对应的仿真和试飞launch文件