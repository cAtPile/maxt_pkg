# feat_RubbonMission_guide
鲁棒任务，面向结果编程，仅为保证演示顺利

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. include:feat_ParamDeliverNode_guide
2. include:feat_LogReportNode_guide
3. feat_LoadWaypointsNode_guide
4. 按航点顺序飞行 子树 注意高度

5. RubbonMission.xml
    步骤:
    1. ParamDeliverNode input:TargetString(输入的暗号)
    2. LoadWaypointsNode 导入航点 但是这是一个个无序的航点，具体执行需要翻译
    3. Transformer 暗号翻译和航点再组织
        input:TargetString/waypointslib
        一个翻译成各个航点
        按顺序存到数组里 MissionWPs 和航点数量 MissionWPnum
    4. 按顺序飞行