# feat_RubbonMission_guide
鲁棒任务，面向结果编程，仅为保证演示顺利

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. include:feat_ParamDeliverNode_guide
1. 包含模拟日志上报节点 LogReportNode
    关于本节点:
    1. input：需要输出的字符串
    2. 直接在节点中输出文字即可 ROS_INFO

2. 航点列表 waypointGroup_list.yaml
    这是多组航点公用的航点组列表
    示例:
    ```
    waypointgroup_1:
        waypoint_1:
            longitude:118
            latitude:31
        waypoint_2:
            longitude:119
            latitude:32
        ...
    waypointgroup_2:
        waypoint_1:
            longitude:118
            latitude:31
        waypoint_2:
            longitude:119
            latitude:32
        ...  
    ```
    
3. 包含航点列表读取节点 LoadWaypointsNode
    关于本节点实现方式:
    1. 读取航点列表，并计数，输出航点组和航点数
    2. input: 航点组id

