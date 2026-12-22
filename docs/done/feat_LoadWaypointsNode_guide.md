# feat_LoadWaypointsNode_guide
导入航点仓库

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 航点列表 waypoint_list.yaml
    这是航点列表示例:
    ```
    waypoint_1:
        longitude:118
        latitude:31
    waypoint_2:
        longitude:119
        latitude:32
    ...
    ```
    
2. 包含航点列表读取节点 LoadWaypointsNode
    关于本节点实现方式:
    1. 读取 waypoint_list.yaml 中的航点列表并存在一组航点组中
    2. output 一组航点