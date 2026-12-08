# feat_reoportPath_guide

航点报告

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 创建新的bt节点 ReportPathNode
    关于本节点：
    1. 其主要用于向地面站报告 TraversePathGeneratorNode 生成的航点组
    2. input:   waypoints（RegionWaypoints航点组数据，已定义）
                waypoint_count
    3. 本节点将生成的path报告到 /home/a/catkin_ws/src/maxt_pkg/script/mission_table/route_http_bridge.py
        然后经由 route_http_bridge 发送到地面站
2. 请修改 route_http_bridge 可以使其发送本类型消息，
    并更新/home/a/catkin_ws/src/maxt_pkg/docs/接口文档/mission_table.md文档