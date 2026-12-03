# feat_missiontable_guide_1

任务看板，在地面站观察任务状态

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 创建 script/mission_table/route_http_bridge.py 用来做ROS消息到http消息的转发
2. 请订阅 /mavros/local_position/pose 处理后经过 mission_table 转发