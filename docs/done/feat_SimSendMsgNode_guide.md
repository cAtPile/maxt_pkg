# feat_SimSendMsgNode_guide
仿真经纬度发送

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 本节点进行仿真的经纬度发送，以实现飞机不动但是能发出消息
2. 参考的节点是 SendGeoPoseNode 
3. 节点名称是 SimSendMsgNode 分别在 /home/a/catkin_ws/src/maxt_pkg/include/maxt_pkg/maxt_nodes 建立头文件
    在 /home/a/catkin_ws/src/maxt_pkg/src/maxt_nodes 建立源文件
4. inputport:
    1. longitude/latitude 是要发出的坐标
