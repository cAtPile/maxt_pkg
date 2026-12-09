# feature_MapbasedMission_guide

本模块用来仿照 /home/a/catkin_ws/src/maxt_pkg/config/mission/test/GeobasedMission.xml 实现整个任务

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 建立 MapbasedMission.xml 任务
    关于 MapbasedMission 的实现方法：
    1. 起飞
    2. 仿照 CoveragePatrolTree 
        遍历的区域原点是map系的(5,-25) 遍历的范围边长是50m，均可设置
    3. 寻找 二维码 然后伺服

## 要求
1. 不做新的节点

         
    
