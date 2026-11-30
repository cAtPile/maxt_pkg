# feature_Map2Local_guide

本模块用来实现任务地图系到Local系的转换

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 构建一个新的节点 Map2Local 
    关于 Map2Local 节点：
    1. input: map_x/y/z 右手系前左上
    2. output: 供NavRaw使用的local_x/y/z
    3. 关于map系 其类似于原Nav系
        其需要根据起飞时飞机的航向角做标定，以起飞时飞机的机头朝向为yaw=0
        另外其需要将Home点做抵消
2. 构建子树 NavMapTree
    关于 NavMapTree 子树：
    1. input: map_x/y/z
    2. 然后经过 Map2Local 后 交给NavRaw执行
3. 构建完成后 NavMapTree 已经全面替代 NavNode ，请清理 NavNode
         
    
