
关于nav系列的我的重构的想法

已有的功能尽量不变，
1. bt层作为人能交互的执行层
    建立以下Node:
    1. LocalNav 本地坐标系，需要做角度矫正和home点的offset
    2. GlobalNav 全球坐标系，由于PX4的bug，将目标经纬度转换局部坐标系后进行飞行
    3. RawNav 未经任何处理的nav

2. include: feat_NavgationExecutor_guide.md

3. 建立一个唯一发布心跳的线程

4. 建立一个port用来封装统一接口

5. adaptor 通过 override 来适配各个版本