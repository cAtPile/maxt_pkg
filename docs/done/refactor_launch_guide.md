# refactor_launch_guide

重构launch相关内容

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 创建一个基础的launch mission_basement.launch
    关于本mission_basement：
    1. 其是仿真和试飞均要启动的节点
    2. 包括 参数导入 启动mavros 装载bt树 maxt_test_node 启动qr检测节点 地面站等

2. 修改原来的 /home/a/catkin_ws/src/maxt_pkg/launch/sim.launch 为 sim_env.launch
    启动包括软件在环仿真 world fake虚拟硬件等其他功能

3. 创建一个sim_mission.launch
    其用来启动仿真和 mission_basement 和 sim_env
    参数分别是：
    1. 启动虚拟硬件
    2. 启动子功能节点
    3. 行为树路径
    4. 和其他传递参数

4. 创建一个fly_mission.launch
    用来启动 mission_basement
        参数分别是：
        1. 启动硬件
        2. 启动子功能节点
        3. 行为树路径
        4. 和其他传递参数
        5. run_uav = true 时全量启动，安全起见默认为false 
