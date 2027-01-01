# feat_NavgationExecutor_guide

本模块用具体执行具体的曲线和pid对其之类的内容，以解放mavkit中执行飞行的内容

## Supreme Principle
请阅读 SupremePrinciple.md

## 注意
不修改本文件

## 实现内容
1. 建立目标状态:
    1. RUNNING 正在曲线飞行
    2. ALIGNING 末端对其
    3. WAITING 等待目标
    4. REACHED 到达目标
    5. CANCELED 减速
    6. STOPPED 保持
    7. FAILED 任务失败
    8. CURVE_TIMEOUT 曲线超时
    9. ALIGNING_TIMEOUT 对齐超时
    10. NAV_TIMEOUT 任务超时
2. 建立目标结构 NavigationGoal:
```
    struct NavigationGoal {
        Eigen::Vector3d position;
        std::optional<double> yaw;
    };
```
3. 内部状态:
    1. IDLE,           // 空闲
    2. PREPARING,      // 初始化轨迹
    3. TRACKING,       // 曲线跟踪
    4. ALIGNING,       // PID末端对齐
    5. STOPPING,       // 减速停车
    6. HOLDING         // 保持位置
4. 其需要暴露以下接口:
    1. StartTarget() 设置目标并开始
    2. Status() 当前状态
    3. Reset() 重置状态和目标
    4. Hold() 保持指定位置或当前位置
    5. Cancel() 取消当前任务，执行减速
5. 任务tick()推进
    任务内部包含:
        update() 更新数值
            update() 内部维护状态机：
                switch (phase_) {
                    case NavPhase::IDLE:
                        break;

                    case NavPhase::TRACKING:
                        updateTracking();
                        break;

                    case NavPhase::ALIGNING:
                        updateAligning();
                        break;

                    case NavPhase::STOPPING:
                        updateStopping();
                        break;

                    case NavPhase::HOLDING:
                        updateHolding();
                        break;
                }
        load() 装载
3. 心跳线程周期调用 Executor 
4. 取消强制成功逻辑

## 要求
1. 在/home/a/catkin_ws/src/maxt_pkg/navgation_executor完成构建
2. 不修改外部模块

         
    
