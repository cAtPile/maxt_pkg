# NavigationExecutor

在 maxt_pkg 根目录执行以下命令。独立构建依赖 C++17、Eigen3 和仓库内的
`../include/maxt_pkg/{quintic_curve,pid_controller}.hpp`，测试使用 GoogleTest。
仅构建库可添加 `-DBUILD_TESTING=OFF`。

```sh
cmake -S navgation_executor -B /tmp/maxt-nav
cmake --build /tmp/maxt-nav
(cd /tmp/maxt-nav && ctest --output-on-failure)
```

## 接入心跳

由宿主持有一个长期存在的实例。下面的 nh 是已加载 config/nav.yaml 的私有节点句柄。
坐标统一使用 MAVROS 原始 local，位置单位 m，速度 m/s，航向 rad。坐标转换由上层完成。

```cpp
#include <navigation_executor/navigation_executor.hpp>

maxt::NavigationExecutor nav(maxt::loadNavigationConfig(nh));

// 行为树启动时提交一次，运行时轮询 nav.Status()
bool accepted = nav.StartTarget({Eigen::Vector3d(1, 2, 3), std::nullopt});

// 唯一心跳线程每周期调用，now 是单调递增的秒数
auto command = nav.tick({position, velocity, yaw, velocity_fresh}, now);
```

- 心跳负责提供有效测量值。建议按现有 MavKit 的 0.5 s 窗口计算速度新鲜度。
  velocity_fresh 为 false 时无法确认到达或停车。该标志不替代宿主的数据失效保护。
- 空结果表示空闲，由宿主负责维持心跳。TRAJECTORY 启用位置、速度和加速度，
  VELOCITY 只启用速度，POSITION 只启用位置。发布方必须屏蔽未启用的字段。
  yaw 有值时直接作为航向设点，无值时忽略航向。模块不发布消息，也不创建线程。
- StartTarget 在下一拍从实测位置和速度规划五次曲线。再次提交会重新规划。
  RUNNING 结束后进入 ALIGNING，三轴 PID 输出限速后的速度。
  位置、速度和可选航向同时满足容差才会 REACHED，随后持续保持目标。
  非零初速时轨迹时长采用估算，不能保证全程严格满足速度和加速度上限。
- Cancel 进入 CANCELED，持续调用 tick 直至减速完成且实测低速持续达标，
  随后 STOPPED。Hold() 锁定下一拍实测位置与航向，Hold(goal) 直接保持指定目标。
  减速期间 StartTarget 和 Hold 返回 false，重复 Cancel 不重启减速。
- 非有限导航目标触发 FAILED。NAV_TIMEOUT 优先于分阶段超时。
  CURVE_TIMEOUT 表示规划时长超过曲线预算且已耗尽预算。
  ALIGNING_TIMEOUT 从曲线计划结束时计时。失败后仍需继续 tick 执行减速和保持，
  Status() 保留失败原因，减速完成后可重新提交目标。
- Reset 立即释放输出并恢复 WAITING，会中断减速，仅在宿主已接管时使用。

## 参数

构造时读取一次共享配置，也可直接传入 NavigationConfig。默认值见
[配置头文件](include/navigation_executor/navigation_config.hpp)。
nav/timeout 和 nav/curve_timeout 默认均为 60 s，如需单独报告曲线超时，
将后者设为更短的时间。nav/aligning_timeout 回退到 nav/hold_timeout，
默认 3 s，到期按失败处理。航向容差沿用 re_heading/tolerance_deg。
