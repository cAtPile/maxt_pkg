# t_logger

面向 Linux 的 C++17 日志库，独立于 ROS 和 BehaviorTree.CPP。优先使用系统 fmt 10，缺少时使用 third_party 中的 [fmt 10.2.1](https://github.com/fmtlib/fmt/releases/tag/10.2.1) 源码子集和原始许可证。

## 独立构建

在 maxt_pkg 根目录执行以下命令。测试依赖 GoogleTest，仅构建库时可加 `-DBUILD_TESTING=OFF`。

```sh
cmake -S t_logger -B /tmp/maxt-logger-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/maxt-logger-build -j4
(cd /tmp/maxt-logger-build && ctest --output-on-failure)
```

接入其他 CMake 工程时使用 `add_subdirectory(t_logger)`，再用 `target_link_libraries(my_target PRIVATE t_logger)` 链接。

## 使用

```cpp
#include <t_logger/logger.hpp>

int main() {
    t_logger::Config config;
    config.module_levels["ConnectCheck"] = t_logger::Level::TRACE;
    config.file = "maxt.log";
    config.rotate_bytes = 10 * 1024 * 1024;
    t_logger::Runtime runtime(config);

    auto core = t_logger::get_logger("SYSTEM", "MaxtCore", runtime);
    core.info("Initialized");

    auto node = t_logger::get_logger("NODE", "ConnectCheck", runtime);
    node.trace("attempt {}", 1);
    node.succeed("Drone connected");
    runtime.shutdown();
    return runtime.output_errors() || runtime.dropped();
}
```

终端和文件均使用系统 Unix 时间戳，秒后固定 9 位小数，例如 `[1797931998.666063767]`。

`SUCCEED` 用于报告成功，终端显示为绿色。等级顺序为 `INFO < SUCCEED < WARN`。

默认实例首次使用时创建 `maxt_pkg/log/YYYY-MM-DD_HH-MM-SS/`。直接由 roslaunch 启动的进程按父进程时间归档，其他进程按首次使用时间归档。跨启动器时可统一设置 `MAXT_LOG_DIR` 指定本次任务目录。目录时间精度为秒，同秒启动可能共用目录。

主节点写入 `maxt.log`，其他进程按程序名或 Python 脚本名命名，重名追加数字。每个文件按 50 MiB 滚动，保留一份 .1 备份。旧任务目录需自行清理。初始化文件失败时退回终端输出。显式构造的 Runtime 仍按传入配置工作。

省略 runtime 会使用共享默认实例，默认 INFO、同时写入 stderr 和无色文本文件、交互终端自动着色。标签按 28 字节补齐，设 `tag_width = 0` 可关闭对齐。模块过滤按名称精确匹配。记录外部文本请使用 `log.info("{}", text)`。

## 运行约束

- Runtime 需比引用它的日志对象活得更久。多线程可以共享配置好的日志对象。
- 调用线程过滤等级、格式化消息并加锁入队。后台线程负责排版、终端及文件写入。存在内存分配和锁竞争，未提供硬实时保证。
- 默认最多容纳 4096 条待处理记录，含当前批次。满载或关闭后丢弃新记录，所有等级均适用，包括 FATAL。通过 dropped() 查看计数。FATAL 不终止进程。
- 文件默认追加，滚动阈值为 0 时关闭滚动，开启后保留一份 .1 备份。每个文件只使用一个 Runtime。文件打开失败会抛出异常，后台输出异常通过 output_errors() 统计。
- flush() 等待此前入队的记录处理并刷新用户态缓冲。shutdown() 停止接收并排空队列，析构时自动执行。两者都可能等待 I/O，避免在控制循环内调用。

## 终端示例

在 t_logger 目录下运行以下命令。

```sh
cmake -S . -B build
cmake --build build --target logger_demo -j4
./build/logger_demo
```

示例仅为 ConnectCheck 开启 TRACE，展示七个日志等级。错误和故障均为模拟消息。交互终端显示颜色，重定向 stderr 时自动关闭颜色。

## 节流输出

```cpp
logger_.info_throttle(1.0, "Waiting for drone connection");
logger_.warn_throttle(0.5, "Distance {:.2f} m", distance);
```

支持 trace、debug、info、succeed、warn、error。首个参数为秒数，非正值关闭节流。
首次立即输出，之后使用 steady_clock 判断间隔，到期后再次调用才输出。被抑制的消息跳过格式化和入队，函数实参仍会求值。

同一 Runtime 内，按类别、模块、级别、源文件和行号独立计时，多线程共享计时状态。
使用 GCC/Clang 的 __builtin_FILE() 和 __builtin_LINE() 获取位置。同一行的同类调用共享计时。

## maxt_pkg Python 脚本

构建完整 catkin 工作区并加载 `devel/setup.bash` 后，脚本通过 ctypes 调用同一套 C++ 日志实现。独立构建 t_logger 时不生成 Python 绑定。

```python
from maxt_pkg.t_logger import get_logger

logger = get_logger("camera")
logger.info("Camera %d ready", camera_id)
logger.warn_throttle(2.0, "Image conversion failed: %s", error)
```

脚本保留 Python 的 % 格式化，在进入 C++ 节流判断前完成。日志默认写入 stderr 和文件，不再发布到 /rosout。
运行 `python3 t_logger/tests/python_logger_test.py` 可验证输出和节流。
