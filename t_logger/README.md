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

省略 runtime 会使用共享默认实例，默认 INFO、仅 stderr、交互终端自动着色。标签按 28 字节补齐，设 `tag_width = 0` 可关闭对齐。模块过滤按名称精确匹配。记录外部文本请使用 `log.info("{}", text)`。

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
