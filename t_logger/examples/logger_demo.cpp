#include <t_logger/logger.hpp>

int main() {
    t_logger::Config config;
    config.module_levels["ConnectCheck"] = t_logger::Level::TRACE;
    t_logger::Runtime runtime(config);

    auto core = t_logger::get_logger("SYSTEM", "MaxtCore", runtime);
    auto node = t_logger::get_logger("NODE", "ConnectCheck", runtime);

    core.info("Logger demo started");
    core.succeed("Initialization complete");
    node.trace("Checking heartbeat, attempt {}", 1);
    node.debug("Heartbeat interval: {} ms", 100);
    node.warn("No response for {:.1f} s", 1.5);
    node.error("Connection failed after {} attempts", 3);
    core.fatal("Simulated startup failure");

    // FATAL 只记录日志，示例主动等待后台线程完成输出。
    runtime.shutdown();
    return runtime.dropped() || runtime.output_errors();
}
