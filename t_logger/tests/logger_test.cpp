#include <gtest/gtest.h>
#include <t_logger/logger.hpp>
#include "../src/record.hpp"
#include <algorithm>
#include <fstream>
#include <thread>
#include <unistd.h>

using namespace t_logger;

class LoggerTest : public testing::Test {
protected:
    Config config;
    void SetUp() override {
        char path[] = "/tmp/t_logger_test_XXXXXX";
        int fd = mkstemp(path);
        ASSERT_GE(fd, 0);
        close(fd);
        config.file = path;
        config.console = false;
        config.tag_width = 0;
    }
    void TearDown() override {
        std::remove(config.file.c_str());
        std::remove((config.file + ".1").c_str());
    }
    std::string read(std::string suffix = "") {
        std::ifstream input(config.file + suffix);
        return {std::istreambuf_iterator<char>(input), {}};
    }
};

TEST_F(LoggerTest, ModuleFilterAndFormat) {
    config.module_levels["Sensor"] = Level::TRACE;
    Runtime runtime(config);
    auto log = get_logger("SYSTEM", "MaxtCore", runtime);
    log.debug("hidden");
    log.info("Initialized");
    auto sensor = get_logger("BT-B", "Sensor", runtime);
    sensor.trace("value={:.2f}", 1.234);
    log.warn("warning");
    runtime.flush();
    auto text = read();
    EXPECT_EQ(text.find("hidden"), std::string::npos);
    EXPECT_EQ(text.find("[INFO:SYSTEM:MaxtCore] Initialized"), 23u);
    EXPECT_NE(text.find("[TRACE:BT-B:Sensor] value=1.23"), std::string::npos);
    EXPECT_NE(text.find("[WARN:SYSTEM:MaxtCore] warning"), std::string::npos);
    EXPECT_EQ(text.find('\033'), std::string::npos);
}

TEST_F(LoggerTest, RotationOnRestart) {
    config.rotate_bytes = 40;
    { Runtime first(config); get_logger("SYS", "Test", first).info("first"); }
    { Runtime second(config); get_logger("SYS", "Test", second).fatal("second"); }
    EXPECT_NE(read(".1").find("first"), std::string::npos);
    EXPECT_NE(read().find("second"), std::string::npos);
}

TEST_F(LoggerTest, ConcurrentProducersAndShutdown) {
    Runtime runtime(config);
    auto log = get_logger("SYS", "Test", runtime);
    std::thread threads[4];
    for (auto& thread : threads)
        thread = std::thread([&] { for (int i = 0; i < 1000; ++i) log.info("{}", i); });
    for (auto& thread : threads) thread.join();
    runtime.shutdown();
    runtime.shutdown();
    auto text = read();
    EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 4000);
    EXPECT_EQ(runtime.output_errors(), 0u);
    log.error("closed");
    EXPECT_EQ(runtime.dropped(), 1u);
}

TEST_F(LoggerTest, OverflowAccounting) {
    config.capacity = 1;
    Runtime runtime(config);
    auto log = get_logger("SYS", "Test", runtime);
    for (int i = 0; i < 10000; ++i) log.info("{}", i);
    runtime.flush();
    auto text = read();
    EXPECT_EQ(std::count(text.begin(), text.end(), '\n') + runtime.dropped(), 10000u);
}

TEST(Formatter, ColorAndAlignment) {
    Record r{std::chrono::system_clock::time_point{std::chrono::seconds{1797931998} + std::chrono::nanoseconds{42}}, Level::FATAL, "NODE", "Test", "message"};
    EXPECT_EQ(format_line(r, 0, false), "[1797931998.000000042] [FATAL:NODE:Test] message\n");
    EXPECT_EQ(format_line(r, 0, true),
              "[1797931998.000000042] \033[97;41m[FATAL:NODE:Test] message\033[0m\n");
    EXPECT_EQ(format_line(r, 28, false).find("message"), 52u);
    r.level = Level::INFO;
    EXPECT_NE(format_line(r, 28, true).find("\033[37m[INFO:"), std::string::npos);
    EXPECT_EQ(format_line(r, 28, false).find("message"), 52u);
}

TEST_F(LoggerTest, SuccessLevel) {
    config.module_levels["Quiet"] = Level::WARN;
    Runtime runtime(config);
    get_logger("NODE", "Test", runtime).succeed("Connected {}", 1);
    get_logger("NODE", "Quiet", runtime).succeed("hidden");
    runtime.flush();
    const auto text = read();
    EXPECT_NE(text.find("[SUCCEED:NODE:Test] Connected 1"), std::string::npos);
    EXPECT_EQ(text.find("hidden"), std::string::npos);
    Record r{{}, Level::SUCCEED, "NODE", "Test", "connected"};
    EXPECT_NE(format_line(r, 0, true).find("\033[32m[SUCCEED:"), std::string::npos);
}

TEST_F(LoggerTest, ThrottleBySiteAndModule) {
    Runtime runtime(config);
    for (auto module : {"A", "B"}) {
        for (int i = 0; i < 3; ++i) {
            auto log = get_logger("NODE", module, runtime);
            log.info_throttle(60, "first {}", i);
            log.info_throttle(60, "second {}", i);
        }
    }
    runtime.flush();
    auto text = read();
    EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 4);
    EXPECT_NE(text.find("first 0"), std::string::npos);
    EXPECT_NE(text.find("second 0"), std::string::npos);
    EXPECT_EQ(runtime.dropped(), 0u);
}

TEST_F(LoggerTest, ThrottleExpiryAndBypass) {
    Runtime runtime(config);
    auto log = get_logger("NODE", "Test", runtime);
    auto emit = [&] { log.warn_throttle(0.01, "retry"); };
    emit();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    emit();
    for (int i = 0; i < 2; ++i) log.error_throttle(0, "always");
    runtime.flush();
    auto text = read();
    EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 4);
}

TEST_F(LoggerTest, ConcurrentThrottle) {
    Runtime runtime(config);
    auto log = get_logger("NODE", "Test", runtime);
    std::thread threads[4];
    for (auto& thread : threads)
        thread = std::thread([&] {
            for (int i = 0; i < 100; ++i) log.succeed_throttle(60, "ready");
        });
    for (auto& thread : threads) thread.join();
    runtime.flush();
    auto text = read();
    EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 1);
}
