#pragma once
#include "config.hpp"
#include <fmt/format.h>
#include <memory>
#include <utility>

namespace t_logger {
// Capture the caller before entering the variadic logging method.
struct ThrottleInterval {
    constexpr ThrottleInterval(double seconds, const char* file = __builtin_FILE(),
                               int line = __builtin_LINE())
        : seconds(seconds), file(file), line(line) {}
    double seconds;
    const char* file;
    int line;
};

class Logger;
class Runtime {
public:
    explicit Runtime(Config config = {});
    ~Runtime();
    Runtime(const Runtime&) = delete;
    Runtime& operator=(const Runtime&) = delete;
    void flush();
    void shutdown();
    std::size_t dropped() const;
    std::size_t output_errors() const;
private:
    friend class Logger;
    struct Impl;
    std::unique_ptr<Impl> impl_;
    bool enabled(Level level, const std::string& module) const;
    bool allow(ThrottleInterval interval, Level level, const std::string& category,
               const std::string& module);
    void submit(Level level, const std::string& category, const std::string& module,
                std::string message);
};

Runtime& default_runtime();

class Logger {
public:
    bool enabled(Level level) const { return runtime_->enabled(level, module_); }

    template<class... Args>
    void trace(fmt::format_string<Args...> pattern, Args&&... args) const {
        log(Level::TRACE, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void debug(fmt::format_string<Args...> pattern, Args&&... args) const {
        log(Level::DEBUG, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void info(fmt::format_string<Args...> pattern, Args&&... args) const {
        log(Level::INFO, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void succeed(fmt::format_string<Args...> pattern, Args&&... args) const {
        log(Level::SUCCEED, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void warn(fmt::format_string<Args...> pattern, Args&&... args) const {
        log(Level::WARN, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void error(fmt::format_string<Args...> pattern, Args&&... args) const {
        log(Level::ERROR, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void fatal(fmt::format_string<Args...> pattern, Args&&... args) const {
        log(Level::FATAL, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void trace_throttle(ThrottleInterval interval, fmt::format_string<Args...> pattern,
                       Args&&... args) const {
        throttled(interval, Level::TRACE, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void debug_throttle(ThrottleInterval interval, fmt::format_string<Args...> pattern,
                       Args&&... args) const {
        throttled(interval, Level::DEBUG, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void info_throttle(ThrottleInterval interval, fmt::format_string<Args...> pattern,
                       Args&&... args) const {
        throttled(interval, Level::INFO, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void succeed_throttle(ThrottleInterval interval, fmt::format_string<Args...> pattern,
                       Args&&... args) const {
        throttled(interval, Level::SUCCEED, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void warn_throttle(ThrottleInterval interval, fmt::format_string<Args...> pattern,
                       Args&&... args) const {
        throttled(interval, Level::WARN, pattern, std::forward<Args>(args)...);
    }

    template<class... Args>
    void error_throttle(ThrottleInterval interval, fmt::format_string<Args...> pattern,
                       Args&&... args) const {
        throttled(interval, Level::ERROR, pattern, std::forward<Args>(args)...);
    }

private:
    template<class... Args>
    void throttled(ThrottleInterval interval, Level level, fmt::format_string<Args...> pattern,
                   Args&&... args) const {
        if (enabled(level) && runtime_->allow(interval, level, category_, module_))
            runtime_->submit(level, category_, module_,
                             fmt::format(pattern, std::forward<Args>(args)...));
    }

    friend Logger get_logger(std::string, std::string, Runtime&);
    Logger(std::string category, std::string module, Runtime& runtime)
        : runtime_(&runtime), category_(std::move(category)), module_(std::move(module)) {}

    template<class... Args>
    void log(Level level, fmt::format_string<Args...> pattern, Args&&... args) const {
        if (enabled(level))
            runtime_->submit(level, category_, module_,
                             fmt::format(pattern, std::forward<Args>(args)...));
    }

    Runtime* runtime_;
    std::string category_, module_;
};

inline Logger get_logger(std::string category, std::string module,
                         Runtime& runtime = default_runtime()) {
    return Logger(std::move(category), std::move(module), runtime);
}
}
