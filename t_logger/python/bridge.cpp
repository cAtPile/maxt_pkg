#include <t_logger/logger.hpp>

// Keep C++ exceptions from crossing the ctypes boundary.
extern "C" bool maxt_log(const char* module, const char* level, const char* message,
                         double seconds, const char* file, int line) noexcept {
    try {
        const auto logger = t_logger::get_logger("SCRIPT", module);
        const t_logger::ThrottleInterval interval(seconds, file, line);
        const std::string_view name(level);
        if (name == "info") logger.info_throttle(interval, "{}", message);
        else if (name == "warn") logger.warn_throttle(interval, "{}", message);
        else if (name == "error") logger.error_throttle(interval, "{}", message);
        else if (name == "fatal") logger.fatal("{}", message);
        else if (name == "succeed") logger.succeed("{}", message);
        else return false;
        return true;
    } catch (...) {
        return false;
    }
}
