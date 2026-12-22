#pragma once
#include <t_logger/config.hpp>
#include <chrono>

namespace t_logger {
struct Record {
    std::chrono::system_clock::time_point time;
    Level level;
    std::string category, module, message;
};
std::string format_line(const Record& record, std::size_t width, bool color);
}
