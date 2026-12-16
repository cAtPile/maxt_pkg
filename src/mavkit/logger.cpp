#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <boost/shared_array.hpp>
#include <cstdarg>

namespace maxt {
namespace {

// 复用 ROS 的可扩容格式化缓冲区，每次调用独立保存消息。
std::string formatMessage(const char* fmt, va_list args) {
    std::size_t size = 256;
    boost::shared_array<char> buffer(new char[size]);
    ros::console::vformatToBuffer(buffer, size, fmt, args);
    return buffer.get();
}

} // namespace

void MavKit::debug(const std::string& source, const char* fmt, ...) const {
    va_list args;
    va_start(args, fmt);
    ROS_DEBUG("[%s] %s", source.c_str(), formatMessage(fmt, args).c_str());
    va_end(args);
}

void MavKit::info(const std::string& source, const char* fmt, ...) const {
    va_list args;
    va_start(args, fmt);
    ROS_INFO("[%s] %s", source.c_str(), formatMessage(fmt, args).c_str());
    va_end(args);
}

void MavKit::warn(const std::string& source, const char* fmt, ...) const {
    va_list args;
    va_start(args, fmt);
    ROS_WARN("[%s] %s", source.c_str(), formatMessage(fmt, args).c_str());
    va_end(args);
}

void MavKit::error(const std::string& source, const char* fmt, ...) const {
    va_list args;
    va_start(args, fmt);
    ROS_ERROR("[%s] %s", source.c_str(), formatMessage(fmt, args).c_str());
    va_end(args);
}

void MavKit::fatal(const std::string& source, const char* fmt, ...) const {
    va_list args;
    va_start(args, fmt);
    ROS_FATAL("[%s] %s", source.c_str(), formatMessage(fmt, args).c_str());
    va_end(args);
}

} // namespace maxt
