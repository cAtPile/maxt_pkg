#include "sink.hpp"
#include <cstdio>
#include <unistd.h>

namespace t_logger {
Sinks::Sinks(const Config& config)
    : config_(config), color_(config.color && isatty(STDERR_FILENO)) {
    if (!config.file.empty()) {
        file_.exceptions(std::ios::badbit | std::ios::failbit);
        file_.open(config.file, std::ios::app | std::ios::ate);
        file_.seekp(0, std::ios::end);
        bytes_ = static_cast<std::size_t>(file_.tellp());
    }
}

void Sinks::write(const Record& record) {
    auto line = format_line(record, config_.tag_width, false);
    bool failed = false;
    if (config_.console) {
        auto colored = color_ ? format_line(record, config_.tag_width, true) : std::string{};
        const auto& output = color_ ? colored : line;
        failed = std::fwrite(output.data(), 1, output.size(), stderr) != output.size();
    }
    if (!config_.file.empty()) {
        if (config_.rotate_bytes && bytes_ && bytes_ + line.size() > config_.rotate_bytes) {
            file_.close();
            if (std::rename(config_.file.c_str(), (config_.file + ".1").c_str()) != 0) {
                file_.open(config_.file, std::ios::app);
                throw std::ios_base::failure("log rotation failed");
            }
            file_.open(config_.file, std::ios::app);
            bytes_ = 0;
        }
        file_ << line;
        bytes_ += line.size();
    }
    if (failed) throw std::ios_base::failure("stderr write failed");
}

void Sinks::flush() {
    if (file_.is_open()) file_.flush();
    if (config_.console && std::fflush(stderr)) throw std::ios_base::failure("stderr flush failed");
}
}
