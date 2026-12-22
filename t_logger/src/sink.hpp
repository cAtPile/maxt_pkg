#pragma once
#include "record.hpp"
#include <fstream>

namespace t_logger {
class Sinks {
public:
    explicit Sinks(const Config& config);
    void write(const Record& record);
    void flush();
private:
    const Config& config_;
    std::ofstream file_;
    std::size_t bytes_ = 0;
    bool color_;
};
}
