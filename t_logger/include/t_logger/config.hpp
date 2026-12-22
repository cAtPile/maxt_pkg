#pragma once
#include "level.hpp"
#include <cstddef>
#include <string>
#include <unordered_map>

namespace t_logger {
struct Config {
    Level level = Level::INFO;
    std::unordered_map<std::string, Level> module_levels;
    std::size_t capacity = 4096;
    bool console = true;
    bool color = true;
    std::size_t tag_width = 28;
    std::string file;
    std::size_t rotate_bytes = 0; 
};
}
