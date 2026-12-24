#pragma once

#include <string>

namespace mavkit {

// 返回包根目录，找不到包时返回空字符串。
std::string getPackagePath(const std::string& package_name);

} // namespace mavkit
