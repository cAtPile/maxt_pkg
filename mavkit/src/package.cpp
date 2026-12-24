#include <mavkit/package.hpp>
#include <ros/package.h>

namespace mavkit {

std::string getPackagePath(const std::string& package_name) {
    return ros::package::getPath(package_name);
}

} // namespace mavkit
