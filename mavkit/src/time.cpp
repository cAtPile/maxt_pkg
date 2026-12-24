#include <mavkit/time.hpp>

namespace mavkit::time {

Time now() {
    return Time::now();
}

WallTime wallNow() {
    return WallTime::now();
}

SteadyTime steadyNow() {
    return SteadyTime::now();
}

} // namespace mavkit::time
