#include <t_logger/logger.hpp>

namespace t_logger {
Runtime& default_runtime() {
    static Runtime runtime;
    return runtime;
}

}
