#include <t_logger/logger.hpp>
#include <cerrno>
#include <fcntl.h>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sys/stat.h>
#include <unistd.h>

namespace t_logger {
namespace {
namespace fs = std::filesystem;

std::string process_name() {
    std::ifstream args("/proc/self/cmdline");
    std::string arg;
    std::getline(args, arg, '\0');
    auto name = fs::path(arg).filename().string();
    if (name == "maxt_test_node") return "maxt";
    if (name.find("python") == 0 && std::getline(args, arg, '\0') && fs::path(arg).extension() == ".py")
        name = fs::path(arg).stem().string();
    return name.empty() ? "process" : name;
}

fs::path session_directory() {
    if (const auto dir = std::getenv("MAXT_LOG_DIR"); dir && *dir) return dir;

    // Sibling nodes can start seconds apart. Use their launcher's timestamp.
    auto start = std::time(nullptr);
    const auto parent = "/proc/" + std::to_string(getppid());
    std::string command;
    struct stat metadata{};
    if (std::getline(std::ifstream(parent + "/comm"), command) &&
        command == "roslaunch" && ::stat(parent.c_str(), &metadata) == 0)
        start = metadata.st_mtime;

    std::tm local{};
    char stamp[32];
    if (!localtime_r(&start, &local) ||
        !std::strftime(stamp, sizeof stamp, "%Y-%m-%d_%H-%M-%S", &local))
        throw std::runtime_error("cannot format session time");
    return fs::path(T_LOGGER_LOG_ROOT).lexically_normal() / stamp;
}

Runtime make_runtime() {
    try {
        auto dir = session_directory();
        fs::create_directories(dir);
        auto name = process_name();
        auto path = dir / (name + ".log");
        // Reserve the name atomically when identical nodes launch together.
        for (unsigned i = 1; ; ++i) {
            int fd = ::open(path.c_str(), O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC, 0644);
            if (fd >= 0) {
                ::close(fd);
                break;
            }
            if (errno != EEXIST) throw std::system_error(errno, std::generic_category(), path.string());
            path = dir / (name + "_" + std::to_string(i) + ".log");
        }
        Config config;
        config.file = path.string();
        config.rotate_bytes = 50 * 1024 * 1024;
        return Runtime(config);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "t_logger: console only (%s)\n", error.what());
        return Runtime{};
    }
}
}

Runtime& default_runtime() {
    static Runtime runtime = make_runtime();
    return runtime;
}
}
