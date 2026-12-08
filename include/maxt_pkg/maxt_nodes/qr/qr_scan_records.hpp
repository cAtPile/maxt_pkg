#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <string>

namespace maxt {
struct QrScanMean {
    double x = 0;
    double y = 0;
    std::uint64_t count = 0;
};

// 同一任务的多个巡检航段共享记录，ROS 回调与日志节点并发访问。
struct QrScanRecords {
    std::mutex mutex;
    std::map<std::string, QrScanMean> entries;
};
}
