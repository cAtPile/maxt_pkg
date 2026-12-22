#include <maxt_pkg/maxt_nodes/qr/qr_info.hpp>

namespace maxt {
BT::NodeStatus QrInfo::tick() {
    std::lock_guard<std::mutex> lock(records_->mutex);
    logger_.info("{} QR IDs", records_->entries.size());
    for (const auto& entry : records_->entries) {
        const auto& mean = entry.second;
        logger_.info("id={} local_x={} local_y={} samples={}", entry.first, mean.x, mean.y, mean.count);
    }
    return BT::NodeStatus::SUCCESS;
}
}
