#include <maxt_pkg/maxt_nodes/qr/qr_info.hpp>
#include <ros/console.h>

namespace maxt {
BT::NodeStatus QrInfo::tick() {
    std::lock_guard<std::mutex> lock(records_->mutex);
    ROS_INFO_STREAM("QrInfo: " << records_->entries.size() << " QR IDs");
    for (const auto& entry : records_->entries) {
        const auto& mean = entry.second;
        ROS_INFO_STREAM("QrInfo: id=" << entry.first << " local_x=" << mean.x
                        << " local_y=" << mean.y << " samples=" << mean.count);
    }
    return BT::NodeStatus::SUCCESS;
}
}
