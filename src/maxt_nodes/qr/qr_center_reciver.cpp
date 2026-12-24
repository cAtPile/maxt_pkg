#include <maxt_pkg/maxt_nodes/qr/qr_center_reciver.hpp>
#include <cmath>
#include <mavkit/mission_topics.hpp>

namespace maxt {
QrCenterReciver::QrCenterReciver(const std::string& name, const BT::NodeConfiguration& config,
                                 const mavkit::Topics& topics, MavKit& mav, std::shared_ptr<QrScanRecords> records)
    : MaxtStatefulActionNode(name, config), topics_(topics), mav_(mav), records_(records) {
    scan_publisher_ = mavkit::mission::advertiseScans(topics_);
}

BT::NodeStatus QrCenterReciver::onStart() {
    subscriber_ = mavkit::mission::subscribeContent(topics_, 32,
        [this](const std::string& id) { record(id); });
    return BT::NodeStatus::RUNNING;
}

void QrCenterReciver::record(const std::string& id) {
    if (id.empty()) return;
    const auto pose = mav_.getPoseSample();
    const auto& p = pose.pose.position;
    if (!pose.valid || !std::isfinite(p.x()) || !std::isfinite(p.y())) return;

    // 每条有效消息采一次飞机位置，按 ID 累计均值，跨航段保留。
    std::vector<mavkit::mission::ScanPoint> points;
    {
        std::lock_guard<std::mutex> lock(records_->mutex);
        auto& mean = records_->entries[id];
        ++mean.count;
        mean.x += (p.x() - mean.x) / mean.count;
        mean.y += (p.y() - mean.y) / mean.count;
        points.reserve(records_->entries.size());
        for (const auto& [key, value] : records_->entries) {
            points.push_back({key, value.x, value.y, value.count});
        }
    }
    mavkit::mission::publishScans(scan_publisher_, pose, points);
}

void QrCenterReciver::onHalted() {
    subscriber_.shutdown();
}
}
