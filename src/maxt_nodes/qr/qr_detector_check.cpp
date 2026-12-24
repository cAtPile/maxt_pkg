#include <maxt_pkg/maxt_nodes/qr/qr_detector_check.hpp>
#include <mavkit/mission_topics.hpp>

namespace maxt {
QrDetectorCheck::QrDetectorCheck(const std::string& name, const BT::NodeConfiguration& config,
                                 const mavkit::Topics& topics)
    : MaxtStatefulActionNode(name, config), topics_(topics),
      trigger_(mavkit::mission::advertiseTrigger(topics_)) {}

BT::PortsList QrDetectorCheck::providedPorts() {
    return {BT::InputPort<bool>("qr_trigger")};
}

BT::NodeStatus QrDetectorCheck::onStart() {
    bool enabled;
    if (!getInput("qr_trigger", enabled)) return BT::NodeStatus::FAILURE;
    mavkit::mission::publishTrigger(trigger_, enabled);
    if (!enabled) return BT::NodeStatus::SUCCESS;

    // 每次启动单独记录首帧，避免上一次订阅的回调影响本次检查。
    received_ = std::make_shared<std::atomic<bool>>(false);
    content_ = mavkit::mission::subscribeContent(topics_, 1,
        [flag = received_](const std::string&) { flag->store(true); });
    deadline_ = mavkit::time::wallNow() + mavkit::time::WallDuration(3.0);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus QrDetectorCheck::onRunning() {
    const bool ready = received_->load();
    if (!ready && mavkit::time::wallNow() < deadline_) return BT::NodeStatus::RUNNING;
    content_.shutdown();
    return ready ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

void QrDetectorCheck::onHalted() {
    content_.shutdown();
}
}
