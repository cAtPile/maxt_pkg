#include <maxt_pkg/maxt_nodes/qr/qr_detector_check.hpp>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>

namespace maxt {
QrDetectorCheck::QrDetectorCheck(const std::string& name, const BT::NodeConfiguration& config,
                                 const mavkit::Topics& topics)
    : MaxtStatefulActionNode(name, config), topics_(topics),
      trigger_(topics_.advertise<std_msgs::Bool>("/qr_center/trigger", 1, true)) {}

BT::PortsList QrDetectorCheck::providedPorts() {
    return {BT::InputPort<bool>("qr_trigger")};
}

BT::NodeStatus QrDetectorCheck::onStart() {
    std_msgs::Bool command;
    bool enabled;
    if (!getInput("qr_trigger", enabled)) return BT::NodeStatus::FAILURE;
    command.data = enabled;
    trigger_.publish(command);
    if (!command.data) return BT::NodeStatus::SUCCESS;

    // 每次启动单独记录首帧，避免上一次订阅的回调影响本次检查。
    received_ = std::make_shared<std::atomic<bool>>(false);
    content_ = topics_.subscribe<std_msgs::String>("/qr_center/content", 1,
        [flag = received_](const std_msgs::String::ConstPtr&) { flag->store(true); });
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
