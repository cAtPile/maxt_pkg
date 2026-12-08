#pragma once

#include <atomic>
#include <memory>
#include <behaviortree_cpp_v3/action_node.h>
#include <ros/ros.h>

namespace maxt {
class QrDetectorCheck : public BT::StatefulActionNode {
public:
    QrDetectorCheck(const std::string& name, const BT::NodeConfiguration& config,
                    ros::NodeHandle& nh);
    static BT::PortsList providedPorts();

private:
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

    ros::NodeHandle nh_;
    ros::Publisher trigger_;
    ros::Subscriber content_;
    std::shared_ptr<std::atomic<bool>> received_;
    ros::WallTime deadline_;
};
}
