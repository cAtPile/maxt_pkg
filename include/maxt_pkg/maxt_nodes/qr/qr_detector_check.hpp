#pragma once

#include <atomic>
#include <mavkit/time.hpp>
#include <memory>
#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <ros/ros.h>

namespace maxt {
class QrDetectorCheck : public MaxtStatefulActionNode {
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
    mavkit::time::WallTime deadline_;
};
}
