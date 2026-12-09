#pragma once

#include <behaviortree_cpp_v3/action_node.h>
#include <ros/ros.h>

namespace maxt {

class ReportPathNode : public BT::SyncActionNode {
public:
    ReportPathNode(const std::string& name, const BT::NodeConfiguration& config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ros::NodeHandle nh_;
    ros::Publisher publisher_;
};

} // namespace maxt
