#pragma once

#include <behaviortree_cpp_v3/action_node.h>
#include <ros/ros.h>

namespace maxt {

class SimSendMsgNode : public BT::SyncActionNode {
public:
    SimSendMsgNode(const std::string& name, const BT::NodeConfiguration& config,
                   ros::NodeHandle& nh);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ros::Publisher publisher_;
};

} // namespace maxt
