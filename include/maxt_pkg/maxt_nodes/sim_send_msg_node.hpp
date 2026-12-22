#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <ros/ros.h>

namespace maxt {

class SimSendMsgNode : public MaxtSyncActionNode {
public:
    SimSendMsgNode(const std::string& name, const BT::NodeConfiguration& config,
                   ros::NodeHandle& nh);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ros::Publisher publisher_;
};

} // namespace maxt
