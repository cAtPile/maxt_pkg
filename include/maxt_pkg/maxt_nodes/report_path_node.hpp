#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <ros/ros.h>

namespace maxt {

class ReportPathNode : public MaxtSyncActionNode {
public:
    ReportPathNode(const std::string& name, const BT::NodeConfiguration& config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ros::NodeHandle nh_;
    ros::Publisher publisher_;
};

} // namespace maxt
