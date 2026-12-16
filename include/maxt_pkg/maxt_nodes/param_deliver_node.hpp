#pragma once

#include <behaviortree_cpp_v3/action_node.h>
#include <ros/node_handle.h>

namespace maxt {

// 每次执行时从任务节点的 ROS 命名空间读取参数，写入当前行为树黑板。
class ParamDeliverNode : public BT::SyncActionNode {
public:
    ParamDeliverNode(const std::string& name, const BT::NodeConfiguration& config,
                     const ros::NodeHandle& nh)
        : BT::SyncActionNode(name, config), nh_(nh) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    ros::NodeHandle nh_;
};

} // namespace maxt
