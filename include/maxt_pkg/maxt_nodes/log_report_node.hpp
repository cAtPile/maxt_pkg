#pragma once

#include <behaviortree_cpp_v3/action_node.h>

namespace maxt {

// 每次执行时读取当前输入，通过 ROS 日志模拟上报。
class LogReportNode : public BT::SyncActionNode {
public:
    LogReportNode(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

} // namespace maxt
