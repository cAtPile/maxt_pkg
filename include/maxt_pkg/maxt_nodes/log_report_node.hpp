#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>

namespace maxt {

// 每次执行时读取当前输入，通过节点日志模拟上报。
class LogReportNode : public MaxtSyncActionNode {
public:
    LogReportNode(const std::string& name, const BT::NodeConfiguration& config)
        : MaxtSyncActionNode(name, config) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

} // namespace maxt
