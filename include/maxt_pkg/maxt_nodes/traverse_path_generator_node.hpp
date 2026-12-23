#ifndef MAXT_TRAVERSE_PATH_GENERATOR_NODE_HPP
#define MAXT_TRAVERSE_PATH_GENERATOR_NODE_HPP

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <maxt_pkg/maxt_nodes/region_waypoints.hpp>

namespace maxt {

// 二维航点保持输入坐标系；该节点只规划，不发送飞行指令。
class TraversePathGeneratorNode : public MaxtSyncActionNode {
public:
    TraversePathGeneratorNode(const std::string& name, const BT::NodeConfiguration& config)
        : MaxtSyncActionNode(name, config) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

} // namespace maxt

#endif
