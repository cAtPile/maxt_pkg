#pragma once

#include <maxt_pkg/maxt_nodes.hpp>

namespace maxt {

class Map2Local : public MaxtSyncActionNode {
public:
    Map2Local(const std::string& name, const BT::NodeConfiguration& config)
        : MaxtSyncActionNode(name, config) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;
};

} // namespace maxt
