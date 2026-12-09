#pragma once

#include <maxt_pkg/maxt_nodes.hpp>

namespace maxt {

class MapAlignmentNode : public BT::SyncActionNode {
public:
    MapAlignmentNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    MavKit& mav_;
};

} // namespace maxt
