#pragma once

#include <maxt_pkg/maxt_nodes.hpp>

namespace maxt {

class Heading2Local : public MaxtSyncActionNode {
public:
    Heading2Local(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
        : MaxtSyncActionNode(name, config), mav_(mav) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    MavKit& mav_;
};

} // namespace maxt
