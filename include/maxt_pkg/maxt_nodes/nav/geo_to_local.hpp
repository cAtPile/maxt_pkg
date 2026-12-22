#pragma once

#include <maxt_pkg/maxt_nodes.hpp>

namespace maxt {

bool geoToLocalXY(MavKit& mav, double longitude, double latitude, double& x, double& y);

class Geo2Local : public MaxtSyncActionNode {
public:
    Geo2Local(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
        : MaxtSyncActionNode(name, config), mav_(mav) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    MavKit& mav_;
};

} // namespace maxt
