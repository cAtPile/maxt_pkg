#pragma once

#include <maxt_pkg/maxt_nodes.hpp>
#include <mavkit/time.hpp>

namespace maxt {

class AutoArmNode final : public MavActionNode {
public:
    using MavActionNode::MavActionNode;

    static BT::PortsList providedPorts();
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    mavkit::time::SteadyTime next_request_;
    bool observed_arm_{false};
};

} // namespace maxt
