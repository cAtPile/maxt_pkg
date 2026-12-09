#pragma once

#include <maxt_pkg/maxt_nodes.hpp>

namespace maxt {

class WaitArmNode : public MavActionNode {
public:
    using MavActionNode::MavActionNode;

    static BT::PortsList providedPorts();
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    bool observed_arm_{false};
};

} // namespace maxt
