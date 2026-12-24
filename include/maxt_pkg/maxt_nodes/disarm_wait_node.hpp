#pragma once

#include <mavkit/time.hpp>
#include <maxt_pkg/maxt_nodes.hpp>

namespace maxt {

class DisarmWaitNode : public MavActionNode {
public:
    using MavActionNode::MavActionNode;

    static BT::PortsList providedPorts();
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    mavkit::time::Time start_;
    double seconds_{0};
};

} // namespace maxt
