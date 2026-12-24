#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <mavkit/topics.hpp>

namespace maxt {

class SimSendMsgNode : public MaxtSyncActionNode {
public:
    SimSendMsgNode(const std::string& name, const BT::NodeConfiguration& config,
                   mavkit::Topics topics);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    mavkit::Publisher publisher_;
};

} // namespace maxt
