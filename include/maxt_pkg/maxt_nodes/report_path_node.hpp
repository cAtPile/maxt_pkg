#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <mavkit/topics.hpp>

namespace maxt {

class ReportPathNode : public MaxtSyncActionNode {
public:
    ReportPathNode(const std::string& name, const BT::NodeConfiguration& config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    mavkit::Topics topics_;
    mavkit::Publisher publisher_;
};

} // namespace maxt
