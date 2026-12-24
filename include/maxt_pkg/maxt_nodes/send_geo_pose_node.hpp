#ifndef MAXT_SEND_GEO_POSE_NODE_HPP
#define MAXT_SEND_GEO_POSE_NODE_HPP

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <mavkit/mission_topics.hpp>

namespace maxt {

class SendGeoPoseNode : public MaxtSyncActionNode {
public:
    SendGeoPoseNode(const std::string& name, const BT::NodeConfiguration& config,
                    mavkit::Topics topics);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    mavkit::mission::GeoPublisher publisher_;
};

} // namespace maxt
#endif
