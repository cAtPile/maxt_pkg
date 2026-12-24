#ifndef MAXT_NODES_HOVER_HPP
#define MAXT_NODES_HOVER_HPP

#include <maxt_pkg/maxt_nodes.hpp>
#include <mavkit/time.hpp>

namespace maxt {

class HoverNode : public MavActionNode {
public:
    HoverNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    double hover_duration_{1.0};
    mavkit::time::Time start_time_;
    bool waiting_for_stop_{false};
};

} // namespace maxt

#endif
