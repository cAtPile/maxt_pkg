#ifndef MAXT_NODES_NAV_RAW_HPP
#define MAXT_NODES_NAV_RAW_HPP

#include <maxt_pkg/maxt_nodes.hpp>
#include <mavkit/params.hpp>
#include <mavkit/navigation_executor.hpp>

namespace maxt {

class NavRawNode : public MavActionNode {
public:
    NavRawNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav, const mavkit::params::Mission& params);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    mavkit::params::Mission params_;
    double tolerance_;
    mavkit::NavigationExecutor::Id goal_id_{0};
    bool accept_hold_timeout_{true};
};

} // namespace maxt

#endif
