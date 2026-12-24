#ifndef MAXT_NODES_NAV_RAW_HPP
#define MAXT_NODES_NAV_RAW_HPP

#include <maxt_pkg/maxt_nodes.hpp>
#include <mavkit/params.hpp>
#include <mavkit/time.hpp>

namespace maxt {

class NavRawNode : public MavActionNode {
public:
    NavRawNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav, const mavkit::params::Mission& params);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    BT::NodeStatus startNavigation();
    bool waiting_for_stop_{false};
    mavkit::params::Mission params_;
    double tx_{0.0}, ty_{0.0}, tz_{0.0};
    double tolerance_{0.1};
    double timeout_{60.0};

    double T_{1.0};
    mavkit::time::Time traj_start_;
    mavkit::time::Time start_time_;
    mavkit::time::Time last_time_;
    mavkit::time::Time hold_start_;
    bool holding_{false};
    double hold_timeout_{3.0};

};

} // namespace maxt

#endif
