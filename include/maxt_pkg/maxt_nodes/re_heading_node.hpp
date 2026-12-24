#ifndef MAXT_RE_HEADING_NODE_HPP
#define MAXT_RE_HEADING_NODE_HPP

#include <maxt_pkg/maxt_nodes.hpp>
#include <mavkit/params.hpp>
#include <mavkit/time.hpp>
#include <mavkit/quintic_curve.hpp>

namespace maxt {

class ReHeadingNode : public MavActionNode {
public:
    ReHeadingNode(const std::string& name, const BT::NodeConfiguration& config,
                  MavKit& mav, const mavkit::params::Mission& params);
    static BT::PortsList providedPorts();
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;
private:
    mavkit::params::Mission params_;
    Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
    bool waiting_for_stop_{false};
    double target_yaw_{0.0}, duration_{0.0}, timeout_{60.0};
    double tolerance_{0.0}, hold_timeout_{3.0};
    double coefficients_[6]{};
    // 曲线起点及沿最短方向展开的目标角；末端测量由 MavKit 管理。
    double last_yaw_{0.0}, measured_yaw_{0.0}, unwrapped_target_{0.0};
    mavkit::time::Time start_time_, last_time_, hold_start_;
    bool holding_{false};
};

} // namespace maxt
#endif
