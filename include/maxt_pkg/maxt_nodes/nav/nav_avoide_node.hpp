#ifndef MAXT_NODES_NAV_AVOIDE_HPP
#define MAXT_NODES_NAV_AVOIDE_HPP

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <mavkit/time.hpp>
#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <mavkit/planner_topics.hpp>

namespace maxt {


class NavAvoideNode : public MaxtStatefulActionNode {
public:
    NavAvoideNode(const std::string& name, const BT::NodeConfiguration& config,
                  MavKit& mav, const mavkit::Topics& topics);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    void command(const mavkit::PlannerCommand& msg);

    MavKit& mav_;
    mavkit::PlannerTopics planner_;
    mavkit::Publisher targets_;
    Eigen::Vector3d goal_{Eigen::Vector3d::Zero()};
    std::string goal_frame_;
    mavkit::time::Time goal_stamp_;
    mavkit::time::WallTime start_;
    double timeout_, tolerance_;
    bool target_rejected_{false};
    bool sent_{false}, endpoint_commanded_{false};
};

} // namespace maxt

#endif
