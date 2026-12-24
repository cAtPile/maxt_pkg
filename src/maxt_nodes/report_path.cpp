#include <maxt_pkg/maxt_nodes/report_path_node.hpp>
#include <mavkit/mission_topics.hpp>
#include <maxt_pkg/maxt_nodes/region_waypoints.hpp>

namespace maxt {
ReportPathNode::ReportPathNode(const std::string& name, const BT::NodeConfiguration& config)
    : MaxtSyncActionNode(name, config),
      // 保留最新规划，允许转发器稍后订阅。
      publisher_(mavkit::mission::advertisePath(topics_)) {}

BT::PortsList ReportPathNode::providedPorts() {
    return {BT::InputPort<RegionWaypoints>("waypoints"), BT::InputPort<int>("waypoint_count")};
}

BT::NodeStatus ReportPathNode::tick() {
    RegionWaypoints points;
    int count;
    if (!getInput("waypoints", points) || !getInput("waypoint_count", count) ||
        count < 0 || points.size() != static_cast<std::size_t>(count)) {
        logger_.error("ReportPath requires a waypoint list and matching waypoint_count");
        return BT::NodeStatus::FAILURE;
    }
    mavkit::mission::publishPath(publisher_, points);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
