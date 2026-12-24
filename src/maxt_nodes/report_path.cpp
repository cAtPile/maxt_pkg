#include <maxt_pkg/maxt_nodes/report_path_node.hpp>
#include <mavkit/time.hpp>
#include <maxt_pkg/maxt_nodes/region_waypoints.hpp>
#include <geometry_msgs/PoseArray.h>

namespace maxt {
ReportPathNode::ReportPathNode(const std::string& name, const BT::NodeConfiguration& config)
    : MaxtSyncActionNode(name, config),
      // 保留最新规划，允许转发器稍后订阅。
      publisher_(topics_.advertise<geometry_msgs::PoseArray>("/mission_table/path", 1, true)) {}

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
    geometry_msgs::PoseArray path;
    path.header.stamp = mavkit::time::now();
    path.poses.reserve(points.size());
    for (const auto& point : points) {
        geometry_msgs::Pose pose;
        pose.position.x = point[0];
        pose.position.y = point[1];
        pose.orientation.w = 1.0;
        path.poses.push_back(pose);
    }
    publisher_.publish(path);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
