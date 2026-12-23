#include <maxt_pkg/maxt_nodes/load_waypoints_node.hpp>
#include <maxt_pkg/maxt_nodes/region_waypoints.hpp>
#include <ros/package.h>
#include <ros/ros.h>
#include <yaml-cpp/yaml.h>

namespace maxt {
BT::PortsList LoadWaypointsNode::providedPorts() {
    return {BT::OutputPort<RegionWaypoints>("waypoints", "Ordered longitude/latitude pairs")};
}

BT::NodeStatus LoadWaypointsNode::tick() {
    const auto path = ros::package::getPath("maxt_pkg") + "/config/waypoint_list.yaml";
    RegionWaypoints waypoints;
    try {
        const auto list = YAML::LoadFile(path);
        if (!list.IsMap() || list.size() == 0) {
            logger_.error("LoadWaypoints expected a non-empty waypoint map in {}", path);
            return BT::NodeStatus::FAILURE;
        }

        // 直接遍历 YAML 映射，保留文件中的书写顺序。
        waypoints.reserve(list.size());
        for (const auto& entry : list) {
            const auto& point = entry.second;
            const double longitude = point["longitude"].as<double>();
            const double latitude = point["latitude"].as<double>();
            waypoints.push_back({{longitude, latitude}});
        }
    } catch (const YAML::Exception& error) {
        logger_.error("LoadWaypoints failed to read {}: {}", path, error.what());
        return BT::NodeStatus::FAILURE;
    }

    const auto result = setOutput("waypoints", waypoints);
    if (!result) {
        logger_.error("LoadWaypoints failed to write waypoints: {}", result.error());
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
