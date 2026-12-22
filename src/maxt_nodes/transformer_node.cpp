#include <maxt_pkg/maxt_nodes/transformer_node.hpp>
#include <maxt_pkg/maxt_nodes/region_waypoints.hpp>
#include <ros/ros.h>
#include <string>

namespace maxt {
BT::PortsList TransformerNode::providedPorts() {
    return {
        BT::InputPort<std::string>("TargetString"),
        BT::InputPort<RegionWaypoints>("WPlib"),
        BT::OutputPort<RegionWaypoints>("MissionWPs"),
        BT::OutputPort<int>("MissionWPnum")
    };
}

BT::NodeStatus TransformerNode::tick() {
    std::string target;
    RegionWaypoints library;
    if (!getInput("TargetString", target) || target.empty() || !getInput("WPlib", library)) {
        logger_.error("Transformer requires a non-empty TargetString and a waypoint library");
        return BT::NodeStatus::FAILURE;
    }

    // 暗号顺序与 waypoint_list.yaml 中各航点的书写顺序一致。
    static const std::string codes = "BHMFQT";
    RegionWaypoints mission;
    mission.reserve(target.size());
    for (char code : target) {
        const auto index = codes.find(code);
        if (index == std::string::npos || index >= library.size()) {
            logger_.error("Transformer found no waypoint for code '{}'", code);
            return BT::NodeStatus::FAILURE;
        }
        mission.push_back(library[index]);
    }

    if (!setOutput("MissionWPs", mission) ||
        !setOutput("MissionWPnum", static_cast<int>(mission.size()))) {
        logger_.error("Transformer failed to write mission waypoints or count");
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
