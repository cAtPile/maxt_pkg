#include <maxt_pkg/maxt_nodes/nav/map_to_local.hpp>
#include <maxt_pkg/survey_geometry.hpp>

namespace maxt {

BT::PortsList Map2Local::providedPorts() {
    return {
        BT::InputPort<double>("map_x"), BT::InputPort<double>("map_y"), BT::InputPort<double>("map_z"),
        BT::InputPort<double>("home_raw_x"), BT::InputPort<double>("home_raw_y"), BT::InputPort<double>("home_raw_z"),
        BT::InputPort<double>("takeoff_yaw_raw"),
        BT::OutputPort<double>("local_x"), BT::OutputPort<double>("local_y"), BT::OutputPort<double>("local_z")
    };
}

BT::NodeStatus Map2Local::tick() {
    double x, y, z, home_x, home_y, home_z, yaw;
    if (!getInput("map_x", x) || !getInput("map_y", y) || !getInput("map_z", z) ||
        !getInput("home_raw_x", home_x) || !getInput("home_raw_y", home_y) ||
        !getInput("home_raw_z", home_z) || !getInput("takeoff_yaw_raw", yaw)) {
        return BT::NodeStatus::FAILURE;
    }

    // 地图原点为起飞点，水平轴按起飞航向定义为前、左。
    const auto offset = surveyOffsetToLocal(x, y, yaw);
    if (!setOutput("local_x", home_x + offset[0]) || !setOutput("local_y", home_y + offset[1]) ||
        !setOutput("local_z", home_z + z)) {
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
