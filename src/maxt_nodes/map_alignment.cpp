#include <maxt_pkg/maxt_nodes/map_alignment_node.hpp>

namespace maxt {
MapAlignmentNode::MapAlignmentNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
    : MaxtSyncActionNode(name, config), mav_(mav) {}

BT::PortsList MapAlignmentNode::providedPorts() {
    return {
        BT::InputPort<double>("map_x", 0.0, "reference map x (world)"),
        BT::InputPort<double>("map_y", 0.0, "reference map y (world)"),
        BT::InputPort<double>("fact_x", 0.0, "reference SLAM x"),
        BT::InputPort<double>("fact_y", 0.0, "reference SLAM y")
    };
}

BT::NodeStatus MapAlignmentNode::tick() {
    const auto map_x = getInput<double>("map_x");
    const auto map_y = getInput<double>("map_y");
    const auto fact_x = getInput<double>("fact_x");
    const auto fact_y = getInput<double>("fact_y");
    if (!map_x || !map_y || !fact_x || !fact_y ||
        (map_x.value() == 0.0 && map_y.value() == 0.0)) {
        logger_.error("invalid reference inputs");
        return BT::NodeStatus::FAILURE;
    }
    logger_.info("map_x={} map_y={} fact_x={} fact_y={}",
                 map_x.value(), map_y.value(), fact_x.value(), fact_y.value());
    // 用地图与 SLAM 的对应参考向量更新航向偏移。
    mav_.mavCalibrate(map_x.value(), map_y.value(), fact_x.value(), fact_y.value());
    logger_.succeed("Map alignment complete");
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
