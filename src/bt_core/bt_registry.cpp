#include <maxt_pkg/maxt_nodes/qr/qr_center_reciver.hpp>
#include <maxt_pkg/maxt_nodes/qr/qr_info.hpp>
#include <maxt_pkg/maxt_nodes/qr/target_select.hpp>
#include <maxt_pkg/maxt_nodes/qr/target_list.hpp>
#include <maxt_pkg/maxt_nodes/qr/qr_detector_check.hpp>
#include <maxt_pkg/maxt_core.hpp>
#include <maxt_pkg/maxt_nodes/play_audio_node.hpp>
#include <maxt_pkg/maxt_nodes/traverse_path_generator_node.hpp>
#include <maxt_pkg/maxt_nodes/report_path_node.hpp>
#include <maxt_pkg/maxt_nodes/get_region_waypoint_node.hpp>
#include <maxt_pkg/maxt_nodes/load_waypoints_node.hpp>
#include <maxt_pkg/maxt_nodes/transformer_node.hpp>
#include <maxt_pkg/maxt_nodes/param_deliver_node.hpp>
#include <maxt_pkg/maxt_nodes/log_report_node.hpp>
#include <maxt_pkg/maxt_nodes/guidance_node.hpp>
#include <maxt_pkg/maxt_nodes/send_geo_pose_node.hpp>
#include <maxt_pkg/maxt_nodes/sim_send_msg_node.hpp>

#include <maxt_pkg/maxt_nodes/takeoff_node.hpp>
#include <maxt_pkg/maxt_nodes/auto_arm/auto_arm_node.hpp>
#include <maxt_pkg/maxt_nodes/wait_arm_node.hpp>
#include <maxt_pkg/maxt_nodes/disarm_wait_node.hpp>

#include <maxt_pkg/maxt_nodes/hover_node.hpp>
#include <maxt_pkg/maxt_nodes/connect_check_node.hpp>
#include <maxt_pkg/maxt_nodes/map_alignment_node.hpp>
#include <maxt_pkg/maxt_nodes/touch_down_node.hpp>

#include <maxt_pkg/maxt_nodes/nav/map_to_local.hpp>
#include <maxt_pkg/maxt_nodes/nav/nav_raw_node.hpp>
#include <maxt_pkg/maxt_nodes/nav/nav_avoide_node.hpp>
#include <maxt_pkg/maxt_nodes/re_heading_node.hpp>
#include <maxt_pkg/maxt_nodes/nav/geo_to_local.hpp>
#include <maxt_pkg/maxt_nodes/nav/heading_to_local.hpp>
#include <maxt_pkg/maxt_nodes/nav/hight_ref_to_local.hpp>

namespace maxt {

void MaxtCore::registerNodes() {

    factory_.registerNodeType<TraversePathGeneratorNode>("TraversePathGenerator");
    factory_.registerNodeType<ReportPathNode>("ReportPath");
    factory_.registerNodeType<LogReportNode>("LogReport");
    factory_.registerNodeType<GetRegionWaypointNode>("GetRegionWaypoint");
    factory_.registerNodeType<LoadWaypointsNode>("LoadWaypoints");
    factory_.registerNodeType<TransformerNode>("Transformer");
    factory_.registerNodeType<Map2Local>("Map2Local");
    factory_.registerNodeType<HightRef2Local>("HightRef2Local");

    factory_.registerBuilder<ParamDeliverNode>("ParamDeliver",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<ParamDeliverNode>(name, config, nh_);
        });

    auto scan_records = std::make_shared<QrScanRecords>();

    factory_.registerBuilder<SimSendMsgNode>("SimSendMsg",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<SimSendMsgNode>(name, config, nh_);
        });

    factory_.registerBuilder<SendGeoPoseNode>("SendGeoPose",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<SendGeoPoseNode>(name, config, nh_);
        });
        
    factory_.registerBuilder<PlayAudioNode>("PlayAudio",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<PlayAudioNode>(name, config, *mav_, nh_);
        });

    factory_.registerBuilder<TargetList>("TargetList",
        [scan_records](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<TargetList>(name, config, scan_records);
        });

    factory_.registerBuilder<QrCenterReciver>("QrCenterReciver",
        [this, scan_records](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<QrCenterReciver>(name, config, nh_, *mav_, scan_records);
        });

    factory_.registerBuilder<TargetSelect>("TargetSelect",
        [this, scan_records](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<TargetSelect>(name, config, *mav_, scan_records);
        });

    factory_.registerBuilder<QrInfo>("QrInfo",
        [scan_records](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<QrInfo>(name, config, scan_records);
        });

    factory_.registerBuilder<QrDetectorCheck>("QrDetectorCheck",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<QrDetectorCheck>(name, config, nh_);
        });

    factory_.registerBuilder<DisarmWaitNode>("DisarmWait",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<DisarmWaitNode>(name, config, *mav_);
        });

    factory_.registerBuilder<WaitArmNode>("WaitArm",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<WaitArmNode>(name, config, *mav_);
        });

    factory_.registerBuilder<AutoArmNode>("AutoArm",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<AutoArmNode>(name, config, *mav_);
        });

    factory_.registerBuilder<TakeoffNode>("Takeoff", 
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<TakeoffNode>(name, config, *mav_);
        });

    factory_.registerBuilder<Heading2Local>("Heading2Local",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<Heading2Local>(name, config, *mav_);
        });
    factory_.registerBuilder<Geo2Local>("Geo2Local",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<Geo2Local>(name, config, *mav_);
        });

    factory_.registerBuilder<ReHeadingNode>("ReHeading",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<ReHeadingNode>(name, config, *mav_, nh_);
        });

    factory_.registerBuilder<NavAvoideNode>("NavAvoide",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<NavAvoideNode>(name, config, *mav_, nh_);
        });

    factory_.registerBuilder<NavRawNode>("NavRaw",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<NavRawNode>(name, config, *mav_, nh_);
        });

    factory_.registerBuilder<HoverNode>("Hover",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<HoverNode>(name, config, *mav_);
        });

    factory_.registerBuilder<ConnectCheckNode>("ConnectCheck", 
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<ConnectCheckNode>(name, config, *mav_);
        });

    factory_.registerBuilder<MapAlignmentNode>("MapAlignment",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<MapAlignmentNode>(name, config, *mav_);
        });

    factory_.registerBuilder<TouchDownNode>("TouchDown",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<TouchDownNode>(name, config, *mav_);
        });

    factory_.registerBuilder<GuidanceNode>("Guidance",
        [this](const std::string& name, const BT::NodeConfiguration& config) {
            return std::make_unique<GuidanceNode>(name, config, *mav_);
        });

    logger_.info("Behavior tree nodes registered");
}

} // namespace maxt
