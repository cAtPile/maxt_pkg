#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <maxt_pkg/maxt_nodes/qr/qr_scan_records.hpp>
#include <std_msgs/String.h>

namespace maxt {
class QrCenterReciver : public MaxtStatefulActionNode {
public:
    QrCenterReciver(const std::string& name, const BT::NodeConfiguration& config,
                    ros::NodeHandle nh, MavKit& mav, std::shared_ptr<QrScanRecords> records);
    static BT::PortsList providedPorts() { return {}; }

private:
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override { return BT::NodeStatus::RUNNING; }
    void onHalted() override;
    void record(const std_msgs::String::ConstPtr& message);

    ros::NodeHandle nh_;
    MavKit& mav_;
    std::shared_ptr<QrScanRecords> records_;
    ros::Publisher scan_publisher_;
    ros::Subscriber subscriber_;
};
}
