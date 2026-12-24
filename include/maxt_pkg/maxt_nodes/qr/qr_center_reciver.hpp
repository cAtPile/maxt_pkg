#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <maxt_pkg/maxt_nodes/qr/qr_scan_records.hpp>
#include <mavkit/topics.hpp>
#include <std_msgs/String.h>

namespace maxt {
class QrCenterReciver : public MaxtStatefulActionNode {
public:
    QrCenterReciver(const std::string& name, const BT::NodeConfiguration& config,
                    const mavkit::Topics& topics, MavKit& mav, std::shared_ptr<QrScanRecords> records);
    static BT::PortsList providedPorts() { return {}; }

private:
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override { return BT::NodeStatus::RUNNING; }
    void onHalted() override;
    void record(const std_msgs::String::ConstPtr& message);

    mavkit::Topics topics_;
    MavKit& mav_;
    std::shared_ptr<QrScanRecords> records_;
    mavkit::Publisher scan_publisher_;
    mavkit::Subscription subscriber_;
};
}
