#pragma once

#include <behaviortree_cpp_v3/action_node.h>
#include <maxt_pkg/maxt_nodes/qr/qr_scan_records.hpp>
#include <memory>
#include <maxt_pkg/mavkit/maxt_mav.hpp>

namespace maxt {
class TargetSelect : public BT::SyncActionNode {
public:
    TargetSelect(const std::string& name, const BT::NodeConfiguration& config,
                 MavKit& mav, std::shared_ptr<QrScanRecords> records)
        : BT::SyncActionNode(name, config), mav_(mav), records_(records) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    MavKit& mav_;
    std::shared_ptr<QrScanRecords> records_;
};
}
