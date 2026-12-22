#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <maxt_pkg/maxt_nodes/qr/qr_scan_records.hpp>
#include <memory>
#include <maxt_pkg/mavkit/maxt_mav.hpp>

namespace maxt {
class TargetSelect : public MaxtSyncActionNode {
public:
    TargetSelect(const std::string& name, const BT::NodeConfiguration& config,
                 MavKit& mav, std::shared_ptr<QrScanRecords> records)
        : MaxtSyncActionNode(name, config), mav_(mav), records_(records) {}

    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    MavKit& mav_;
    std::shared_ptr<QrScanRecords> records_;
};
}
