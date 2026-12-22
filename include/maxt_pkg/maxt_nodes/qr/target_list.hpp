#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <ros/node_handle.h>
#include <maxt_pkg/maxt_nodes/qr/qr_scan_records.hpp>
#include <memory>

namespace maxt {
class TargetList : public MaxtSyncActionNode {
public:
    TargetList(const std::string& name, const BT::NodeConfiguration& config,
               std::shared_ptr<QrScanRecords> records)
        : MaxtSyncActionNode(name, config), records_(records) {}
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    std::shared_ptr<QrScanRecords> records_;
};
}
