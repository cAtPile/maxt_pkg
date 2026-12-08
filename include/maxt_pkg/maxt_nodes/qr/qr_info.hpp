#pragma once

#include <behaviortree_cpp_v3/action_node.h>
#include <maxt_pkg/maxt_nodes/qr/qr_scan_records.hpp>

namespace maxt {
class QrInfo : public BT::SyncActionNode {
public:
    QrInfo(const std::string& name, const BT::NodeConfiguration& config,
           std::shared_ptr<QrScanRecords> records)
        : BT::SyncActionNode(name, config), records_(records) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override;

private:
    std::shared_ptr<QrScanRecords> records_;
};
}
