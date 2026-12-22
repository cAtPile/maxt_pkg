#pragma once

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <maxt_pkg/maxt_nodes/qr/qr_scan_records.hpp>

namespace maxt {
class QrInfo : public MaxtSyncActionNode {
public:
    QrInfo(const std::string& name, const BT::NodeConfiguration& config,
           std::shared_ptr<QrScanRecords> records)
        : MaxtSyncActionNode(name, config), records_(records) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override;

private:
    std::shared_ptr<QrScanRecords> records_;
};
}
