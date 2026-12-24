#pragma once

#include <atomic>
#include <mavkit/time.hpp>
#include <memory>
#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <mavkit/topics.hpp>

namespace maxt {
class QrDetectorCheck : public MaxtStatefulActionNode {
public:
    QrDetectorCheck(const std::string& name, const BT::NodeConfiguration& config,
                    const mavkit::Topics& topics);
    static BT::PortsList providedPorts();

private:
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

    mavkit::Topics topics_;
    mavkit::Publisher trigger_;
    mavkit::Subscription content_;
    std::shared_ptr<std::atomic<bool>> received_;
    mavkit::time::WallTime deadline_;
};
}
