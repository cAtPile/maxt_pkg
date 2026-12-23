#pragma once

#include <behaviortree_cpp_v3/behavior_tree.h>
#include <t_logger/logger.hpp>
#include <vector>

namespace maxt {
class BtLogger {
public:
    void attach(BT::TreeNode* root) {
        subscriptions_.clear();
        BT::applyRecursiveVisitor(root, [this](BT::TreeNode* node) {
            subscriptions_.push_back(node->subscribeToStatusChange(
                [log = t_logger::get_logger("BT", node->name())](
                    BT::TimePoint, const BT::TreeNode&, BT::NodeStatus from, BT::NodeStatus to) {
                    if (log.enabled(t_logger::Level::INFO)) {
                        log.info("{} -> {}", BT::toStr(from, true), BT::toStr(to, true));
                    }
                }));
        });
    }

private:
    std::vector<BT::TreeNode::StatusChangeSubscriber> subscriptions_;
};
} // namespace maxt
