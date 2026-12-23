#pragma once

#include <behaviortree_cpp_v3/action_node.h>
#include <t_logger/logger.hpp>

namespace maxt {

template <typename Base>
class MaxtActionNode : public Base {
public:
    MaxtActionNode(const std::string& name, const BT::NodeConfiguration& config)
        : Base(name, config), logger_(t_logger::get_logger("NODE", name)) {}

protected:
    const t_logger::Logger logger_;
};

using MaxtSyncActionNode = MaxtActionNode<BT::SyncActionNode>;
using MaxtStatefulActionNode = MaxtActionNode<BT::StatefulActionNode>;

} // namespace maxt
