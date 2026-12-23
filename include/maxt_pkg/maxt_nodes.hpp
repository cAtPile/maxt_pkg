#ifndef MAXT_NODES_HPP
#define MAXT_NODES_HPP

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <maxt_pkg/mavkit/maxt_mav.hpp>

namespace maxt {

/**
 * @brief 基础动作节点类，提供对 MavKit 的访问权限
 */
class MavActionNode : public MaxtStatefulActionNode {
public:
    MavActionNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
        : MaxtStatefulActionNode(name, config), mav_(mav) {}

    MavActionNode() = delete;

protected:
    // 记录原始 local 实测中断点，再触发减速。调用方须声明 breakpoint 输出端口。
    void recordBreakpointAndSlowDown();

    MavKit& mav_;
};

} // namespace maxt

#endif // MAXT_NODES_HPP
