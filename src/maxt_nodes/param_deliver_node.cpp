#include <maxt_pkg/maxt_nodes/param_deliver_node.hpp>
#include <ros/console.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace maxt {

BT::PortsList ParamDeliverNode::providedPorts() {
    return {
        BT::InputPort<std::string>("launch_param"),
        BT::OutputPort<>("blackboard_param")
    };
}

BT::NodeStatus ParamDeliverNode::tick() {
    std::string param;
    if (!getInput("launch_param", param) || param.empty()) {
        ROS_ERROR("[ParamDeliver] launch_param is required");
        return BT::NodeStatus::FAILURE;
    }

    try {
        XmlRpc::XmlRpcValue value;
        if (!nh_.getParam(param, value)) {
            ROS_ERROR_STREAM("[ParamDeliver] Missing ROS parameter: " << nh_.resolveName(param));
            return BT::NodeStatus::FAILURE;
        }

        // 通过输出端口映射写入黑板，保留 ROS 标量的原始类型。
        BT::Result result;
        switch (value.getType()) {
            case XmlRpc::XmlRpcValue::TypeBoolean:
                result = setOutput("blackboard_param", static_cast<bool>(value));
                break;
            case XmlRpc::XmlRpcValue::TypeInt:
                result = setOutput("blackboard_param", static_cast<int>(value));
                break;
            case XmlRpc::XmlRpcValue::TypeDouble:
                result = setOutput("blackboard_param", static_cast<double>(value));
                break;
            case XmlRpc::XmlRpcValue::TypeString:
                result = setOutput("blackboard_param", static_cast<const std::string&>(value));
                break;
            default:
                ROS_ERROR_STREAM("[ParamDeliver] Expected a scalar parameter: " << param);
                return BT::NodeStatus::FAILURE;
        }
        if (!result) {
            ROS_ERROR_STREAM("[ParamDeliver] " << param << ": " << result.error());
            return BT::NodeStatus::FAILURE;
        }
    } catch (const std::exception& error) {
        ROS_ERROR_STREAM("[ParamDeliver] " << param << ": " << error.what());
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
