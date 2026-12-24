#ifndef MAXT_SEND_GEO_POSE_NODE_HPP
#define MAXT_SEND_GEO_POSE_NODE_HPP

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <mavkit/time.hpp>
#include <mavkit/topics.hpp>
#include <sensor_msgs/NavSatFix.h>
#include <geometry_msgs/PoseStamped.h>
#include <mutex>

namespace maxt {

class SendGeoPoseNode : public MaxtSyncActionNode {
public:
    SendGeoPoseNode(const std::string& name, const BT::NodeConfiguration& config,
                    mavkit::Topics topics);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

private:
    void onPose(const geometry_msgs::PoseStamped::ConstPtr& message);
    geometry_msgs::PoseStamped local_pose_;
    mavkit::time::WallTime pose_received_at_;
    mavkit::Subscription pose_subscriber_;
    bool pose_valid_{false};
    void onFix(const sensor_msgs::NavSatFix::ConstPtr& message);

    std::mutex mutex_;
    sensor_msgs::NavSatFix fix_;
    mavkit::time::WallTime received_at_;
    bool valid_{false};
    mavkit::Publisher publisher_;
    mavkit::Subscription subscriber_;
};

} // namespace maxt
#endif
