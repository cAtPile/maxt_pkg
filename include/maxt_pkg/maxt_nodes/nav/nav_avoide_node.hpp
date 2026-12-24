#ifndef MAXT_NODES_NAV_AVOIDE_HPP
#define MAXT_NODES_NAV_AVOIDE_HPP

#include <maxt_pkg/maxt_nodes/action_node.hpp>
#include <mavkit/time.hpp>
#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <maxt_pkg/PositionCommand.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud.h>
#include <tf2_ros/transform_listener.h>

namespace maxt {


class NavAvoideNode : public MaxtStatefulActionNode {
public:
    NavAvoideNode(const std::string& name, const BT::NodeConfiguration& config,
                  MavKit& mav, const ros::NodeHandle& nh);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    void command(const maxt_pkg::PositionCommand::ConstPtr& msg);
    void cloud(const sensor_msgs::PointCloud::ConstPtr& msg);
    void odometry(const nav_msgs::Odometry::ConstPtr& msg);

    MavKit& mav_;
    ros::CallbackQueue queue_;
    ros::NodeHandle nh_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    ros::Publisher goals_, targets_, planner_cloud_, planner_odom_;
    ros::Subscriber commands_, lidar_cloud_, mavros_odom_;
    geometry_msgs::PoseStamped goal_;
    mavkit::time::WallTime start_;
    double timeout_, tolerance_;
    bool target_rejected_{false};
    bool sent_{false}, endpoint_commanded_{false};
    bool odom_forwarded_{false}, cloud_forwarded_{false};
};

} // namespace maxt

#endif
