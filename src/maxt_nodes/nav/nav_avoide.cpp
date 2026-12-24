#include <maxt_pkg/maxt_nodes/nav/nav_avoide_node.hpp>
#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <maxt_pkg/adaptor_r1/planner_debug.hpp>
#include <sensor_msgs/point_cloud_conversion.h>
#include <tf2/LinearMath/Transform.h>
#include <cmath>

namespace maxt {
NavAvoideNode::NavAvoideNode(const std::string& name, const BT::NodeConfiguration& config,
                             MavKit& mav, const ros::NodeHandle& nh)
    : MaxtStatefulActionNode(name, config), mav_(mav), nh_(nh, ros::this_node::getNamespace()),
      tf_listener_(tf_buffer_) {
    nh_.setCallbackQueue(&queue_);
    goals_ = nh_.advertise<geometry_msgs::PoseStamped>("/goal", 1);
    targets_ = adaptor_r1::advertisePlannerDebug(nh_);
    planner_cloud_ = nh_.advertise<sensor_msgs::PointCloud2>("/cloud", 1);
    planner_odom_ = nh_.advertise<nav_msgs::Odometry>("/diff_planner/odom", 1);
}

BT::PortsList NavAvoideNode::providedPorts() {
    return {
        BT::InputPort<double>("x"),
        BT::InputPort<double>("y"),
        BT::InputPort<double>("z"),
        BT::InputPort<double>("timeout", 60.0, "timeout (s)"),
        BT::InputPort<double>("tolerance", 0.1, "endpoint tolerance (m)")
    };
}

BT::NodeStatus NavAvoideNode::onStart() {
    auto& p = goal_.pose.position;
    if (!getInput("x", p.x) || !getInput("y", p.y) || !getInput("z", p.z) ||
        !getInput("timeout", timeout_) || !getInput("tolerance", tolerance_) ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(timeout_) || timeout_ <= 0 ||
        !std::isfinite(tolerance_) || tolerance_ <= 0) {
        logger_.error("Invalid goal, timeout or tolerance.");
        return BT::NodeStatus::FAILURE;
    }
    target_rejected_ = sent_ = endpoint_commanded_ = false;
    odom_forwarded_ = cloud_forwarded_ = false;
    start_ = mavkit::time::wallNow();
    commands_ = nh_.subscribe("/position_cmd", 1, &NavAvoideNode::command, this);
    lidar_cloud_ = nh_.subscribe("/lidar/points", 1, &NavAvoideNode::cloud, this);
    mavros_odom_ = nh_.subscribe("/mavros/local_position/odom", 1, &NavAvoideNode::odometry, this);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavAvoideNode::onRunning() {
    if ((mavkit::time::wallNow() - start_).toSec() >= timeout_) {
        logger_.warn("Timed out before reaching the goal.");
        onHalted();
        return BT::NodeStatus::FAILURE;
    }
    const auto pose = mav_.getPoseSample();
    if (!sent_ && odom_forwarded_ && cloud_forwarded_ && !pose.frame_id.empty() &&
        goals_.getNumSubscribers() && commands_.getNumPublishers()) {
        goal_.header.frame_id = pose.frame_id;
        goal_.header.stamp = mavkit::time::now();
        goal_.pose.orientation.w = 1;
        goals_.publish(goal_);
        sent_ = true;
        const auto& p = goal_.pose.position;
        logger_.info("Published /goal in {}: pos=({:.3f}, {:.3f}, {:.3f}), stamp={:.3f}",
                 goal_.header.frame_id, p.x, p.y, p.z, goal_.header.stamp.toSec());
    }
    queue_.callAvailable(mavkit::time::WallDuration(0));
    if (target_rejected_) {
        logger_.error("Avoidance target rejected.");
        onHalted();
        return BT::NodeStatus::FAILURE;
    }
    if (!endpoint_commanded_) return BT::NodeStatus::RUNNING;
    const auto& p = pose.pose.position;
    const auto& goal = goal_.pose.position;
    if (!(std::hypot(p.x() - goal.x, p.y() - goal.y, p.z() - goal.z) <= tolerance_)) {
        return BT::NodeStatus::RUNNING;
    }
    onHalted();
    return BT::NodeStatus::SUCCESS;
}

void NavAvoideNode::command(const maxt_pkg::PositionCommand::ConstPtr& msg) {
    if (target_rejected_) return;
    const char* rejection = nullptr;
    if (!sent_) {
        rejection = "goal not published";
    } else if (msg->header.stamp < goal_.header.stamp) {
        rejection = "command predates goal";
    } else if (msg->trajectory_flag != msg->TRAJECTORY_STATUS_READY) {
        rejection = "trajectory status is not READY";
    }
    if (!rejection) {
        const CurveState sample{
            {msg->position.x, msg->position.y, msg->position.z},
            {msg->velocity.x, msg->velocity.y, msg->velocity.z},
            {msg->acceleration.x, msg->acceleration.y, msg->acceleration.z}};
        if (!mav_.setAvoidanceTarget(sample, msg->yaw, msg->yaw_dot)) {
            endpoint_commanded_ = false;
            target_rejected_ = !mav_.isSlowingDown();
            rejection = target_rejected_ ? "target rejected" : "slowing down";
        }
    }
    logger_.info_throttle(1.0,
        "/position_cmd {}: trajectory_id={} flag={} frame={} stamp={:.3f} "
        "pos=({:.3f}, {:.3f}, {:.3f}) vel=({:.3f}, {:.3f}, {:.3f}) acc=({:.3f}, {:.3f}, {:.3f}) "
        "yaw={:.3f} yaw_rate={:.3f}",
        rejection ? rejection : "accepted",
        static_cast<unsigned>(msg->trajectory_id), static_cast<unsigned>(msg->trajectory_flag),
        msg->header.frame_id.c_str(), msg->header.stamp.toSec(),
        msg->position.x, msg->position.y, msg->position.z,
        msg->velocity.x, msg->velocity.y, msg->velocity.z,
        msg->acceleration.x, msg->acceleration.y, msg->acceleration.z,
        msg->yaw, msg->yaw_dot);
    if (rejection) return;

    adaptor_r1::publishPlannerDebug(targets_, *msg, goal_.header.frame_id);
    const auto& p = goal_.pose.position;
    endpoint_commanded_ = std::hypot(p.x - msg->position.x, p.y - msg->position.y,
                                     p.z - msg->position.z) <= tolerance_;
}

void NavAvoideNode::odometry(const nav_msgs::Odometry::ConstPtr& msg) {
    if (planner_odom_.getNumSubscribers() == 0) return;

    const auto& q = msg->pose.pose.orientation;
    const tf2::Quaternion body_to_local(q.x, q.y, q.z, q.w);
    if (!std::isfinite(body_to_local.length2()) || body_to_local.length2() <= 0) return;

    // Diff-Planner reads linear velocity in the same frame as the odometry pose.
    nav_msgs::Odometry output = *msg;
    auto& v = output.twist.twist.linear;
    const auto local = tf2::quatRotate(body_to_local.normalized(), tf2::Vector3(v.x, v.y, v.z));
    v.x = local.x();
    v.y = local.y();
    v.z = local.z();
    planner_odom_.publish(output);
    odom_forwarded_ = true;
}

void NavAvoideNode::cloud(const sensor_msgs::PointCloud::ConstPtr& msg) {
    const auto frame = mav_.getFrameId();
    if (!odom_forwarded_ || frame.empty() || msg->points.empty() ||
        planner_cloud_.getNumSubscribers() == 0) return;

    try {
        const auto stamped = tf_buffer_.lookupTransform(frame, msg->header.frame_id,
                                                        msg->header.stamp, mavkit::time::Duration(0.03));
        const auto& q = stamped.transform.rotation;
        const auto& t = stamped.transform.translation;
        const tf2::Transform to_local(tf2::Quaternion(q.x, q.y, q.z, q.w),
                                      tf2::Vector3(t.x, t.y, t.z));
        sensor_msgs::PointCloud transformed = *msg;
        transformed.header.frame_id = frame;
        for (auto& point : transformed.points) {
            const auto p = to_local * tf2::Vector3(point.x, point.y, point.z);
            point.x = p.x();
            point.y = p.y();
            point.z = p.z();
        }
        sensor_msgs::PointCloud2 output;
        if (sensor_msgs::convertPointCloudToPointCloud2(transformed, output)) {
            planner_cloud_.publish(output);
            cloud_forwarded_ = true;
        }
    } catch (const tf2::TransformException& e) {
        logger_.warn_throttle(1.0, "Cannot transform lidar cloud to {}: {}",
                          frame.c_str(), e.what());
    }
}

void NavAvoideNode::onHalted() {
    commands_.shutdown();
    lidar_cloud_.shutdown();
    mavros_odom_.shutdown();
    queue_.clear();
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
}

} // namespace maxt
