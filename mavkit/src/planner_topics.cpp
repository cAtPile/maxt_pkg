#include <mavkit/planner_topics.hpp>
#include <mavkit/transforms.hpp>
#include <maxt_pkg/PositionCommand.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/point_cloud_conversion.h>

namespace mavkit {

struct PlannerTopics::Impl {
    CallbackQueue queue;
    Topics topics;
    transforms::FrameTransformer transformer;
    Publisher goals, clouds, odom;
    Subscription commands, lidar, mavros_odom;
    bool odom_forwarded{false}, cloud_forwarded{false};

    explicit Impl(const Topics& parent) : topics(parent, queue) {
        goals = topics.advertise<geometry_msgs::PoseStamped>("/goal", 1);
        clouds = topics.advertise<sensor_msgs::PointCloud2>("/cloud", 1);
        odom = topics.advertise<nav_msgs::Odometry>("/diff_planner/odom", 1);
    }

    void forwardOdometry(const nav_msgs::Odometry::ConstPtr& msg) {
        if (!odom.subscriberCount()) return;
        // Diff-Planner 要求线速度与位姿处于同一坐标系。
        nav_msgs::Odometry output = *msg;
        if (!transforms::rotateVector(msg->pose.pose.orientation, output.twist.twist.linear)) return;
        odom.publish(output);
        odom_forwarded = true;
    }

    void forwardCloud(const sensor_msgs::PointCloud& msg, const std::string& frame,
                      const std::function<void(const std::string&, const std::string&)>& warn) {
        if (!odom_forwarded || frame.empty() || msg.points.empty() || !clouds.subscriberCount()) return;
        sensor_msgs::PointCloud transformed;
        std::string error;
        if (!transformer.transformCloud(msg, frame, time::Duration(0.03), transformed, error)) {
            warn(frame, error);
            return;
        }
        sensor_msgs::PointCloud2 output;
        if (sensor_msgs::convertPointCloudToPointCloud2(transformed, output)) {
            clouds.publish(output);
            cloud_forwarded = true;
        }
    }
};

PlannerTopics::PlannerTopics(const Topics& parent) : impl_(std::make_unique<Impl>(parent)) {}
PlannerTopics::~PlannerTopics() = default;

Topics& PlannerTopics::topics() { return impl_->topics; }

void PlannerTopics::start(std::function<void(const PlannerCommand&)> command,
                          std::function<std::string()> frame,
                          std::function<void(const std::string&, const std::string&)> warn) {
    auto& io = *impl_;
    io.odom_forwarded = io.cloud_forwarded = false;
    io.commands = io.topics.subscribe<maxt_pkg::PositionCommand>("/position_cmd", 1,
        [command = std::move(command)](const maxt_pkg::PositionCommand::ConstPtr& msg) {
            PlannerCommand input;
            input.sample.position = {msg->position.x, msg->position.y, msg->position.z};
            input.sample.velocity = {msg->velocity.x, msg->velocity.y, msg->velocity.z};
            input.sample.acceleration = {msg->acceleration.x, msg->acceleration.y, msg->acceleration.z};
            input.frame_id = msg->header.frame_id;
            input.stamp = msg->header.stamp;
            input.sequence = msg->header.seq;
            input.trajectory_id = msg->trajectory_id;
            input.trajectory_flag = msg->trajectory_flag;
            input.ready = msg->trajectory_flag == msg->TRAJECTORY_STATUS_READY;
            input.yaw = msg->yaw;
            input.yaw_dot = msg->yaw_dot;
            command(input);
        });
    io.lidar = io.topics.subscribe<sensor_msgs::PointCloud>("/lidar/points", 1,
        [this, frame = std::move(frame), warn = std::move(warn)](const sensor_msgs::PointCloud::ConstPtr& msg) {
            impl_->forwardCloud(*msg, frame(), warn);
        });
    io.mavros_odom = io.topics.subscribe("/mavros/local_position/odom", 1,
                                        &Impl::forwardOdometry, impl_.get());
}

bool PlannerTopics::ready() const {
    return impl_->odom_forwarded && impl_->cloud_forwarded &&
           impl_->goals.subscriberCount() && impl_->commands.publisherCount();
}

void PlannerTopics::publishGoal(const Eigen::Vector3d& position, const std::string& frame,
                                time::Time stamp) {
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = frame;
    goal.header.stamp = stamp;
    goal.pose.position.x = position.x();
    goal.pose.position.y = position.y();
    goal.pose.position.z = position.z();
    goal.pose.orientation.w = 1;
    impl_->goals.publish(goal);
}

void PlannerTopics::poll() { impl_->queue.poll(); }

void PlannerTopics::stop() {
    impl_->commands.shutdown();
    impl_->lidar.shutdown();
    impl_->mavros_odom.shutdown();
    impl_->queue.clear();
}

} // namespace mavkit
