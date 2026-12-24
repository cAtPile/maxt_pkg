#include <maxt_pkg/adaptor_r1/planner_debug.hpp>
#include <mavros_msgs/PositionTarget.h>

namespace maxt::adaptor_r1 {

mavkit::Publisher advertisePlannerDebug(mavkit::Topics& topics) {
    return topics.advertise<mavros_msgs::PositionTarget>("diff_planner/setpoint", 1);
}

void publishPlannerDebug(const mavkit::Publisher& publisher,
                         const mavkit::PlannerCommand& command,
                         const std::string& frame_id) {
    if (!publisher.subscriberCount()) return;
    mavros_msgs::PositionTarget target;
    target.header.seq = command.sequence;
    target.header.stamp = command.stamp;
    // 规划器标记为 world，实际使用输入里程计的坐标系。
    target.header.frame_id = frame_id;
    target.coordinate_frame = target.FRAME_LOCAL_NED;
    target.position.x = command.sample.position.x();
    target.position.y = command.sample.position.y();
    target.position.z = command.sample.position.z();
    target.velocity.x = command.sample.velocity.x();
    target.velocity.y = command.sample.velocity.y();
    target.velocity.z = command.sample.velocity.z();
    target.acceleration_or_force.x = command.sample.acceleration.x();
    target.acceleration_or_force.y = command.sample.acceleration.y();
    target.acceleration_or_force.z = command.sample.acceleration.z();
    target.yaw = command.yaw;
    target.yaw_rate = command.yaw_dot;
    publisher.publish(target);
}

} // namespace maxt::adaptor_r1
