#include <maxt_pkg/adaptor_r1/planner_debug.hpp>
#include <mavros_msgs/PositionTarget.h>

namespace maxt::adaptor_r1 {

mavkit::Publisher advertisePlannerDebug(mavkit::Topics& topics) {
    return topics.advertise<mavros_msgs::PositionTarget>("diff_planner/setpoint", 1);
}

void publishPlannerDebug(const mavkit::Publisher& publisher,
                         const maxt_pkg::PositionCommand& command,
                         const std::string& frame_id) {
    if (!publisher.subscriberCount()) return;
    mavros_msgs::PositionTarget target;
    target.header = command.header;
    // 规划器标记为 world，实际使用输入里程计的坐标系。
    target.header.frame_id = frame_id;
    target.coordinate_frame = target.FRAME_LOCAL_NED;
    target.position = command.position;
    target.velocity = command.velocity;
    target.acceleration_or_force = command.acceleration;
    target.yaw = command.yaw;
    target.yaw_rate = command.yaw_dot;
    publisher.publish(target);
}

} // namespace maxt::adaptor_r1
