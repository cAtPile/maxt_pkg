#pragma once

#include <maxt_pkg/PositionCommand.h>
#include <ros/ros.h>

namespace maxt::adaptor_r1 {

ros::Publisher advertisePlannerDebug(ros::NodeHandle& nh);
void publishPlannerDebug(const ros::Publisher& publisher,
                         const maxt_pkg::PositionCommand& command,
                         const std::string& frame_id);

} // namespace maxt::adaptor_r1
