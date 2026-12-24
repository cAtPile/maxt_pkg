#pragma once

#include <mavkit/planner_topics.hpp>

namespace maxt::adaptor_r1 {

mavkit::Publisher advertisePlannerDebug(mavkit::Topics& topics);
void publishPlannerDebug(const mavkit::Publisher& publisher,
                         const mavkit::PlannerCommand& command,
                         const std::string& frame_id);

} // namespace maxt::adaptor_r1
