#pragma once

#include <maxt_pkg/PositionCommand.h>
#include <mavkit/topics.hpp>

namespace maxt::adaptor_r1 {

mavkit::Publisher advertisePlannerDebug(mavkit::Topics& topics);
void publishPlannerDebug(const mavkit::Publisher& publisher,
                         const maxt_pkg::PositionCommand& command,
                         const std::string& frame_id);

} // namespace maxt::adaptor_r1
