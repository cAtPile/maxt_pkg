#pragma once

#include <mavkit/maxt_mav.hpp>
#include <mavkit/time.hpp>
#include <mavkit/topics.hpp>
#include <functional>
#include <memory>

namespace mavkit {

struct PlannerCommand {
    CurveState sample;
    std::string frame_id;
    time::Time stamp;
    std::uint32_t sequence, trajectory_id;
    std::uint8_t trajectory_flag;
    bool ready;
    double yaw, yaw_dot;
};

// 每个避障节点独占一个队列，在 tick 内依序转发传感器数据和处理指令。
class PlannerTopics {
public:
    explicit PlannerTopics(const Topics& parent);
    ~PlannerTopics();
    // 调试发布器须沿用规划器的命名空间和重映射。
    Topics& topics();
    void start(std::function<void(const PlannerCommand&)> command,
               std::function<std::string()> frame,
               std::function<void(const std::string&, const std::string&)> warn);
    bool ready() const;
    void publishGoal(const Eigen::Vector3d& position, const std::string& frame,
                     time::Time stamp);
    void poll();
    void stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace mavkit
