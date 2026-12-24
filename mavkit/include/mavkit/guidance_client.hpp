#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mavkit {

struct GuidanceGoal {
    std::string target_id;
};

struct GuidanceFeedback {
    bool target_visible{false};
    float error_u{0};
    float error_v{0};
};

// 一次查询返回同一目标状态的判断结果和描述。
class GuidanceClient {
public:
    struct State {
        bool done;
        bool succeeded;
        std::string description;
    };

    using FeedbackCallback = std::function<void(const GuidanceFeedback&)>;

    explicit GuidanceClient(const std::string& name);
    ~GuidanceClient();

    bool isServerConnected() const;
    void sendGoal(const GuidanceGoal& goal, FeedbackCallback feedback);
    void cancelGoal();
    State getState() const;
    std::optional<std::string> resultMessage() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace mavkit
