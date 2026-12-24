#pragma once

#include <actionlib/client/simple_action_client.h>
#include <mavkit/time.hpp>
#include <string>

namespace mavkit {

// 单目标客户端，默认由调用方已有的回调线程处理反馈。
template<class Action>
class ActionClient {
    using Backend = actionlib::SimpleActionClient<Action>;

public:
    using Goal = typename Action::_action_goal_type::_goal_type;
    using FeedbackCallback = typename Backend::SimpleFeedbackCallback;

    // 一次查询的快照，避免多次判断期间目标状态变化。
    class State {
    public:
        explicit State(const actionlib::SimpleClientGoalState& state) : state_(state) {}

        bool isDone() const { return state_.isDone(); }
        bool succeeded() const {
            return state_ == actionlib::SimpleClientGoalState::SUCCEEDED;
        }
        std::string toString() const { return state_.toString(); }

    private:
        actionlib::SimpleClientGoalState state_;
    };

    explicit ActionClient(const std::string& name, bool spin_thread = false)
        : client_(name, spin_thread) {}

    bool isServerConnected() const { return client_.isServerConnected(); }

    bool waitForServer(const time::Duration& timeout) const {
        return client_.waitForServer(timeout);
    }

    void sendGoal(const Goal& goal, const FeedbackCallback& feedback = {}) {
        client_.sendGoal(goal, {}, {}, feedback);
    }

    void cancelGoal() { client_.cancelGoal(); }
    State getState() const { return State(client_.getState()); }
    auto getResult() const { return client_.getResult(); }

private:
    Backend client_;
};

} // namespace mavkit
