#include <mavkit/guidance_client.hpp>
#include <mavkit/action_client.hpp>
#include <maxt_pkg/GuidanceAction.h>
#include <utility>

namespace mavkit {

struct GuidanceClient::Impl {
    explicit Impl(const std::string& name) : client(name, false) {}
    ActionClient<maxt_pkg::GuidanceAction> client;
};

GuidanceClient::GuidanceClient(const std::string& name)
    : impl_(std::make_unique<Impl>(name)) {}

GuidanceClient::~GuidanceClient() = default;

bool GuidanceClient::isServerConnected() const {
    return impl_->client.isServerConnected();
}

void GuidanceClient::sendGoal(const GuidanceGoal& goal, FeedbackCallback feedback) {
    maxt_pkg::GuidanceGoal message;
    message.target_id = goal.target_id;
    // 回调按目标持有，避免旧目标的反馈写入新目标的快照。
    impl_->client.sendGoal(message,
        [feedback = std::move(feedback)](const maxt_pkg::GuidanceFeedbackConstPtr& msg) {
            if (feedback) {
                feedback({msg->target_visible != 0, msg->error_u, msg->error_v});
            }
        });
}

void GuidanceClient::cancelGoal() {
    impl_->client.cancelGoal();
}

GuidanceClient::State GuidanceClient::getState() const {
    const auto state = impl_->client.getState();
    return {state.isDone(), state.succeeded(), state.toString()};
}

std::optional<std::string> GuidanceClient::resultMessage() const {
    const auto result = impl_->client.getResult();
    if (!result) {
        return std::nullopt;
    }
    return result->message;
}

} // namespace mavkit
