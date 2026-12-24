#pragma once

#include <ros/callback_queue.h>
#include <ros/node_handle.h>
#include <ros/this_node.h>
#include <cstdint>
#include <string>
#include <utility>

namespace mavkit {

class Publisher {
public:
    Publisher() = default;
    explicit Publisher(ros::Publisher publisher) : publisher_(std::move(publisher)) {}

    template<class Message>
    void publish(const Message& message) const {
        publisher_.publish(message);
    }

    std::uint32_t subscriberCount() const { return publisher_.getNumSubscribers(); }

private:
    ros::Publisher publisher_;
};

class Subscription {
public:
    Subscription() = default;
    explicit Subscription(ros::Subscriber subscriber) : subscriber_(std::move(subscriber)) {}

    std::uint32_t publisherCount() const { return subscriber_.getNumPublishers(); }
    void shutdown() { subscriber_.shutdown(); }

private:
    ros::Subscriber subscriber_;
};

// 需要在 tick 中同步处理消息的节点独占一个队列。
class CallbackQueue {
public:
    void poll() { queue_.callAvailable(); }
    void clear() { queue_.clear(); }

private:
    friend class Topics;
    ros::CallbackQueue queue_;
};

class Topics {
public:
    Topics() = default;
    explicit Topics(const ros::NodeHandle& handle) : handle_(handle) {}

    // 队列须比使用它的 Topics 和订阅存活更久。
    Topics(const Topics& parent, CallbackQueue& queue)
        : handle_(parent.handle_, ros::this_node::getNamespace()) {
        handle_.setCallbackQueue(&queue.queue_);
    }

    template<class Message>
    Publisher advertise(const std::string& topic, std::uint32_t depth, bool latch = false) {
        return Publisher(handle_.advertise<Message>(topic, depth, latch));
    }

    template<class Message, class Callback>
    Subscription subscribe(const std::string& topic, std::uint32_t depth, Callback callback) {
        return Subscription(handle_.subscribe<Message>(topic, depth, std::move(callback)));
    }

    template<class Node, class Argument>
    Subscription subscribe(const std::string& topic, std::uint32_t depth,
                           void (Node::*callback)(Argument), Node* node) {
        return Subscription(handle_.subscribe(topic, depth, callback, node));
    }

private:
    ros::NodeHandle handle_;
};

} // namespace mavkit
