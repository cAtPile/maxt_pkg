#pragma once

#include <mavkit/mav_types.hpp>
#include <mavkit/topics.hpp>
#include <array>
#include <functional>
#include <memory>
#include <vector>

namespace mavkit::mission {

using Path = std::vector<std::array<double, 2>>;
Publisher advertisePath(Topics& topics);
void publishPath(const Publisher& publisher, const Path& points);

struct ScanPoint {
    std::string id;
    double x, y;
    std::uint64_t count;
};

Publisher advertiseScans(Topics& topics);
void publishScans(const Publisher& publisher, const PoseSample& pose,
                  const std::vector<ScanPoint>& points);
Publisher advertiseTrigger(Topics& topics);
void publishTrigger(const Publisher& publisher, bool enabled);
Subscription subscribeContent(Topics& topics, std::uint32_t depth,
                              std::function<void(const std::string&)> callback);

struct LocalPosition {
    std::string frame_id;
    double x{0}, y{0}, z{0};
    std::uint64_t stamp_ns{0};
    std::uint32_t sequence{0};
};

Publisher advertiseServo(Topics& topics);
void publishSimulated(const Publisher& publisher, const std::string& id,
                      double longitude, double latitude, const LocalPosition& position);

// 保留 GPS 原始消息（包括状态和协方差），只向节点返回发送结果。
class GeoPublisher {
public:
    enum class Status { Sent, MissingFix, MissingPose };
    explicit GeoPublisher(Topics& topics);
    ~GeoPublisher();
    Status publish(const std::string& id, double max_age, GlobalPose& sent) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace mavkit::mission
