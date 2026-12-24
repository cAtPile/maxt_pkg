#include <mavkit/mission_topics.hpp>
#include <mavkit/time.hpp>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <maxt_pkg/QrScanSnapshot.h>
#include <maxt_pkg/QrServoResult.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <cmath>
#include <limits>
#include <mutex>

namespace mavkit::mission {

Publisher advertisePath(Topics& topics) {
    return topics.advertise<geometry_msgs::PoseArray>("/mission_table/path", 1, true);
}

void publishPath(const Publisher& publisher, const Path& points) {
    geometry_msgs::PoseArray path;
    path.header.stamp = time::now();
    path.poses.reserve(points.size());
    for (const auto& point : points) {
        geometry_msgs::Pose pose;
        pose.position.x = point[0];
        pose.position.y = point[1];
        pose.orientation.w = 1.0;
        path.poses.push_back(pose);
    }
    publisher.publish(path);
}

Publisher advertiseScans(Topics& topics) {
    return topics.advertise<maxt_pkg::QrScanSnapshot>("/mission_table/qr_scan_records", 1, true);
}

void publishScans(const Publisher& publisher, const PoseSample& pose,
                  const std::vector<ScanPoint>& points) {
    maxt_pkg::QrScanSnapshot snapshot;
    snapshot.header.seq = pose.sequence;
    snapshot.header.stamp.fromNSec(pose.stamp_ns);
    snapshot.header.frame_id = pose.frame_id;
    snapshot.points.reserve(points.size());
    for (const auto& point : points) {
        snapshot.points.emplace_back();
        auto& output = snapshot.points.back();
        output.id = point.id;
        output.x = point.x;
        output.y = point.y;
        output.count = point.count;
    }
    publisher.publish(snapshot);
}

Publisher advertiseTrigger(Topics& topics) {
    return topics.advertise<std_msgs::Bool>("/qr_center/trigger", 1, true);
}

void publishTrigger(const Publisher& publisher, bool enabled) {
    std_msgs::Bool command;
    command.data = enabled;
    publisher.publish(command);
}

Subscription subscribeContent(Topics& topics, std::uint32_t depth,
                              std::function<void(const std::string&)> callback) {
    return topics.subscribe<std_msgs::String>("/qr_center/content", depth,
        [callback = std::move(callback)](const std_msgs::String::ConstPtr& msg) {
            callback(msg->data);
        });
}

Publisher advertiseServo(Topics& topics) {
    return topics.advertise<maxt_pkg::QrServoResult>("/QRCode_pose/servo_result", 10);
}

void publishSimulated(const Publisher& publisher, const std::string& id,
                      double longitude, double latitude, const LocalPosition& position) {
    maxt_pkg::QrServoResult result;
    result.qr_id = id;
    result.fix.header.stamp = time::now();
    result.fix.latitude = latitude;
    result.fix.longitude = longitude;
    result.fix.altitude = std::numeric_limits<double>::quiet_NaN();
    auto& local = result.local_position;
    local.header.frame_id = position.frame_id;
    local.header.seq = position.sequence;
    local.header.stamp.fromNSec(position.stamp_ns);
    if (local.header.stamp.isZero()) local.header.stamp = result.fix.header.stamp;
    local.point.x = position.x;
    local.point.y = position.y;
    local.point.z = position.z;
    publisher.publish(result);
}

struct GeoPublisher::Impl {
    std::mutex mutex;
    maxt_pkg::QrServoResult latest;
    time::WallTime pose_received, fix_received;
    bool pose_valid{false}, fix_valid{false};
    Publisher publisher;
    Subscription pose_sub, fix_sub;

    explicit Impl(Topics& topics) : publisher(advertiseServo(topics)) {
        pose_sub = topics.subscribe("/mavros/local_position/pose", 1, &Impl::onPose, this);
        fix_sub = topics.subscribe("/mavros/global_position/global", 1, &Impl::onFix, this);
    }

    void onPose(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto& p = msg->pose.position;
        pose_valid = !msg->header.frame_id.empty() && std::isfinite(p.x) &&
                     std::isfinite(p.y) && std::isfinite(p.z);
        latest.local_position.header = msg->header;
        latest.local_position.point = p;
        pose_received = time::wallNow();
    }

    void onFix(const sensor_msgs::NavSatFix::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex);
        latest.fix = *msg;
        fix_received = time::wallNow();
        fix_valid = msg->status.status >= sensor_msgs::NavSatStatus::STATUS_FIX &&
                    std::isfinite(msg->latitude) && std::isfinite(msg->longitude) &&
                    std::abs(msg->latitude) <= 90.0 && std::abs(msg->longitude) <= 180.0;
    }
};

GeoPublisher::GeoPublisher(Topics& topics) : impl_(std::make_unique<Impl>(topics)) {}
GeoPublisher::~GeoPublisher() = default;

GeoPublisher::Status GeoPublisher::publish(const std::string& id, double max_age,
                                           GlobalPose& sent) const {
    maxt_pkg::QrServoResult result;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        const auto now = time::wallNow();
        if (!impl_->fix_valid || (now - impl_->fix_received).toSec() > max_age)
            return Status::MissingFix;
        if (!impl_->pose_valid || (now - impl_->pose_received).toSec() > max_age)
            return Status::MissingPose;
        result = impl_->latest;
    }
    result.qr_id = id;
    impl_->publisher.publish(result);
    sent = {result.fix.latitude, result.fix.longitude, result.fix.altitude};
    return Status::Sent;
}

} // namespace mavkit::mission
