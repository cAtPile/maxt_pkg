#include <mavkit/navigation_executor.hpp>
#include <gtest/gtest.h>
#include <limits>

namespace mavkit {
namespace {
using Status = NavigationStatus;
const NavigationGoal goal{{1, 2, 3}, 0.1, 10, 3};
const Eigen::Vector3d away = Eigen::Vector3d::Zero();

TEST(Navigation, WaitingDoesNotConsumeTimeout) {
    NavigationExecutor nav;
    const auto id = nav.start(goal);
    ASSERT_NE(id, 0u);
    nav.update(ros::Time(100), 2, away);
    EXPECT_EQ(nav.status(id), Status::WaitingForStop);
    nav.beginTracking(ros::Time(100));
    nav.update(ros::Time(101), 2, goal.target);
    EXPECT_EQ(nav.status(id), Status::Tracking);
    nav.update(ros::Time(102), 2, goal.target);
    EXPECT_EQ(nav.status(id), Status::Reached);
}

TEST(Navigation, AlignmentUsesThreeDimensionalError) {
    NavigationExecutor nav;
    const auto id = nav.start(goal);
    nav.beginTracking(ros::Time(1));
    nav.update(ros::Time(3), 2, {1, 2, 3.2});
    EXPECT_EQ(nav.status(id), Status::Aligning);
    nav.update(ros::Time(4), 2, {1, 2, 3.05});
    EXPECT_EQ(nav.status(id), Status::Reached);
    EXPECT_FALSE(nav.cancel(id));
}

TEST(Navigation, AlignmentTimeoutIsDistinctAndTerminal) {
    NavigationExecutor nav;
    const auto id = nav.start(goal);
    nav.beginTracking(ros::Time(1));
    nav.update(ros::Time(3), 2, away);
    nav.update(ros::Time(6), 2, away);
    EXPECT_EQ(nav.status(id), Status::Aligning);
    nav.update(ros::Time(7), 2, away);
    nav.update(ros::Time(15), 2, goal.target);
    EXPECT_EQ(nav.status(id), Status::HoldTimedOut);
}

TEST(Navigation, OverallTimeoutTakesPriority) {
    NavigationExecutor nav;
    const auto id = nav.start(goal);
    nav.beginTracking(ros::Time(1));
    nav.update(ros::Time(9), 8, away);
    nav.update(ros::Time(13), 8, goal.target);
    EXPECT_EQ(nav.status(id), Status::TimedOut);
}

TEST(Navigation, OnlyCurrentGoalCanCancel) {
    NavigationExecutor nav;
    const auto old = nav.start(goal);
    nav.beginTracking(ros::Time(1));
    const auto id = nav.start(goal);
    EXPECT_EQ(nav.status(old), Status::Canceled);
    EXPECT_FALSE(nav.cancel(old));
    EXPECT_TRUE(nav.cancel(id));
    nav.beginTracking(ros::Time(3));
    EXPECT_EQ(nav.status(id), Status::Canceled);
    const auto next = nav.start(goal);
    nav.beginTracking(ros::Time(4));
    nav.interrupt();
    nav.update(ros::Time(7), 2, goal.target);
    EXPECT_EQ(nav.status(next), Status::Canceled);
}

TEST(Navigation, InvalidRequestPreservesActiveGoal) {
    NavigationExecutor nav;
    const auto id = nav.start(goal);
    auto invalid = goal;
    invalid.target.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(nav.start(invalid), 0u);
    EXPECT_EQ(nav.status(id), Status::WaitingForStop);
}
} // namespace
} // namespace mavkit

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
