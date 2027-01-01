#include <navigation_executor/navigation_executor.hpp>
#include <gtest/gtest.h>
#include <map>

namespace maxt {
namespace {
using Mode = NavigationSetpoint::Mode;
using Vec = Eigen::Vector3d;
const NavigationState origin{Vec::Zero(), Vec::Zero(), 0};
const NavigationGoal target{Vec::UnitX(), std::nullopt};

TEST(Navigation, IdleHoldReset) {
    NavigationExecutor nav;
    EXPECT_FALSE(nav.tick(origin, 0));
    EXPECT_EQ(nav.Status(), NavStatus::WAITING);
    nav.Hold();
    nav.tick(origin, 1);
    NavigationState moved{Vec::Ones(), Vec::Zero(), 1};
    auto out = nav.tick(moved, 2);
    ASSERT_TRUE(out);
    EXPECT_EQ(out->position, origin.position);
    EXPECT_EQ(out->yaw, 0);
    nav.Hold(target);
    EXPECT_EQ(nav.tick(origin, 3)->position, target.position);
    nav.Reset();
    EXPECT_FALSE(nav.tick(origin, 4));
}

TEST(Navigation, TrackAlignReachAndHold) {
    NavigationExecutor nav;
    ASSERT_TRUE(nav.StartTarget(target));
    auto out = nav.tick(origin, 10);
    ASSERT_TRUE(out);
    EXPECT_EQ(out->mode, Mode::TRAJECTORY);
    EXPECT_EQ(out->position, origin.position);
    out = nav.tick(origin, 11);
    EXPECT_GT(out->position.x(), 0);
    EXPECT_LT(out->position.x(), 1);
    EXPECT_GT(out->velocity.x(), 0);
    EXPECT_FALSE(out->yaw);
    out = nav.tick(origin, 12.1);
    EXPECT_EQ(out->mode, Mode::VELOCITY);
    EXPECT_EQ(nav.Status(), NavStatus::ALIGNING);
    EXPECT_DOUBLE_EQ(out->velocity.x(), 1);
    EXPECT_GT(nav.tick(origin, 12.2)->velocity.x(), 1);
    NavigationState arrived{target.position, Vec::UnitX(), 0};
    nav.tick(arrived, 12.3);
    EXPECT_EQ(nav.Status(), NavStatus::ALIGNING);
    arrived.velocity.setZero();
    out = nav.tick(arrived, 12.4);
    EXPECT_EQ(out->mode, Mode::POSITION);
    EXPECT_EQ(nav.Status(), NavStatus::REACHED);
    EXPECT_EQ(nav.tick(origin, 100)->position, target.position);
}

TEST(Navigation, YawWrapAndSpeedLimit) {
    NavigationExecutor nav;
    nav.StartTarget({Vec::Zero(), 3.14});
    nav.tick(origin, 0);
    nav.tick(origin, 1);
    EXPECT_EQ(nav.Status(), NavStatus::ALIGNING);
    NavigationState state{Vec::Constant(20), Vec::Zero(), -3.14};
    EXPECT_NEAR(nav.tick(state, 1.1)->velocity.norm(), 6, 1e-9);
    state.position.setZero();
    nav.tick(state, 1.2);
    EXPECT_EQ(nav.Status(), NavStatus::REACHED);
}

TEST(Navigation, BrakingRequiresContinuousLowSpeed) {
    NavigationExecutor nav;
    nav.StartTarget(target);
    nav.tick(origin, 0);
    nav.Cancel();
    NavigationState moving{Vec::Zero(), Vec::UnitX(), 0};
    EXPECT_EQ(nav.tick(moving, 1)->velocity, moving.velocity);
    nav.Cancel();
    EXPECT_FALSE(nav.StartTarget(target));
    EXPECT_FALSE(nav.Hold());
    auto mid = nav.tick(moving, 1.75);
    EXPECT_NEAR(mid->velocity.x(), 0.5, 1e-9);
    EXPECT_NEAR(mid->acceleration.x(), -1, 1e-9);
    nav.tick(origin, 2.5);
    nav.tick(moving, 2.8);
    nav.tick(origin, 3);
    nav.tick(origin, 3.2);
    EXPECT_EQ(nav.Status(), NavStatus::CANCELED);
    EXPECT_EQ(nav.tick(origin, 3.5)->mode, Mode::POSITION);
    EXPECT_EQ(nav.Status(), NavStatus::STOPPED);
    EXPECT_TRUE(nav.StartTarget(target));
}

TEST(Navigation, TimeoutRemainsFailureAfterStop) {
    for (auto reason : {NavStatus::CURVE_TIMEOUT, NavStatus::NAV_TIMEOUT,
                        NavStatus::ALIGNING_TIMEOUT}) {
        NavigationConfig c;
        if (reason == NavStatus::CURVE_TIMEOUT) c.curve_timeout = 1;
        if (reason == NavStatus::NAV_TIMEOUT) c.nav_timeout = 1;
        NavigationExecutor nav(c);
        nav.StartTarget(target);
        nav.tick(origin, 0);
        nav.tick(origin, 1);
        nav.tick(origin, 3);
        nav.tick(origin, 6);
        EXPECT_EQ(nav.Status(), reason);
        nav.tick(origin, 8);
        EXPECT_EQ(nav.tick(origin, 9)->mode, Mode::POSITION);
        EXPECT_EQ(nav.Status(), reason);
    }
}

TEST(Navigation, StaleVelocityCannotConfirmArrivalOrStop) {
    NavigationExecutor nav;
    NavigationState stale = origin;
    stale.velocity_fresh = false;
    nav.StartTarget({Vec::Zero(), std::nullopt});
    nav.tick(origin, 0);
    nav.tick(stale, 1);
    EXPECT_EQ(nav.Status(), NavStatus::ALIGNING);
    nav.Cancel();
    nav.tick(origin, 2);
    nav.tick(stale, 3);
    nav.tick(stale, 4);
    EXPECT_EQ(nav.Status(), NavStatus::CANCELED);
    nav.tick(origin, 5);
    nav.tick(origin, 6);
    EXPECT_EQ(nav.Status(), NavStatus::STOPPED);
}

TEST(Navigation, InvalidGoalFails) {
    NavigationExecutor nav;
    EXPECT_FALSE(nav.StartTarget({Vec::Zero(), NAN}));
    EXPECT_EQ(nav.Status(), NavStatus::FAILED);
}

TEST(Navigation, LoadSharedParameters) {
    struct Params {
        std::map<std::string, double> values;
        double param(const std::string& key, double fallback) const {
            return values.count(key) ? values.at(key) : fallback;
        }
    };
    Params params{{{"nav/hold_timeout", 4}, {"nav/v_max", 2}}};
    EXPECT_EQ(loadNavigationConfig(params).aligning_timeout, 4);
    params.values["nav/aligning_timeout"] = 5;
    auto config = loadNavigationConfig(params);
    EXPECT_EQ(config.aligning_timeout, 5);
    EXPECT_EQ(config.v_max, 2);
}
}  // namespace
}  // namespace maxt
