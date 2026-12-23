#include "../src/local_targets.hpp"
#include <gtest/gtest.h>

namespace mavkit::local_targets {
TEST(LocalTargets, ControlMatrix) {
    const CurveState s{{1,2,3}, {4,5,6}, {7,8,9}};
    const auto h = hover(s.position, 0.5);
    const auto v = vertical({1,2}, -6, 0.5);
    const auto g = guidance(3, {4,5}, 0.5);
    const auto r = heading(s.position, 0.5, -0.25);
    const auto a = trajectory(s, 0.5, 0.0);
    const auto q = trajectory(s, 0.5, std::nullopt);
    const auto l = precisionLanding(s.velocity);
    // MAVLink 位顺序从低到高为位置、速度、加速度、力标志、Yaw、YawRate。
    EXPECT_EQ(h.type_mask, 0b100111111000);
    EXPECT_EQ(v.type_mask, 0b100111011100);
    EXPECT_EQ(g.type_mask, 0b100111100011);
    EXPECT_EQ(r.type_mask, 0b000111111000);
    EXPECT_EQ(a.type_mask, 0);
    EXPECT_EQ(q.type_mask, Target::IGNORE_YAW_RATE);
    EXPECT_EQ(l.type_mask, 0b110111000111);
    for (const auto* t : {&h,&v,&g,&r,&a,&q,&l}) {
        EXPECT_TRUE(valid(*t));
        EXPECT_EQ(t->coordinate_frame, Target::FRAME_LOCAL_NED);
        EXPECT_EQ(t->yaw, t == &l ? 0 : 0.5);
    }
    EXPECT_EQ(h.position.z, 3);
    EXPECT_EQ(v.position.y, 2);
    EXPECT_EQ(v.velocity.z, -6);
    EXPECT_EQ(g.position.z, 3);
    EXPECT_EQ(g.velocity.x, 4);
    EXPECT_EQ(g.velocity.y, 5);
    EXPECT_EQ(r.yaw_rate, -0.25);
    EXPECT_EQ(a.acceleration_or_force.z, 9);
    EXPECT_EQ(q.velocity.y, 5);
    EXPECT_EQ(l.velocity.z, 6);
}

TEST(LocalTargets, InvalidInputs) {
    EXPECT_FALSE(valid(hover({NAN,0,0}, 0)));
    EXPECT_FALSE(valid(heading({0,0,0}, 0, INFINITY)));
    EXPECT_FALSE(valid(vertical({0,0}, 0, 1e100)));
}
} // namespace mavkit::local_targets

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
