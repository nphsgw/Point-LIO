#include <gtest/gtest.h>

#include <array>
#include <climits>
#include <cstddef>
#include <cstdint>

#include "ivox/eigen_types.h"

namespace {

// BL-018: preserve the original two's-complement hash, including sign extension
// before the size_t modulo. Check both a reference using the implementation's
// formula and fixed values from the original code below.
TEST(IvoxHashUb, ThreeDimensions) {
    const std::array<std::array<int, 3>, 16> inputs{{
        {{30, 0, 0}}, {{39, 0, 0}}, {{0, 0, 45}}, {{0, 5000, 0}},
        {{-30, 0, 0}}, {{0, -5000, 0}}, {{0, 0, -45}},
        {{INT_MIN, 0, 0}}, {{0, INT_MIN, 0}}, {{0, 0, INT_MIN}},
        {{INT_MAX, 0, 0}}, {{0, INT_MAX, 0}}, {{0, 0, INT_MAX}},
        {{0, 0, 0}}, {{1, -2, 3}}, {{INT_MIN, INT_MAX, -45}},
    }};
    std::size_t checked = 0;
    for (const auto& input : inputs) {
        const std::uint32_t bits =
            (std::uint32_t(input[0]) * std::uint32_t(73856093)) ^
            (std::uint32_t(input[1]) * std::uint32_t(471943)) ^
            (std::uint32_t(input[2]) * std::uint32_t(83492791));
        const std::size_t expected = std::size_t(std::int32_t(bits)) % 10000000;
        const Vec3i key(input[0], input[1], input[2]);
        EXPECT_EQ(expected, faster_lio::hash_vec<3>{}(key)) << key.transpose();
        ++checked;
    }
    EXPECT_EQ(16u, checked);
}

TEST(IvoxHashUb, TwoDimensions) {
    const std::array<std::array<int, 2>, 12> inputs{{
        {{30, 0}}, {{39, 0}}, {{0, 5000}}, {{-30, 0}}, {{0, -5000}},
        {{INT_MIN, 0}}, {{0, INT_MIN}}, {{INT_MAX, 0}}, {{0, INT_MAX}},
        {{0, 0}}, {{1, -2}}, {{INT_MIN, INT_MAX}},
    }};
    std::size_t checked = 0;
    for (const auto& input : inputs) {
        const std::uint32_t bits =
            (std::uint32_t(input[0]) * std::uint32_t(73856093)) ^
            (std::uint32_t(input[1]) * std::uint32_t(471943));
        const std::size_t expected = std::size_t(std::int32_t(bits)) % 10000000;
        const Vec2i key(input[0], input[1]);
        EXPECT_EQ(expected, faster_lio::hash_vec<2>{}(key)) << key.transpose();
        ++checked;
    }
    EXPECT_EQ(12u, checked);
}

TEST(IvoxHashUb, MatchesOriginalWrappedValues) {
    // Values supplied by the review: the original signed-int expression built
    // with -fwrapv, also cross-checked with an independent Python calculation.
    struct Case3 {
        std::array<int, 3> input;
        std::size_t expected;
    };
    const std::array<Case3, 5> cases3{{
        {{{30, 0, 0}}, 267110u},
        {{{-30, 0, 0}}, 9284506u},
        {{{1, -2, 3}}, 3035402u},
        {{{39, 0, 0}}, 4971947u},
        {{{0, 0, 45}}, 1759915u},
    }};
    std::size_t checked = 0;
    for (const auto& test : cases3) {
        const Vec3i key(test.input[0], test.input[1], test.input[2]);
        EXPECT_EQ(test.expected, faster_lio::hash_vec<3>{}(key)) << key.transpose();
        ++checked;
    }
    EXPECT_EQ(5252296u, faster_lio::hash_vec<2>{}(Vec2i(0, -5000)));
    ++checked;
    EXPECT_EQ(6u, checked);
}

}  // namespace
