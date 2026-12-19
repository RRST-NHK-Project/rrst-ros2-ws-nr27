#include <gtest/gtest.h>

#include <cmath>

#include "tr_dokusute/jerk_limited_filter.hpp"

namespace tr_dokusute {
namespace {

constexpr float kDt = 0.02f;  // tr_motion_profile の周期 [s]
const Vec3f kAccelMax{1.5f, 1.5f, 3.0f};
constexpr float kJerkNorm = 5.0f;

float NormalizedNorm(const Vec3f& v) {
  float sum = 0.0f;
  for (std::size_t i = 0; i < 3; ++i) {
    const float n = v[i] / kAccelMax[i];
    sum += n * n;
  }
  return std::sqrt(sum);
}

// 斜めに走る → 止まって旋回 → 止まる、の目標 (golden と同じ並び)
Vec3f Target(int k) {
  if (k < 60) return {0.5f, 0.3f, 0.0f};
  if (k < 120) return {0.0f, 0.0f, 1.0f};
  return {0.0f, 0.0f, 0.0f};
}

struct Golden {
  int step;
  Vec3f velocity;
  Vec3f accel;
};

// Python 版 (tools/swerve_stack/motion_profile.py の VectorJerkLimitedFilter、
// double) で同じ目標を流した値。
const Golden kGolden[] = {
    {0, {0.0025725f, 0.0015435f, 0.0f}, {0.1286239f, 0.0771744f, 0.0f}},
    {5, {0.0540221f, 0.0324132f, 0.0f}, {0.7717436f, 0.4630462f, 0.0f}},
    {20, {0.4190510f, 0.2514306f, 0.0f}, {1.0867277f, 0.6520366f, 0.0f}},
    {40, {0.5f, 0.3f, 0.0f}, {0.0f, 0.0f, 0.0f}},
    {60,
     {0.4980472f, 0.2988283f, 0.0039057f},
     {-0.0976417f, -0.0585850f, 0.1952834f}},
    {80,
     {0.1777824f, 0.1066695f, 0.6444351f},
     {-0.9764168f, -0.5858501f, 1.9528337f}},
    {119, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}},
    {140, {0.0f, 0.0f, 0.0796723f}, {0.0f, 0.0f, -1.7032769f}},
    {199, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}},
};

TEST(VectorJerkLimitedFilter, MatchesPythonReference) {
  VectorJerkLimitedFilter filter;
  ASSERT_TRUE(filter.Configure(kAccelMax, kJerkNorm));
  std::size_t next = 0;
  for (int k = 0; k < 200 && next < std::size(kGolden); ++k) {
    filter.Update(Target(k), kDt);
    if (k != kGolden[next].step) continue;
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_NEAR(filter.velocity()[i], kGolden[next].velocity[i], 1e-4f)
          << "step " << k << " axis " << i;
      EXPECT_NEAR(filter.accel()[i], kGolden[next].accel[i], 1e-4f)
          << "step " << k << " axis " << i;
    }
    ++next;
  }
  EXPECT_EQ(next, std::size(kGolden));
}

TEST(VectorJerkLimitedFilter, KeepsAccelAndJerkWithinLimits) {
  VectorJerkLimitedFilter filter;
  ASSERT_TRUE(filter.Configure(kAccelMax, kJerkNorm));
  Vec3f prev_accel{};
  for (int k = 0; k < 200; ++k) {
    filter.Update(Target(k), kDt);
    const Vec3f a = filter.accel();
    EXPECT_LE(NormalizedNorm(a), 1.0f + 1e-5f) << "step " << k;
    Vec3f da{};
    for (std::size_t i = 0; i < 3; ++i) da[i] = a[i] - prev_accel[i];
    // 目標に揃える (snap) 1 周期だけは加速度を 0 に落とすので除く。
    // その時の |a| は J_n dt 未満なので、変化も J_n dt 未満に収まる。
    EXPECT_LE(NormalizedNorm(da), kJerkNorm * kDt + 1e-5f) << "step " << k;
    prev_accel = a;
  }
}

TEST(VectorJerkLimitedFilter, KeepsDirectionWhenStartingDiagonally) {
  // 止まった所から斜めに走り出すと、途中も vx : vy = 5 : 3 のまま (曲がらない)
  VectorJerkLimitedFilter filter;
  ASSERT_TRUE(filter.Configure(kAccelMax, kJerkNorm));
  for (int k = 0; k < 60; ++k) {
    filter.Update({0.5f, 0.3f, 0.0f}, kDt);
    const Vec3f v = filter.velocity();
    EXPECT_NEAR(v[0] * 0.3f, v[1] * 0.5f, 1e-6f) << "step " << k;
    EXPECT_FLOAT_EQ(v[2], 0.0f);
  }
}

TEST(VectorJerkLimitedFilter, StopsWithinScurveTime) {
  // 0.5 m/s から 0 へ。A = 1.5、J = A J_n = 7.5 なので
  // dv = 0.5 >= A^2/J = 0.3 で、かかる時間は dv/A + A/J = 0.533 s。
  VectorJerkLimitedFilter filter;
  ASSERT_TRUE(filter.Configure(kAccelMax, kJerkNorm));
  for (int k = 0; k < 100; ++k) filter.Update({0.5f, 0.0f, 0.0f}, kDt);
  ASSERT_FLOAT_EQ(filter.velocity()[0], 0.5f);
  int steps = 0;
  while (filter.velocity()[0] != 0.0f && steps < 100) {
    filter.Update({0.0f, 0.0f, 0.0f}, kDt);
    ++steps;
  }
  EXPECT_NEAR(steps * kDt, 0.5333f, 2.0f * kDt);
}

TEST(VectorJerkLimitedFilter, OvershootIsOnlyJerkTimesDtSquared) {
  // 合意した式 (docs/scurve_prompt.md の §3.4 の追記) は、離散化のせいで
  // 目標を 0.11 J dt^2 ほど行き過ぎてから、揃える処理で目標に止まる。
  // 0.5 m/s から止めると、後ろ向きになるのは J dt^2 の大きさ (0.3 mm/s) まで。
  VectorJerkLimitedFilter filter;
  ASSERT_TRUE(filter.Configure(kAccelMax, kJerkNorm));
  for (int k = 0; k < 100; ++k) filter.Update({0.5f, 0.0f, 0.0f}, kDt);
  const float jerk = kAccelMax[0] * kJerkNorm;  // [m/s^3]
  const float bound = 0.15f * jerk * kDt * kDt;
  for (int k = 0; k < 100; ++k) {
    filter.Update({0.0f, 0.0f, 0.0f}, kDt);
    EXPECT_GE(filter.velocity()[0], -bound) << "step " << k;
  }
  EXPECT_FLOAT_EQ(filter.velocity()[0], 0.0f);
}

TEST(VectorJerkLimitedFilter, RejectsNonPositiveLimits) {
  VectorJerkLimitedFilter filter;
  EXPECT_FALSE(filter.Configure({1.5f, 0.0f, 3.0f}, kJerkNorm));
  EXPECT_FALSE(filter.Configure(kAccelMax, 0.0f));
  EXPECT_FALSE(filter.Configure(kAccelMax, std::nanf("")));
  EXPECT_TRUE(filter.Configure(kAccelMax, kJerkNorm));
}

TEST(VectorJerkLimitedFilter, ResetReturnsToRest) {
  VectorJerkLimitedFilter filter;
  ASSERT_TRUE(filter.Configure(kAccelMax, kJerkNorm));
  for (int k = 0; k < 10; ++k) filter.Update({0.5f, 0.0f, 0.0f}, kDt);
  filter.Reset();
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(filter.velocity()[i], 0.0f);
    EXPECT_FLOAT_EQ(filter.accel()[i], 0.0f);
  }
}

}  // namespace
}  // namespace tr_dokusute
