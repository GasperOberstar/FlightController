#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <type_traits>

#include <fc/math/vec3.h>

using fc::Vec3;
using fc::cross;
using fc::dot;
using fc::length;
using fc::lengthSq;
using fc::normalize;

namespace {

constexpr float kTol = 1e-5f;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

const Vec3 X{1.0f, 0.0f, 0.0f};
const Vec3 Y{0.0f, 1.0f, 0.0f};
const Vec3 Z{0.0f, 0.0f, 1.0f};
const Vec3 ZERO{0.0f, 0.0f, 0.0f};

// NaN-safe: a NaN operand makes the comparison false, so the check fails.
bool near(float a, float b, float tol = kTol) { return std::fabs(a - b) <= tol; }

::testing::AssertionResult nearVec(const Vec3& a, const Vec3& b, float tol = kTol) {
    if (near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol))
        return ::testing::AssertionSuccess();
    return ::testing::AssertionFailure()
           << "{" << a.x << "," << a.y << "," << a.z << "} != {"
           << b.x << "," << b.y << "," << b.z << "} (tol " << tol << ")";
}

// Exact comparison: only where float arithmetic is exact (small integers,
// x*0, x*1, x*-1). NaN never compares equal, so NaN output fails.
::testing::AssertionResult exactVec(const Vec3& a, const Vec3& b) {
    if (a.x == b.x && a.y == b.y && a.z == b.z)
        return ::testing::AssertionSuccess();
    return ::testing::AssertionFailure()
           << "{" << a.x << "," << a.y << "," << a.z << "} != {"
           << b.x << "," << b.y << "," << b.z << "} (exact)";
}

}  // namespace

// ---------- layout ----------
static_assert(sizeof(Vec3) == 12);
static_assert(std::is_trivially_copyable_v<Vec3>);
static_assert(std::is_standard_layout_v<Vec3>);

// ---------- + and - ----------
TEST(Vec3AddSub, Basic) {
    const Vec3 a{1, 2, 3}, b{4, 5, 6};
    EXPECT_TRUE(exactVec(a + b, Vec3{5, 7, 9}));
    EXPECT_TRUE(exactVec(b - a, Vec3{3, 3, 3}));
}

TEST(Vec3AddSub, SelfSubtractionIsZero) {
    const Vec3 a{1, 2, 3};
    EXPECT_TRUE(exactVec(a - a, ZERO));
}

TEST(Vec3AddSub, ZeroIsIdentity) {
    const Vec3 a{1, 2, 3};
    EXPECT_TRUE(exactVec(a + ZERO, a));
}

TEST(Vec3AddSub, AdditionIsCommutative) {
    const Vec3 a{1, 2, 3}, b{4, 5, 6};
    EXPECT_TRUE(exactVec(a + b, b + a));
}

TEST(Vec3AddSub, WorksOnConstObjects) {
    // Compiles only if the operators are const-qualified.
    const Vec3 a{1, 2, 3};
    const Vec3 b{4, 5, 6};
    const Vec3 sum = a + b;
    const Vec3 diff = b - a;
    EXPECT_TRUE(exactVec(sum, Vec3{5, 7, 9}));
    EXPECT_TRUE(exactVec(diff, Vec3{3, 3, 3}));
}

// ---------- scalar * ----------
TEST(Vec3ScalarMul, MemberAndFreeFunction) {
    const Vec3 v{1, 2, 3};
    EXPECT_TRUE(exactVec(v * 2.0f, Vec3{2, 4, 6}));
    EXPECT_TRUE(exactVec(2.0f * v, Vec3{2, 4, 6}));
}

TEST(Vec3ScalarMul, SpecialScalars) {
    const Vec3 v{1, 2, 3};
    EXPECT_TRUE(exactVec(v * 0.0f, ZERO));
    EXPECT_TRUE(exactVec(v * 1.0f, v));
    EXPECT_TRUE(exactVec(v * -1.0f, Vec3{-1, -2, -3}));
}

// ---------- cross ----------
TEST(Vec3Cross, RightHandedBasis) {
    EXPECT_TRUE(nearVec(cross(X, Y), Z));
    EXPECT_TRUE(nearVec(cross(Y, Z), X));
    EXPECT_TRUE(nearVec(cross(Z, X), Y));
}

TEST(Vec3Cross, ReversedBasisGivesNegatives) {
    EXPECT_TRUE(nearVec(cross(Y, X), Vec3{0, 0, -1}));
    EXPECT_TRUE(nearVec(cross(Z, Y), Vec3{-1, 0, 0}));
    EXPECT_TRUE(nearVec(cross(X, Z), Vec3{0, -1, 0}));
}

TEST(Vec3Cross, SelfCrossIsZero) {
    const Vec3 a{1, 2, 3};
    EXPECT_TRUE(exactVec(cross(a, a), ZERO));
}

TEST(Vec3Cross, HandComputedValue) {
    // (2*6-3*5, 3*4-1*6, 1*5-2*4)
    EXPECT_TRUE(exactVec(cross(Vec3{1, 2, 3}, Vec3{4, 5, 6}), Vec3{-3, 6, -3}));
}

TEST(Vec3Cross, AntiCommutative) {
    const Vec3 a{1, 2, 3}, b{4, -5, 6};
    EXPECT_TRUE(exactVec(cross(a, b), cross(b, a) * -1.0f));
}

TEST(Vec3Cross, PerpendicularToBothInputs) {
    const Vec3 a{1, 2, 3}, b{4, -5, 6};
    const Vec3 n = cross(a, b);
    EXPECT_TRUE(exactVec(n, Vec3{27, 6, -13}));  // hand computed
    EXPECT_NEAR(dot(n, a), 0.0f, kTol);
    EXPECT_NEAR(dot(n, b), 0.0f, kTol);
}

TEST(Vec3Cross, ParallelVectorsGiveZero) {
    EXPECT_TRUE(exactVec(cross(Vec3{1, 2, 3}, Vec3{2, 4, 6}), ZERO));
}

TEST(Vec3Cross, LagrangeIdentity) {
    // |a x b|^2 = |a|^2 |b|^2 - (a.b)^2. Hand-computed, all exact integers:
    //   {1,2,3} x {4,5,6}   : 14*77 - 32^2 = 54
    //   {2,-1,3} x {-1,4,2} : 14*21 - 0    = 294  (perpendicular case)
    //   {1,0,2} x {3,1,-1}  :  5*11 - 1    = 54
    const Vec3 as[] = {{1, 2, 3}, {2, -1, 3}, {1, 0, 2}};
    const Vec3 bs[] = {{4, 5, 6}, {-1, 4, 2}, {3, 1, -1}};
    const float expected[] = {54.0f, 294.0f, 54.0f};
    for (int i = 0; i < 3; ++i) {
        const float d = dot(as[i], bs[i]);
        EXPECT_EQ(lengthSq(cross(as[i], bs[i])), expected[i]) << "pair " << i;
        EXPECT_EQ(lengthSq(as[i]) * lengthSq(bs[i]) - d * d, expected[i]) << "pair " << i;
    }
}

// ---------- dot ----------
TEST(Vec3Dot, BasisVectors) {
    EXPECT_EQ(dot(X, X), 1.0f);
    EXPECT_EQ(dot(X, Y), 0.0f);
    EXPECT_EQ(dot(X, X * -1.0f), -1.0f);
}

TEST(Vec3Dot, HandComputed) {
    EXPECT_EQ(dot(Vec3{1, 2, 3}, Vec3{4, 5, 6}), 32.0f);
}

TEST(Vec3Dot, SymmetricAndZero) {
    const Vec3 a{1, -2, 3.5f}, b{0.25f, 4, -1};  // all exact in float
    EXPECT_EQ(dot(a, b), dot(b, a));
    EXPECT_EQ(dot(a, ZERO), 0.0f);
}

// ---------- lengthSq / length ----------
TEST(Vec3Length, KnownValues) {
    EXPECT_EQ(lengthSq(Vec3{3, 4, 0}), 25.0f);
    EXPECT_NEAR(length(Vec3{3, 4, 0}), 5.0f, kTol);
    EXPECT_EQ(length(ZERO), 0.0f);
    EXPECT_NEAR(length(Vec3{1, 2, 2}), 3.0f, kTol);
}

TEST(Vec3Length, ConsistentWithDot) {
    const Vec3 v{1.5f, -2.0f, 0.75f};
    EXPECT_FLOAT_EQ(lengthSq(v), dot(v, v));
}

TEST(Vec3Length, NegationDoesNotChangeLength) {
    const Vec3 v{1.5f, -2.0f, 0.75f};
    EXPECT_EQ(length(v * -1.0f), length(v));
}

// ---------- normalize ----------
TEST(Vec3Normalize, KnownValues) {
    EXPECT_TRUE(nearVec(normalize(Vec3{3, 4, 0}), Vec3{0.6f, 0.8f, 0.0f}));
    EXPECT_TRUE(nearVec(normalize(Vec3{0, 0, 5}), Z));
}

TEST(Vec3Normalize, ResultHasUnitLengthAndKeepsDirection) {
    const Vec3 vs[] = {{1, 2, 3}, {-7, 0.1f, 30}, {0, -2, 0}, {100, 200, -300}};
    for (const Vec3& v : vs) {
        EXPECT_NEAR(length(normalize(v)), 1.0f, kTol);
        EXPECT_TRUE(nearVec(normalize(v * 3.0f), normalize(v)));
    }
}

TEST(Vec3Normalize, ZeroVectorReturnsZero) {
    EXPECT_TRUE(exactVec(normalize(ZERO), ZERO));
}

TEST(Vec3Normalize, TinyVectorReturnsZero) {
    // n2 = 3e-14: passes only if your epsilon is above that.
    EXPECT_TRUE(exactVec(normalize(Vec3{1e-7f, 1e-7f, 1e-7f}), ZERO));
}

TEST(Vec3Normalize, NaNInXReturnsZero) {
    EXPECT_TRUE(exactVec(normalize(Vec3{kNaN, 0, 1}), ZERO));
}

TEST(Vec3Normalize, NaNInYReturnsZero) {
    EXPECT_TRUE(exactVec(normalize(Vec3{0, kNaN, 1}), ZERO));
}

TEST(Vec3Normalize, NaNInZReturnsZero) {
    EXPECT_TRUE(exactVec(normalize(Vec3{0, 1, kNaN}), ZERO));
}

TEST(Vec3Normalize, InfinityReturnsZero) {
    // Without the isFinite guard: n2 = inf -> inv = 0 -> inf*0 = NaN.
    // Remove the guard temporarily and confirm this test goes red.
    EXPECT_TRUE(exactVec(normalize(Vec3{kInf, 0, 0}), ZERO));
    EXPECT_TRUE(exactVec(normalize(Vec3{0, -kInf, 0}), ZERO));
    EXPECT_TRUE(exactVec(normalize(Vec3{1, 2, kInf}), ZERO));
}

TEST(Vec3Normalize, OverflowingFiniteInputReturnsZero) {
    // DOCUMENTED BEHAVIOR: (1e20)^2 = 1e40 > FLT_MAX, so n2 overflows to inf
    // and the input is treated as invalid. Magnitudes above ~1.8e19 are rejected.
    EXPECT_TRUE(exactVec(normalize(Vec3{1e20f, 1e20f, 1e20f}), ZERO));
}

TEST(Vec3Normalize, LargestSafeInputStillNormalizes) {
    // Boundary: 3 * (1e19)^2 = 3e38 < FLT_MAX (3.4e38), so n2 is still finite.
    const float c = 0.57735027f;
    EXPECT_TRUE(nearVec(normalize(Vec3{1e19f, 1e19f, 1e19f}), Vec3{c, c, c}));
}