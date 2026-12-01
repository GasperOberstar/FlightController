#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <type_traits>

#include <fc/math/quat.h>
#include <fc/math/vec3.h>

namespace {

using fc::Quat;
using fc::Vec3;

constexpr float kTol = 1e-5f;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kSinCos45 = 0.7071068f;

const Quat kIdentity{1.0f, 0.0f, 0.0f, 0.0f};
const Quat kQi{0.0f, 1.0f, 0.0f, 0.0f};
const Quat kQj{0.0f, 0.0f, 1.0f, 0.0f};
const Quat kQk{0.0f, 0.0f, 0.0f, 1.0f};

double toD(float x) { return static_cast<double>(x); }

// Test-local helpers, independent of the code under test.
float tDot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

float tLenSq(const Vec3& v) { return tDot(v, v); }

float qNorm(const Quat& q) {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

Quat qNeg(const Quat& q) { return {-q.w, -q.x, -q.y, -q.z}; }

// Independent normalizer so test inputs don't depend on operator!.
Quat mkUnit(float w, float x, float y, float z) {
    const float n = std::sqrt(w * w + x * x + y * y + z * z);
    return {w / n, x / n, y / n, z / n};
}

// Full sandwich q * {0, v} * ~q, vector part.
Vec3 rotateSandwich(const Quat& q, const Vec3& v) {
    const Quat p{0.0f, v.x, v.y, v.z};
    const Quat r = q * p * ~q;
    return {r.x, r.y, r.z};
}

void expectNearVec(const Vec3& actual, const Vec3& expected, float tol = kTol) {
    EXPECT_NEAR(toD(actual.x), toD(expected.x), toD(tol));
    EXPECT_NEAR(toD(actual.y), toD(expected.y), toD(tol));
    EXPECT_NEAR(toD(actual.z), toD(expected.z), toD(tol));
}

void expectNearQuat(const Quat& actual, const Quat& expected, float tol = kTol) {
    EXPECT_NEAR(toD(actual.w), toD(expected.w), toD(tol));
    EXPECT_NEAR(toD(actual.x), toD(expected.x), toD(tol));
    EXPECT_NEAR(toD(actual.y), toD(expected.y), toD(tol));
    EXPECT_NEAR(toD(actual.z), toD(expected.z), toD(tol));
}

void expectNotNearQuat(const Quat& a, const Quat& b, float tol = kTol) {
    const bool allNear =
        std::fabs(a.w - b.w) <= tol && std::fabs(a.x - b.x) <= tol &&
        std::fabs(a.y - b.y) <= tol && std::fabs(a.z - b.z) <= tol;
    EXPECT_FALSE(allNear);
}

}  // namespace

// ---------- Compile-time layout ----------

TEST(MathLayout, TriviallyCopyableAndStandardLayoutWithExpectedSizes) {
    EXPECT_EQ(sizeof(Vec3), 12u);
    EXPECT_EQ(sizeof(Quat), 16u);
    EXPECT_TRUE(std::is_trivially_copyable_v<Vec3>);
    EXPECT_TRUE(std::is_standard_layout_v<Vec3>);
    EXPECT_TRUE(std::is_trivially_copyable_v<Quat>);
    EXPECT_TRUE(std::is_standard_layout_v<Quat>);
}

// ---------- Vec3 ----------

TEST(Vec3, BasisCrossProductsFollowRightHandRule) {
    const Vec3 x{1.0f, 0.0f, 0.0f};
    const Vec3 y{0.0f, 1.0f, 0.0f};
    const Vec3 z{0.0f, 0.0f, 1.0f};

    expectNearVec(fc::cross(x, y), z);
    expectNearVec(fc::cross(y, z), x);
    expectNearVec(fc::cross(z, x), y);

    expectNearVec(fc::cross(y, x), Vec3{0.0f, 0.0f, -1.0f});
    expectNearVec(fc::cross(z, y), Vec3{-1.0f, 0.0f, 0.0f});
    expectNearVec(fc::cross(x, z), Vec3{0.0f, -1.0f, 0.0f});
}

TEST(Vec3, CrossProductIsOrthogonalAndZeroForParallelVectors) {
    const Vec3 a{1.0f, 2.0f, 3.0f};
    const Vec3 b{4.0f, -5.0f, 6.0f};

    expectNearVec(fc::cross(a, a), Vec3{0.0f, 0.0f, 0.0f});

    const Vec3 c = fc::cross(a, b);
    expectNearVec(c, Vec3{27.0f, 6.0f, -13.0f});
    EXPECT_NEAR(toD(tDot(c, a)), 0.0, toD(kTol));
    EXPECT_NEAR(toD(tDot(c, b)), 0.0, toD(kTol));
}

TEST(Vec3, AdditionSubtractionAndScalarMultiplication) {
    const Vec3 a{1.0f, 2.0f, 3.0f};
    const Vec3 b{4.0f, 5.0f, 6.0f};

    expectNearVec(a + b, Vec3{5.0f, 7.0f, 9.0f});
    expectNearVec(a - a, Vec3{0.0f, 0.0f, 0.0f});
    expectNearVec(b - a, Vec3{3.0f, 3.0f, 3.0f});
    expectNearVec(a * 2.0f, Vec3{2.0f, 4.0f, 6.0f});
    expectNearVec(2.0f * a, Vec3{2.0f, 4.0f, 6.0f});
    expectNearVec(2.0f * a, a * 2.0f);
}

// ---------- Quat: multiplication ----------

TEST(Quat, BasisProductsFollowHamiltonRules) {
    expectNearQuat(kQi * kQj, kQk);
    expectNearQuat(kQj * kQk, kQi);
    expectNearQuat(kQk * kQi, kQj);

    expectNearQuat(kQj * kQi, qNeg(kQk));
    expectNearQuat(kQk * kQj, qNeg(kQi));
    expectNearQuat(kQi * kQk, qNeg(kQj));

    const Quat negOne{-1.0f, 0.0f, 0.0f, 0.0f};
    expectNearQuat(kQi * kQi, negOne);
    expectNearQuat(kQj * kQj, negOne);
    expectNearQuat(kQk * kQk, negOne);
}

TEST(Quat, IdentityAssociativityNormAndNonCommutativity) {
    const Quat q{0.5f, -1.5f, 2.0f, 0.25f};
    expectNearQuat(kIdentity * q, q);
    expectNearQuat(q * kIdentity, q);

    const Quat a = mkUnit(1.0f, 2.0f, 3.0f, 4.0f);
    const Quat b = mkUnit(-2.0f, 1.0f, 0.5f, 3.0f);
    const Quat c = mkUnit(0.3f, -1.0f, 2.0f, -0.7f);
    expectNearQuat((a * b) * c, a * (b * c));
    EXPECT_NEAR(toD(qNorm(a * b)), 1.0, toD(kTol));

    const Quat rz{kSinCos45, 0.0f, 0.0f, kSinCos45};
    const Quat rx{kSinCos45, kSinCos45, 0.0f, 0.0f};
    expectNotNearQuat(rz * rx, rx * rz);
}

// ---------- Quat: conjugate ----------

TEST(Quat, ConjugateNegatesVectorPartAndIsInvolution) {
    const Quat q{1.0f, 2.0f, 3.0f, 4.0f};
    expectNearQuat(~q, Quat{1.0f, -2.0f, -3.0f, -4.0f});
    expectNearQuat(~~q, q);
}

TEST(Quat, UnitConjugateIsInverseAndAntihomomorphicUnderProduct) {
    const Quat u = mkUnit(1.0f, 2.0f, 3.0f, 4.0f);
    expectNearQuat(u * ~u, kIdentity);

    const Quat a = mkUnit(1.0f, -2.0f, 0.5f, 3.0f);
    const Quat b = mkUnit(2.0f, 1.0f, -1.0f, 0.3f);
    expectNearQuat(~(a * b), ~b * ~a);
}

// ---------- Quat: normalize (!) ----------

TEST(Quat, BangNormalizesValidQuaternionsToUnitLength) {
    expectNearQuat(!Quat{2.0f, 0.0f, 0.0f, 0.0f}, kIdentity);
    expectNearQuat(!Quat{1.0f, 1.0f, 1.0f, 1.0f}, Quat{0.5f, 0.5f, 0.5f, 0.5f});
    EXPECT_NEAR(toD(qNorm(!Quat{1.0f, 2.0f, 3.0f, 4.0f})), 1.0, toD(kTol));
    EXPECT_NEAR(toD(qNorm(!Quat{-7.0f, 0.1f, 30.0f, -2.0f})), 1.0, toD(kTol));
}

TEST(Quat, BangReturnsIdentityForTinyOrZeroNorm) {
    expectNearQuat(!Quat{0.0f, 0.0f, 0.0f, 0.0f}, kIdentity);
    expectNearQuat(!Quat{1e-7f, 1e-7f, 1e-7f, 1e-7f}, kIdentity);
}

TEST(Quat, BangReturnsIdentityForNonFiniteOrOverflowingNorm) {
    expectNearQuat(!Quat{kNaN, 0.0f, 0.0f, 1.0f}, kIdentity);
    expectNearQuat(!Quat{1.0f, kNaN, 0.0f, 0.0f}, kIdentity);
    expectNearQuat(!Quat{1.0f, 0.0f, kNaN, 0.0f}, kIdentity);
    expectNearQuat(!Quat{1.0f, 0.0f, 0.0f, kNaN}, kIdentity);

    expectNearQuat(!Quat{kInf, 0.0f, 0.0f, 0.0f}, kIdentity);
    expectNearQuat(!Quat{0.0f, -kInf, 0.0f, 0.0f}, kIdentity);
    expectNearQuat(!Quat{1e30f, 1e30f, 0.0f, 0.0f}, kIdentity);
}

// ---------- rotate ----------

TEST(QuatRotate, BasisAndIdentityRotations) {
    const Vec3 v{0.3f, -1.2f, 2.5f};
    expectNearVec(fc::rotate(kIdentity, v), v);

    const Quat rz{kSinCos45, 0.0f, 0.0f, kSinCos45};
    const Quat rx{kSinCos45, kSinCos45, 0.0f, 0.0f};
    const Quat ry{kSinCos45, 0.0f, kSinCos45, 0.0f};

    expectNearVec(fc::rotate(rz, Vec3{1.0f, 0.0f, 0.0f}), Vec3{0.0f, 1.0f, 0.0f});
    expectNearVec(fc::rotate(rx, Vec3{0.0f, 1.0f, 0.0f}), Vec3{0.0f, 0.0f, 1.0f});
    expectNearVec(fc::rotate(ry, Vec3{0.0f, 0.0f, 1.0f}), Vec3{1.0f, 0.0f, 0.0f});
    expectNearVec(fc::rotate(kQk, Vec3{1.0f, 0.0f, 0.0f}), Vec3{-1.0f, 0.0f, 0.0f});
    expectNearVec(fc::rotate(rz, Vec3{0.0f, 0.0f, 1.0f}), Vec3{0.0f, 0.0f, 1.0f});
}

TEST(QuatRotate, PreservesLengthCompositionDoubleCoverAndMatchesSandwich) {
    const Vec3 v{0.3f, -1.2f, 2.5f};
    const Quat q = mkUnit(1.0f, 2.0f, 3.0f, 4.0f);
    expectNearVec(fc::rotate(~q, fc::rotate(q, v)), v);
    EXPECT_NEAR(toD(tLenSq(fc::rotate(q, v))), toD(tLenSq(v)), 1e-4);

    const Quat rz{kSinCos45, 0.0f, 0.0f, kSinCos45};
    const Quat rx{kSinCos45, kSinCos45, 0.0f, 0.0f};
    const Vec3 e{1.0f, 0.0f, 0.0f};
    expectNearVec(fc::rotate(rz * rx, e), fc::rotate(rz, fc::rotate(rx, e)));
    expectNearVec(fc::rotate(rz * rx, e), Vec3{0.0f, 1.0f, 0.0f});
    expectNearVec(fc::rotate(rx * rz, e), Vec3{0.0f, 0.0f, 1.0f});

    expectNearVec(fc::rotate(q, v), fc::rotate(qNeg(q), v));

    const Quat qs[] = {
        mkUnit(0.3f, -0.5f, 0.7f, 0.2f),
        mkUnit(-1.0f, 0.1f, 0.4f, 0.9f),
        mkUnit(0.8f, 0.8f, -0.3f, 0.1f),
        mkUnit(0.01f, 1.0f, 1.0f, -1.0f),
    };
    const Vec3 vs[] = {
        {1.0f, 2.0f, 3.0f},
        {-0.5f, 0.25f, 4.0f},
        {0.0f, 0.0f, 1.0f},
    };
    for (const Quat& qq : qs) {
        for (const Vec3& vv : vs) {
            expectNearVec(fc::rotate(qq, vv), rotateSandwich(qq, vv), 1e-4f);
        }
    }
}

// ---------- degenerate / edge ----------

TEST(QuatRotate, ZeroVectorAndNonUnitPrecondition) {
    const Quat q = mkUnit(1.0f, 2.0f, 3.0f, 4.0f);
    expectNearVec(fc::rotate(q, Vec3{0.0f, 0.0f, 0.0f}), Vec3{0.0f, 0.0f, 0.0f});

    const Vec3 v{1.0f, 2.0f, 3.0f};
    const Quat big{2.0f, 0.0f, 0.0f, 0.0f};
    expectNearVec(rotateSandwich(big, v), Vec3{4.0f, 8.0f, 12.0f});
    expectNearVec(fc::rotate(big, v), v);
}

TEST(QuatRotate, RepeatedUnnormalizedMultipliesStayBoundedAndRestoreWithBang) {
    constexpr float kHalf = 0.5e-3f;
    const Quat dq{std::cos(kHalf), 0.0f, 0.0f, std::sin(kHalf)};
    Quat acc = kIdentity;
    for (int n = 0; n < 100000; ++n) {
        acc = acc * dq;
    }
    const float drift = std::fabs(qNorm(acc) - 1.0f);
    SCOPED_TRACE(drift);
    EXPECT_TRUE(std::isfinite(drift));
    EXPECT_LT(drift, 0.1f);
    EXPECT_NEAR(toD(qNorm(!acc)), 1.0, toD(kTol));
}