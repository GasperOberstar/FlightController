#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <type_traits>

#include <fc/math/constants.h>
#include <fc/math/quat.h>
#include <fc/math/vec3.h>

using fc::integrateGyro;
using fc::kPi;
using fc::kSmallAngleSq;
using fc::normalize;
using fc::Quat;
using fc::quatFromRotVec;
using fc::rotate;
using fc::Vec3;

namespace {

constexpr float kTol = 1e-5f;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kS = 0.70710678f;  // sin/cos 45 deg

const Quat I{1, 0, 0, 0};

bool near(float a, float b, float tol = kTol) { return std::fabs(a - b) <= tol; }

::testing::AssertionResult nearQuat(const Quat& a, const Quat& b, float tol = kTol) {
    if (near(a.w, b.w, tol) && near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol))
        return ::testing::AssertionSuccess();
    return ::testing::AssertionFailure()
           << "{" << a.w << "," << a.x << "," << a.y << "," << a.z << "} != {"
           << b.w << "," << b.x << "," << b.y << "," << b.z << "} (tol " << tol << ")";
}

::testing::AssertionResult nearVec(const Vec3& a, const Vec3& b, float tol = kTol) {
    if (near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol))
        return ::testing::AssertionSuccess();
    return ::testing::AssertionFailure()
           << "{" << a.x << "," << a.y << "," << a.z << "} != {"
           << b.x << "," << b.y << "," << b.z << "} (tol " << tol << ")";
}

template <class T>
bool bitEqual(const T& a, const T& b) {
    static_assert(std::is_trivially_copyable_v<T>);
    return std::memcmp(&a, &b, sizeof(T)) == 0;
}

// Largest component difference, for asserting two quats are clearly different.
float maxDiff(const Quat& a, const Quat& b) {
    return std::fmax(std::fmax(std::fabs(a.w - b.w), std::fabs(a.x - b.x)),
                     std::fmax(std::fabs(a.y - b.y), std::fabs(a.z - b.z)));
}

float qNorm(const Quat& q) {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

// Independent normalizer so test inputs don't depend on the code under test.
Quat mkUnit(float w, float x, float y, float z) {
    const float n = std::sqrt(w * w + x * x + y * y + z * z);
    return {w / n, x / n, y / n, z / n};
}

// Full sandwich q * {0,v} * ~q, vector part (valid reference for unit q).
Vec3 rotateSandwich(const Quat& q, const Vec3& v) {
    const Quat p{0.0f, v.x, v.y, v.z};
    const Quat r = q * p * ~q;
    return {r.x, r.y, r.z};
}

Quat negate(const Quat& q) { return {-q.w, -q.x, -q.y, -q.z}; }

void expectNormalizeFailsUnchanged(const Quat& input) {
    Quat q = input;
    EXPECT_FALSE(normalize(q));
    EXPECT_TRUE(bitEqual(q, input));
}

// Non-trivial start orientation used by the integrateGyro tests.
const Quat kStart = mkUnit(1.0f, 2.0f, 3.0f, 4.0f);

}  // namespace

// ---------- layout ----------
static_assert(sizeof(Quat) == 16);
static_assert(std::is_trivially_copyable_v<Quat>);
static_assert(std::is_standard_layout_v<Quat>);
static_assert(std::is_aggregate_v<Quat>);

// ---------- defaults ----------
TEST(QuatDefaults, DefaultAndValueInitAreIdentity) {
    Quat a;
    Quat b{};
    EXPECT_TRUE(bitEqual(a, I));
    EXPECT_TRUE(bitEqual(b, I));
}

// ---------- multiplication ----------
TEST(QuatMul, BasisProductsRegressionForYZSwap) {
    const Quat qi{0, 1, 0, 0}, qj{0, 0, 1, 0}, qk{0, 0, 0, 1};
    EXPECT_TRUE(nearQuat(qi * qj, qk));
    EXPECT_TRUE(nearQuat(qj * qk, qi));
    EXPECT_TRUE(nearQuat(qk * qi, qj));

    EXPECT_TRUE(nearQuat(qj * qi, negate(qk)));
    EXPECT_TRUE(nearQuat(qk * qj, negate(qi)));
    EXPECT_TRUE(nearQuat(qi * qk, negate(qj)));
}

TEST(QuatMul, BasisSquaresAreMinusOne) {
    const Quat qi{0, 1, 0, 0}, qj{0, 0, 1, 0}, qk{0, 0, 0, 1};
    const Quat m1{-1, 0, 0, 0};
    EXPECT_TRUE(nearQuat(qi * qi, m1));
    EXPECT_TRUE(nearQuat(qj * qj, m1));
    EXPECT_TRUE(nearQuat(qk * qk, m1));
}

TEST(QuatMul, IdentityOnEitherSide) {
    const Quat q{0.5f, -1.5f, 2.0f, 0.25f};  // exact in float
    EXPECT_TRUE(nearQuat(I * q, q));
    EXPECT_TRUE(nearQuat(q * I, q));
}

TEST(QuatMul, AssociativeAndUnitPreserving) {
    const Quat a = mkUnit(1, 2, 3, 4), b = mkUnit(-2, 1, 0.5f, 3), c = mkUnit(0.3f, -1, 2, -0.7f);
    EXPECT_TRUE(nearQuat((a * b) * c, a * (b * c)));
    EXPECT_NEAR(qNorm(a * b), 1.0f, kTol);
}

TEST(QuatMul, NotCommutative) {
    const Quat rz{kS, 0, 0, kS}, rx{kS, kS, 0, 0};
    EXPECT_GT(maxDiff(rz * rx, rx * rz), 0.1f);
}

// ---------- conjugate ----------
TEST(QuatConj, FlipsVectorPart) {
    EXPECT_TRUE(nearQuat(~Quat{1, 2, 3, 4}, Quat{1, -2, -3, -4}));
}

TEST(QuatConj, DoubleConjugateIsIdentityOperation) {
    const Quat q{1, 2, 3, 4};
    EXPECT_TRUE(nearQuat(~~q, q));
}

TEST(QuatConj, QTimesConjIsIdentityForUnit) {
    const Quat u = mkUnit(1, 2, 3, 4);
    EXPECT_TRUE(nearQuat(u * ~u, I));
}

TEST(QuatConj, ReversesProductOrder) {
    const Quat a = mkUnit(1, -2, 0.5f, 3), b = mkUnit(2, 1, -1, 0.3f);
    EXPECT_TRUE(nearQuat(~(a * b), ~b * ~a));
}

// ---------- normalize(Quat&) ----------
TEST(QuatNormalize, KnownValues) {
    Quat a{2, 0, 0, 0};
    EXPECT_TRUE(normalize(a));
    EXPECT_TRUE(nearQuat(a, I));

    Quat b{1, 1, 1, 1};
    EXPECT_TRUE(normalize(b));
    EXPECT_TRUE(nearQuat(b, Quat{0.5f, 0.5f, 0.5f, 0.5f}));
}

TEST(QuatNormalize, ResultHasUnitNorm) {
    const Quat qs[] = {{1, 2, 3, 4}, {-7, 0.1f, 30, -2}, {0.01f, 0, 0, 0}, {100, -200, 300, -400}};
    for (Quat q : qs) {
        ASSERT_TRUE(normalize(q));
        EXPECT_NEAR(qNorm(q), 1.0f, kTol);
    }
}

TEST(QuatNormalize, ZeroFailsAndIsUnchanged) { expectNormalizeFailsUnchanged(Quat{0, 0, 0, 0}); }

TEST(QuatNormalize, TinyFailsAndIsUnchanged) {
    // n2 = 4e-14: passes only if kNormEps is above that.
    expectNormalizeFailsUnchanged(Quat{1e-7f, 1e-7f, 1e-7f, 1e-7f});
}

TEST(QuatNormalize, NaNInWFailsAndIsUnchanged) { expectNormalizeFailsUnchanged(Quat{kNaN, 0, 0, 1}); }
TEST(QuatNormalize, NaNInXFailsAndIsUnchanged) { expectNormalizeFailsUnchanged(Quat{1, kNaN, 0, 0}); }
TEST(QuatNormalize, NaNInYFailsAndIsUnchanged) { expectNormalizeFailsUnchanged(Quat{1, 0, kNaN, 0}); }
TEST(QuatNormalize, NaNInZFailsAndIsUnchanged) { expectNormalizeFailsUnchanged(Quat{1, 0, 0, kNaN}); }

TEST(QuatNormalize, InfinityFailsAndIsUnchanged) {
    // Break-it check: remove the isFinite(n2) guard and these go red.
    expectNormalizeFailsUnchanged(Quat{kInf, 0, 0, 0});
    expectNormalizeFailsUnchanged(Quat{0, -kInf, 0, 0});
}

TEST(QuatNormalize, OverflowingFiniteInputFailsAndIsUnchanged) {
    // (1e20)^2 overflows float, so n2 = inf.
    expectNormalizeFailsUnchanged(Quat{1e20f, 0, 0, 0});
}

// ---------- rotate ----------
TEST(QuatRotate, IdentityLeavesVectorUnchanged) {
    const Vec3 v{0.3f, -1.2f, 2.5f};
    EXPECT_TRUE(nearVec(rotate(I, v), v));
}

TEST(QuatRotate, NinetyDegreesAboutEachAxis) {
    const Quat rx{kS, kS, 0, 0}, ry{kS, 0, kS, 0}, rz{kS, 0, 0, kS};
    EXPECT_TRUE(nearVec(rotate(rz, Vec3{1, 0, 0}), Vec3{0, 1, 0}));
    EXPECT_TRUE(nearVec(rotate(rx, Vec3{0, 1, 0}), Vec3{0, 0, 1}));
    EXPECT_TRUE(nearVec(rotate(ry, Vec3{0, 0, 1}), Vec3{1, 0, 0}));
}

TEST(QuatRotate, OneEightyAboutZ) {
    EXPECT_TRUE(nearVec(rotate(Quat{0, 0, 0, 1}, Vec3{1, 0, 0}), Vec3{-1, 0, 0}));
}

TEST(QuatRotate, InverseUndoesRotation) {
    const Quat q = mkUnit(1, 2, 3, 4);
    const Vec3 v{0.3f, -1.2f, 2.5f};
    EXPECT_TRUE(nearVec(rotate(~q, rotate(q, v)), v));
}

TEST(QuatRotate, PreservesLength) {
    const Quat q = mkUnit(1, 2, 3, 4);
    const Vec3 v{0.3f, -1.2f, 2.5f};
    const Vec3 r = rotate(q, v);
    EXPECT_NEAR(fc::lengthSq(r), fc::lengthSq(v), 1e-4f);
}

TEST(QuatRotate, AxisIsUnchanged) {
    const Quat rz{kS, 0, 0, kS};
    EXPECT_TRUE(nearVec(rotate(rz, Vec3{0, 0, 1}), Vec3{0, 0, 1}));
}

TEST(QuatRotate, CompositionConventionPinned) {
    const Quat rz{kS, 0, 0, kS}, rx{kS, kS, 0, 0};
    const Vec3 e{1, 0, 0};
    EXPECT_TRUE(nearVec(rotate(rz * rx, e), rotate(rz, rotate(rx, e))));
    EXPECT_TRUE(nearVec(rotate(rz * rx, e), Vec3{0, 1, 0}));
    EXPECT_TRUE(nearVec(rotate(rx * rz, e), Vec3{0, 0, 1}));  // order matters
}

TEST(QuatRotate, DoubleCover) {
    const Quat q = mkUnit(1, 2, 3, 4);
    const Vec3 v{0.3f, -1.2f, 2.5f};
    EXPECT_TRUE(nearVec(rotate(q, v), rotate(negate(q), v)));
}

TEST(QuatRotate, MatchesFullSandwichForUnitQuats) {
    const Quat qs[] = {mkUnit(0.3f, -0.5f, 0.7f, 0.2f), mkUnit(-1, 0.1f, 0.4f, 0.9f),
                       mkUnit(0.8f, 0.8f, -0.3f, 0.1f), mkUnit(0.01f, 1, 1, -1)};
    const Vec3 vs[] = {{1, 2, 3}, {-0.5f, 0.25f, 4}, {0, 0, 1}};
    for (const Quat& q : qs)
        for (const Vec3& v : vs)
            EXPECT_TRUE(nearVec(rotate(q, v), rotateSandwich(q, v), 1e-4f));
}

TEST(QuatRotate, ZeroVectorStaysZero) {
    EXPECT_TRUE(nearVec(rotate(mkUnit(1, 2, 3, 4), Vec3{0, 0, 0}), Vec3{0, 0, 0}));
}

TEST(QuatRotate, NonUnitQuatIsAPreconditionViolation) {
    // For q = {2,0,0,0} the sandwich gives 4*v, but the cheap formula has
    // u = 0 and returns v unchanged. Unit length is a precondition.
    const Vec3 v{1, 2, 3};
    const Quat big{2, 0, 0, 0};
    EXPECT_TRUE(nearVec(rotateSandwich(big, v), Vec3{4, 8, 12}));
    EXPECT_TRUE(nearVec(rotate(big, v), v));
}

TEST(QuatEdge, UnnormalizedRepeatedMultiplyDrifts) {
    // Shows why the estimator must normalize every step.
    const float half = 0.5e-3f;
    const Quat dq{std::cos(half), 0, 0, std::sin(half)};
    Quat acc;
    for (int n = 0; n < 100000; ++n) acc = acc * dq;
    const float drift = std::fabs(qNorm(acc) - 1.0f);
    std::printf("info: norm drift after 100000 unnormalized multiplies = %g\n",
                static_cast<double>(drift));
    EXPECT_TRUE(std::isfinite(drift));
    EXPECT_LT(drift, 0.1f);  // sanity bound, not a quality claim
    ASSERT_TRUE(normalize(acc));
    EXPECT_NEAR(qNorm(acc), 1.0f, kTol);
}

// ---------- quatFromRotVec ----------
TEST(QuatFromRotVec, ZeroVectorIsIdentity) {
    EXPECT_TRUE(nearQuat(quatFromRotVec(Vec3{0, 0, 0}), I));
}

TEST(QuatFromRotVec, NinetyDegreesAboutEachAxis) {
    const float h = kPi * 0.5f;
    EXPECT_TRUE(nearQuat(quatFromRotVec(Vec3{h, 0, 0}), Quat{kS, kS, 0, 0}));
    EXPECT_TRUE(nearQuat(quatFromRotVec(Vec3{0, h, 0}), Quat{kS, 0, kS, 0}));
    EXPECT_TRUE(nearQuat(quatFromRotVec(Vec3{0, 0, h}), Quat{kS, 0, 0, kS}));
}

TEST(QuatFromRotVec, TinyRotationIsUnitAndHalfAngle) {
    const Quat q = quatFromRotVec(Vec3{1e-5f, 0, 0});
    EXPECT_NEAR(qNorm(q), 1.0f, 1e-6f);
    EXPECT_NEAR(q.x, 5e-6f, 1e-9f);
}

TEST(QuatFromRotVec, ContinuousAcrossSeriesThreshold) {
    // Assumes the threshold sits near theta = 0.01. Pin that so the test
    // really straddles the branch switch.
    constexpr float tLo = 0.009f, tHi = 0.011f;
    ASSERT_LT(tLo * tLo, kSmallAngleSq);
    ASSERT_GT(tHi * tHi, kSmallAngleSq);

    for (float theta : {tLo, tHi}) {
        // About x: q = {cos(t/2), sin(t/2), 0, 0}, reference computed in double.
        const double half = 0.5 * static_cast<double>(theta);
        const Quat ref{static_cast<float>(std::cos(half)), static_cast<float>(std::sin(half)), 0, 0};
        EXPECT_TRUE(nearQuat(quatFromRotVec(Vec3{theta, 0, 0}), ref, 2e-7f)) << "theta " << theta;
    }
}

TEST(QuatFromRotVec, AlwaysUnitNormOverSweep) {
    for (int i = 0; i <= 200; ++i) {
        const float theta = static_cast<float>(i) * 0.05f;  // 0 .. 10 rad
        const Vec3 v{theta / 3.0f, 2.0f * theta / 3.0f, 2.0f * theta / 3.0f};
        EXPECT_NEAR(qNorm(quatFromRotVec(v)), 1.0f, 1e-6f) << "theta " << theta;
    }
    for (float theta : {1e-8f, 1e-6f, 1e-4f, 0.0099f, 0.0101f}) {
        EXPECT_NEAR(qNorm(quatFromRotVec(Vec3{0, theta, 0})), 1.0f, 1e-6f) << "theta " << theta;
    }
}

TEST(QuatFromRotVec, TenSmallStepsEqualOneBigStep) {
    Quat acc;
    const Quat step = quatFromRotVec(Vec3{0, 0, kPi / 20.0f});
    for (int i = 0; i < 10; ++i) acc = acc * step;
    EXPECT_TRUE(nearQuat(acc, quatFromRotVec(Vec3{0, 0, kPi * 0.5f})));
}

TEST(QuatFromRotVec, OppositeVectorGivesConjugate) {
    // First vector uses the series branch, the others the exact branch.
    const Vec3 vs[] = {{0.001f, -0.002f, 0.003f}, {0.3f, -0.5f, 0.2f}, {2.0f, 1.0f, -3.0f}};
    for (const Vec3& v : vs) {
        EXPECT_TRUE(nearQuat(quatFromRotVec(v * -1.0f), ~quatFromRotVec(v)));
    }
}

// ---------- integrateGyro ----------
TEST(IntegrateGyro, InvalidDtFailsAndLeavesQUnchanged) {
    // Omega must be NONZERO: with zero omega a bad dt would be harmless and
    // removing the dt > 0 check would go undetected.
    const Vec3 omega{0.5f, -0.3f, 0.2f};
    for (float dt : {0.0f, -0.001f, -kInf, kNaN, kInf}) {
        Quat q = kStart;
        EXPECT_FALSE(integrateGyro(q, omega, dt)) << "dt " << dt;
        EXPECT_TRUE(bitEqual(q, kStart)) << "dt " << dt;
    }
}

TEST(IntegrateGyro, NonFiniteOmegaFailsUnchangedAndDoesNotPoison) {
    const float dt = 0.001f;
    const Vec3 good{0.5f, -0.3f, 0.2f};
    for (float bad : {kNaN, kInf, -kInf}) {
        const Vec3 omegas[] = {{bad, 0, 0}, {0, bad, 0}, {0, 0, bad}};
        for (const Vec3& w : omegas) {
            Quat poisoned = kStart;
            Quat reference = kStart;

            EXPECT_FALSE(integrateGyro(poisoned, w, dt));
            EXPECT_TRUE(bitEqual(poisoned, kStart));

            // A good sample afterwards behaves exactly as if the bad one never happened.
            EXPECT_TRUE(integrateGyro(poisoned, good, dt));
            EXPECT_TRUE(integrateGyro(reference, good, dt));
            EXPECT_TRUE(bitEqual(poisoned, reference));
        }
    }
}

TEST(IntegrateGyro, ZeroOmegaSucceedsAndKeepsOrientation) {
    // Not bit-exact for a general q: normalize may move it by an ulp.
    Quat q = kStart;
    EXPECT_TRUE(integrateGyro(q, Vec3{0, 0, 0}, 0.001f));
    EXPECT_TRUE(nearQuat(q, kStart, 1e-6f));

    // Identity has n2 == 1 exactly, so it stays bit-for-bit.
    Quat id;
    EXPECT_TRUE(integrateGyro(id, Vec3{0, 0, 0}, 0.001f));
    EXPECT_TRUE(bitEqual(id, I));
}

TEST(IntegrateGyro, OneRadianAboutZOverOneSecond) {
    // Hand computed: angle = 1 rad -> {cos 0.5, 0, 0, sin 0.5}
    Quat q;
    bool ok = true;
    for (int i = 0; i < 1000; ++i) ok = integrateGyro(q, Vec3{0, 0, 1.0f}, 0.001f) && ok;
    EXPECT_TRUE(ok);
    EXPECT_TRUE(nearQuat(q, Quat{0.8775826f, 0, 0, 0.4794255f}, 1e-4f));
}

TEST(IntegrateGyro, NinetyDegreesAboutXRotatesYIntoZ) {
    // Rate pi/2 rad/s for 1 s about the body x axis.
    Quat q;
    bool ok = true;
    for (int i = 0; i < 1000; ++i) ok = integrateGyro(q, Vec3{kPi * 0.5f, 0, 0}, 0.001f) && ok;
    EXPECT_TRUE(ok);
    EXPECT_TRUE(nearVec(rotate(q, Vec3{0, 1, 0}), Vec3{0, 0, 1}, 1e-4f));
}

TEST(IntegrateGyro, NormStaysOneOver100kSteps) {
    Quat q = kStart;
    bool ok = true;
    for (int i = 0; i < 100000; ++i) ok = integrateGyro(q, Vec3{0.3f, -0.2f, 0.5f}, 0.001f) && ok;
    EXPECT_TRUE(ok);
    EXPECT_NEAR(qNorm(q), 1.0f, kTol);
}

TEST(IntegrateGyro, HugeFiniteOmegaFailsAndLeavesQUnchanged) {
    // 1e30 passes isFinite(omega), but theta^2 overflows to inf, so the
    // candidate becomes NaN and normalize() rejects it.
    Quat q = kStart;
    EXPECT_FALSE(integrateGyro(q, Vec3{1e30f, 0, 0}, 0.001f));
    EXPECT_TRUE(bitEqual(q, kStart));
}

TEST(IntegrateGyro, ConventionBodyFrameRightMultiply) {
    // dt = 1 so omega == the rotation vector r.
    const Vec3 r{0.4f, -0.3f, 0.5f};
    const Quat dq = quatFromRotVec(r);

    Quat body = kStart * dq;   // body-frame increment (the intended convention)
    Quat world = dq * kStart;  // world-frame increment
    ASSERT_TRUE(normalize(body));
    ASSERT_TRUE(normalize(world));

    // Only meaningful if the two orders really differ.
    ASSERT_GT(maxDiff(body, world), 1e-2f);

    Quat q = kStart;
    EXPECT_TRUE(integrateGyro(q, r, 1.0f));
    EXPECT_TRUE(nearQuat(q, body, 1e-6f));
    EXPECT_FALSE(nearQuat(q, world, 1e-3f));
} 