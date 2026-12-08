# Quaternion and Vec3 math

`fc::Quat` and `fc::Vec3` are the attitude math types for the estimator.
Header-only (`core/include/fc/math/quat.h`, `vec3.h`), float-only, no heap,
no exceptions. Both are plain aggregates: trivially copyable and standard
layout, so they can be memcpy'd into telemetry or blackbox buffers.

## Conventions

These are fixed. Changing any of them means auditing every caller.

- Hamilton convention (`i*j = k`), not JPL.
- Component order is `(w, x, y, z)`, `w` is the scalar part.
- `q` rotates vectors **from body frame to world frame**.
- Body axes: FRD (x forward, y right, z down).
- World axes: NED (x north, y east, z down).
- Identity quaternion means the body is aligned with the world (level).
- `a * b` means "apply b first, then a":
  `rotate(a * b, v) == rotate(a, rotate(b, v))`.
- Gyro integration right-multiplies, because the gyro measures body-frame
  rates: `q = q * dq`.
- `~q` is the inverse rotation (world to body) for a unit `q`.
- Euler angles (telemetry/OSD only): ZYX aerospace order, radians.
- Units: angles in radians, rates in rad/s, time in seconds.

## Types

    struct Vec3 { float x, y, z; };
    struct Quat { float w=1, x=0, y=0, z=0; };   // default = identity

`sizeof(Vec3) == 12`, `sizeof(Quat) == 16`. Both are asserted at compile time
together with `is_trivially_copyable` and `is_standard_layout`.

`Quat` defaults to identity because a zero quaternion is not a rotation and
cannot be normalized. The cost is that `Quat` is no longer trivially default
constructible: `Quat q;` now performs four stores. Large raw buffers of
quaternions (for example a blackbox ring) should not be arrays of `Quat`.

## Vec3 API

    Vec3  operator+(Vec3), operator-(Vec3), operator*(float)
    Vec3  operator*(float, Vec3)
    Vec3  cross(a, b)
    float dot(a, b)
    float lengthSq(v), length(v)
    bool  isFinite(v)
    bool  normalize(Vec3& v)

Operators exist only where the meaning is unambiguous. `dot`, `cross` and
`normalize` are named functions. There is deliberately no `Vec3 * Vec3` and
no `operator/`: in a control loop, write `v * (1.0f / s)` so the division
is visible.

`cross` follows the right-hand rule: `x × y = z`, `y × z = x`, `z × x = y`,
and swapping the operands negates the result.

## Quat API

    Quat  operator*(Quat)        // Hamilton product
    Quat  operator~()            // conjugate
    bool  normalize(Quat& q)
    Vec3  rotate(q, v)
    Quat  quatFromRotVec(r)
    bool  integrateGyro(Quat& q, omega, dt)

### Hamilton product

Sixteen multiplies, twelve add/subs. Non-commutative. It does not
renormalize: rounding error accumulates in the norm, so the estimator must
call `normalize` once per update.

### Conjugate

`~q = (w, -x, -y, -z)`. For a unit quaternion this is the inverse. For a
non-unit quaternion it is not (the true inverse divides by the squared
norm). Unit length is a precondition, not something checked here.

### rotate

    u  = (q.x, q.y, q.z)
    t  = 2 * cross(u, v)
    v' = v + q.w * t + cross(u, t)

This is `q * (0, v) * ~q` expanded and simplified, using two cross products
instead of two full quaternion products. For the world-to-body direction
call `rotate(~q, v)`; there is no second function.

A non-unit `q` scales the result. That is expected behavior, not an error.

## Normalize contract

Both `normalize(Quat&)` and `normalize(Vec3&)` work in place and return
`bool`:

- Success: the object is scaled to unit length and the function returns
  `true`.
- Failure: the function returns `false` and the object is **left exactly
  unchanged**. The caller decides what to do (keep the last good value,
  reset, count a fault).

Both are `[[nodiscard]]`. Failure means the squared norm is not finite, or
not above `kNormEps`.

The check is an accept-list (`n2 > kNormEps && isFinite(n2)`), so NaN fails
it. A `<=` comparison would let NaN through, because NaN compares false with
everything.

An earlier design returned identity (or a zero vector) on bad input. That
was rejected for `Quat`: identity silently says "the drone is level", which
is a plausible-looking wrong answer.

## quatFromRotVec

Builds the delta quaternion for a rotation vector `r` (direction is the
axis, length is the angle in radians):

    theta = |r|
    q = (cos(theta/2), r * sin(theta/2) / theta)

The division by `theta` is 0/0 at zero, so below a threshold a series is
used instead:

    w = 1 - theta²/8
    s = 0.5 - theta²/48        // then (x,y,z) = r * s

The truncation error of the series is about theta⁴/384 in `w`. At the
threshold this is far below float epsilon, so the series is as accurate as
the exact branch there.

Function is exact everywhere, not series-only. A series-only version would
return wrong quaternions for large angles (tests, board alignment, angle
mode), and a later `normalize` would hide the error by rescaling instead of
fixing it.

## integrateGyro

    q = normalize(q * quatFromRotVec(omega * dt))

`omega` is the body-frame rate in rad/s, so `omega * dt` is the rotation
during this step in radians. The function:

1. Rejects the sample (returns `false`, `q` unchanged) if `dt` is not finite
   and positive, or if `omega` is not finite.
2. Computes the result into a candidate, not into `q`.
3. Normalizes the candidate. If that fails, returns `false`.
4. Commits `q = candidate` only on success.

This mirrors `Pid::update`: a bad sample never changes state, so the next
good sample continues as if the bad one never happened. Without the
candidate step, one NaN would poison `q` permanently.

## Constants

| Name            | Value   | Meaning |
|-----------------|---------|---------|
| `kNormEps`      | `1e-12f`| Minimum squared norm for `normalize`. A norm of about 1e-6. |
| `kSmallAngleSq` | `1e-4f` | Threshold on theta² for the series branch (theta of about 0.01 rad). |

A realistic gyro step (2000 deg/s at 8 kHz is about 0.0044 rad) is below
the threshold and takes the cheap branch. A 90 degree rotation takes the
exact branch.

(Verify `kSmallAngleSq` against the value in `constants.h` and update this
table if they differ.)

## Overflow and edge behavior

- A huge finite input (for example a component of `1e20f`) overflows the
  squared norm to infinity, so `normalize` returns `false` even though the
  input was finite. Acceptable for gyro and accelerometer ranges.
- A huge finite `omega * dt` can overflow `theta²` to infinity. The trig
  branch then produces NaN, `normalize` rejects it, and `integrateGyro`
  returns `false` safely.
- Infinite `n2` would otherwise give `1/sqrt(n2) = 0` and `inf * 0 = NaN`,
  which is why `isFinite(n2)` is part of the guard.

All finite checks rely on IEEE semantics (`x - x == 0` is false for NaN and
infinity). `-ffast-math` must not be used.

## Known gaps

- **No accelerometer correction yet.** Gyro-only integration drifts. The
  Mahony-style correction (predicted gravity `rotate(~q, {0,0,1})` against
  the measured direction, error from `cross`) is the next step. The sign must
  be pinned by a test, since the wrong sign diverges.
- **Yaw has no reference** until a magnetometer or GPS heading is added.
- **No `Euler` struct or `toEuler` yet.** Euler angles are for telemetry
  only; clamp the `asin` argument when it is written.
- **No quaternion error function** (`~q_current * q_target` with the
  `w < 0` shortest-path flip) until angle mode.
- **`dt` is passed per call** to `integrateGyro`. The planned
  `AttitudeEstimator` will validate and store it once.
- **Failure is only reported, not counted.** A bad-sample counter for
  failsafe belongs in the estimator class.
- **Unit length is a precondition** for `rotate` and `~`. Nothing checks it.

## Test notes

`tests/test_quat.cpp` and `tests/test_vec3.cpp`. Expected values are worked
out by hand, not copied from the code's output. Float comparisons use
`EXPECT_NEAR`; exact comparison is used only where the arithmetic is exact
(small integers) and for "unchanged on failure" checks.

Quat tests cover:

- `i*j = k`, `j*k = i`, `k*i = j` and the three reverses (this catches a
  swapped y/z, a bug that survived several review rounds)
- `i*i = j*j = k*k = -1`, identity on either side, associativity, norm
  preserved by unit products
- `q * ~q` is identity, `~~q = q`, `~(a*b) = ~b * ~a`
- `rotate`: identity is a no-op, 90 degrees about each axis, length
  preserved, `rotate(~q, rotate(q, v)) = v`, `q` and `-q` rotate
  identically, and the composition test
  `rotate(a*b, v) == rotate(a, rotate(b, v))` that pins the `a * b`
  convention
- `normalize`: valid input, and for zero, tiny, NaN in each component,
  infinity and huge finite input: returns `false` and the object is
  bit-for-bit unchanged
- `quatFromRotVec`: zero gives identity, 90 degrees about each axis, norm
  is 1, series and exact branches agree on both sides of the threshold,
  ten small steps equal one large step
- `integrateGyro`: bad `dt` and bad `omega` leave `q` unchanged and the
  next good sample works, a constant 1 rad/s about z for 1 s gives
  `(0.8776, 0, 0, 0.4794)`, and the norm stays about 1 after 100,000 steps

Vec3 tests cover the unit-axis cross cases and reverses, `cross` of
parallel vectors, `dot({1,2,3},{4,5,6}) = 32`, `length({3,4,0}) = 5`,
`normalize({3,4,0}) = {0.6,0.8,0}`, and `isFinite` with NaN and infinity in
each component.