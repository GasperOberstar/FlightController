#pragma once

namespace fc{
    inline constexpr float kPi = 3.14159265358979f;
    inline constexpr float kNormEps = 1e-12f;
    inline constexpr float kSmallAngleSq = 1e-4f;
    inline constexpr float kGravity       = 1.0f;   // g, accel is expected in g
    inline constexpr float kAccelGateTol  = 0.2f;   // g
    inline constexpr float kAccelGateLoSq = (kGravity - kAccelGateTol) * (kGravity - kAccelGateTol);
    inline constexpr float kAccelGateHiSq = (kGravity + kAccelGateTol) * (kGravity + kAccelGateTol);
    inline constexpr float kBiasLimit = 0.35f;
}