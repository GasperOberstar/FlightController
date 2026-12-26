#pragma once
#include <fc/math/quat.h>
#include <fc/math/vec3.h>

namespace fc{
    struct UpdateResult{
        bool gyroIntegrated=false;
        bool accelUsed=false;
    };

    class AttitudeEstimator{
    private:
        Quat q_;
        Vec3 integral_;
        float kp_=0.0f;
        float ki_=0.0f; //Precomputed w/ dt [Ki*dt]
        float dt_=0.0f;
        bool configured_=false;
    public:
        [[nodiscard]]bool configure(float kp, float ki, float dt);
        [[nodiscard]]UpdateResult update(const Vec3& gyro, const Vec3& accel);
        void reset(...);
        Quat attitude() const;
    };
}