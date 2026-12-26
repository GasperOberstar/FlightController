#include <fc/attitude_estimator.h>
#include <fc/math/utils.h>
#include <fc/math/constants.h>

namespace fc{
    bool AttitudeEstimator::configure(float kp, float ki, float dt){
        if(!(isFinite(dt) && isFinite(kp) && isFinite(ki) && 
        dt>0.0f && kp>=0.0f && ki>=0.0f && isFinite(ki*dt)))
            return false;
        kp_=kp;
        ki_=ki*dt;
        dt_=dt;
        configured_=true;
        return true;
    }

    UpdateResult AttitudeEstimator::update(const Vec3& gyro, const Vec3& accel){
        if(!(configured_ && isFinite(gyro)))
            return UpdateResult{false, false};

        Vec3 omega=gyro;
        Vec3 integralCand=integral_;
        bool accelUsed=false;

        Vec3 aDown=accel*(-1.0f);
        const float magSq = lengthSq(accel);
        const bool gatePass = magSq >= kAccelGateLoSq && magSq <= kAccelGateHiSq;
        if(isFinite(accel) && normalize(aDown) && gatePass){
            Vec3 gPred=rotate(~q_,{0.0f,0.0f,1.0f});
            Vec3 err=cross(aDown, gPred);
            integralCand=integralCand + ki_*err;
            integralCand.x=clamp(integralCand.x, -kBiasLimit, kBiasLimit);
            integralCand.y=clamp(integralCand.y, -kBiasLimit, kBiasLimit);
            integralCand.z=clamp(integralCand.z, -kBiasLimit, kBiasLimit);
            omega=gyro + kp_*err + integralCand;
            accelUsed=true;
        }
        else{
            omega=gyro + integralCand;
        }

        Quat qCand=q_;
        if(!integrateGyro(qCand, omega, dt_))
            return UpdateResult{false, false};
        q_=qCand;
        integral_=integralCand;

        return UpdateResult{true, accelUsed};
    }
}