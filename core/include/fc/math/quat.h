#pragma once
#include <type_traits>
#include <cmath>

#include <fc/math/constants.h>
#include <fc/math/utils.h>
#include <fc/math/vec3.h>

namespace fc{
    //Body axes:  FRD (x forward, y right, z down)
    //World axes: NED (x north, y east, z down)
    //Euler angles: ZYX aerospace (yaw, then pitch, then roll), angles in radians
    //Identity quaternion = body aligned with world (drone level)
    struct Quat{
        float w=1.0f;
        float x=0.0f;
        float y=0.0f;
        float z=0.0f;

        //Hamilton product
        Quat operator*(const Quat& rhs) const{
            return{
                w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z, // w (scalar)
                w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y, // x (i)
                w * rhs.y - x * rhs.z + y * rhs.w + z * rhs.x, // y (j)
                w * rhs.z + x * rhs.y - y * rhs.x + z * rhs.w  // z (k)
            };
        }

        //Conjugation
        Quat operator~() const{
            return{
                w, -x, -y, -z
            };
        }
    };
    static_assert(sizeof(Quat) == 16);
    static_assert(std::is_trivially_copyable_v<Quat>);
    static_assert(std::is_standard_layout_v<Quat>);
    static_assert(std::is_aggregate_v<Quat>);

    [[nodiscard]]inline bool normalize(Quat& q){
        float n2=q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
        if (!(n2>kNormEps && fc::isFinite(n2)))
            return false;
        float inv=1.0f/std::sqrt(n2);
            q.w*=inv; q.x*=inv; q.y*=inv; q.z*=inv;
        return true;
    }
    
    inline Vec3 rotate(const Quat& q, const Vec3& v){
        Vec3 u={q.x, q.y, q.z};
        Vec3 t=2.0f*cross(u, v);
        return v + q.w * t + cross(u, t);
    }

    inline Quat quatFromRotVec(const Vec3& v){
        float thetaSq=v.x*v.x + v.y*v.y + v.z*v.z;
        float w, s;
        if(thetaSq < kSmallAngleSq){
            w=1.0f - thetaSq/8.0f;
            s=0.5f - thetaSq/48.0f;
        }
        else{
            float theta=std::sqrt(thetaSq);
            float halftheta=0.5f*theta;
            w=std::cos(halftheta);
            s=std::sin(halftheta)/theta;
        }
        return{w, v.x*s, v.y*s, v.z*s};
    }

    [[nodiscard]]inline bool integrateGyro(Quat& q, const Vec3& omega, float dt){
        if(!(isFinite(dt) && dt>0.0f && isFinite(omega)))
            return false;
        Quat candidate=q*quatFromRotVec(omega*dt);
        if(!normalize(candidate))
            return false;
        q=candidate;
        return true;
    }
}