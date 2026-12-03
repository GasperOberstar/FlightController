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
        float w, x, y, z;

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

        //Normalization
        Quat operator!() const{
            float n2=w*w + x*x + y*y + z*z;
            if (!(n2>kNormEps && fc::isFinite(n2)))
                return{1.0f,0.0f,0.0f,0.0f};
            float inv=1.0f/std::sqrt(n2);
            return{w*inv, x*inv, y*inv, z*inv};
        }

    };
    static_assert(sizeof(Quat) == 16);
    static_assert(std::is_trivially_copyable_v<Quat>);
    static_assert(std::is_standard_layout_v<Quat>);

    inline Vec3 rotate(const Quat& q, const Vec3& v){
        Vec3 u={q.x, q.y, q.z};
        Vec3 t=2.0f*cross(u, v);
        return v + q.w * t + cross(u, t);
    }
}