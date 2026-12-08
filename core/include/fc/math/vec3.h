#pragma once
#include <type_traits>
#include <cmath>
#include <fc/math/constants.h>
#include <fc/math/utils.h>

namespace fc{
    struct Vec3 {
        float x=0.0f;
        float y=0.0f;
        float z=0.0f;

        Vec3 operator+(const Vec3& rhs) const{
            return{
                x+rhs.x,
                y+rhs.y,
                z+rhs.z
            };
        }

        Vec3 operator-(const Vec3& rhs) const{
            return{
                x-rhs.x,
                y-rhs.y,
                z-rhs.z
            };
        }

        Vec3 operator*(float s) const {
            return { x*s, y*s, z*s };
        }
    };
    static_assert(sizeof(Vec3) == 12);
    static_assert(std::is_trivially_copyable_v<Vec3>);
    static_assert(std::is_standard_layout_v<Vec3>);
    static_assert(std::is_aggregate_v<Vec3>);

    inline Vec3 cross(const Vec3& a, const Vec3& b){
        return{
            a.y*b.z - a.z*b.y,
            a.z*b.x - a.x*b.z,
            a.x*b.y - a.y*b.x
        };
    }
    
    inline Vec3 operator*(float s, const Vec3& v) {
        return v * s;
    }

    inline float dot(const Vec3& a, const Vec3& b){
        return a.x*b.x + a.y*b.y + a.z*b.z;
    }

    inline float lengthSq(const Vec3& v){
        return dot(v, v);
    }

    inline float length(const Vec3& v){
        return std::sqrt(lengthSq(v));
    }

    [[nodiscard]]inline bool normalize(Vec3& v){
        float n2=v.x*v.x + v.y*v.y + v.z*v.z;
        if (!(n2>kNormEps && fc::isFinite(n2)))
            return false;
        float inv=1.0f/std::sqrt(n2);
        v.x*=inv; v.y*=inv; v.z*=inv;
        return true;
    }

    [[nodiscard]] inline bool isFinite(const Vec3& v){
        return(isFinite(v.x) && isFinite(v.y) && isFinite(v.z));
    }
}