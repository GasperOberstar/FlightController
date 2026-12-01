#pragma once
#include <type_traits>
#include <cmath>

namespace fc{
    struct Vec3 {
        float x, y, z;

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
}
