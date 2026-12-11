// sin and cos with the same float results as the game.

#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

namespace ap::sim {
#if defined(_WIN32) || defined(AP_SIM_CRT_TRIG)
    // sin of the game (calls the same sinf)
    inline float gsin(float x) { return ::sinf(x); }
    // cos of the game (calls the same cosf)
    inline float gcos(float x) { return ::cosf(x); }
#else
    namespace gdmath_detail {
        inline double (*volatile const g_sin)(double) = ::sin;
        inline double (*volatile const g_cos)(double) = ::cos;
    }
    // sin with the same float result as the game, outside windows
    inline float gsin(float x) { return static_cast<float>(gdmath_detail::g_sin(static_cast<double>(x))); }
    // cos with the same float result as the game, outside windows
    inline float gcos(float x) { return static_cast<float>(gdmath_detail::g_cos(static_cast<double>(x))); }
#endif
    // computes the cosine and sine of an angle
    inline void gcosSin(float x, float& c, float& s) {
        struct Entry {
            uint32_t key;
            bool used;
            float c;
            float s;
        };
        static thread_local Entry table[4096] = {};
        uint32_t bits;
        std::memcpy(&bits, &x, sizeof bits);
        Entry& e = table[(bits * 2654435761u) >> 20];
        if (!e.used || e.key != bits) {
            e.key = bits;
            e.used = true;
            e.c = gcos(x);
            e.s = gsin(x);
        }
        c = e.c;
        s = e.s;
    }
    // sin in double precision
    inline double gsin(double x) { return std::sin(x); }
    // cos in double precision
    inline double gcos(double x) { return std::cos(x); }
}
