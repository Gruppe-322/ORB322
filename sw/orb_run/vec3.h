/* vec3.h - 3D-vektor og 3x3-matrix til attitude-beregningen */
#pragma once

#include <algorithm>
#include <cmath>

static const double DEG2RAD = M_PI / 180.0;
static const double RAD2DEG = 180.0 / M_PI;

struct Vec3
{
    double x, y, z;

    Vec3 operator+(const Vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
};

struct Mat3
{
    double m[3][3]; /* [række][søjle] */
};

inline double dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Vec3 cross(const Vec3 &a, const Vec3 &b)
{
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

inline double norm(const Vec3 &v) { return std::sqrt(dot(v, v)); }

inline Vec3 normalize(const Vec3 &v)
{
    double n = norm(v);
    if (n < 1e-12)
        return {0.0, 0.0, 0.0};
    return v / n;
}

inline Mat3 transpose(const Mat3 &A)
{
    Mat3 T{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            T.m[r][c] = A.m[c][r];
    return T;
}

inline Mat3 mat_mul(const Mat3 &A, const Mat3 &B)
{
    Mat3 C{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            C.m[r][c] = A.m[r][0] * B.m[0][c] + A.m[r][1] * B.m[1][c] + A.m[r][2] * B.m[2][c];
    return C;
}

inline Vec3 mat_vec_mul(const Mat3 &A, const Vec3 &v)
{
    return {A.m[0][0] * v.x + A.m[0][1] * v.y + A.m[0][2] * v.z,
            A.m[1][0] * v.x + A.m[1][1] * v.y + A.m[1][2] * v.z,
            A.m[2][0] * v.x + A.m[2][1] * v.y + A.m[2][2] * v.z};
}

/* 3x3-matrix ud fra tre søjlevektorer (til TRIAD) */
inline Mat3 make_basis(const Vec3 &col0, const Vec3 &col1, const Vec3 &col2)
{
    Mat3 M{};
    M.m[0][0] = col0.x; M.m[0][1] = col1.x; M.m[0][2] = col2.x;
    M.m[1][0] = col0.y; M.m[1][1] = col1.y; M.m[1][2] = col2.y;
    M.m[2][0] = col0.z; M.m[2][1] = col1.z; M.m[2][2] = col2.z;
    return M;
}

/* Vinkel i radianer mellem to vektorer */
inline double angle_between_rad(const Vec3 &u, const Vec3 &v)
{
    double cos_theta = dot(normalize(u), normalize(v));
    cos_theta = std::max(-1.0, std::min(1.0, cos_theta)); /* hold i [-1, 1], ellers kan acos give NaN */
    return std::acos(cos_theta);
}
