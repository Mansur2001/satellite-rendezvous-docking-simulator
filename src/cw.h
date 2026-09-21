// cw.h — Clohessy-Wiltshire relative orbital dynamics.
//
// Frame: LVLH centered on the target satellite (target at origin).
//   x — radial      (outward, away from Earth)
//   y — along-track (direction of orbital motion)
//   z — cross-track (completes the right-handed frame)
// Units: meters, meters/second. Assumes the target is in a circular orbit.
//
// The CW equations describe how a nearby "chaser" spacecraft drifts relative
// to the target under gravity-gradient and Coriolis effects:
//
//   x'' =  2*n*y' + 3*n^2*x + ux
//   y'' = -2*n*x'          + uy
//   z'' = -n^2*z           + uz
//
// where n is the mean motion of the reference orbit and u is control
// acceleration (thrusters). This is the standard linearized model used for
// real rendezvous / proximity-operations design.

#pragma once

#include <array>

using Vec3   = std::array<double, 3>;  // 3-vector
using State6 = std::array<double, 6>;  // [x, y, z, vx, vy, vz]

// Control + natural acceleration of the chaser in the LVLH frame.
inline Vec3 cw_accel(const State6& s, const Vec3& u, double n) {
    const double x = s[0], y = s[1], z = s[2];
    const double vx = s[3], vy = s[4], vz = s[5];
    (void)y; (void)vz;  // y, vz don't appear in the accel terms
    return {
        2.0 * n * vy + 3.0 * n * n * x + u[0],  // radial: Coriolis + gravity gradient
        -2.0 * n * vx + u[1],                    // along-track: Coriolis
        -n * n * z + u[2]                        // cross-track: harmonic oscillator
    };
}

// Time derivative of the 6-element state: [vx, vy, vz, ax, ay, az].
inline State6 cw_deriv(const State6& s, const Vec3& u, double n) {
    const Vec3 a = cw_accel(s, u, n);
    return {s[3], s[4], s[5], a[0], a[1], a[2]};
}

// Classical 4th-order Runge-Kutta step. Control u is held constant over dt,
// which is fine for small dt (we use 0.5 s).
inline State6 rk4_step(const State6& s, const Vec3& u, double n, double dt) {
    const State6 k1 = cw_deriv(s, u, n);
    State6 s2, s3, s4;
    for (int i = 0; i < 6; i++) s2[i] = s[i] + 0.5 * dt * k1[i];
    const State6 k2 = cw_deriv(s2, u, n);
    for (int i = 0; i < 6; i++) s3[i] = s[i] + 0.5 * dt * k2[i];
    const State6 k3 = cw_deriv(s3, u, n);
    for (int i = 0; i < 6; i++) s4[i] = s[i] + dt * k3[i];
    const State6 k4 = cw_deriv(s4, u, n);
    State6 out;
    for (int i = 0; i < 6; i++)
        out[i] = s[i] + dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    return out;
}
