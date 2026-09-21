// guidance.h — waypoint-based PD guidance law for autonomous rendezvous.
//
// Mission profile (a simplified version of a real RPOD sequence):
//   1. Fly from the initial offset to a HOLD POINT 150 m below the target.
//   2. When captured there, continue to FINAL APPROACH 15 m out.
//   3. When captured at final approach, declare DOCKED.
//
// Control law per axis:  u = -kp * (r - r_waypoint) - kd * v
// saturated at u_max (thruster limit). Gains are chosen so the closed loop
// is roughly critically damped on the orbital timescale, and kp is large
// enough to overcome the 3*n^2 gravity-gradient term in the radial axis.

#pragma once

#include "cw.h"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

struct Waypoint {
    Vec3 pos;          // LVLH position, meters
    const char* name;
    double tol;        // capture radius, meters
    double vmax;       // max speed (m/s) allowed to advance past this waypoint
};

class RendezvousGuidance {
public:
    // n: mean motion of the reference orbit (rad/s), needed for the
    // gravity-gradient feedforward term.
    explicit RendezvousGuidance(double n)
        : n_(n)
        , kp_(2.0e-5)      // 1/s^2 — net radial stiffness stays positive
        , kd_(9.0e-3)      // 1/s   — ~critical damping: kd ≈ 2*sqrt(kp)
        , u_max_(0.02)     // m/s^2 — thruster saturation
        , wp_(0)
        , dv_(0.0)
        , docked_(false) {
        waypoints_.push_back({{-150.0, 0.0, 0.0}, "HOLD POINT", 5.0, 1.0});
        waypoints_.push_back({{-15.0, 0.0, 0.0}, "FINAL APPROACH", 2.0, 0.3});
        waypoints_.push_back({{0.0, 0.0, 0.0}, "DOCKING", 0.5, 0.1});
    }

    // Compute the control acceleration for this step and advance the mission
    // phase if the current waypoint is captured. Also accumulates delta-v.
    Vec3 update(const State6& s, double dt) {
        const Vec3 zero = {0.0, 0.0, 0.0};
        if (docked_) return zero;

        const Waypoint& w = waypoints_[wp_];
        const double dx = s[0] - w.pos[0];
        const double dy = s[1] - w.pos[1];
        const double dz = s[2] - w.pos[2];
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double spd =
            std::sqrt(s[3] * s[3] + s[4] * s[4] + s[5] * s[5]);

        if (dist < w.tol && spd < w.vmax) {
            if (wp_ + 1 < waypoints_.size()) {
                wp_++;  // advance to the next waypoint
            } else {
                docked_ = true;
                return zero;
            }
        }

        const Waypoint& t = waypoints_[wp_];
        double ux = -kp_ * (s[0] - t.pos[0]) - kd_ * s[3];
        double uy = -kp_ * (s[1] - t.pos[1]) - kd_ * s[4];
        double uz = -kp_ * (s[2] - t.pos[2]) - kd_ * s[5];

        // Feedforward: cancel the radial gravity-gradient term (3*n^2*x).
        // Without this, PD control settles with a steady-state offset —
        // the thrusters would fight gravity forever and never quite reach
        // the waypoint. (The z-channel's -n^2*z term is restoring, so it
        // needs no compensation.)
        ux -= 3.0 * n_ * n_ * s[0];

        // Thruster saturation: cap the magnitude, keep the direction.
        const double mag = std::sqrt(ux * ux + uy * uy + uz * uz);
        if (mag > u_max_) {
            const double k = u_max_ / mag;
            ux *= k; uy *= k; uz *= k;
        }

        dv_ += std::sqrt(ux * ux + uy * uy + uz * uz) * dt;
        return {ux, uy, uz};
    }

    const std::vector<Waypoint>& waypoints() const { return waypoints_; }
    const Waypoint& current_waypoint() const { return waypoints_[wp_]; }
    std::size_t waypoint_index() const { return wp_; }
    double delta_v_used() const { return dv_; }  // m/s
    bool docked() const { return docked_; }

    std::string phase() const {
        if (docked_) return "DOCKED";
        return std::string("RENDEZVOUS -> ") + waypoints_[wp_].name;
    }

private:
    double n_;  // mean motion, rad/s
    double kp_, kd_, u_max_;
    std::vector<Waypoint> waypoints_;
    std::size_t wp_;
    double dv_;
    bool docked_;
};
