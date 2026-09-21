// test_mission.cpp — headless test of the mission logic (no graphics).
//
// Flies the full rendezvous from the initial state with the real guidance law
// and CW dynamics. Passes if the chaser docks within 2 hours of sim time.
// Run: ./mission_test   (exit code 0 = docked)

#include "cw.h"
#include "guidance.h"

#include <cmath>
#include <cstdio>

int main() {
    constexpr double N = 0.00113;  // mean motion, rad/s
    constexpr double DT = 0.5;     // physics step, s

    State6 s = {-600.0, 300.0, 80.0, 0.0, 0.0, 0.0};
    RendezvousGuidance g(N);

    double t = 0.0;
    while (t < 7200.0 && !g.docked()) {
        const Vec3 u = g.update(s, DT);
        s = rk4_step(s, u, N, DT);
        t += DT;
    }

    const double range =
        std::sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    std::printf("t=%.0fs  docked=%d  final_range=%.2fm  delta_v=%.2fm/s\n", t,
                g.docked() ? 1 : 0, range, g.delta_v_used());
    return g.docked() ? 0 : 1;
}
