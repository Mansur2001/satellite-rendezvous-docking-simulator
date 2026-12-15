// main.cpp — real-time 3D rendezvous visualizer.
//
// Simulates a chaser satellite performing an autonomous rendezvous with a
// target using Clohessy-Wiltshire relative dynamics and a PD guidance law,
// rendered live with raylib.
//
// Controls:
//   1..5   time warp (1x, 10x, 100x, 500x, 2000x)
//   Space  pause / resume
//   R      reset the scenario
//   Mouse  drag to orbit the camera, wheel to zoom

#include "raylib.h"
#include "rlgl.h"  // for rlSetClipPlanes
#include "cw.h"
#include "guidance.h"

#if defined(__EMSCRIPTEN__)
#include <emscripten/emscripten.h>
#include <emscripten/html5.h>
#endif

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

constexpr double MEAN_MOTION = 0.00113;  // rad/s — ~400 km circular LEO
constexpr double PHYS_DT     = 0.5;      // physics timestep, seconds
constexpr double TRAIL_EVERY = 5.0;      // sim-seconds between trail points
constexpr std::size_t TRAIL_MAX = 4000;

const State6 CHASER_0 = {-600.0, 300.0, 80.0, 0.0, 0.0, 0.0};
const double WARPS[] = {1.0, 10.0, 100.0, 500.0, 2000.0};

// LVLH (x = radial, y = along-track, z = cross-track) -> raylib scene coords
// (raylib is y-up, so radial maps to scene Y).
Vector3 toScene(double x, double y, double z) {
    return {static_cast<float>(z), static_cast<float>(x), static_cast<float>(y)};
}
Vector3 toScene(const State6& s) { return toScene(s[0], s[1], s[2]); }

struct Sim {
    State6 chaser = CHASER_0;
    RendezvousGuidance guidance{MEAN_MOTION};
    std::vector<Vector3> trail;
    double t = 0.0;          // sim time, seconds
    double trailClock = 0.0;
    int warpIdx = 3;         // start at 500x — the approach takes ~35 sim-minutes
    bool paused = false;

    void reset() {
        chaser = CHASER_0;
        guidance = RendezvousGuidance(MEAN_MOTION);
        trail.clear();
        t = 0.0;
        trailClock = 0.0;
        paused = false;
    }

    void step(double dt) {
        const Vec3 u = guidance.update(chaser, dt);
        chaser = rk4_step(chaser, u, MEAN_MOTION, dt);
        t += dt;
        trailClock += dt;
        if (trailClock >= TRAIL_EVERY) {
            trailClock = 0.0;
            trail.push_back(toScene(chaser));
            if (trail.size() > TRAIL_MAX) trail.erase(trail.begin());
        }
    }
};

struct App {
    Camera3D camera{};
    std::vector<Vector3> stars;
    Sim sim;
};

App* g_app = nullptr;

void drawSatellite(Vector3 pos, float body, Color bodyCol, Color panelCol) {
    DrawCube(pos, body, body, body, bodyCol);
    DrawCubeWires(pos, body, body, body, DARKGRAY);
    // solar wings extend along cross-track (scene X)
    const float wing = body * 2.2f;
    DrawCube({pos.x - body * 1.6f, pos.y, pos.z}, wing, body * 0.12f,
             body * 1.4f, panelCol);
    DrawCube({pos.x + body * 1.6f, pos.y, pos.z}, wing, body * 0.12f,
             body * 1.4f, panelCol);
}

std::string fmtTime(double t) {
    const int s = static_cast<int>(t);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "T+%02d:%02d:%02d", s / 3600, (s / 60) % 60,
                  s % 60);
    return buf;
}

// The shell sizes #canvas with CSS. Raylib 5.5 does not track that on its
// own, so copy the CSS box into the framebuffer when it changes.
void syncCanvasToViewport() {
#if defined(__EMSCRIPTEN__)
    double cssW = 0.0;
    double cssH = 0.0;
    if (emscripten_get_element_css_size("#canvas", &cssW, &cssH) !=
        EMSCRIPTEN_RESULT_SUCCESS) {
        return;
    }
    const int w = static_cast<int>(cssW);
    const int h = static_cast<int>(cssH);
    if (w < 2 || h < 2) return;
    if (w != GetScreenWidth() || h != GetScreenHeight()) {
        SetWindowSize(w, h);
    }
#else
    (void)0;
#endif
}

void updateDrawFrame() {
    syncCanvasToViewport();

    App& app = *g_app;
    Sim& sim = app.sim;

    // ---- input ----
    if (IsKeyPressed(KEY_ONE)) sim.warpIdx = 0;
    if (IsKeyPressed(KEY_TWO)) sim.warpIdx = 1;
    if (IsKeyPressed(KEY_THREE)) sim.warpIdx = 2;
    if (IsKeyPressed(KEY_FOUR)) sim.warpIdx = 3;
    if (IsKeyPressed(KEY_FIVE)) sim.warpIdx = 4;
    if (IsKeyPressed(KEY_SPACE)) sim.paused = !sim.paused;
    if (IsKeyPressed(KEY_R)) sim.reset();
    UpdateCamera(&app.camera, CAMERA_ORBITAL);

    // ---- physics: fixed-step accumulator so sim speed is warp-exact ----
    if (!sim.paused) {
        double budget = GetFrameTime() * WARPS[sim.warpIdx];
        if (budget > 40.0) budget = 40.0;  // avoid spiral of death
        while (budget >= PHYS_DT) {
            sim.step(PHYS_DT);
            budget -= PHYS_DT;
        }
    }

    // ---- derived telemetry ----
    const double rx = sim.chaser[0], ry = sim.chaser[1], rz = sim.chaser[2];
    const double vx = sim.chaser[3], vy = sim.chaser[4], vz = sim.chaser[5];
    const double range = std::sqrt(rx * rx + ry * ry + rz * rz);
    const double rangeRate =
        range > 1e-6 ? (rx * vx + ry * vy + rz * vz) / range : 0.0;

    const int W = GetScreenWidth();
    const int H = GetScreenHeight();

    // ---- draw ----
    BeginDrawing();
    ClearBackground({8, 10, 16, 255});

    BeginMode3D(app.camera);
    for (const auto& s : app.stars) DrawPoint3D(s, {90, 100, 130, 255});

    // approach corridor: wireframe cone along the R-bar toward the target
    {
        const Vector3 apex = {0, 0, 0};
        const float c = 8.0f, d = -160.0f;  // 16 m square at 160 m out
        const Vector3 corners[4] = {
            {-c, d, -c}, {c, d, -c}, {c, d, c}, {-c, d, c}};
        for (int i = 0; i < 4; i++) {
            DrawLine3D(apex, corners[i], {70, 70, 90, 255});
            DrawLine3D(corners[i], corners[(i + 1) % 4], {70, 70, 90, 255});
        }
    }

    // waypoint markers (capture radius shown as wireframe sphere)
    {
        const auto& wps = sim.guidance.waypoints();
        for (std::size_t i = 0; i < wps.size(); i++) {
            const bool active = (i == sim.guidance.waypoint_index());
            DrawSphereWires(
                toScene(wps[i].pos[0], wps[i].pos[1], wps[i].pos[2]),
                static_cast<float>(wps[i].tol), 12, 12,
                active ? LIME : Color{60, 60, 70, 255});
        }
    }

    // flown trajectory
    for (std::size_t i = 1; i < sim.trail.size(); i++)
        DrawLine3D(sim.trail[i - 1], sim.trail[i], SKYBLUE);

    // guidance tether: chaser -> active waypoint
    if (!sim.guidance.docked()) {
        const Waypoint& w = sim.guidance.current_waypoint();
        DrawLine3D(toScene(sim.chaser),
                   toScene(w.pos[0], w.pos[1], w.pos[2]), Fade(LIME, 0.35f));
    }

    drawSatellite({0, 0, 0}, 5.0f, LIGHTGRAY, GOLD);          // target
    drawSatellite(toScene(sim.chaser), 2.5f, ORANGE,          // chaser
                  {200, 120, 40, 255});

    EndMode3D();

    // ---- HUD ----
    DrawText("RENDEZVOUS VISUALIZER - Clohessy-Wiltshire proximity ops", 12,
             12, 20, RAYWHITE);
    char buf[128];
    std::snprintf(buf, sizeof(buf), "phase: %s",
                  sim.guidance.phase().c_str());
    DrawText(buf, 12, 44, 18, sim.guidance.docked() ? LIME : SKYBLUE);
    std::snprintf(buf, sizeof(buf), "range: %.1f m   range rate: %+.2f m/s",
                  range, rangeRate);
    DrawText(buf, 12, 68, 18, RAYWHITE);
    std::snprintf(buf, sizeof(buf), "%s   warp: %.0fx%s   delta-v: %.2f m/s",
                  fmtTime(sim.t).c_str(), WARPS[sim.warpIdx],
                  sim.paused ? "   PAUSED" : "", sim.guidance.delta_v_used());
    DrawText(buf, 12, 92, 18, RAYWHITE);
    DrawText("axes - Y: radial (R-bar) | Z: along-track (V-bar) | X: "
             "cross-track",
             12, H - 44, 16, GRAY);
    DrawText("1-5 warp | SPACE pause | R reset | drag orbit | wheel zoom",
             12, H - 22, 16, GRAY);

    if (sim.guidance.docked()) {
        const char* msg = "RENDEZVOUS COMPLETE - press R to fly again";
        DrawText(msg, W / 2 - MeasureText(msg, 22) / 2, H / 2 - 11, 22,
                 LIME);
    }

    EndDrawing();
}

}  // namespace

int main() {
#if defined(__EMSCRIPTEN__)
    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
#endif

    const int W = 1280, H = 800;
    InitWindow(W, H, "Rendezvous Visualizer — Clohessy-Wiltshire Proximity Ops");
#if !defined(__EMSCRIPTEN__)
    SetTargetFPS(60);
#endif
    rlSetClipPlanes(0.1f, 20000.0f);

    static App app;
    app.camera.position = {480.0f, 360.0f, 480.0f};
    app.camera.target = {30.0f, -220.0f, 110.0f};
    app.camera.up = {0.0f, 1.0f, 0.0f};
    app.camera.fovy = 45.0f;
    app.camera.projection = CAMERA_PERSPECTIVE;

    // starfield backdrop
    for (int i = 0; i < 600; i++) {
        const float th = static_cast<float>(GetRandomValue(0, 628)) / 100.0f;
        const float ph = static_cast<float>(GetRandomValue(-157, 157)) / 100.0f;
        const float r = static_cast<float>(GetRandomValue(1200, 1800));
        app.stars.push_back(
            {r * cosf(ph) * cosf(th), r * sinf(ph), r * cosf(ph) * sinf(th)});
    }

    g_app = &app;

#if defined(__EMSCRIPTEN__)
    EM_ASM({
        var splash = document.getElementById("splash");
        if (splash) splash.hidden = true;
        document.title = "Rendezvous Visualizer";
        var canvas = document.getElementById("canvas");
        if (canvas) canvas.focus();
    });
    // fps 0: browser requestAnimationFrame. simulate_infinite_loop keeps the page alive.
    emscripten_set_main_loop(updateDrawFrame, 0, 1);
#else
    while (!WindowShouldClose()) updateDrawFrame();
    CloseWindow();
#endif
    return 0;
}
