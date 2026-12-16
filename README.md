# Rendezvous Visualizer

A real-time 3D simulation of autonomous satellite rendezvous, built in C++.
A chaser spacecraft flies a three-waypoint approach (hold point → final approach
→ docking) to the target station, using real orbital mechanics — no faked motion.

## What's actually simulated

- **Clohessy-Wiltshire relative dynamics** — the linearized equations of motion
  for a spacecraft near a target in circular orbit, covering gravity-gradient
  and Coriolis effects. Integrated with 4th-order Runge-Kutta at a fixed 0.5 s
  step.
- **PD guidance law** with thruster saturation — the chaser autonomously flies
  the waypoint sequence. Gains are tuned for the orbital timescale and chosen
  to overcome the radial gravity-gradient term.
- **Telemetry** — range, range rate, delta-v used, mission phase, all live.

The scenario (400 km circular LEO, R-bar approach) mirrors the rendezvous /
proximity-operations problem that satellite-servicing vehicles fly.

## Controls

| Input | Action |
|---|---|
| `1`–`5` | Time warp: 1x, 10x, 100x, 500x, 2000x |
| `Space` | Pause / resume |
| `R` | Reset the scenario |
| Mouse drag / wheel | Orbit camera / zoom |

The approach takes ~35 minutes of sim time, so it starts at 500x warp.

## Build

You need a C++17 compiler, CMake ≥ 3.15, and git. raylib is fetched
automatically — nothing to install manually.

**macOS** (with Homebrew):
```
brew install cmake
cmake -B build && cmake --build build
./build/rendezvous
```

**Linux** (Ubuntu/Debian):
```
sudo apt install build-essential cmake git \
  libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev \
  libxcursor-dev libxi-dev
cmake -B build && cmake --build build
./build/rendezvous
```

**Windows**: install Visual Studio 2022 (with C++ tools) and CMake, then
```
cmake -B build
cmake --build build --config Release
.\build\Release\rendezvous.exe
```

## Web

The visualizer also builds to WebAssembly with the [Emscripten SDK](https://emscripten.org/)
(this repo is built with **3.1.74**). On the web the frame loop is
`emscripten_set_main_loop`, so the page does not need ASYNCIFY. Desktop
builds still use the blocking loop, and `mission_test` is unchanged.

```
# once per shell, after installing emsdk
source /path/to/emsdk/emsdk_env.sh

./scripts/build-web.sh
```

That writes `site/index.html`, `site/index.js`, and `site/index.wasm`.
The same configure step is the `web` CMake preset:

```
emcmake cmake --preset web
cmake --build --preset web
```

Then copy `build-web/index.{html,js,wasm}` into `site/` (the script does this).

Wasm will not load from `file://`. Serve the folder:

```
python3 -m http.server -d site 8080
```

Open http://localhost:8080. The canvas fills the browser window and follows
resizes. Click the page if the keys do not respond yet.

| Input | Action |
|---|---|
| `1`–`5` | Time warp: 1x, 10x, 100x, 500x, 2000x |
| `Space` | Pause / resume |
| `R` | Reset the scenario |
| Mouse drag / wheel | Orbit camera / zoom |

`site/` is already populated, so a host with no Emscripten toolchain can
publish it as a static site. From the repo root:

```
vercel deploy
```

`vercel.json` sets an empty build command, publishes `site/`, and serves
`index.wasm` as `application/wasm`.

GitHub Actions (`.github/workflows/web.yml`) rebuilds the site with emsdk
3.1.74 on every push and pull request and uploads `site/` as the
`rendezvous-web` artifact. On a push, if `VERCEL_TOKEN`, `VERCEL_ORG_ID`,
and `VERCEL_PROJECT_ID` are set, it also runs `vercel deploy --prebuilt`.
Missing secrets skip that step instead of failing the job.

## Project layout

```
src/
  cw.h         Clohessy-Wiltshire dynamics + RK4 integrator
  guidance.h   waypoint sequencer + PD control law with saturation
  main.cpp     raylib visualization, camera, HUD, sim loop
test/
  test_mission.cpp   headless test: flies the mission, asserts docking
web/
  shell.html   HTML shell: full-window canvas, title, controls hint
scripts/
  build-web.sh configure, build, and copy the static site into site/
site/          committed static build (index.html, index.js, index.wasm)
```

Run the headless test any time with `./build/mission_test` — it exits 0 only
if the chaser docks within 2 hours of sim time.

## Make it yours (ideas)

- Enforce the approach corridor: abort to the hold point if the chaser
  leaves the cone.
- Log telemetry to CSV and plot range / delta-v in Python.
- Add a 6-DOF attitude model for the chaser.
- Replace the PD law with an LQR controller and compare fuel use.
- Render the Earth below (big sphere, ~6371 km radius at 400 km altitude).
