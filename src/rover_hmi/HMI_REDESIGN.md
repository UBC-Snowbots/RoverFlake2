# HMI redesign: static Dear ImGui operator interface

Status: **design / planning** (2026-12-06). Nothing here is built yet.

This document records the plan for the replacement of `rover_hmi_core` (the Qt plugin HMI, removed in
#268). It covers what to carry over, the toolkit choice, the architecture, video, the virtual twin, and
Nav2 integration.

The old code is still readable from git, from the commit just before the removal:

```bash
git show 2880bb4^:src/rover_hmi_core/src/<path>      # one file
git archive 2880bb4^ src/rover_hmi_core | tar -x -C /tmp/old_hmi   # whole package
```

---

## 1. Why replace it

`rover_hmi_core` had ~30 pluginlib modules. The panels themselves were mostly reasonable; the weight was
in the framework around them and in things an HMI shouldn't own.

**Framework (~2,500 lines that a static HMI doesn't need):**
- A dwindle tiling window manager inside the app (`tiling_container.cpp` 1,558 lines, `dwindle_tree`,
  `layout_store`), saved JSON layouts, runtime `/hmi/load_layout` and `/hmi/show_panels` topics.
- "Wall mode": three instances broadcasting layout save/load snapshots to each other over DDS.
- Per-module `saveState`/`restoreState`, tiling-op hooks, a keybinding overlay, a font-scale cache.
- pluginlib runtime discovery, for a fixed set of panels that all lived in one package.

This re-implemented i3 inside Qt on a machine that already runs i3 (`setup_scripts/i3/rover_hmi.conf`).

**Responsibilities that don't belong in an HMI:**
- `arm/driver_process.cpp` forked `moteus_driver` from the GUI. Closing a window shouldn't own a hardware driver.
- `moveit/rviz_module.cpp` launched RViz + `robot_state_publisher` and reparented the window with xdotool.
- `science_sim_module` published mock sensor data from the operator UI.
- `spectrometer_module` ran a Python capture/predict pipeline via `QProcess`.
- Arm and power plots duplicated what PlotJuggler already does (`plotjuggler_configs/moteus_arm_plots.xml`).

A lot of the remaining code was QSS strings, `ResizeScaler` font hacks and widget lifecycle.

---

## 2. Goals and non-goals

**Goals**
- **Static.** A fixed set of screens with fixed layouts. No runtime tiling, docking or layout persistence.
  If something needs to move, change the code.
- **Every value shows its age.** Stale data is visibly stale (greyed, age shown). This is built into the
  data layer, not into each panel.
- **One process per monitor** (or one process with fixed windows), placed by i3.
- **The HMI is a client only.** It never launches drivers, simulators or pipelines.
- Integrated video, a virtual twin, and full Nav2 control without RViz.

**Non-goals**
- Replacing RViz / PlotJuggler / Foxglove as *developer* tools. They stay, run separately.
- A plugin system. Panels are compiled in.
- Touchscreen-first UX (see §3, revisit if the base station is touch).

---

## 3. Toolkit: Dear ImGui (+ ImPlot), with caveats

**Why it fits.** A static dashboard is "draw the latest state of N topics every frame", which is exactly
immediate mode. No widget lifecycle, no signal/slot plumbing, no stylesheets. ImPlot covers the few
in-HMI plots. Same OpenGL context hosts video textures and the 3D twin. Small dependency footprint.

**Costs to plan for**
1. **Video is entirely on us.** ImGui only draws textures; decoding and upload are ours (§6). Already
   solved upstream by the ffmpeg decompressor + shared memory.
2. **Continuous redraw.** Cap the frame rate (~30 Hz) with `glfwWaitEventsTimeout` + vsync, or the base
   station burns CPU/GPU for nothing. Staleness displays need periodic redraws anyway, so don't go fully
   event-driven.
3. **No docking.** The docking branch quietly reintroduces the tiling problem. Use fixed
   `SetNextWindowPos/Size` per panel.
4. **Fonts / DPI are manual.** Load one font at a fixed size per monitor at startup.
5. **Weak touch support.** Fine for mouse/keyboard/gamepad.
6. **Safety inputs.** `if (Button("STOP")) publish()` is fine, but the e-stop must not depend on GUI
   focus: keep a gamepad/physical stop as well.
7. **Looks like a dev tool by default.** Spend a little time on a theme (colours, spacing, one font).

**Alternatives considered**
- *Static Qt Widgets.* The bloat came from the architecture, not Qt. A fixed-layout Qt app would also be
  small. ImGui's advantage is that it pushes toward static and simple, and makes overlays trivial.
- *Foxglove / Lichtblick.* Cameras, plots, 3D, maps and publish buttons out of the box; custom panels in
  TypeScript; runs in a browser. Foxglove changed its licensing in 2024 (Lichtblick is the open-source
  fork), so check current terms before depending on it. Rejected mainly because we want one integrated
  C++ operator app.
- *RViz as a library (`rviz_common`).* Qt + Ogre widget; doesn't embed in a GLFW/ImGui app.

**Backend:** GLFW + OpenGL 3.3 (`imgui_impl_glfw` + `imgui_impl_opengl3`). Vulkan works but needs staging
buffers and descriptor sets for every texture, for no benefit here.

**Version note:** ImGui 1.92 reworked texture handling (`ImTextureRef`, backend-managed textures). Casting
a GL texture name to `ImTextureID` still works for user textures; follow the examples of the version we
vendor.

---

## 4. Architecture

```
                 ┌────────────────────── HMI process ───────────────────────┐
 ROS graph ──▶   │ ROS thread (executor)        │ UI thread (GLFW/ImGui/GL) │
 (DDS / SHM)     │  subscriptions, action       │  reads StateStore         │
                 │  clients, service clients    │  uploads textures         │
                 │        │ write                │  draws screens            │
                 │        ▼                      │  enqueues commands ─┐     │
                 │  StateStore: Latest<T>  ◀─────┤ read                │     │
                 │  CommandQueue  ◀──────────────┴─────────────────────┘     │
                 └───────────────────────────────────────────────────────────┘
```

- **ROS thread:** a `MultiThreadedExecutor` (or a single-threaded one) spinning in its own thread. All
  callbacks only write into the state store. No GL, no ImGui.
- **UI thread:** owns the GLFW window and GL context. Each frame: read state, upload any new textures,
  draw. User actions push commands (publish / service call / action goal) onto a queue that the ROS side
  drains, or call thread-safe publishers directly. Never block the UI thread on a service or action.
- **One process per monitor.** Run one HMI instance per screen with a `screen` parameter (e.g.
  `ops`, `arm`, `science`) and let i3 place it by window title, as `rover_hmi.conf` does today. Simpler
  than ImGui multi-viewport.

### 4.1 State store and staleness

```cpp
template <class T>
struct Latest {
  std::mutex m;
  std::shared_ptr<const T> msg;            // last message (ConstSharedPtr, no copy)
  std::chrono::steady_clock::time_point arrived;
  uint64_t seq = 0;                        // bumps on every message
};
```

- Arrival time uses the **steady clock on receipt**, never the sender's header stamp (clock skew between
  machines makes stamps useless for staleness). Same rule as the old `StaleMonitor`.
- Each topic gets a stale threshold (e.g. 0.5 s for wheel states, 3 s for power, 10 s for heart beats).
- A shared helper draws any value with its staleness: normal colour when fresh, greyed + age (`3.2 s`)
  when stale, a distinct "never received" state.
- This is the single most valuable idea from the old HMI; build it first.

---

## 5. Screens and panels

### 5.1 Proposed screens

| Screen | Contents |
|---|---|
| **Ops** (always on) | Drivetrain stop, subsystems/heart, power summary, cameras, nav status strip, comms/staleness overview |
| **Nav / Twin** | Virtual twin (3D + top-down), Nav2 controls, GNSS waypoints |
| **Arm** | Motor status table, command send, config, arm twin view (ghost of commanded pose) |
| **Science** | Science control, pipeline status, sensor readouts |

Persistent strip on every screen: e-stop state, nav state, worst staleness, battery.

### 5.2 Panels to carry over (behaviour and topic contracts, not code)

| Panel | Topics / interfaces | Notes |
|---|---|---|
| Drivetrain stop | pub `/drivetrain/remote_stop` (Bool), sub `/drivetrain/remote_stop_status` | Always visible. Distinct from Nav2 cancel (§8). |
| Subsystems | pub `/heart/request`, sub `/heart/running_subsystems` (`rover_msgs/HeartRequest`); hosts from `rover_manager/config/heart.yaml` | Per-computer up/down + kill/run/restart. Probably the most used panel. |
| Power | sub `/power/status` (`PowerStatus`), pub `/power/module_enable` | Merge old Power Summary + VAW Tree + Wheel Telemetry into one electrical view. |
| Wheel telemetry | sub `/drivetrain/wheel_states` (`WheelStates`) | Part of the electrical view; also colours wheels in the twin. |
| Arm status | sub `/arm/moteus_feedback` (`MoteusArmStatus`) | Table of the 6 joints; faults also colour arm links in the twin. |
| Arm command | pub `/arm/command` (`ArmCommand`), `/arm/hmi_log` | |
| Arm config | pub `/arm/config_update` (`MoteusConfigUpdate`), `/arm/config_refresh` | |
| Arm log | sub `/arm/config_log`, `/arm/hmi_log` | Small scrolling text box. |
| Lights | pub `/lights/cmd`, sub `/lights/feedback` (`Float64MultiArray`) | |
| PTZ | pub `/ptz/control` (`Vector3`: x pan, y tilt, z zoom; sign = direction, 0 = stop) | Press = move, release = stop. |
| Science control | pub `/science/command` (`ScienceModule`) | |
| Science pipeline / readouts | sub `/science/command`, `/science/sensor_data` (`ScienceSensorData`) | Compact readouts; heavy analysis elsewhere. |
| Cameras | sub `/<name>/image_raw_decoded` per camera in `src/cameras/config/cameras.yaml` | §6. Labels/order from a small HMI config. |

The old GNSS Mission panel used `rover_mapping` services (`/mission/*`, `/tag_point`, `/segment_*`), and
`rover_mapping` was removed in #268. GNSS waypoint driving moves to Nav2 `follow_gps_waypoints` (§8).

### 5.3 Dropped or moved out

| Old module | Where it goes |
|---|---|
| Tiling / layouts / wall mode / pluginlib | Gone. Fixed screens + i3. |
| `DriverProcess` (forks `moteus_driver`) | Launch files / heart supervisor. |
| RViz embed | RViz runs separately as a dev tool; operators use the twin (§7). |
| Arm plots, power timeline | PlotJuggler (`plotjuggler_configs/`). Keep at most a few ImPlot sparklines. |
| Science sim | A standalone test node or a rosbag. |
| Spectrometer pipeline (`python_runner`, `curve_builder`, scripts) | A ROS node; the HMI only shows its result. |
| Virtual joystick (Drive) | `drive_control` already takes a gamepad. |
| Vending decoder, Morse viewer, task timers, scoring rubric | Competition-specific. If still needed, a separate "tasks" window, decided per competition. |
| Cat placeholder images | Sorry. |

---

## 6. Video

### 6.1 Pipeline

```
Jetson: camera ─▶ ffmpeg_image_transport (hevc_nvmpi) ─▶ /<cam>/image_raw/ffmpeg ──radio──▶
Base:   image_transport republish (ffmpeg → raw) ─▶ /<cam>/image_raw_decoded ──SHM (iceoryx)──▶ HMI
```

- The decompressor (`src/cameras/launch/jetson_decompressor.launch.py`) stays a separate process.
- Between it and the HMI, frames go over Cyclone DDS shared memory (iceoryx, RouDi running on the base
  station). This avoids the loopback cost: with `MaxMessageSize` 65500 B, a 640×480 BGR frame would
  otherwise be ~15 UDP fragments.
- Not truly zero-copy: `sensor_msgs/Image` isn't a fixed-size type, so Cyclone serializes into the SHM
  chunk and deserializes on receipt (two memcpys per frame). Negligible at these sizes.
- **Keep SHM working:**
  - The HMI must run with the same `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `CYCLONEDDS_URI` as the
    decoder, and RouDi must be up before both. Start them from systemd / the launch file, not by hand.
  - Each machine's generated `network_stuff/dds_profile_cyclone.xml` must contain the `<SharedMemory>`
    block (the template has it; older generated copies may not).
  - A frame must fit in one RouDi mempool chunk. 640×480 BGR (~0.9 MB) should fit the defaults; 1080p
    BGR (~6.2 MB) likely needs a RouDi config file with larger chunks. Check against the iceoryx version.
  - Cyclone only uses SHM for compatible QoS (keep-last, volatile, same host) and silently falls back to
    the network otherwise. Verify by comparing CPU with RouDi up vs down.

### 6.2 Display in ImGui

- **Subscription:** keep-last depth 1, best-effort for display. The ROS callback only stores the
  `ConstSharedPtr` and bumps `seq`; never queue frames.
- **Upload:** one GL texture per camera. On the UI thread, upload only when `seq` changed (not every UI
  frame). Reallocate with `glTexImage2D` on size change, otherwise `glTexSubImage2D`.
- **Row padding:** honour `msg.step` with `GL_UNPACK_ROW_LENGTH` and `GL_UNPACK_ALIGNMENT 1`.
- **Encodings** (check `msg.encoding`; the ffmpeg decoder most likely emits `bgr8`):

  | Encoding | Upload |
  |---|---|
  | `bgr8` / `rgb8` | `GL_BGR` / `GL_RGB` directly, no CPU conversion |
  | `mono8` | `GL_RED` + `GL_TEXTURE_SWIZZLE_RGBA` = R,R,R,1 |
  | `16UC1` (depth) | colormap via CPU LUT or a small shader (`ImDrawList::AddCallback`) |
  | YUV | convert on CPU, or have the decoder output BGR |

- **If uploads stutter** with many large streams: double-buffered pixel-buffer objects per camera. Don't
  start there.
- **Drawing:** aspect-fit inside the panel, then overlays on `GetWindowDrawList()`: camera label, frame
  age, red border + "NO SIGNAL 2.4 s" over the last frame (dimmed) when stale, crosshair, detection boxes.
- **Hidden cameras:** unsubscribe when not on screen.

```cpp
void upload(CamSlot& c) {
  sensor_msgs::msg::Image::ConstSharedPtr img;
  { std::lock_guard l(c.m); if (c.seq == c.uploaded_seq) return; img = c.latest; c.uploaded_seq = c.seq; }
  if (!c.tex) glGenTextures(1, &c.tex);
  glBindTexture(GL_TEXTURE_2D, c.tex);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, img->step / 3);
  if (int(img->width) != c.w || int(img->height) != c.h) {
    c.w = img->width; c.h = img->height;
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, c.w, c.h, 0, GL_BGR, GL_UNSIGNED_BYTE, img->data.data());
  } else {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, c.w, c.h, GL_BGR, GL_UNSIGNED_BYTE, img->data.data());
  }
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
}
// draw: ImGui::Image((ImTextureID)(intptr_t)c.tex, fitted_size);
```

---

## 7. Virtual twin

### 7.1 Decision

A custom OpenGL view inside the HMI for operators. RViz stays a separate developer tool, never embedded.

| Option | Integration | Verdict |
|---|---|---|
| Embed RViz window (old xdotool approach) | Fake; focus/input/stacking problems | No |
| RViz beside the HMI via i3 | None | Dev use only |
| `rviz_common` as a library | Qt/Ogre, doesn't fit GLFW/ImGui | No |
| Foxglove / Lichtblick 3D | Separate app | Debug only |
| Unity | Separate, heavy | Unity stays the simulator |
| **Custom GL view in ImGui** | Full | **Chosen** |

### 7.2 Why it's realistic

- Renders into an off-screen framebuffer shown with `ImGui::Image`, like a camera. Labels via `ImDrawList`.
- Small robots: `chassis.urdf` 17 links, `dev_arm.urdf` 10 links, all STL.
  Triangle counts (measured): big rover ~950k, mini rover ~132k, arm ~345k.
  Drawable as is, but simplify once offline to ~10–20% (meshoptimizer or Blender) for load time and
  integrated GPUs. Operators don't need CAD detail.
- Parts: `urdfdom` (already in the ROS install) for parsing, a ~30-line binary STL loader, one
  flat-shading shader, an orbit/ortho camera, a grid. Estimated first version: 1,000–1,500 lines.

### 7.3 Design

- **Robot pose from our own forward kinematics**, from `/joint_states` + the URDF. Only the world pose
  (`map → odom → base_link`) comes from TF. Reasons:
  1. **Mimic joints.** `robot_state_publisher` doesn't apply `<mimic>` (see `rover_description/CLAUDE.md`).
     Our FK applies the rocker/differential coupling (R = −L, differential = 0.25·L) itself.
  2. **Per-joint staleness.** TF shows the last transform forever; our FK knows each joint's age and can
     grey out stale links.
  3. **Ghost model for free.** The same code draws a translucent second arm from commanded joint values.
- **URDF source:** subscribe to `/robot_description` (transient-local QoS), so the twin matches what's
  running. Resolve `package://` mesh paths with `ament_index_cpp`. If the arm is a separate description,
  load both and attach the arm base via TF or a fixed mount offset.
- **Status colouring from the shared state store:** motor fault → that arm link red; hot wheel → orange;
  stale → grey; whole view tinted red while the drivetrain stop is active.
- **Layers:** grid, robot, ghost arm, LiDAR scan, Nav2 costmaps/plans/footprint (§8), GNSS waypoints,
  optional camera frustums.
- **Camera presets:** chase, top-down (orthographic, used for nav), arm close-up; free orbit optional.
- **Rendering details:** SolidWorks STLs only have face normals, so use flat shading. Honour `scale`
  attributes on meshes. Enable MSAA on the framebuffer or thin rods will shimmer. `ImGuizmo` for a view
  cube, and later for dragging an arm target.

### 7.4 Leave to RViz

MoveIt planning interaction, interactive markers, point clouds, costmap debugging beyond the operator
view, and anything needing RViz's plugin ecosystem.

---

## 8. Nav2 integration (no RViz)

Nav2 isn't set up yet: `rover_navigate` has `simple_planner.py` + a synthetic LiDAR, and
`localization_dev` runs `robot_localization` (UKF + navsat). Design the HMI against Nav2's standard
interfaces now; this code depends only on `nav2_msgs` (installed) and can be written before Nav2 runs.

### 8.1 Commands

| Function | Interface |
|---|---|
| Go to a point | `navigate_to_pose` action (`nav2_msgs/action/NavigateToPose`) |
| Route through several points (one plan) | `navigate_through_poses` action |
| Waypoints with a task at each | `follow_waypoints` action |
| **GNSS waypoints** (main outdoor mode) | `follow_gps_waypoints` action; lat/lon converted through navsat_transform's `fromLL` service |
| Cancel | action cancel; an all-zero goal ID + zero stamp cancels all goals |
| Start / pause / resume / reset Nav2 | `/lifecycle_manager_navigation/manage_nodes` (`ManageLifecycleNodes`), `is_active` |
| Clear costmaps | `/global_costmap/clear_entirely_global_costmap`, `/local_costmap/clear_entirely_local_costmap` |
| Speed limit slider | `/speed_limit` (`nav2_msgs/SpeedLimit`) |
| Reset pose | `robot_localization` `set_pose` service (`/initialpose` is for AMCL only) |

Don't use the bare `/goal_pose` topic (RViz's "2D Goal"): no feedback, no result, no cancel.

### 8.2 Displays

| Display | Source |
|---|---|
| Distance remaining, ETA, recoveries, elapsed time | action feedback |
| What it's doing (planning, following, spinning, backing up) | `/behavior_tree_log` |
| Global plan | `/plan` (`nav_msgs/Path`) |
| Local plan / trajectories | controller-dependent (DWB vs MPPI publish different topics) |
| Costmaps | `/{global,local}_costmap/costmap` + `costmap_updates` |
| Footprint | `/local_costmap/published_footprint` |
| Lifecycle state | `is_active` service |

### 8.3 In the twin (top-down preset)

- **Costmaps are textures:** one byte per cell, uploaded like a camera frame, coloured in the shader,
  drawn on the ground plane. Apply `costmap_updates` as sub-rectangle uploads.
- **Click to set a goal, drag for heading:** project the mouse onto the ground plane (simple arithmetic
  with the orthographic camera).
- Plans, waypoints and footprint as GL lines; waypoint numbers and distance remaining as `ImDrawList` text.
- GNSS waypoints converted through the same `fromLL` service Nav2 uses, so the operator sees exactly
  where Nav2 will drive.

### 8.4 Rules

1. **Nav state comes from the action status/feedback topics**, not the HMI's own goal handle
   (`/navigate_to_pose/_action/status`, `/navigate_to_pose/_action/feedback`, same for the other actions).
   Nav2 keeps driving if the HMI restarts (client disconnect doesn't cancel a goal), and goals can come
   from the CLI or another screen. A restarted HMI must still show "navigating, 34 m left" and its Cancel
   (cancel-all) must still work.
2. **Cancel is not the e-stop.** "Stop navigating" (action cancel) and "stop the rover"
   (`/drivetrain/remote_stop`) are separate, visually distinct buttons.
3. **Command arbitration:** `twist_mux` (or equivalent) between Nav2's `cmd_vel` and the gamepad, teleop
   at higher priority. The HMI shows which source currently owns the drivetrain. (`twist_mux` is not
   installed on this machine yet.)
4. **Costmaps over the radio:** a 100 × 100 m rolling global costmap at 0.1 m is ~1 MB per full publish.
   Keep the costmaps' `publish_frequency` low (~1 Hz), rely on `costmap_updates`, or render on demand.
5. **Lifecycle visibility:** show Nav2's lifecycle state and grey out nav controls when it's inactive.

---

## 9. Cleanup still to do after #268

- `src/rover_launchers/launch/hmi.launch.py` and `hmi_wall.launch.py` still launch
  `rover_hmi_core`/`rover_hmi` (dangling).
- `setup_scripts/i3/rover_hmi.conf` binds windows by the old `[instance]` title prefix; update for the
  new per-screen titles.
- This package (`rover_hmi`) still holds the older GTK HMI (`glade_files/`, `css_files/`, `src/`,
  `archive/`). Decide whether the new HMI replaces it in place or lives in a new package.

---

## 10. Suggested build order

1. **Skeleton:** GLFW + ImGui + ImPlot window, ROS thread, `Latest<T>` store with staleness helpers,
   capped frame rate, `screen` parameter.
2. **Ops screen:** drivetrain stop, subsystems, power, persistent status strip.
3. **Cameras:** texture upload path from §6.2 against `/<cam>/image_raw_decoded`.
4. **Twin v1:** URDF + STL loading, FK from `/joint_states` with mimic, render-to-texture panel,
   presets. Start with `chassis.urdf`.
5. **Nav2 client:** state from status/feedback topics, goals, cancel-all, lifecycle; then top-down
   costmap/plan layers and click-to-goal. Can be developed against Nav2's own simulation before the rover
   runs Nav2.
6. **Arm screen** (+ ghost arm), then **Science screen**.

## 11. Open questions

- Is the base station a touchscreen? (Affects the ImGui choice, §3.)
- Final camera resolutions (they're commented out in `src/cameras/config/*.yaml`); affects RouDi chunk
  sizes (§6.1).
- Which Nav2 controller (DWB vs MPPI)? Determines the local-plan topics (§8.2).
- Is the arm part of the rover URDF or separate? (§7.3)
- Which competition helper tools (§5.3) are still wanted, and where they live.
- New package or replace the GTK `rover_hmi` in place? (§9)
