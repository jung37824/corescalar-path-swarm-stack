# CoreScalar Integrated Navigation Stack v2.1.0 — System Integration Guide

**ABI Version:** `0x020100` (Native Single-ABI, Pure ISO C99, Zero-Heap, Zero-BSS)  
**Target Ecosystem:** CoreScalar 6-Engine Suite (`cs_nav`, `cs_ins_eskf`, `cs_gnss_io`, `cs_leo`, `cs_adcs`, `cs_path`)

---

## 1. 6-Engine Namespace & Coexistence Rules

`CoreScalar Integrated Navigation Stack v2.1.0` is engineered to compile and link inside a single C99/C++ translation unit alongside all five sibling CoreScalar engines without macro, typedef, enum, or linker symbol collisions.

| Engine | Public Header | Namespace Prefix | ABI Version | License Blob Parity |
| :--- | :--- | :--- | :---: | :---: |
| **GNSS Nav** | `cs_nav.h` | `cs_nav_*` / `CS_NAV_*` | `0x010408` | — |
| **GNSS/INS ESKF** | `cs_ins_eskf.h` | `cs_ins_*` / `CS_INS_*` | `0x010102` | — |
| **GNSS I/O Add-On** | `cs_gnss_io.h` | `cs_gnss_io_*` / `CS_GNSS_IO_*` | `0x010000` | — |
| **LEO RTOD / OISL** | `cs_leo.h` | `cs_leo_*` / `cs_oisl_*` | `0x010100` | `sizeof(cs_path_license_blob_t) == sizeof(cs_leo_license_blob_t)` |
| **Satellite ADCS** | `cs_adcs.h` | `cs_adcs_*` / `CS_ADCS_*` | `0x010100` | `sizeof(cs_path_license_blob_t) == sizeof(cs_adcs_license_blob_t)` |
| **Nav Stack v2.1.0** | `cs_path_stack.h` | `cs_path_*` / `cs_gpath_*` / `cs_swarm_v2_*` | `0x020100` | Native `cs_path_license_blob_t` |

### Hardened Integration Rules
1. **Single Native ABI (`0x020100`):** Legacy Swarm v1.5.1 wrappers (`corescalar_nav.h`, `cs_legacy_v151_compat.c`) are completely removed in v2.1.0. Any configuration passing `abi_version == 0x020000u` is rejected with `CS_PATH_ERR_INVALID_ARG`.
2. **Header-Only Zero-Copy Bridge (`include/cs_path_suite_bridge.h`):** Connects ESKF, GNSS Nav, and GNSS I/O Add-On outputs directly to `cs_swarm_agent_t` and `cs_swarm_nav_cov_t` without circular `#include` dependencies.
3. **Zero Hidden Exports & Zero File I/O:** Both `libcs_path_pro.so` and `libcs_path_lite.so` are built with `-fvisibility=hidden` and `cs_path_exports.map` (exactly **24** exported `T` symbols), `RELRO+NOW`, **0** `libstdc++` references, **0** heap symbols (`malloc/calloc/realloc/free`), and **0** POSIX file I/O symbols (`fopen/open/write/unlink`) for read-only containers and bare-metal RTOS targets.
4. **Compile-Time Layout Assertions:** `cs_swarm_v2.h` and `cs_path_suite_bridge.h` statically enforce exact 64-bit natural-alignment sizes (`cs_path_wall_t = 64 B`, `cs_path_circle_obs_t = 32 B`, `cs_path_vortex_t = 64 B`, `cs_swarm_nav_cov_t = 80 B`, `cs_swarm_dyn_obs_t = 96 B`, `cs_swarm_agent_t = 232 B`, `cs_swarm_v2_cfg_t = 256 B`).

---

## 2. Coordinate Frame Mapping (NED ↔ ENU)

CoreScalar Navigation Stack v2.1.0 operates internally in a right-handed local **ENU** (`[East, North, Up]`) frame (2D uses `[East, North, 0]`).

### Velocity & Covariance Permutation (`cs_path_bridge_from_eskf_ned`)
Given an ESKF NED velocity $\mathbf{v}_{\text{NED}} = [v_N, v_E, v_D]^T$ and $3 \times 3$ position covariance $\mathbf{P}_{\text{NED}}$:
- **Velocity:** $v_E^{\text{ENU}} = v_E$, $v_N^{\text{ENU}} = v_N$, $v_U^{\text{ENU}} = -v_D$.
- **Covariance:** $\mathbf{P}_{\text{ENU}} = \mathbf{T}\,\mathbf{P}_{\text{NED}}\,\mathbf{T}^T$ with $\mathbf{T} = \begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}$, flipping the signs of the East-Up and North-Up off-diagonal terms automatically.
- **Dual-Antenna Heading (`cs_path_bridge_from_gnss_io_heading`):** Converts clockwise-from-North heading $\psi_{\text{CW}}$ to ENU unit heading `heading_u = [sin(psi), cos(psi), 0]`.

---

## 3. Multi-Rate Architecture & Stale-Hold Prevention

Production vehicles run asynchronous loops across heterogeneous sensors and planners. Mixing these rates without explicit age handling causes ghost obstacles, covariance underestimation, or control jitter.

| Subsystem | Typical Rate | Interface into v2.1.0 | Anti-Pitfall Safeguard |
| :--- | :---: | :--- | :--- |
| **GNSS / RF Add-On** | 1–10 Hz | `rf_jam_state`, `heading_north_cw_rad` | Inflates `P_rr` by `2.25x` (`1.5x` 1-sigma) when `jam_state >= 3`. |
| **GNSS/INS ESKF** | 50–200 Hz | `cs_path_bridge_from_eskf_ned_v21()` | Inflates `P_rr` for `mode == 5 (COASTING)` (`2.25x`), `alert_flags != 0` (`1.44x`), and adds `(drift_rate * nav_age_s)^2`. |
| **LiDAR / Radar Tracker** | 5–10 Hz | `cs_swarm_dyn_obs_t` (`age_ms`) | Linear extrapolation `vel_est * dt_gap` + velocity/acceleration-aware gap variance `var_gap = (k_gap*dt + 0.5*a_max*dt^2)^2`. |
| **Module 2 Swarm Control** | 20–100 Hz | `cs_swarm_v2_step()` | Rate-invariant Stage 10 LPF (`1 - exp(-dt/tau_p)`) + time-gated trap dwell (`20/50/100 Hz` invariant). |
| **Module 1 Global Planner** | Event-driven | `cs_gpath_build_graph()` / `plan_agent()` | Staggered per-tick replanning (`<= K` agents/tick) prevents WCET spikes. |

### Mandatory Stale-Hold Prohibition
**Never hold and re-inject expired navigation or obstacle buffers when an upstream sensor drops out.**
- **Navigation Covariance:** Call `cs_path_bridge_from_eskf_ned_v21()` with live `nav_valid`, `nav_age_ms`, and `max_nav_age_ms` (e.g., `500 ms`). If `nav_valid == 0` or `nav_age_ms > max_nav_age_ms`, the bridge zeros the struct and sets `cov.valid = 0`. Pass `cov_opt = (cov.valid ? &cov : NULL)` (or pass the array directly; `cs_swarm_v2_step` ignores entries with `valid == 0`).
- **Dynamic Obstacles:** Populate tracks with `cs_path_bridge_set_dyn_obs()` using relative `age_ms` (avoiding FP64 absolute-timestamp truncation). Tracks with `age_ms > cfg.dyn_obs_max_age_ms` (presets: AMR `500 ms`, Multirotor `400 ms`, Fixed-Wing `350 ms`) are immediately discarded (`w = 0.0`) inside both the bridge and the core Stage 5/9 kernels—eliminating ghost avoidance.

---

## 4. WCET Control: Staggered Per-Tick Replanning on Map Change

When a dynamic obstacle blocks a corridor and `cs_path_world_set_geometry()` increments `world_rev`, all active agents holding stale routes receive `CS_SWARM_FLAG_NEED_REPLAN` on the very next tick (`1-tick stale detection`). Replanning all $N$ agents synchronously in a single control tick can cause a temporary latency spike.

**Recommended Pattern (verified in `examples/ex01_amr_warehouse_2d.c`):**
1. Rebuild the shared graph (`cs_gpath_build_graph`, ~`0.045–0.12 ms`) and, for shared hubs, the reverse Dijkstra goal field (`cs_gpath_build_goal_field`) once on the map-change event.
2. Inside the 20–50 Hz control loop, maintain a round-robin cursor `rr_cursor` and replan **at most `K` flagged agents per tick** (e.g., `K = 4` for `N = 16–64`, `K = 8–16` for larger fleets).
3. Un-replanned agents remain 100% collision-free during the 2–4 tick stagger window because Module 2 Stage 9 Citardauq CCD enforces continuous-time 0-penetration against the updated `cs_path_world_t` immediately.
4. When a fresh route is installed into `routes_opt[i]`, `cs_swarm_v2_step()` detects the route signature change and automatically resets `stall_timer_s = 0` to prevent immediate replan chattering.

---

## 5. Low-Rate Moving Target Upsampling (C1 Cubic Hermite)

When tracking a moving target (`CS_SWARM_FLAG_MOVING_GOAL`) whose telemetry arrives at a low rate (e.g., 5–10 Hz) while Module 2 runs at 20–100 Hz:
- **Avoid Zero-Order Hold (ZOH) or piecewise-linear interpolation:** Discontinuous target velocity jumps excite `omega_los = (rho x rho_dot) / (||rho||^2 + eps)` spikes at every keyframe boundary.
- **Recommended Pattern (verified in `SIL-13`):** Upsample keyframe pairs $(\mathbf{p}_0, \mathbf{v}_0)$ and $(\mathbf{p}_1, \mathbf{v}_1)$ over interval $T_{\text{kf}}$ with a **C1 Cubic Hermite spline** to feed continuous `goal_pos[3]` and `goal_vel[3]` at every control tick.
- In `SIL-13`, 5 Hz → 20 Hz C1 Hermite upsampling on a 3D helical target with a 34-tick occlusion zone achieved **`0.160 m`** final tracking error, **`5.55 deg`** maximum coasting turn rate, and **0** 10x penetrations.

---

## 6. Pro & Lite Memory, Stack, and OS Peak RSS Budgets

All workspaces are caller-owned, 64-byte aligned static arenas (`CS_PATH_WORKSPACE_ALIGN = 64u`). Runtime heap allocation inside all v2.1.0 APIs is strictly **0 B** (verified via `--wrap=malloc/calloc/realloc/free`).

| Resource Metric | Pro (`N=2,000`, `V=1024`, `E=16384`) | Lite (`N=128`, `V=256`, `E=4096`) | Hard Limit |
| :--- | :---: | :---: | :---: |
| **World Arena (`cs_path_world_t`)** | `69,056 B` (`67.4 KB`) | `19,904 B` (`19.4 KB`) | 64 B aligned |
| **Module 1 Arena (`cs_gpath_ctx_t`)** | `631,360 B` (`616.6 KB`) | `141,888 B` (`138.6 KB`) | 64 B aligned |
| **Module 2 Arena (`cs_swarm_v2_ctx_t`)** | `481,792 B` (`470.5 KB`) | `31,744 B` (`31.0 KB`) | 64 B aligned |
| **Total Engine Static Arena (`W+M1+M2`)** | **`1,182,208 B` (`1,154.5 KB`)** | **`193,536 B` (`189.0 KB`)** | 0 B Heap |
| **Caller `agents[]` Array (`232 B/agent`)** | `464,000 B` (`453.1 KB`) | `29,696 B` (`29.0 KB`) | Caller-owned |
| **Core Binary `.text` / `.data` / `.bss`** | `109,995 B` / `0 B` / `0 B` | `109,995 B` / `0 B` / `0 B` | `.data/.bss = 0 B` |
| **Max Stack — World (`-fstack-usage`)** | `480 B` (`cs_path_world_nearest_static`) | `480 B` | `<= 512 B` |
| **Max Stack — Core (`-fstack-usage`)** | `640 B` (`cs_swarm_apply_guard`) | `640 B` | `<= 1,024 B` |
| **Isolated C99 Process OS `VmHWM` (Peak RSS)** | **`5,780 KB` (`5.64 MB`)** | **`5,572 KB` (`5.44 MB`)** | Includes Linux `glibc/libm` |

### Platform Presets (`cs_swarm_v2_apply_preset`)

| Preset | `c0_mps` | `radius_m` | `d_hat_obs` / `d_hat_agent` | `dyn_obs_gap_k` / `a_max` / `max_age_ms` | Mode Flags |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`CS_SWARM_PRESET_AMR_2D`** | `2.0 m/s` | `0.35 m` | `0.70 m` / `1.00 m` | `0.35` / `2.0 m/s^2` / `500 ms` | Ground 2D |
| **`CS_SWARM_PRESET_MULTIROTOR`** | `8.0 m/s` | `0.50 m` | `1.80 m` / `2.50 m` | `0.50` / `4.0 m/s^2` / `400 ms` | 3D Multirotor |
| **`CS_SWARM_PRESET_FIXED_WING`** | `25.0 m/s` (`c_min 15.0`) | `2.50 m` | `15.0 m` / `18.0 m` | `1.00` / `6.0 m/s^2` / `350 ms` | `CS_SWARM_FLAG_FIXED_WING` |
