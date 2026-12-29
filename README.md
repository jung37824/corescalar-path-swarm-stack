# CoreScalar Integrated Navigation Stack v2.1.0

**Deterministic Pure ISO C99 Global Path Planning & Continuous-Time Zero-Penetration Swarm Engine**

`CoreScalar Integrated Navigation Stack v2.1.0` unifies a Zermelo-Fermat anisotropic global topological planner (**Module 1**, `cs_gpath_*`) and an $O(N)$ continuous-time collision-free swarm controller (**Module 2**, `cs_swarm_v2_*`) over a shared static AABB-BVH & relativistic flow world (**Shared World**, `cs_path_world_*`).

- **Single Native ABI (`0x020100`):** Legacy Swarm v1.5.1 compatibility wrappers have been removed in v2.1.0 for a clean, minimal 24-symbol C99 ABI.
- **Zero-Heap & Zero-BSS:** 0 B runtime heap allocation (`--wrap=malloc/calloc/realloc/free`), 0 B global mutable `.data`/`.bss`, 64-byte aligned caller-owned static arenas, 0 POSIX file I/O symbols, and no `libstdc++` dependency.
- **Strict Embedded Stack Bounds:** World `<= 480 B` (limit `512 B`), Core `<= 640 B` (limit `1,024 B`).
- **Continuous-Time 0-Penetration:** Analytical Citardauq sphere/capsule CCD + Cauchy-Schwarz mutual half-space projection + distance-coupled uniaxial refraction guard $\Gamma(d)$.
- **v2.1.0 Native Capabilities:** Stage 8.1 moving-target LOS guidance (`goal_vel[3]`, $\omega_{\text{los}}$) with short-term occlusion coasting, low-rate (5–10 Hz) `age_ms` maneuvering obstacle IGG-III with fail-safe expiry, rate-invariant Stage 10 progress LPF (`20/50/100 Hz`), Smith (1961) closed-form 3×3 covariance eigenvalue inflation, and 6-engine CoreScalar suite coexistence (`cs_path_suite_bridge.h`).

---

## 1. Quick Start & Build Targets

```bash
# Build Pro & Lite static/shared libraries + verify all 3 examples
make all

# Run formal v2.1.0 ABI & 6-engine header coexistence tests
make test-abi

# Run full 14-case SIL verification suite (10x sub-stepped audit + 0-heap audit)
make sil-pro
make sil-lite

# Measure isolated pure-C99 OS Peak RSS (VmHWM)
make rss-audit
```

### Verified Commercial Examples (`examples/`)
| Example | Scenario | Verified Output |
| :--- | :--- | :--- |
| `ex01_amr_warehouse_2d.c` | 2D AMR fleet (`N=16`), `MANY_TO_ONE_FLOW`, map block at tick 25 with `K=4`/tick staggered replanning | `16/16` reached (`770 ticks`), rebuild `0.115 ms`, max tick `100.7 us`, 10x pen `0` |
| `ex02_drone_eskf_bridge.c` | 3D Multirotor + `cs_path_suite_bridge.h` (ESKF `COASTING`, `jam_state=3`, Stale Nav non-injection, 5 Hz `age_ms` obstacles) | `1/1` reached (`179 ticks`), $P_{00}$ `0.091 -> 0.688`, stale blocked `20/20`, 10x pen `0` |
| `ex03_moving_target_v21.c` | 3D Multirotor 4-UAV escort (`goal_vel` + $\omega_{\text{los}}$) + 3D Fixed-Wing 4-ship formation in swirl flow | Escort err `0.009 m`; FW `min_vair 15.00 m/s`, `max_beta 0.000 deg`, 10x pen `0` |

---

## 2. Formal SIL Verification Summary (`SIL-01 ~ SIL-14`, Pro & Lite)

Compiled with `gcc -std=c99 -O3 -fno-fast-math -Wall -Wextra -Werror -pedantic -Wshadow -Wconversion -Wdouble-promotion` (**0 warnings**).

| Case | Scenario | Pro (`N=2,000`) | Lite (`N=128`) | Result |
| :--- | :--- | :--- | :--- | :---: |
| **SIL-01** | 2D Doorway-40 Bottleneck | `40/40`, `71.75 s`, mean turn `1.56 deg` (`< 3.0 deg`), pen `0` | Same | **PASS** |
| **SIL-02** | 2D Ring-64 & 180° Hysteresis | `64/64`, `63.90 s`, mean turn `1.42 deg` (`< 2.5 deg`), flips `0` | Same | **PASS** |
| **SIL-03** | Warehouse Multi-Aisle & Many-to-One Flow | Query `8.12 us/agent`, `32/32` transit, pen `0` | Query `9.48 us/agent`, `32/32` | **PASS** |
| **SIL-04** | Open-Wall / Deep U-Trap / 4-Room Maze | Spurious `0`, U-Trap `4/4`, Maze `8/8`, pen `0` | Same | **PASS** |
| **SIL-05** | 3D Anisotropy / Oblate-Kerr / $\Omega_{\text{LT}}$ | ALT `-92.59%`, Fermat `+27.74%`, $\Omega_{\text{LT}}$ `-100.00%` | ALT `-79.63%`, Fermat `+27.74%` | **PASS** |
| **SIL-06** | 3D Dense (`N=64`) & Large-Scale WCET | 2D **`449.4 Hz`** (`p99 3,329 us`), 3D **`436.4 Hz`** (`p99 3,093 us`, FP `99.6%`) | 2D **`20,888.5 Hz`** (`p99 77 us`), 3D **`10,439.5 Hz`** (`FP 100.0%`) | **PASS** |
| **SIL-07** | Heterogeneous Priority Yielding (`m=4` vs `m=1`) | `m=4` `11.45 s` vs `m=1` `11.60 s`, sym err `0.0`, pen `0` | Same | **PASS** |
| **SIL-08** | 3D Fixed-Wing Formation (`N=16`) | `min_vair 15.00 m/s`, `max_beta 0.000 deg`, stall/turn viol `0` | Same | **PASS** |
| **SIL-09** | ESKF Jamming $P_{rr}$ Coupling (Smith 1961) | Exact 3×3 eig OK, `r_eff 6.06 m -> 1.28 m`, drift pen `0` | Same | **PASS** |
| **SIL-10** | Dynamic Map `world_rev` & IGG-III Spikes | 1-tick stale, rebuild `0.045 ms`, `8/8`, spikes `10/10` (`0.000 deg`) | rebuild `0.038 ms`, `8/8`, `10/10` | **PASS** |
| **SIL-11** | v2.1.0 ABI (`0x020100`) & 6-Engine Coexistence | Stale v2.0 rej, 3 presets, 6-engine headers OK, Stale-Hold blocked | Same | **PASS** |
| **SIL-12** | Static Safety, 0-Heap & SRAM Audit | Heap `0`, NaN `0`, 10x pen `0`, Arena `1,154.5 KB` (`VmHWM 5.64 MB`) | Heap `0`, NaN `0`, 10x pen `0`, Arena `189.0 KB` (`VmHWM 5.44 MB`) | **PASS** |
| **SIL-13** | Moving-Target Pursuit & Escort (v2.1.0) | 2D `0.127 m`, 3D C1 Hermite `0.160 m` (occ `34`, `5.55 deg`), Escort5 `0.118 m`, pen `0` | Same | **PASS** |
| **SIL-14** | 5–10 Hz `age_ms` IGG-III & 20/50/100 Hz Invariance | False rej `0.0%`, spike rej `100.0%`, exp disc `100.0%`, LPF diff `1.87e-16`, replan `0.85/0.86/0.85 s` | Same | **PASS** |

---

## 3. Historical A/B Benchmark vs Swarm v1.5.1 & ORCA (14 Scenarios)

Measured on the frozen 14-scenario continuous-time swept-collision audit benchmark (stationary path preserved bit-identically in v2.1.0):

| Scenario | Reach% (v2.1 / ORCA) | Swept Cols (v2.1 / ORCA) | Travel Time vs v1.5.1 | Mean Turn vs v1.5.1 | Active Hz (vs ORCA) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **2D Ring-64 (Vortex)** | `100.0%` / `100.0%` | **`0`** / `919` | `7.637 s` (**`-15.7%`**) | `2.94 deg` (**`-66.9%`**) | `8,618 Hz` (**`1.10x`**) |
| **3D Sph-128 (3D Vortex)** | `100.0%` / `100.0%` | **`0`** / `1,266` | `9.369 s` | `2.62 deg` (**`-56.5%`**) | `2,579 Hz` (**`1.45x`**) |
| **2D Doorway N=40 (Walls, M1+M2)** | **`100.0%`** / `57.5%` | **`0`** / `51` | `8.626 s` (**`-22.0%`**) | `10.85 deg` (**`-34.6%`**) | `11,551 Hz` (**`1.09x`**) |
| **2D Warehouse N=80 (Mix, M1+M2)** | `100.0%` / `100.0%` | **`0`** / `382` | `9.286 s` (**`-27.3%`**) | `5.74 deg` (**`-63.5%`**) | `5,335 Hz` (`0.87x`) |
| **3D Beams+Sph N=64 (Mix)** | `100.0%` / `100.0%` | **`0`** / `4` | `5.959 s` (**`-10.4%`**, `-0.3%` vs ORCA) | `3.92 deg` (**`-32.4%`**) | `8,612 Hz` (**`1.93x`**) |
| **2D Scale N=200 / 500 / 1000 / 2000** | **`100.0%`** all | **`0`** / `81..6,867` | **`-23.9%` ~ `-42.9%`** | **`-52.8%` ~ `-63.8%`** | N=500–2000 **`1.05x–1.40x`** |
| **3D Scale N=200 / 500 / 1000 / 2000** | **`100.0%`** all | **`0`** / `0..7` | N=500–2000 **`-5.4%` ~ `-14.4%`** | **`-26.8%` ~ `-78.5%`** | `153–2,723 Hz` |
| **S14 Deep U-Trap N=8 (M1+M2)** | **`100.0%`** *(Local 0.0%)* | **`0`** | `10.887 s` *(M1 build `0.019 ms`)* | `2.11 deg` | `106,519 Hz` |

---

## 4. Documentation & Commercial Licensing

- **Integration Guide:** See [`docs/INTEGRATION_GUIDE.md`](docs/INTEGRATION_GUIDE.md) ([Korean](docs/INTEGRATION_GUIDE_KR.md)) for 6-engine coexistence, ENU/NED transforms, multi-rate stale-hold prevention, staggered replanning, and SRAM/RSS budgets.
- **Commercial Licensing & Inquiries:** CoreScalar Inc. — `k.jung@corescalar.com`
