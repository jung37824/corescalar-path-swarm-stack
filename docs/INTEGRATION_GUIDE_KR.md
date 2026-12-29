# CoreScalar Integrated Navigation Stack v2.1.0 — 시스템 연동 가이드

**ABI 버전:** `0x020100` (단일 네이티브 ABI, Pure ISO C99, 0 B 힙, 0 B `.data/.bss`)  
**대상 생태계:** CoreScalar 6대 엔진 통합 스위트 (`cs_nav`, `cs_ins_eskf`, `cs_gnss_io`, `cs_leo`, `cs_adcs`, `cs_path`)

---

## 1. 6대 엔진 네임스페이스 및 단일 빌드 공존 규칙

`CoreScalar Integrated Navigation Stack v2.1.0`은 기존 CoreScalar 5종 엔진과 단일 C99/C++ 번역 단위(TU)에서 헤더를 동시 포함하고 링크해도 매크로·타입·열거형·심볼 충돌이 발생하지 않도록 설계되었습니다(`tests/test_ecosystem_coexist.c` 및 `SIL-11` 검증 완료).

| 엔진 | 공개 헤더 | 네임스페이스 접두어 | ABI 버전 | 라이선스 블롭 정합성 |
| :--- | :--- | :--- | :---: | :---: |
| **GNSS Nav** | `cs_nav.h` | `cs_nav_*` / `CS_NAV_*` | `0x010408` | — |
| **GNSS/INS ESKF** | `cs_ins_eskf.h` | `cs_ins_*` / `CS_INS_*` | `0x010102` | — |
| **GNSS I/O Add-On** | `cs_gnss_io.h` | `cs_gnss_io_*` / `CS_GNSS_IO_*` | `0x010000` | — |
| **LEO RTOD / OISL** | `cs_leo.h` | `cs_leo_*` / `cs_oisl_*` | `0x010100` | `sizeof(cs_path_license_blob_t) == sizeof(cs_leo_license_blob_t)` |
| **Satellite ADCS** | `cs_adcs.h` | `cs_adcs_*` / `CS_ADCS_*` | `0x010100` | `sizeof(cs_path_license_blob_t) == sizeof(cs_adcs_license_blob_t)` |
| **Nav Stack v2.1.0** | `cs_path_stack.h` | `cs_path_*` / `cs_gpath_*` / `cs_swarm_v2_*` | `0x020100` | 네이티브 `cs_path_license_blob_t` |

### 핵심 연동 규약
1. **v2.1.0 단일 네이티브 ABI:** 레거시 Swarm v1.5.1 래퍼(`corescalar_nav.h`, `cs_legacy_v151_compat.c`)는 v2.1.0에서 완전 제거되었습니다. 구버전 `abi_version == 0x020000u` 전달 시 `CS_PATH_ERR_INVALID_ARG`를 반환해 오연동을 차단합니다.
2. **헤더-온리 제로카피 브리지 (`include/cs_path_suite_bridge.h`):** 타 엔진 헤더에 대한 순환 `#include` 없이 ESKF·GNSS Nav·Add-On 출력을 `cs_swarm_agent_t`와 `cs_swarm_nav_cov_t`로 직접 변환합니다.
3. **심볼 은닉 및 파일 I/O 0건:** `libcs_path_pro.so` / `libcs_path_lite.so`는 `-fvisibility=hidden` + `cs_path_exports.map`으로 정확히 **24개**의 `T` 심볼만 노출하며, `RELRO+NOW`, `libstdc++` 미의존, 힙 심볼(`malloc/calloc/realloc/free`) **0건**, POSIX 파일 I/O 심볼(`fopen/open/write/unlink`) **0건**을 만족해 Read-Only 컨테이너 및 임베디드 RTOS에 그대로 탑재할 수 있습니다.
4. **컴파일 타임 레이아웃 정적 단언:** `cs_path_wall_t = 64 B`, `cs_path_circle_obs_t = 32 B`, `cs_path_vortex_t = 64 B`, `cs_swarm_nav_cov_t = 80 B`, `cs_swarm_dyn_obs_t = 96 B`, `cs_swarm_agent_t = 232 B`, `cs_swarm_v2_cfg_t = 256 B`의 8바이트 자연 정렬 크기를 컴파일 시점에 검증합니다.

---

## 2. 좌표계 매핑 (NED ↔ ENU)

Navigation Stack v2.1.0의 내부 물리 좌표계는 오른손 로컬 **ENU** (`[East, North, Up]`, 2D는 `[East, North, 0]`)입니다.

- **속도 변환 (`cs_path_bridge_from_eskf_ned`):** ESKF NED 속도 $[v_N, v_E, v_D]^T$를 $[v_E, v_N, -v_D]^T$로 변환합니다.
- **공분산 변환:** 3×3 위치 공분산 $\mathbf{P}_{\text{NED}}$를 치환 행렬 $\mathbf{T} = \begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}$로 변환($\mathbf{T}\mathbf{P}_{\text{NED}}\mathbf{T}^T$)해 East-Up / North-Up 비대각 부호까지 정확히 반영합니다.
- **이중 안테나 방위각 (`cs_path_bridge_from_gnss_io_heading`):** 북기준 시계방향 방위각 $\psi_{\text{CW}}$를 ENU 단위 기수 벡터 `[sin(psi), cos(psi), 0]`으로 변환합니다.

---

## 3. 멀티레이트 연동 및 Stale Hold(구값 재사용) 차단 규약

실운용 플랫폼에서는 센서·추정기·플래너가 서로 다른 주기로 동작합니다. 경과시간(`age_ms`) 처리나 무효 데이터 차단이 누락되면 고스트 장애물 급선회, 공분산 과소평가, 제어 지터가 발생합니다.

| 서브시스템 | 권장 주기 | v2.1.0 연동 인터페이스 | 실전 함정 방지 기법 |
| :--- | :---: | :--- | :--- |
| **GNSS / RF Add-On** | 1~10 Hz | `rf_jam_state`, `heading_north_cw_rad` | `jam_state >= 3` 시 $P_{rr}$ `2.25배`(1-σ `1.5배`) 즉시 팽창 |
| **GNSS/INS ESKF** | 50~200 Hz | `cs_path_bridge_from_eskf_ned_v21()` | `mode == 5 (COASTING)`(`2.25배`), `alert_flags != 0`(`1.44배`), 지연 `(drift_rate * nav_age_s)^2` 가산 |
| **LiDAR / 레이더 트래커** | 5~10 Hz | `cs_swarm_dyn_obs_t` (`age_ms`) | `vel_est * dt_gap` 선형 외삽 + 가속도 인지 갭 분산 `(k_gap*dt + 0.5*a_max*dt^2)^2` |
| **Module 2 군집 제어** | 20~100 Hz | `cs_swarm_v2_step()` | 시간상수 정규화 LPF(`1 - exp(-dt/tau_p)`) + 포위 체류시간 게이트(20/50/100 Hz 주기 불변) |
| **Module 1 전역 플래너** | 이벤트 기반 | `cs_gpath_build_graph()` / `plan_agent()` | 틱당 최대 `K`대 분산 재계획으로 WCET 스파이크 차단 |

### Stale Hold(만료 데이터 홀드 재사용) 금지 원칙
- **항법 공분산:** `cs_path_bridge_from_eskf_ned_v21()`에 `nav_valid`, `nav_age_ms`, `max_nav_age_ms`(권장 `500 ms`)를 반드시 전달하십시오. `nav_valid == 0`이거나 `nav_age_ms > max_nav_age_ms`이면 구조체를 0으로 지우고 `cov.valid = 0`을 설정합니다. 이전 틱의 항법 공분산을 그대로 재사용해서는 안 됩니다.
- **동적 장애물:** 절대 타임스탬프의 FP64 정밀도 절삭을 피하기 위해 상대 경과시간 `age_ms`를 사용합니다. `cs_path_bridge_set_dyn_obs()` 및 코어 Stage 5/9는 `age_ms > dyn_obs_max_age_ms`(프리셋: AMR `500 ms`, 멀티로터 `400 ms`, 고정익 `350 ms`)인 만료 트랙을 즉시 폐기(`w = 0.0`)해 고스트 회피 기동을 원천 차단합니다(`SIL-14` 만료 폐기율 `100.0%`, 고스트 조향 `0.000°`).

---

## 4. 맵 변경 시 틱당 분산 재계획 (WCET 스파이크 제어)

동적 장애물로 통로가 차단되어 `cs_path_world_set_geometry()`가 `world_rev`를 증가시키면, 다음 틱에서 기존 경로를 보유한 에이전트들이 동시에 `CS_SWARM_FLAG_NEED_REPLAN`을 반환합니다(1틱 스테일 감지). 모든 에이전트를 한 틱에 몰아 재계획하면 제어 주기 WCET가 급증할 수 있습니다.

**권장 구현 패턴 (`examples/ex01_amr_warehouse_2d.c` 실측 검증 완료):**
1. 맵 변경 이벤트 발생 시 공용 그래프(`cs_gpath_build_graph`, `0.045~0.12 ms`)와 공용 허브용 역방향 Dijkstra 필드(`cs_gpath_build_goal_field`)를 1회 재빌드합니다.
2. 제어 틱마다 라운드로빈 커서(`rr_cursor`)를 이용해 `CS_SWARM_FLAG_NEED_REPLAN`이 켜진 에이전트 중 **틱당 최대 `K`대**만 재계획합니다(예: `N=16~64`에서 `K=4`).
3. 대기 중인 에이전트도 Module 2 Stage 9 Citardauq CCD가 갱신된 `cs_path_world_t` 기준으로 즉시 연속시간 0-관통을 강제하므로 분산 재계획 구간 중 안전성이 100% 유지됩니다.
4. 새 경로가 입력되면 `cs_swarm_v2_step()`이 경로 서명 변화를 감지해 `stall_timer_s = 0`으로 초기화하므로 연속 재계획 채터링이 발생하지 않습니다.

---

## 5. 저주기 이동 표적 업샘플링 (C1 에르미트 보간 권장)

`CS_SWARM_FLAG_MOVING_GOAL` 모드로 5~10 Hz 저주기 이동 표적을 20~100 Hz 제어 루프에서 추격·호위할 때, 영차 홀드(ZOH)나 직선 보간을 사용하면 키프레임 경계에서 속도 불연속이 발생해 시선 각속도 $\omega_{\text{los}} = (\rho \times \dot{\rho}) / (\|\rho\|^2 + \epsilon)$에 스파이크가 유입됩니다.

- **권장 패턴 (`SIL-13` 검증 완료):** 인접 키프레임 $(\mathbf{p}_0, \mathbf{v}_0)$, $(\mathbf{p}_1, \mathbf{v}_1)$ 사이를 **C1 3차 에르미트(Cubic Hermite) 보간**으로 업샘플링해 연속적인 `goal_pos[3]`과 `goal_vel[3]`을 공급하십시오.
- `SIL-13`에서 5 Hz → 20 Hz C1 에르미트 업샘플링 + 34틱 일시 차폐 코스팅 조합으로 3D 선회 표적 최종 오차 **`0.160 m`**, 차폐 구간 최대 조향 **`5.55°`**, 10× 관통 **`0건`**을 달성했습니다.

---

## 6. Pro / Lite SRAM · 스택 · OS Peak RSS 예산표

모든 작업 메모리는 호출자가 64바이트 정렬로 제공하는 정적 아레나(`CS_PATH_WORKSPACE_ALIGN = 64u`)이며, 런타임 힙 호출은 전 API에서 **`0 B`**입니다(`--wrap=malloc/calloc/realloc/free` 감사 완료).

| 자원 항목 | Pro (`N=2,000`, `V=1024`, `E=16384`) | Lite (`N=128`, `V=256`, `E=4096`) | 상한 규약 |
| :--- | :---: | :---: | :---: |
| **World 정적 아레나 (`cs_path_world_t`)** | `69,056 B` (`67.4 KB`) | `19,904 B` (`19.4 KB`) | 64 B 정렬 |
| **Module 1 정적 아레나 (`cs_gpath_ctx_t`)** | `631,360 B` (`616.6 KB`) | `141,888 B` (`138.6 KB`) | 64 B 정렬 |
| **Module 2 정적 아레나 (`cs_swarm_v2_ctx_t`)** | `481,792 B` (`470.5 KB`) | `31,744 B` (`31.0 KB`) | 64 B 정렬 |
| **엔진 정적 아레나 합계 (`W+M1+M2`)** | **`1,182,208 B` (`1,154.5 KB`)** | **`193,536 B` (`189.0 KB`)** | 0 B 힙 |
| **호출자 `agents[]` 배열 (`232 B/대`)** | `464,000 B` (`453.1 KB`) | `29,696 B` (`29.0 KB`) | 호출자 소유 |
| **코어 바이너리 `.text` / `.data` / `.bss`** | `109,995 B` / `0 B` / `0 B` | `109,995 B` / `0 B` / `0 B` | `.data/.bss = 0 B` |
| **최대 함수 스택 — World (`-fstack-usage`)** | `480 B` (`cs_path_world_nearest_static`) | `480 B` | `<= 512 B` |
| **최대 함수 스택 — Core (`-fstack-usage`)** | `640 B` (`cs_swarm_apply_guard`) | `640 B` | `<= 1,024 B` |
| **순수 C99 격리 OS `VmHWM` (Peak RSS)** | **`5,780 KB` (`5.64 MB`)** | **`5,572 KB` (`5.44 MB`)** | Linux `glibc/libm` 포함 |

### 3대 플랫폼 프리셋 (`cs_swarm_v2_apply_preset`)

| 프리셋 | `c0_mps` | `radius_m` | `d_hat_obs` / `d_hat_agent` | `dyn_obs_gap_k` / `a_max` / `max_age_ms` | 모드 플래그 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`CS_SWARM_PRESET_AMR_2D`** | `2.0 m/s` | `0.35 m` | `0.70 m` / `1.00 m` | `0.35` / `2.0 m/s^2` / `500 ms` | 지상 2D AMR |
| **`CS_SWARM_PRESET_MULTIROTOR`** | `8.0 m/s` | `0.50 m` | `1.80 m` / `2.50 m` | `0.50` / `4.0 m/s^2` / `400 ms` | 3D 멀티로터 |
| **`CS_SWARM_PRESET_FIXED_WING`** | `25.0 m/s` (`c_min 15.0`) | `2.50 m` | `15.0 m` / `18.0 m` | `1.00` / `6.0 m/s^2` / `350 ms` | `CS_SWARM_FLAG_FIXED_WING` |
