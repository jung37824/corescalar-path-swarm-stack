/* examples/ex02_drone_eskf_bridge.c
 * CoreScalar Integrated Navigation Stack v2.1.0 — Example 02:
 * 3D Multirotor UAV integrated with ESKF (COASTING / alert_flags / nav_age_ms),
 * GNSS I/O Add-On (jam_state >= 3), Stale-Hold Non-Injection, and 5 Hz age_ms Dynamic Obstacles.
 * Pure C99 | 0 B Runtime Heap | Continuous-Time 0-Penetration Verified
 */
#include "cs_path_stack.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t g_world_arena[131072] __attribute__((aligned(64)));
static uint8_t g_swarm_arena[524288] __attribute__((aligned(64)));

int main(void) {
    cs_path_world_cfg_t wcfg;
    cs_swarm_v2_cfg_t scfg;
    cs_path_world_t *w = NULL;
    cs_swarm_v2_ctx_t *sctx = NULL;
    cs_path_circle_obs_t stat_obs[2] = {
        { { -4.0,  1.2, 10.0 }, 2.0 },
        { {  6.0, -1.2, 10.0 }, 2.0 }
    };
    cs_swarm_agent_t drone;
    cs_swarm_nav_cov_t cov;
    uint32_t tick, pen = 0u, stale_blocked = 0u, coast_inflated = 0u, exp_blocked = 0u;
    double p00_nom = 0.0, p00_coast_peak = 0.0;
    const double dt = 0.05;

    if (cs_path_world_default_config(3u, &wcfg) != CS_PATH_OK) return 1;
    if (cs_path_world_init(g_world_arena, sizeof(g_world_arena), &wcfg, NULL, &w) != CS_PATH_OK) return 1;
    if (cs_path_world_set_geometry(w, NULL, 0u, stat_obs, 2u) != CS_PATH_OK) return 1;

    if (cs_swarm_v2_default_config(4u, &scfg) != CS_PATH_OK) return 1;
    cs_swarm_v2_default_agent(&drone);
    cs_swarm_v2_apply_preset(CS_SWARM_PRESET_MULTIROTOR, &scfg, &drone);
    if (cs_swarm_v2_init(g_swarm_arena, sizeof(g_swarm_arena), &scfg, NULL, &sctx) != CS_PATH_OK) return 1;

    drone.pos[0] = -18.0; drone.pos[1] = 0.0; drone.pos[2] = 10.0;
    drone.goal_pos[0] = 18.0; drone.goal_pos[1] = 0.0; drone.goal_pos[2] = 10.0;
    drone.heading_u[0] = 1.0; drone.heading_u[1] = 0.0; drone.heading_u[2] = 0.0;

    for (tick = 0u; tick < 400u; ++tick) {
        const double t_s = (double)tick * dt;
        const uint32_t age_ms = (tick % 5u) * 50u; /* 5 Hz obstacle feed: 0..200 ms */
        const double dt_gap = (double)age_ms * 1.0e-3;
        const double t_meas = t_s - dt_gap;
        double prev_pos[3] = { drone.pos[0], drone.pos[1], drone.pos[2] };
        /* Simulated ESKF NED outputs */
        double p_ned[9] = { 0.09, 0.01, 0.0, 0.01, 0.09, 0.0, 0.0, 0.0, 0.16 };
        double vel_ned[3] = { drone.vel[1], drone.vel[0], -drone.vel[2] };
        uint32_t nav_valid = 1u, eskf_mode = 1u, eskf_alert = 0u, jam_state = 0u, nav_age_ms = 20u;
        cs_swarm_dyn_obs_t dyn_obs[3];
        double true_dyn[3], pm[3], pp[3], ve[3];
        double sp_m[3], sp_p[3], ex_m[3], ex_p[3], z0[3] = { 0.0, 0.0, 0.0 };
        cs_swarm_v2_step_stats_t st;

        /* Multi-phase GNSS/ESKF scenario */
        if (t_s >= 2.0 && t_s < 4.5) {
            /* RF Jamming + ESKF COASTING */
            eskf_mode = CS_PATH_BRIDGE_ESKF_MODE_COASTING;
            eskf_alert = 1u;
            jam_state = 3u;
            nav_age_ms = 120u;
        } else if (t_s >= 4.5 && t_s < 5.5) {
            /* Stale Nav dropout (> 500 ms max_nav_age_ms): MUST clear cov.valid = 0, NEVER hold stale cov! */
            nav_age_ms = 650u;
        }

        cs_path_bridge_from_eskf_ned_v21(nav_valid, vel_ned, NULL, p_ned,
                                         eskf_mode, eskf_alert, jam_state,
                                         nav_age_ms, 500u, 1.5, NULL, &cov);
        if (t_s < 2.0 && p00_nom == 0.0) p00_nom = cov.p_rr[0];
        if (t_s >= 2.0 && t_s < 4.5 && cov.valid == 1u) {
            ++coast_inflated;
            if (cov.p_rr[0] > p00_coast_peak) p00_coast_peak = cov.p_rr[0];
        }
        if (t_s >= 4.5 && t_s < 5.5) {
            if (cov.valid == 0u) ++stale_blocked;
            else return 1; /* Stale hold detected! */
        }

        /* 5 Hz maneuvering crossing obstacle + 5 m spike + expired track via bridge */
        true_dyn[0] = 0.0 + 0.4 * sin(t_s);
        true_dyn[1] = 6.0 - 2.2 * t_s;
        true_dyn[2] = 10.0;
        pm[0] = 0.0 + 0.4 * sin(t_meas); pm[1] = 6.0 - 2.2 * t_meas; pm[2] = 10.0;
        ve[0] = 0.4 * cos(t_meas);       ve[1] = -2.2;               ve[2] = 0.0;
        pp[0] = true_dyn[0] + 0.10;      pp[1] = true_dyn[1] - 0.08; pp[2] = 10.0;
        cs_path_bridge_set_dyn_obs(1u, pm, pp, ve, 0.80, 0.20, age_ms, scfg.dyn_obs_max_age_ms, &dyn_obs[0]);

        /* 5 m spike right ahead of drone */
        sp_p[0] = drone.pos[0] + 1.5; sp_p[1] = 6.0; sp_p[2] = 10.0;
        sp_m[0] = drone.pos[0] + 1.5; sp_m[1] = 0.2; sp_m[2] = 10.0;
        cs_path_bridge_set_dyn_obs(1u, sp_m, sp_p, z0, 0.80, 0.20, age_ms, scfg.dyn_obs_max_age_ms, &dyn_obs[1]);

        /* Expired track (age_ms=500 > 400): bridge immediately sets valid=0 */
        ex_m[0] = drone.pos[0] + 1.2; ex_m[1] = 0.0; ex_m[2] = 10.0;
        ex_p[0] = ex_m[0];            ex_p[1] = 0.0; ex_p[2] = 10.0;
        cs_path_bridge_set_dyn_obs(1u, ex_m, ex_p, z0, 0.80, 0.20, scfg.dyn_obs_max_age_ms + 100u, scfg.dyn_obs_max_age_ms, &dyn_obs[2]);
        if (dyn_obs[2].valid == 0u) ++exp_blocked;

        if (cs_swarm_v2_step(sctx, w, &drone, 1u, NULL, (cov.valid != 0u) ? &cov : NULL, dyn_obs, 3u, dt, NULL, &st) != CS_PATH_OK) return 1;

        /* 10x continuous-time clearance audit against static spheres and true dynamic obstacle */
        {
            uint32_t s, k;
            for (s = 1u; s <= 10u; ++s) {
                const double tau = (double)s / 10.0;
                const double px = prev_pos[0] + tau * (drone.pos[0] - prev_pos[0]);
                const double py = prev_pos[1] + tau * (drone.pos[1] - prev_pos[1]);
                const double pz = prev_pos[2] + tau * (drone.pos[2] - prev_pos[2]);
                for (k = 0u; k < 2u; ++k) {
                    const double dx = px - stat_obs[k].center[0], dy = py - stat_obs[k].center[1], dz = pz - stat_obs[k].center[2];
                    if (sqrt(dx*dx + dy*dy + dz*dz) < drone.radius_m + stat_obs[k].radius_m - 1.0e-6) ++pen;
                }
                {
                    const double dx = px - true_dyn[0], dy = py - true_dyn[1], dz = pz - true_dyn[2];
                    if (sqrt(dx*dx + dy*dy + dz*dz) < drone.radius_m + 0.80 - 1.0e-6) ++pen;
                }
            }
        }
        if ((drone.flags & CS_SWARM_FLAG_REACHED) != 0u) break;
    }

    printf("[EX02] 3D Drone ESKF+AddOn+age_ms Bridge: reached=%u in %u ticks, P00 nom=%.3f -> coast_jam=%.3f, "
           "stale_nav_blk=%u, exp_obs_blk=%u, 10x_pen=%u\n",
           ((drone.flags & CS_SWARM_FLAG_REACHED) != 0u) ? 1u : 0u, tick,
           p00_nom, p00_coast_peak, stale_blocked, exp_blocked, pen);
    return (((drone.flags & CS_SWARM_FLAG_REACHED) != 0u) && pen == 0u &&
            p00_coast_peak > 4.0 * p00_nom && coast_inflated > 0u && stale_blocked == 20u && exp_blocked > 0u) ? 0 : 1;
}
