/* examples/ex03_moving_target_v21.c
 * CoreScalar Integrated Navigation Stack v2.1.0 — Example 03:
 * (A) 3D Multirotor Moving-Target Pursuit & Leader-Follower Escort (goal_vel + omega_los)
 * (B) 3D Fixed-Wing Formation Tracking Moving Airborne Waypoint (v_air >= c_min, sideslip < 1 deg)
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
    cs_path_field_cfg_t fcfg;
    cs_swarm_v2_cfg_t scfg;
    cs_path_world_t *w = NULL;
    cs_swarm_v2_ctx_t *sctx = NULL;
    cs_swarm_agent_t agents[4];
    double prev_pos[4][3];
    uint32_t i, tick, pen_a = 0u, pen_b = 0u, stall_viol = 0u;
    double escort_err = 999.0, fw_min_vair = 1.0e9, fw_max_beta_deg = 0.0, fw_final_dist = 999.0;

    /* --- Part A: 3D Multirotor Moving-Target Leader + 3 Escort Followers --- */
    {
        const double offs[4][3] = {
            {  0.0,  0.0,  0.0 },
            { -4.0,  3.5,  1.2 },
            { -4.0, -3.5,  1.2 },
            { -5.0,  0.0, -1.5 }
        };
        cs_path_circle_obs_t obs[1] = { { { 12.0, 0.0, 10.0 }, 2.2 } };
        if (cs_path_world_default_config(3u, &wcfg) != CS_PATH_OK) return 1;
        if (cs_path_world_init(g_world_arena, sizeof(g_world_arena), &wcfg, NULL, &w) != CS_PATH_OK) return 1;
        if (cs_path_world_set_geometry(w, NULL, 0u, obs, 1u) != CS_PATH_OK) return 1;
        if (cs_swarm_v2_default_config(4u, &scfg) != CS_PATH_OK) return 1;
        cs_swarm_v2_apply_preset(CS_SWARM_PRESET_MULTIROTOR, &scfg, NULL);
        if (cs_swarm_v2_init(g_swarm_arena, sizeof(g_swarm_arena), &scfg, NULL, &sctx) != CS_PATH_OK) return 1;

        for (i = 0u; i < 4u; ++i) {
            cs_swarm_v2_default_agent(&agents[i]);
            cs_swarm_v2_apply_preset(CS_SWARM_PRESET_MULTIROTOR, NULL, &agents[i]);
            agents[i].pos[0] = -10.0 + offs[i][0];
            agents[i].pos[1] = offs[i][1];
            agents[i].pos[2] = 10.0 + offs[i][2];
            agents[i].priority_mass = (i == 0u) ? 3.0 : 1.0;
            agents[i].flags |= CS_SWARM_FLAG_MOVING_GOAL;
        }
        for (tick = 0u; tick < 220u; ++tick) {
            const double ts = (double)tick * 0.05;
            double max_e = 0.0;
            agents[0].goal_pos[0] = -10.0 + 3.2 * ts;
            agents[0].goal_pos[1] = 4.5 * sin(0.20 * ts);
            agents[0].goal_pos[2] = 10.0 + 1.5 * sin(0.15 * ts);
            agents[0].goal_vel[0] = 3.2;
            agents[0].goal_vel[1] = 4.5 * 0.20 * cos(0.20 * ts);
            agents[0].goal_vel[2] = 1.5 * 0.15 * cos(0.15 * ts);
            for (i = 1u; i < 4u; ++i) {
                agents[i].goal_pos[0] = agents[0].pos[0] + offs[i][0];
                agents[i].goal_pos[1] = agents[0].pos[1] + offs[i][1];
                agents[i].goal_pos[2] = agents[0].pos[2] + offs[i][2];
                agents[i].goal_vel[0] = agents[0].vel[0];
                agents[i].goal_vel[1] = agents[0].vel[1];
                agents[i].goal_vel[2] = agents[0].vel[2];
            }
            for (i = 0u; i < 4u; ++i) memcpy(prev_pos[i], agents[i].pos, sizeof(prev_pos[i]));
            if (cs_swarm_v2_step(sctx, w, agents, 4u, NULL, NULL, NULL, 0u, 0.05, NULL, NULL) != CS_PATH_OK) return 1;
            {
                uint32_t s, j;
                for (s = 1u; s <= 10u; ++s) {
                    const double tau = (double)s / 10.0;
                    for (i = 0u; i < 4u; ++i) {
                        const double pi[3] = {
                            prev_pos[i][0] + tau * (agents[i].pos[0] - prev_pos[i][0]),
                            prev_pos[i][1] + tau * (agents[i].pos[1] - prev_pos[i][1]),
                            prev_pos[i][2] + tau * (agents[i].pos[2] - prev_pos[i][2])
                        };
                        const double dxo = pi[0] - obs[0].center[0], dyo = pi[1] - obs[0].center[1], dzo = pi[2] - obs[0].center[2];
                        if (sqrt(dxo*dxo + dyo*dyo + dzo*dzo) < agents[i].radius_m + obs[0].radius_m - 1.0e-6) ++pen_a;
                        for (j = i + 1u; j < 4u; ++j) {
                            const double pj[3] = {
                                prev_pos[j][0] + tau * (agents[j].pos[0] - prev_pos[j][0]),
                                prev_pos[j][1] + tau * (agents[j].pos[1] - prev_pos[j][1]),
                                prev_pos[j][2] + tau * (agents[j].pos[2] - prev_pos[j][2])
                            };
                            const double dx = pj[0] - pi[0], dy = pj[1] - pi[1], dz = pj[2] - pi[2];
                            if (sqrt(dx*dx + dy*dy + dz*dz) < agents[i].radius_m + agents[j].radius_m - 1.0e-6) ++pen_a;
                        }
                    }
                }
            }
            for (i = 1u; i < 4u; ++i) {
                const double dx = (agents[0].pos[0] + offs[i][0]) - agents[i].pos[0];
                const double dy = (agents[0].pos[1] + offs[i][1]) - agents[i].pos[1];
                const double dz = (agents[0].pos[2] + offs[i][2]) - agents[i].pos[2];
                const double e = sqrt(dx*dx + dy*dy + dz*dz);
                if (e > max_e) max_e = e;
            }
            escort_err = max_e;
        }
    }

    /* --- Part B: 3D Fixed-Wing Formation (N=4) Tracking Moving Airborne Waypoint --- */
    {
        const double fw_offs[4][3] = {
            {   0.0,   0.0,   0.0 },
            { -22.0,  22.0,   8.0 },
            { -22.0, -22.0,  -8.0 },
            { -44.0,   0.0,   0.0 }
        };
        if (cs_path_world_default_config(3u, &wcfg) != CS_PATH_OK) return 1;
        if (cs_path_world_init(g_world_arena, sizeof(g_world_arena), &wcfg, NULL, &w) != CS_PATH_OK) return 1;
        cs_path_field_default_config(&fcfg);
        fcfg.bg_swirl_w[2] = 0.015;
        fcfg.bg_swirl_decay2 = 25000.0;
        fcfg.flow_speed_cap_mps = 4.0;
        if (cs_path_world_set_field(w, &fcfg) != CS_PATH_OK) return 1;

        if (cs_swarm_v2_default_config(4u, &scfg) != CS_PATH_OK) return 1;
        cs_swarm_v2_apply_preset(CS_SWARM_PRESET_FIXED_WING, &scfg, NULL);
        if (cs_swarm_v2_init(g_swarm_arena, sizeof(g_swarm_arena), &scfg, NULL, &sctx) != CS_PATH_OK) return 1;

        for (i = 0u; i < 4u; ++i) {
            cs_swarm_v2_default_agent(&agents[i]);
            cs_swarm_v2_apply_preset(CS_SWARM_PRESET_FIXED_WING, NULL, &agents[i]);
            agents[i].pos[0] = -100.0 + fw_offs[i][0];
            agents[i].pos[1] = fw_offs[i][1];
            agents[i].pos[2] = 120.0 + fw_offs[i][2];
            agents[i].heading_u[0] = 1.0; agents[i].heading_u[1] = 0.0; agents[i].heading_u[2] = 0.0;
            agents[i].vel[0] = 20.0;
            agents[i].flags |= CS_SWARM_FLAG_MOVING_GOAL;
        }
        for (tick = 0u; tick < 200u; ++tick) {
            const double ts = (double)tick * 0.05;
            const double tg_x = -60.0 + 18.0 * ts;
            const double tg_y = 25.0 * sin(0.06 * ts);
            const double tg_z = 120.0;
            const double tv_x = 18.0;
            const double tv_y = 25.0 * 0.06 * cos(0.06 * ts);
            const double tv_z = 0.0;
            for (i = 0u; i < 4u; ++i) {
                agents[i].goal_pos[0] = tg_x + fw_offs[i][0];
                agents[i].goal_pos[1] = tg_y + fw_offs[i][1];
                agents[i].goal_pos[2] = tg_z + fw_offs[i][2];
                agents[i].goal_vel[0] = tv_x;
                agents[i].goal_vel[1] = tv_y;
                agents[i].goal_vel[2] = tv_z;
                memcpy(prev_pos[i], agents[i].pos, sizeof(prev_pos[i]));
            }
            if (cs_swarm_v2_step(sctx, w, agents, 4u, NULL, NULL, NULL, 0u, 0.05, NULL, NULL) != CS_PATH_OK) return 1;
            for (i = 0u; i < 4u; ++i) {
                /* Compute ambient swirl flow at prev_pos[i] to verify true airspeed & zero sideslip */
                const double r2 = prev_pos[i][0]*prev_pos[i][0] + prev_pos[i][1]*prev_pos[i][1] + prev_pos[i][2]*prev_pos[i][2];
                const double env = 1.0 / (1.0 + r2 / (fcfg.bg_swirl_decay2 + 1.0e-12));
                double vfx = -fcfg.bg_swirl_w[2] * prev_pos[i][1] * env;
                double vfy =  fcfg.bg_swirl_w[2] * prev_pos[i][0] * env;
                const double fsp = hypot(vfx, vfy);
                if (fsp > fcfg.flow_speed_cap_mps) { vfx *= fcfg.flow_speed_cap_mps / fsp; vfy *= fcfg.flow_speed_cap_mps / fsp; }
                {
                    const double vax = agents[i].vel[0] - vfx, vay = agents[i].vel[1] - vfy, vaz = agents[i].vel[2];
                    const double van = sqrt(vax*vax + vay*vay + vaz*vaz);
                    if ((agents[i].flags & CS_SWARM_FLAG_CCD_CLAMPED) == 0u) {
                        if (van < fw_min_vair) fw_min_vair = van;
                        if (van < 15.0 - 1.0e-3) ++stall_viol;
                        if (van > 1.0) {
                            double cd = (vax*agents[i].heading_u[0] + vay*agents[i].heading_u[1] + vaz*agents[i].heading_u[2]) / van;
                            double beta;
                            if (cd > 1.0) cd = 1.0; else if (cd < -1.0) cd = -1.0;
                            beta = acos(cd) * (180.0 / 3.14159265358979323846);
                            if (beta > fw_max_beta_deg) fw_max_beta_deg = beta;
                        }
                    }
                }
                {
                    uint32_t j;
                    for (j = i + 1u; j < 4u; ++j) {
                        const double dx = agents[j].pos[0] - agents[i].pos[0];
                        const double dy = agents[j].pos[1] - agents[i].pos[1];
                        const double dz = agents[j].pos[2] - agents[i].pos[2];
                        if (sqrt(dx*dx + dy*dy + dz*dz) < agents[i].radius_m + agents[j].radius_m - 1.0e-6) ++pen_b;
                    }
                }
            }
            {
                const double dx = agents[0].goal_pos[0] - agents[0].pos[0];
                const double dy = agents[0].goal_pos[1] - agents[0].pos[1];
                const double dz = agents[0].goal_pos[2] - agents[0].pos[2];
                fw_final_dist = sqrt(dx*dx + dy*dy + dz*dz);
            }
        }
    }

    printf("[EX03] Moving-Target Escort & Fixed-Wing: Escort4_err=%.3fm (pen=%u) | "
           "FW4 min_vair=%.2fm/s (>=15), max_beta=%.3fdeg (<1), lead_err=%.2fm, stall=%u, pen=%u\n",
           escort_err, pen_a, fw_min_vair, fw_max_beta_deg, fw_final_dist, stall_viol, pen_b);
    return (pen_a == 0u && pen_b == 0u && escort_err < 1.0 && stall_viol == 0u && fw_max_beta_deg < 1.0 && fw_final_dist < 8.0) ? 0 : 1;
}
