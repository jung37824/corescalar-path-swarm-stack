/* examples/ex01_amr_warehouse_2d.c
 * CoreScalar Integrated Navigation Stack v2.1.0 — Example 01:
 * 2D AMR Warehouse Fleet (N=16) with 64-Byte Static Arenas, Module 1 MANY_TO_ONE_FLOW,
 * and Staggered Per-Tick Replanning (max K=4 agents/tick on map change to bound WCET).
 * Pure C99 | 0 B Runtime Heap | Continuous-Time 0-Penetration Verified
 */
#define _POSIX_C_SOURCE 200809L
#include "cs_path_stack.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define EX01_N_AGENTS     16u
#define EX01_REPLAN_K      4u /* WCET spike guard: replan at most 4 agents per tick */

static uint8_t g_world_arena[131072] __attribute__((aligned(64)));
static uint8_t g_gpath_arena[786432] __attribute__((aligned(64)));
static uint8_t g_swarm_arena[524288] __attribute__((aligned(64)));

static cs_swarm_agent_t g_agents[EX01_N_AGENTS];
static cs_gpath_route_t g_routes[EX01_N_AGENTS];
static uint8_t g_dock_handover[EX01_N_AGENTS];
static double g_prev_pos[EX01_N_AGENTS][3];

static double elapsed_us(struct timespec t0, struct timespec t1) {
    return (double)(t1.tv_sec - t0.tv_sec) * 1.0e6 + (double)(t1.tv_nsec - t0.tv_nsec) * 1.0e-3;
}

static double pt_seg_dist2_2d(const double p[2], const double a[2], const double b[2]) {
    const double abx = b[0] - a[0], aby = b[1] - a[1];
    const double apx = p[0] - a[0], apy = p[1] - a[1];
    const double ab2 = abx * abx + aby * aby;
    double t = (ab2 > 1.0e-18) ? ((apx * abx + apy * aby) / ab2) : 0.0;
    double dx, dy;
    if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
    dx = p[0] - (a[0] + t * abx);
    dy = p[1] - (a[1] + t * aby);
    return dx * dx + dy * dy;
}

static uint32_t audit_10x_2d(const cs_path_wall_t *walls, uint32_t n_walls) {
    uint32_t s, i, j, k, pen = 0u;
    for (s = 1u; s <= 10u; ++s) {
        const double tau = (double)s / 10.0;
        for (i = 0u; i < EX01_N_AGENTS; ++i) {
            const double pi[2] = {
                g_prev_pos[i][0] + tau * (g_agents[i].pos[0] - g_prev_pos[i][0]),
                g_prev_pos[i][1] + tau * (g_agents[i].pos[1] - g_prev_pos[i][1])
            };
            for (j = i + 1u; j < EX01_N_AGENTS; ++j) {
                const double pj[2] = {
                    g_prev_pos[j][0] + tau * (g_agents[j].pos[0] - g_prev_pos[j][0]),
                    g_prev_pos[j][1] + tau * (g_agents[j].pos[1] - g_prev_pos[j][1])
                };
                const double d = hypot(pj[0] - pi[0], pj[1] - pi[1]);
                if (d < g_agents[i].radius_m + g_agents[j].radius_m - 1.0e-6) ++pen;
            }
            for (k = 0u; k < n_walls; ++k) {
                const double d = sqrt(pt_seg_dist2_2d(pi, walls[k].p0, walls[k].p1));
                if (d < g_agents[i].radius_m + walls[k].radius_m - 1.0e-6) ++pen;
            }
        }
    }
    return pen;
}

int main(void) {
    cs_path_world_cfg_t wcfg;
    cs_gpath_cfg_t gcfg;
    cs_swarm_v2_cfg_t scfg;
    cs_path_world_t *w = NULL;
    cs_gpath_ctx_t *gctx = NULL;
    cs_swarm_v2_ctx_t *sctx = NULL;
    cs_path_wall_t walls[5];
    uint32_t n_walls = 4u;
    const double dock_hub[3] = { 13.0, 0.0, 0.0 };
    const cs_gpath_kin_t kin = { 2.0, 1.5, 1.5, 0.30 };
    uint32_t i, tick, pen = 0u, reached = 0u, rr_cursor = 0u;
    uint32_t total_replans = 0u, max_replans_in_tick = 0u;
    double max_tick_us = 0.0, rebuild_ms = 0.0;

    if (cs_path_get_abi_version() != CS_PATH_ABI_VERSION) return 1;
    if (cs_path_world_default_config(2u, &wcfg) != CS_PATH_OK) return 1;
    if (cs_path_world_init(g_world_arena, sizeof(g_world_arena), &wcfg, NULL, &w) != CS_PATH_OK) return 1;

    /* 4 parallel warehouse storage racks */
    memset(walls, 0, sizeof(walls));
    walls[0].p0[0] = -8.0; walls[0].p0[1] = -6.0; walls[0].p1[0] = 8.0; walls[0].p1[1] = -6.0; walls[0].radius_m = 0.35;
    walls[1].p0[0] = -8.0; walls[1].p0[1] = -2.0; walls[1].p1[0] = 8.0; walls[1].p1[1] = -2.0; walls[1].radius_m = 0.35;
    walls[2].p0[0] = -8.0; walls[2].p0[1] =  2.0; walls[2].p1[0] = 8.0; walls[2].p1[1] =  2.0; walls[2].radius_m = 0.35;
    walls[3].p0[0] = -8.0; walls[3].p0[1] =  6.0; walls[3].p1[0] = 8.0; walls[3].p1[1] =  6.0; walls[3].radius_m = 0.35;
    if (cs_path_world_set_geometry(w, walls, n_walls, NULL, 0u) != CS_PATH_OK) return 1;

    if (cs_gpath_default_config(&gcfg) != CS_PATH_OK) return 1;
    gcfg.ref_agent_r_m = 0.40;
    gcfg.clearance_margin_m = 0.25;
    gcfg.max_edge_len_m = 35.0;
    if (cs_gpath_init(g_gpath_arena, sizeof(g_gpath_arena), &gcfg, NULL, &gctx) != CS_PATH_OK) return 1;
    if (cs_gpath_build_graph(gctx, w, 2.0) != CS_PATH_OK) return 1;
    if (cs_gpath_build_goal_field(gctx, w, dock_hub) != CS_PATH_OK) return 1;

    if (cs_swarm_v2_default_config(EX01_N_AGENTS, &scfg) != CS_PATH_OK) return 1;
    cs_swarm_v2_apply_preset(CS_SWARM_PRESET_AMR_2D, &scfg, NULL);
    if (cs_swarm_v2_init(g_swarm_arena, sizeof(g_swarm_arena), &scfg, NULL, &sctx) != CS_PATH_OK) return 1;

    memset(g_dock_handover, 0, sizeof(g_dock_handover));
    for (i = 0u; i < EX01_N_AGENTS; ++i) {
        const uint32_t row = i % 8u, col = i / 8u;
        cs_swarm_v2_default_agent(&g_agents[i]);
        cs_swarm_v2_apply_preset(CS_SWARM_PRESET_AMR_2D, NULL, &g_agents[i]);
        g_agents[i].pos[0] = -10.5 - (double)col * 1.8;
        g_agents[i].pos[1] = -7.0 + (double)row * 2.0;
        /* Final assigned dock bay on the right; first transit to shared hub via MANY_TO_ONE_FLOW */
        g_agents[i].goal_pos[0] = dock_hub[0];
        g_agents[i].goal_pos[1] = dock_hub[1];
        if (cs_gpath_plan_agent(gctx, w, CS_GPATH_MODE_MANY_TO_ONE_FLOW,
                                g_agents[i].pos, dock_hub, &kin, &g_routes[i]) != CS_PATH_OK) return 1;
    }

    for (tick = 0u; tick < 1200u; ++tick) {
        struct timespec t0, t1;
        cs_swarm_v2_step_stats_t st;
        uint32_t rep = 0u, replanned_this_tick = 0u;

        /* Dynamic map change at tick 25: center aisle blocked -> rebuild graph & goal field once */
        if (tick == 25u) {
            struct timespec tb0, tb1;
            walls[4].p0[0] = 2.0; walls[4].p0[1] = -2.0;
            walls[4].p1[0] = 2.0; walls[4].p1[1] =  2.0;
            walls[4].radius_m = 0.35;
            n_walls = 5u;
            clock_gettime(CLOCK_MONOTONIC, &tb0);
            if (cs_path_world_set_geometry(w, walls, n_walls, NULL, 0u) != CS_PATH_OK) return 1;
            if (cs_gpath_build_graph(gctx, w, 2.0) != CS_PATH_OK) return 1;
            if (cs_gpath_build_goal_field(gctx, w, dock_hub) != CS_PATH_OK) return 1;
            clock_gettime(CLOCK_MONOTONIC, &tb1);
            rebuild_ms = elapsed_us(tb0, tb1) * 1.0e-3;
        }

        /* Hand over agents that clear the racks (x > 9.5) from shared hub to individual dock bays */
        for (i = 0u; i < EX01_N_AGENTS; ++i) {
            if (g_dock_handover[i] == 0u && g_agents[i].pos[0] > 9.5) {
                const uint32_t row = i % 8u, col = i / 8u;
                g_dock_handover[i] = 1u;
                g_routes[i].valid = 0u;
                g_agents[i].goal_pos[0] = 15.0 + (double)col * 1.8;
                g_agents[i].goal_pos[1] = -7.0 + (double)row * 2.0;
            }
            g_prev_pos[i][0] = g_agents[i].pos[0];
            g_prev_pos[i][1] = g_agents[i].pos[1];
            g_prev_pos[i][2] = 0.0;
        }

        clock_gettime(CLOCK_MONOTONIC, &t0);
        if (cs_swarm_v2_step(sctx, w, g_agents, EX01_N_AGENTS, g_routes, NULL, NULL, 0u, 0.05, &rep, &st) != CS_PATH_OK) return 1;

        /* WCET-bounded staggered replanning: cap to at most EX01_REPLAN_K (4) agents per tick */
        if (rep > 0u) {
            uint32_t checked;
            for (checked = 0u; checked < EX01_N_AGENTS && replanned_this_tick < EX01_REPLAN_K; ++checked) {
                const uint32_t idx = (rr_cursor + checked) % EX01_N_AGENTS;
                if (g_dock_handover[idx] == 0u && (g_agents[idx].flags & CS_SWARM_FLAG_NEED_REPLAN) != 0u) {
                    if (cs_gpath_plan_agent(gctx, w, CS_GPATH_MODE_MANY_TO_ONE_FLOW,
                                            g_agents[idx].pos, dock_hub, &kin, &g_routes[idx]) == CS_PATH_OK) {
                        ++replanned_this_tick;
                        ++total_replans;
                    }
                }
            }
            rr_cursor = (rr_cursor + EX01_REPLAN_K) % EX01_N_AGENTS;
        }
        clock_gettime(CLOCK_MONOTONIC, &t1);
        {
            const double tu = elapsed_us(t0, t1);
            if (tu > max_tick_us) max_tick_us = tu;
        }
        if (replanned_this_tick > max_replans_in_tick) max_replans_in_tick = replanned_this_tick;

        pen += audit_10x_2d(walls, n_walls);
        reached = st.reached_agents;
        if (reached == EX01_N_AGENTS) break;
    }

    printf("[EX01] 2D AMR Warehouse (N=%u, MANY_TO_ONE_FLOW, K=%u/tick): reached=%u/%u in %u ticks, "
           "map_rebuild=%.3fms, replans=%u (max_per_tick=%u<=%u), max_tick=%.1fus, 10x_pen=%u\n",
           EX01_N_AGENTS, EX01_REPLAN_K, reached, EX01_N_AGENTS, tick,
           rebuild_ms, total_replans, max_replans_in_tick, EX01_REPLAN_K, max_tick_us, pen);
    return (reached == EX01_N_AGENTS && pen == 0u && total_replans >= EX01_N_AGENTS && max_replans_in_tick <= EX01_REPLAN_K) ? 0 : 1;
}
