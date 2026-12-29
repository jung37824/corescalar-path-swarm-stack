#ifndef CS_GPATH_H
#define CS_GPATH_H
#include "cs_path_world.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct cs_gpath_ctx cs_gpath_ctx_t;
typedef enum cs_gpath_mode { CS_GPATH_MODE_MANY_TO_MANY_ALT = 0, CS_GPATH_MODE_MANY_TO_ONE_FLOW = 1 } cs_gpath_mode_t;
#define CS_GPATH_FEAT_CROSSFLOW_REFINE (1u << 0)
#define CS_GPATH_FEAT_FERMAT_PULL      (1u << 1)
#define CS_GPATH_FEAT_TIME_MONOTONIC   (1u << 2)
#define CS_GPATH_FEAT_DEFAULT (CS_GPATH_FEAT_CROSSFLOW_REFINE | CS_GPATH_FEAT_FERMAT_PULL | CS_GPATH_FEAT_TIME_MONOTONIC)
typedef struct cs_gpath_cfg {
    uint32_t abi_version; uint32_t feature_flags; uint32_t max_nodes; uint32_t max_edges;
    uint32_t num_landmarks; uint32_t quad_points; uint32_t fermat_iters; uint32_t max_vis_neighbors;
    double ref_agent_r_m; double clearance_margin_m; double min_obs_node_r_m;
    double max_edge_len_m; double v_min_feas_mps; double fermat_step_gain;
} cs_gpath_cfg_t;
typedef struct cs_gpath_kin { double c0_mps; double max_turn_rps; double max_lat_accel_mps2; double corner_dev_m; } cs_gpath_kin_t;
typedef struct cs_gpath_route {
    uint32_t world_rev; uint32_t count; uint32_t active_idx; uint32_t valid; double total_time_s;
    double wp_pos[CS_PATH_MAX_WAYPOINTS][3]; double wp_v_corner[CS_PATH_MAX_WAYPOINTS];
} cs_gpath_route_t;
typedef struct cs_gpath_diag {
    size_t workspace_bytes_used; uint64_t heap_alloc_bytes; uint64_t total_queries; uint64_t total_nodes_expanded;
    uint32_t built_world_rev; uint32_t num_nodes; uint32_t num_edges; uint32_t num_landmarks_built;
    uint32_t goal_field_valid; uint32_t gen_wraps;
} cs_gpath_diag_t;
CS_PATH_API cs_path_status_t cs_gpath_default_config(cs_gpath_cfg_t *out_cfg);
CS_PATH_API size_t cs_gpath_workspace_size(const cs_gpath_cfg_t *cfg);
CS_PATH_API cs_path_status_t cs_gpath_init(void *workspace_mem, size_t workspace_bytes, const cs_gpath_cfg_t *cfg, const cs_path_license_blob_t *license_opt, cs_gpath_ctx_t **out_ctx);
CS_PATH_API cs_path_status_t cs_gpath_reset(cs_gpath_ctx_t *ctx);
CS_PATH_API cs_path_status_t cs_gpath_build_graph(cs_gpath_ctx_t *ctx, const cs_path_world_t *world, double nominal_c0_mps);
CS_PATH_API cs_path_status_t cs_gpath_build_goal_field(cs_gpath_ctx_t *ctx, const cs_path_world_t *world, const double goal_pos[3]);
CS_PATH_API cs_path_status_t cs_gpath_plan_agent(cs_gpath_ctx_t *ctx, const cs_path_world_t *world, cs_gpath_mode_t mode, const double start_pos[3], const double goal_pos[3], const cs_gpath_kin_t *kin, cs_gpath_route_t *out_route);
CS_PATH_API cs_path_status_t cs_gpath_get_diagnostics(const cs_gpath_ctx_t *ctx, cs_gpath_diag_t *out_diag);
#ifdef __cplusplus
}
#endif
#endif
