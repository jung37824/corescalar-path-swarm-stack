#ifndef CS_SWARM_V2_H
#define CS_SWARM_V2_H
#include "cs_gpath.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct cs_swarm_v2_ctx cs_swarm_v2_ctx_t;

/* Agent status & kinematic mode flags */
#define CS_SWARM_FLAG_FIXED_WING    (1u << 0)
#define CS_SWARM_FLAG_NEED_REPLAN   (1u << 1)
#define CS_SWARM_FLAG_CCD_CLAMPED   (1u << 2)
#define CS_SWARM_FLAG_TRAP_SURROUND (1u << 3)
#define CS_SWARM_FLAG_REACHED       (1u << 4)
#define CS_SWARM_FLAG_YIELDING      (1u << 5)
#define CS_SWARM_FLAG_MOVING_GOAL   (1u << 6)

/* Feature bitmask */
#define CS_SWARM_FEAT_UNIAXIAL_GUARD (1u << 0)
#define CS_SWARM_FEAT_DENSITY_CAP    (1u << 1)
#define CS_SWARM_FEAT_FERMAT_TORQUE  (1u << 2)
#define CS_SWARM_FEAT_ADCS_BRAKING   (1u << 3)
#define CS_SWARM_FEAT_LOCAL_YIELD    (1u << 4)
#define CS_SWARM_FEAT_SURROUND_TRAP  (1u << 5)
#define CS_SWARM_FEAT_DEFAULT        (0x3Fu)

/* Platform presets (Appendix A/B canonical defaults) */
typedef enum cs_swarm_preset {
    CS_SWARM_PRESET_AMR_2D      = 0,
    CS_SWARM_PRESET_MULTIROTOR  = 1,
    CS_SWARM_PRESET_FIXED_WING  = 2
} cs_swarm_preset_t;

typedef struct cs_swarm_nav_cov {
    double p_rr[9];
    uint32_t valid;
    uint32_t nav_mode_hint;
} cs_swarm_nav_cov_t;

/* v2.1.0: relative age_ms replaces 4-byte reserved padding (struct size unchanged: 96 B) */
typedef struct cs_swarm_dyn_obs {
    double pos_meas[3];
    double pos_pred[3];
    double vel_est[3];
    double radius_m;
    double sigma_pos_m;
    uint32_t valid;
    uint32_t age_ms;
} cs_swarm_dyn_obs_t;

/* v2.1.0: Option A native goal_vel[3] added for Stage 8.1 moving-target LOS guidance */
typedef struct cs_swarm_agent {
    double pos[3];
    double vel[3];
    double heading_u[3];
    double goal_pos[3];
    double goal_vel[3];
    double radius_m;
    double priority_mass;
    double c0_mps;
    double c_min_mps;
    double c_eff_mps;
    double diss_rate_s;
    double max_accel_mps2;
    double max_turn_rps;
    double max_alpha_rps2;
    int8_t pass_sign;
    uint8_t reserved[3];
    uint32_t flags;
    double r_obs_metric;
    double progress_lpf;
    double stall_timer_s;
    double replan_cooldown_s;
} cs_swarm_agent_t;

/* v2.1.0: velocity/acceleration-aware gap variance & expiry config for low-rate dyn_obs */
typedef struct cs_swarm_v2_cfg {
    uint32_t abi_version;
    uint32_t feature_flags;
    uint32_t max_agents;
    uint32_t hash_table_size;
    double cell_size_m;
    double d_hat_obs_m;
    double d_hat_agent_m;
    double barrier_e_crit;
    double barrier_eps;
    double igg3_k0;
    double igg3_k1;
    double eta_stat;
    double eta_mov;
    double eta_ccd;
    double refract_gamma;
    double eta_brk;
    double hyst_eps;
    double r_sense_m;
    double density_w_obs;
    double rho_crit;
    double density_delta_g;
    double kappa_rho;
    double kappa_rec;
    double kappa_sigma;
    double trap_dist_m;
    double trap_r_thresh;
    double progress_lpf_beta;
    double progress_stall_eps;
    double stall_replan_s;
    double replan_cooldown_s;
    double goal_tol_m;
    double dyn_obs_gap_k;
    double dyn_obs_max_accel_mps2;
    uint32_t dyn_obs_max_age_ms;
    uint32_t reserved_pad;
} cs_swarm_v2_cfg_t;

typedef struct cs_swarm_v2_step_stats {
    uint32_t active_agents;
    uint32_t reached_agents;
    uint32_t yielding_agents;
    uint32_t replan_count;
    uint32_t fast_path_hits;
    uint32_t ccd_clamps;
    double max_turn_deg;
    double mean_turn_deg;
    double min_obs_clearance_m;
    double min_mut_clearance_m;
} cs_swarm_v2_step_stats_t;

typedef struct cs_swarm_v2_diag {
    size_t workspace_bytes_used;
    uint64_t heap_alloc_bytes;
    uint64_t total_ticks;
    uint64_t total_replans_flagged;
    uint64_t total_ccd_clamps;
} cs_swarm_v2_diag_t;

/* Compile-time ABI layout assertions (x86_64/AArch64 IEEE-754 FP64 natural 8-byte alignment) */
typedef char cs_swarm_assert_wall_64[(sizeof(cs_path_wall_t) == 64u) ? 1 : -1];
typedef char cs_swarm_assert_circle_32[(sizeof(cs_path_circle_obs_t) == 32u) ? 1 : -1];
typedef char cs_swarm_assert_vortex_64[(sizeof(cs_path_vortex_t) == 64u) ? 1 : -1];
typedef char cs_swarm_assert_cov_80[(sizeof(cs_swarm_nav_cov_t) == 80u) ? 1 : -1];
typedef char cs_swarm_assert_dyn_obs_96[(sizeof(cs_swarm_dyn_obs_t) == 96u) ? 1 : -1];
typedef char cs_swarm_assert_agent_232[(sizeof(cs_swarm_agent_t) == 232u) ? 1 : -1];
typedef char cs_swarm_assert_cfg_256[(sizeof(cs_swarm_v2_cfg_t) == 256u) ? 1 : -1];

CS_PATH_API cs_path_status_t cs_swarm_v2_default_config(uint32_t max_agents, cs_swarm_v2_cfg_t *out_cfg);
CS_PATH_API void cs_swarm_v2_default_agent(cs_swarm_agent_t *out_agent);
CS_PATH_API size_t cs_swarm_v2_workspace_size(const cs_swarm_v2_cfg_t *cfg);
CS_PATH_API cs_path_status_t cs_swarm_v2_init(void *workspace_mem, size_t workspace_bytes, const cs_swarm_v2_cfg_t *cfg, const cs_path_license_blob_t *license_opt, cs_swarm_v2_ctx_t **out_ctx);
CS_PATH_API cs_path_status_t cs_swarm_v2_reset(cs_swarm_v2_ctx_t *ctx);
CS_PATH_API cs_path_status_t cs_swarm_v2_step(cs_swarm_v2_ctx_t *ctx, const cs_path_world_t *world, cs_swarm_agent_t *agents, uint32_t num_agents, cs_gpath_route_t *routes_opt, const cs_swarm_nav_cov_t *cov_opt, const cs_swarm_dyn_obs_t *dyn_obs_opt, uint32_t num_dyn_obs, double dt_s, uint32_t *out_replan_count, cs_swarm_v2_step_stats_t *out_stats);
CS_PATH_API cs_path_status_t cs_swarm_v2_get_diagnostics(const cs_swarm_v2_ctx_t *ctx, cs_swarm_v2_diag_t *out_diag);

/* Header-only 3-platform preset helpers (keeps public shared-library symbol count frozen at 24) */
static inline void cs_swarm_v2_apply_preset(cs_swarm_preset_t preset, cs_swarm_v2_cfg_t *io_cfg, cs_swarm_agent_t *io_agent_opt) {
    if (io_cfg != NULL) {
        if (preset == CS_SWARM_PRESET_AMR_2D) {
            io_cfg->cell_size_m = 2.5;
            io_cfg->d_hat_obs_m = 0.70;
            io_cfg->d_hat_agent_m = 1.00;
            io_cfg->r_sense_m = 2.20;
            io_cfg->goal_tol_m = 0.35;
            io_cfg->dyn_obs_gap_k = 0.35;
            io_cfg->dyn_obs_max_accel_mps2 = 2.0;
            io_cfg->dyn_obs_max_age_ms = 500u;
        } else if (preset == CS_SWARM_PRESET_MULTIROTOR) {
            io_cfg->cell_size_m = 5.0;
            io_cfg->d_hat_obs_m = 1.80;
            io_cfg->d_hat_agent_m = 2.50;
            io_cfg->r_sense_m = 4.00;
            io_cfg->goal_tol_m = 0.40;
            io_cfg->dyn_obs_gap_k = 0.50;
            io_cfg->dyn_obs_max_accel_mps2 = 4.0;
            io_cfg->dyn_obs_max_age_ms = 400u;
        } else {
            io_cfg->cell_size_m = 35.0;
            io_cfg->d_hat_obs_m = 15.0;
            io_cfg->d_hat_agent_m = 18.0;
            io_cfg->r_sense_m = 20.0;
            io_cfg->eta_brk = 0.60;
            io_cfg->hyst_eps = 0.03;
            io_cfg->goal_tol_m = 5.0;
            io_cfg->dyn_obs_gap_k = 1.00;
            io_cfg->dyn_obs_max_accel_mps2 = 6.0;
            io_cfg->dyn_obs_max_age_ms = 350u;
        }
    }
    if (io_agent_opt != NULL) {
        if (preset == CS_SWARM_PRESET_AMR_2D) {
            io_agent_opt->radius_m = 0.35;
            io_agent_opt->c0_mps = 2.0;
            io_agent_opt->c_min_mps = 0.40;
            io_agent_opt->c_eff_mps = 2.0;
            io_agent_opt->max_accel_mps2 = 1.5;
            io_agent_opt->max_turn_rps = 1.5;
            io_agent_opt->max_alpha_rps2 = 2.5;
            io_agent_opt->flags &= ~CS_SWARM_FLAG_FIXED_WING;
        } else if (preset == CS_SWARM_PRESET_MULTIROTOR) {
            io_agent_opt->radius_m = 0.50;
            io_agent_opt->c0_mps = 8.0;
            io_agent_opt->c_min_mps = 0.80;
            io_agent_opt->c_eff_mps = 8.0;
            io_agent_opt->max_accel_mps2 = 4.0;
            io_agent_opt->max_turn_rps = 2.0;
            io_agent_opt->max_alpha_rps2 = 4.0;
            io_agent_opt->flags &= ~CS_SWARM_FLAG_FIXED_WING;
        } else {
            io_agent_opt->radius_m = 2.5;
            io_agent_opt->c0_mps = 25.0;
            io_agent_opt->c_min_mps = 15.0;
            io_agent_opt->c_eff_mps = 25.0;
            io_agent_opt->max_accel_mps2 = 3.0;
            io_agent_opt->max_turn_rps = 0.35;
            io_agent_opt->max_alpha_rps2 = 0.60;
            io_agent_opt->flags |= CS_SWARM_FLAG_FIXED_WING;
        }
    }
}

#ifdef __cplusplus
}
#endif
#endif
