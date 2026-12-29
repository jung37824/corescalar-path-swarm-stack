#ifndef CS_PATH_SUITE_BRIDGE_H
#define CS_PATH_SUITE_BRIDGE_H
/* include/cs_path_suite_bridge.h
 * Header-Only Zero-Copy Bridge between CoreScalar Integrated Navigation Stack v2.1.0
 * and sibling CoreScalar engines (GNSS/INS ESKF v1.1.2, GNSS Nav v1.4.8, GNSS I/O Add-On v1.0.0)
 * without circular header dependencies.
 *
 * Anti-Pitfall Guarantees (4-Engine Whitepaper Hardening):
 * 1. Stale Hold Prevention: expired/invalid nav or obstacle inputs immediately clear valid = 0.
 * 2. ESKF COASTING (mode == 5), alert_flags, Add-On jam_state >= 3, and nav_age_ms inflate P_rr.
 * 3. Compile-time ABI size/alignment checks on shared bridge structures.
 */
#include "cs_swarm_v2.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#ifdef __cplusplus
extern "C" {
#endif

#define CS_PATH_BRIDGE_ESKF_MODE_COASTING  5u
#define CS_PATH_BRIDGE_JAM_ALERT_THRESH    3u

/* Compile-time alignment & size assertions for cross-engine zero-copy bridge */
typedef char cs_bridge_assert_cov_size[(sizeof(cs_swarm_nav_cov_t) == 80u) ? 1 : -1];
typedef char cs_bridge_assert_cov_align[((sizeof(cs_swarm_nav_cov_t) % 8u) == 0u) ? 1 : -1];
typedef char cs_bridge_assert_dyn_size[(sizeof(cs_swarm_dyn_obs_t) == 96u) ? 1 : -1];
typedef char cs_bridge_assert_dyn_align[((sizeof(cs_swarm_dyn_obs_t) % 8u) == 0u) ? 1 : -1];
typedef char cs_bridge_assert_agent_size[(sizeof(cs_swarm_agent_t) == 232u) ? 1 : -1];
typedef char cs_bridge_assert_route_align[((sizeof(cs_gpath_route_t) % 8u) == 0u) ? 1 : -1];

/* Convert ESKF NED velocity + 1-sigma NED std (or optional 3x3 NED P_rr) to local ENU agent + cov */
static inline void cs_path_bridge_from_eskf_ned(
    const double vel_ned_mps[3],
    const double pos_std_ned_m[3],
    const double p_rr_ned_opt[9],
    uint32_t nav_mode_hint,
    cs_swarm_agent_t *io_agent_opt,
    cs_swarm_nav_cov_t *out_cov
) {
    if (io_agent_opt != NULL && vel_ned_mps != NULL &&
        isfinite(vel_ned_mps[0]) && isfinite(vel_ned_mps[1]) && isfinite(vel_ned_mps[2])) {
        /* NED -> ENU: E = N_y, N = N_x, U = -N_z */
        io_agent_opt->vel[0] = vel_ned_mps[1];
        io_agent_opt->vel[1] = vel_ned_mps[0];
        io_agent_opt->vel[2] = -vel_ned_mps[2];
    }
    if (out_cov != NULL) {
        memset(out_cov, 0, sizeof(*out_cov));
        out_cov->nav_mode_hint = nav_mode_hint;
        if (p_rr_ned_opt != NULL) {
            /* Permute & flip sign: T_enu_ned = [[0,1,0],[1,0,0],[0,0,-1]] */
            const double *P = p_rr_ned_opt;
            if (isfinite(P[0]) && isfinite(P[4]) && isfinite(P[8])) {
                out_cov->p_rr[0] = P[4];  out_cov->p_rr[1] = P[3];  out_cov->p_rr[2] = -P[5];
                out_cov->p_rr[3] = P[1];  out_cov->p_rr[4] = P[0];  out_cov->p_rr[5] = -P[2];
                out_cov->p_rr[6] = -P[7]; out_cov->p_rr[7] = -P[6]; out_cov->p_rr[8] =  P[8];
                out_cov->valid = 1u;
            }
        } else if (pos_std_ned_m != NULL &&
                   isfinite(pos_std_ned_m[0]) && isfinite(pos_std_ned_m[1]) && isfinite(pos_std_ned_m[2])) {
            const double se = pos_std_ned_m[1], sn = pos_std_ned_m[0], su = pos_std_ned_m[2];
            out_cov->p_rr[0] = se * se;
            out_cov->p_rr[4] = sn * sn;
            out_cov->p_rr[8] = su * su;
            out_cov->valid = 1u;
        }
    }
}

/* v2.1.0 Hardened P_rr covariance inflation for ESKF COASTING, alert_flags, RF jam_state, and nav_age_ms.
 * Prevents stale hold: if nav_valid == 0 or nav_age_ms > max_nav_age_ms (when > 0), clears out_cov->valid = 0.
 */
static inline void cs_path_bridge_inflate_nav_cov(
    uint32_t nav_valid,
    uint32_t eskf_mode,
    uint32_t eskf_alert_flags,
    uint32_t rf_jam_state,
    uint32_t nav_age_ms,
    uint32_t max_nav_age_ms,
    double drift_rate_mps,
    cs_swarm_nav_cov_t *io_cov
) {
    double scale = 1.0;
    double age_var = 0.0;
    uint32_t k;
    if (io_cov == NULL) {
        return;
    }
    if (nav_valid == 0u || (max_nav_age_ms > 0u && nav_age_ms > max_nav_age_ms)) {
        memset(io_cov, 0, sizeof(*io_cov));
        io_cov->valid = 0u;
        return;
    }
    if (io_cov->valid == 0u) {
        return;
    }
    if (eskf_mode == CS_PATH_BRIDGE_ESKF_MODE_COASTING) {
        scale *= 2.25; /* 1.5x 1-sigma radius inflation during INS coasting */
    }
    if (eskf_alert_flags != 0u) {
        scale *= 1.44; /* 1.2x 1-sigma inflation on active ESKF FDIR alert */
    }
    if (rf_jam_state >= CS_PATH_BRIDGE_JAM_ALERT_THRESH) {
        scale *= 2.25; /* 1.5x 1-sigma inflation under RF jamming/spoofing */
        io_cov->nav_mode_hint = rf_jam_state;
    }
    if (nav_age_ms > 0u && drift_rate_mps > 0.0 && isfinite(drift_rate_mps)) {
        const double dt_s = (double)nav_age_ms * 1.0e-3;
        const double d_m = drift_rate_mps * dt_s;
        age_var = d_m * d_m;
    }
    if (scale > 1.0) {
        for (k = 0u; k < 9u; ++k) {
            io_cov->p_rr[k] *= scale;
        }
    }
    if (age_var > 0.0) {
        io_cov->p_rr[0] += age_var;
        io_cov->p_rr[4] += age_var;
        io_cov->p_rr[8] += age_var;
    }
}

/* All-in-one v2.1.0 ESKF + RF Add-On bridge with stale-hold protection */
static inline void cs_path_bridge_from_eskf_ned_v21(
    uint32_t nav_valid,
    const double vel_ned_mps[3],
    const double pos_std_ned_m[3],
    const double p_rr_ned_opt[9],
    uint32_t eskf_mode,
    uint32_t eskf_alert_flags,
    uint32_t rf_jam_state,
    uint32_t nav_age_ms,
    uint32_t max_nav_age_ms,
    double drift_rate_mps,
    cs_swarm_agent_t *io_agent_opt,
    cs_swarm_nav_cov_t *out_cov
) {
    if (nav_valid == 0u || (max_nav_age_ms > 0u && nav_age_ms > max_nav_age_ms)) {
        if (out_cov != NULL) {
            memset(out_cov, 0, sizeof(*out_cov));
            out_cov->valid = 0u;
        }
        return;
    }
    cs_path_bridge_from_eskf_ned(vel_ned_mps, pos_std_ned_m, p_rr_ned_opt, eskf_mode, io_agent_opt, out_cov);
    cs_path_bridge_inflate_nav_cov(nav_valid, eskf_mode, eskf_alert_flags, rf_jam_state,
                                   nav_age_ms, max_nav_age_ms, drift_rate_mps, out_cov);
}

/* Convert CoreScalar GNSS Nav v1.4.8 std_enu[3] directly into diagonal cs_swarm_nav_cov_t */
static inline void cs_path_bridge_from_nav_std_enu(
    const double std_enu_m[3],
    uint32_t fix_status_hint,
    cs_swarm_nav_cov_t *out_cov
) {
    if (out_cov == NULL) {
        return;
    }
    memset(out_cov, 0, sizeof(*out_cov));
    out_cov->nav_mode_hint = fix_status_hint;
    if (std_enu_m != NULL && isfinite(std_enu_m[0]) && isfinite(std_enu_m[1]) && isfinite(std_enu_m[2])) {
        out_cov->p_rr[0] = std_enu_m[0] * std_enu_m[0];
        out_cov->p_rr[4] = std_enu_m[1] * std_enu_m[1];
        out_cov->p_rr[8] = std_enu_m[2] * std_enu_m[2];
        out_cov->valid = 1u;
    }
}

/* Apply dual-antenna heading (clockwise from North) from GNSS I/O Add-On v1.0.0 into ENU heading_u */
static inline void cs_path_bridge_from_gnss_io_heading(
    double heading_north_cw_rad,
    uint32_t rf_jam_state,
    cs_swarm_agent_t *io_agent,
    cs_swarm_nav_cov_t *io_cov_opt
) {
    if (io_agent != NULL && isfinite(heading_north_cw_rad)) {
        io_agent->heading_u[0] = sin(heading_north_cw_rad); /* East */
        io_agent->heading_u[1] = cos(heading_north_cw_rad); /* North */
        io_agent->heading_u[2] = 0.0;
    }
    if (io_cov_opt != NULL && rf_jam_state != 0u) {
        io_cov_opt->nav_mode_hint = rf_jam_state;
    }
}

/* Populate dynamic obstacle track with stale-hold fail-safe (age_ms > max_age_ms -> valid = 0) */
static inline void cs_path_bridge_set_dyn_obs(
    uint32_t track_valid,
    const double pos_meas[3],
    const double pos_pred[3],
    const double vel_est[3],
    double radius_m,
    double sigma_pos_m,
    uint32_t age_ms,
    uint32_t max_age_ms,
    cs_swarm_dyn_obs_t *out_obs
) {
    if (out_obs == NULL) {
        return;
    }
    memset(out_obs, 0, sizeof(*out_obs));
    if (track_valid == 0u || pos_meas == NULL || pos_pred == NULL ||
        (max_age_ms > 0u && age_ms > max_age_ms) ||
        !isfinite(pos_meas[0]) || !isfinite(pos_meas[1]) || !isfinite(pos_meas[2]) ||
        !isfinite(pos_pred[0]) || !isfinite(pos_pred[1]) || !isfinite(pos_pred[2]) ||
        !isfinite(radius_m) || radius_m < 0.0 || !isfinite(sigma_pos_m) || sigma_pos_m < 0.0) {
        out_obs->valid = 0u;
        return;
    }
    out_obs->pos_meas[0] = pos_meas[0]; out_obs->pos_meas[1] = pos_meas[1]; out_obs->pos_meas[2] = pos_meas[2];
    out_obs->pos_pred[0] = pos_pred[0]; out_obs->pos_pred[1] = pos_pred[1]; out_obs->pos_pred[2] = pos_pred[2];
    if (vel_est != NULL && isfinite(vel_est[0]) && isfinite(vel_est[1]) && isfinite(vel_est[2])) {
        out_obs->vel_est[0] = vel_est[0]; out_obs->vel_est[1] = vel_est[1]; out_obs->vel_est[2] = vel_est[2];
    }
    out_obs->radius_m = radius_m;
    out_obs->sigma_pos_m = sigma_pos_m;
    out_obs->age_ms = age_ms;
    out_obs->valid = 1u;
}

#ifdef __cplusplus
}
#endif
#endif
