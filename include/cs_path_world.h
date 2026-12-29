#ifndef CS_PATH_WORLD_H
#define CS_PATH_WORLD_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define CS_PATH_ABI_MAJOR        2u
#define CS_PATH_ABI_MINOR        1u
#define CS_PATH_ABI_PATCH        0u
#define CS_PATH_ABI_VERSION (((uint32_t)CS_PATH_ABI_MAJOR << 16) | ((uint32_t)CS_PATH_ABI_MINOR << 8) | (uint32_t)CS_PATH_ABI_PATCH)
#define CS_PATH_WORKSPACE_ALIGN  64u
#define CS_PATH_WORLD_MAGIC      0x43535057u
#define CS_PATH_GPATH_MAGIC      0x43534750u
#define CS_PATH_SWARM_MAGIC      0x43535357u
#define CS_PATH_MAX_VORTICES     16u
#define CS_PATH_MAX_WAYPOINTS    64u
#define CS_PATH_MAX_LANDMARKS    8u
#if defined(CS_PATH_BUILD_LITE)
    #define CS_PATH_DEFAULT_MAX_WALLS      128u
    #define CS_PATH_DEFAULT_MAX_CIRCLES    64u
    #define CS_PATH_DEFAULT_MAX_NODES      256u
    #define CS_PATH_DEFAULT_MAX_EDGES      4096u
    #define CS_PATH_DEFAULT_NUM_LANDMARKS  4u
    #define CS_PATH_DEFAULT_MAX_AGENTS     128u
#else
    #define CS_PATH_DEFAULT_MAX_WALLS      512u
    #define CS_PATH_DEFAULT_MAX_CIRCLES    256u
    #define CS_PATH_DEFAULT_MAX_NODES      1024u
    #define CS_PATH_DEFAULT_MAX_EDGES      16384u
    #define CS_PATH_DEFAULT_NUM_LANDMARKS  8u
    #define CS_PATH_DEFAULT_MAX_AGENTS     2000u
#endif
#if defined(_WIN32) || defined(__CYGWIN__)
  #if defined(CS_PATH_BUILD_DLL)
    #define CS_PATH_API __declspec(dllexport)
  #elif defined(CS_PATH_USE_DLL)
    #define CS_PATH_API __declspec(dllimport)
  #else
    #define CS_PATH_API
  #endif
#elif defined(__GNUC__) || defined(__clang__)
  #if defined(CS_PATH_BUILD_SHARED)
    #define CS_PATH_API __attribute__((visibility("default")))
  #else
    #define CS_PATH_API
  #endif
#else
  #define CS_PATH_API
#endif
typedef enum cs_path_status {
    CS_PATH_OK = 0, CS_PATH_ERR_NULL_PTR = -1, CS_PATH_ERR_INVALID_ARG = -2,
    CS_PATH_ERR_ALIGN = -3, CS_PATH_ERR_WORKSPACE_SMALL = -4, CS_PATH_ERR_NOT_INITIALIZED = -5,
    CS_PATH_ERR_NO_PATH = -6, CS_PATH_ERR_WORLD_REV_STALE = -7, CS_PATH_ERR_NUMERICAL = -8,
    CS_PATH_ERR_CAPACITY = -9, CS_PATH_ERR_LICENSE_INVALID = -100, CS_PATH_ERR_LICENSE_EXPIRED = -101
} cs_path_status_t;
typedef struct cs_path_license_blob { const uint8_t *data; size_t size; uint64_t device_id; } cs_path_license_blob_t;
typedef struct cs_path_world cs_path_world_t;
typedef struct cs_path_wall { double p0[3]; double p1[3]; double radius_m; uint8_t blocked_p0; uint8_t blocked_p1; uint8_t reserved[6]; } cs_path_wall_t;
typedef struct cs_path_circle_obs { double center[3]; double radius_m; } cs_path_circle_obs_t;
typedef struct cs_path_vortex { double center[3]; double j_vec[3]; double core_r_m; double kerr_a_m; } cs_path_vortex_t;
typedef struct cs_path_field_cfg {
    double lambda_bar; double delta_lambda; double alpha_min; double principal_u[3]; double aniso_refract_k;
    double bg_swirl_w[3]; double bg_swirl_center[3]; double bg_swirl_decay2; double flow_speed_cap_mps;
    uint32_t num_vortices; uint32_t reserved; cs_path_vortex_t vortices[CS_PATH_MAX_VORTICES];
} cs_path_field_cfg_t;
#define CS_PATH_WORLD_FEAT_AUTO_CORNER_SEAL (1u << 0)
#define CS_PATH_WORLD_FEAT_DEFAULT          (CS_PATH_WORLD_FEAT_AUTO_CORNER_SEAL)
typedef struct cs_path_world_cfg {
    uint32_t abi_version; uint32_t dim; uint32_t max_walls; uint32_t max_circles;
    uint32_t feature_flags; uint32_t reserved; double corner_seal_r_m;
} cs_path_world_cfg_t;
typedef struct cs_path_world_diag {
    size_t workspace_bytes_used; uint64_t heap_alloc_bytes; uint32_t world_rev;
    uint32_t num_walls; uint32_t num_circles; uint32_t bvh_node_count;
    double alpha_min_bound; double v_flow_max_ub_mps;
} cs_path_world_diag_t;
CS_PATH_API uint32_t cs_path_get_abi_version(void);
CS_PATH_API cs_path_status_t cs_path_world_default_config(uint32_t dim, cs_path_world_cfg_t *out_cfg);
CS_PATH_API void cs_path_field_default_config(cs_path_field_cfg_t *out_field);
CS_PATH_API size_t cs_path_world_workspace_size(const cs_path_world_cfg_t *cfg);
CS_PATH_API cs_path_status_t cs_path_world_init(void *workspace_mem, size_t workspace_bytes, const cs_path_world_cfg_t *cfg, const cs_path_license_blob_t *license_opt, cs_path_world_t **out_world);
CS_PATH_API cs_path_status_t cs_path_world_set_geometry(cs_path_world_t *world, const cs_path_wall_t *walls, uint32_t num_walls, const cs_path_circle_obs_t *circles, uint32_t num_circles);
CS_PATH_API cs_path_status_t cs_path_world_set_field(cs_path_world_t *world, const cs_path_field_cfg_t *field);
CS_PATH_API uint32_t cs_path_world_get_rev(const cs_path_world_t *world);
CS_PATH_API cs_path_status_t cs_path_world_get_diagnostics(const cs_path_world_t *world, cs_path_world_diag_t *out_diag);
#ifdef __cplusplus
}
#endif
#endif
