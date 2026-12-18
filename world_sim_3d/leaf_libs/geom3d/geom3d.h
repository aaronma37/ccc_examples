#ifndef GEOM3D_H
#define GEOM3D_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
} GeomVec3;

typedef struct {
    float w;
    float x;
    float y;
    float z;
} GeomQuat;

GeomVec3 geom3d_add(GeomVec3 a, GeomVec3 b);
GeomVec3 geom3d_sub(GeomVec3 a, GeomVec3 b);
GeomVec3 geom3d_scale(GeomVec3 v, float s);
float    geom3d_dot(GeomVec3 a, GeomVec3 b);
GeomVec3 geom3d_cross(GeomVec3 a, GeomVec3 b);
float    geom3d_len(GeomVec3 v);
float    geom3d_dist(GeomVec3 a, GeomVec3 b);
GeomVec3 geom3d_normalize(GeomVec3 v);
GeomVec3 geom3d_clamp_len(GeomVec3 v, float max_len);

/* Build an attitude quaternion aligning body +Z with up_world (e.g. thrust + g)
 * and body +X with the horizontal projection of yaw_rad. */
GeomQuat geom3d_quat_from_up_yaw(GeomVec3 up_world, float yaw_rad);
GeomQuat geom3d_quat_nlerp(GeomQuat a, GeomQuat b, float t);

/* Analytic 3D ray intersections: return hit distance t in (0, max_t], or -1.0f on miss. */
float geom3d_ray_sphere(GeomVec3 orig, GeomVec3 dir, GeomVec3 center, float radius, float max_t);
float geom3d_ray_cylinder_z(GeomVec3 orig, GeomVec3 dir, GeomVec3 center, float radius, float half_h, float max_t);
float geom3d_ray_aabb(GeomVec3 orig, GeomVec3 dir, GeomVec3 center, GeomVec3 half_ext, float max_t);

/* Deterministic zero-dep PRNG (xorshift32) */
uint32_t geom3d_rng_next(uint32_t* state);
float    geom3d_rng_uniform01(uint32_t* state);
float    geom3d_rng_gaussian(uint32_t* state);

#ifdef __cplusplus
}
#endif

#endif /* GEOM3D_H */
