#ifndef CLUSTER3D_H
#define CLUSTER3D_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
    uint32_t is_agent;
    uint32_t is_dynamic;
} ClusterPoint;

typedef struct {
    float cx;
    float cy;
    float cz;
    float radius;
    float height;
    uint32_t point_count;
    uint32_t is_agent;
    uint32_t is_dynamic;
} ClusterOut;

/* Zero-heap greedy spatial clustering with front-surface LiDAR center compensation.
 * Returns number of clusters written to out_clusters (up to max_clusters). */
uint32_t cluster3d_extract(
    const ClusterPoint* pts,
    uint32_t pt_count,
    float sensor_x,
    float sensor_y,
    float sensor_z,
    float eps_xy,
    float eps_z,
    ClusterOut* out_clusters,
    uint32_t max_clusters
);

#ifdef __cplusplus
}
#endif

#endif /* CLUSTER3D_H */
