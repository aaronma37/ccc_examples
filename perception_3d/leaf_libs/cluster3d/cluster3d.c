#include "cluster3d.h"
#include <math.h>

#define CLUSTER3D_MAX_PTS 160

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
) {
    if (!pts || !out_clusters || pt_count == 0 || max_clusters == 0) return 0;
    if (pt_count > CLUSTER3D_MAX_PTS) pt_count = CLUSTER3D_MAX_PTS;

    uint8_t visited[CLUSTER3D_MAX_PTS];
    uint32_t queue[CLUSTER3D_MAX_PTS];
    for (uint32_t i = 0; i < pt_count; ++i) visited[i] = 0;

    const float eps_xy2 = eps_xy * eps_xy;
    uint32_t n_clusters = 0;

    for (uint32_t i = 0; i < pt_count && n_clusters < max_clusters; ++i) {
        if (visited[i]) continue;

        uint32_t head = 0, tail = 0;
        visited[i] = 1;
        queue[tail++] = i;

        float sum_x = 0.0f, sum_y = 0.0f, sum_z = 0.0f;
        float min_z = pts[i].z, max_z = pts[i].z;
        uint32_t agent_votes = 0;
        uint32_t dyn_votes = 0;
        uint32_t member_idx[CLUSTER3D_MAX_PTS];
        uint32_t member_n = 0;

        while (head < tail) {
            uint32_t cur = queue[head++];
            const ClusterPoint* p = &pts[cur];
            sum_x += p->x;
            sum_y += p->y;
            sum_z += p->z;
            if (p->z < min_z) min_z = p->z;
            if (p->z > max_z) max_z = p->z;
            if (p->is_agent) ++agent_votes;
            if (p->is_dynamic) ++dyn_votes;
            member_idx[member_n++] = cur;

            for (uint32_t j = 0; j < pt_count; ++j) {
                if (visited[j]) continue;
                if (pts[j].is_agent != p->is_agent) continue;
                float dx = pts[j].x - p->x;
                float dy = pts[j].y - p->y;
                float dz = fabsf(pts[j].z - p->z);
                if ((dx * dx + dy * dy) <= eps_xy2 && dz <= eps_z) {
                    visited[j] = 1;
                    queue[tail++] = j;
                }
            }
        }

        float inv_n = 1.0f / (float)member_n;
        float cx = sum_x * inv_n;
        float cy = sum_y * inv_n;
        float cz = sum_z * inv_n;

        float max_r = 0.0f;
        for (uint32_t m = 0; m < member_n; ++m) {
            const ClusterPoint* p = &pts[member_idx[m]];
            float dx = p->x - cx;
            float dy = p->y - cy;
            float r = sqrtf(dx * dx + dy * dy);
            if (r > max_r) max_r = r;
        }

        uint32_t is_agent = (agent_votes * 2 >= member_n) ? 1u : 0u;
        uint32_t is_dyn   = (dyn_votes   * 2 >= member_n) ? 1u : 0u;

        /* Front-surface LiDAR bias compensation: push estimated center slightly
         * behind the observed surface along the sensor viewing ray. */
        float vx = cx - sensor_x;
        float vy = cy - sensor_y;
        float vlen = sqrtf(vx * vx + vy * vy);
        float est_r = is_agent ? fmaxf(0.42f, max_r + 0.12f) : fmaxf(0.55f, max_r + 0.22f);
        if (est_r > 1.8f) est_r = 1.8f;

        if (vlen > 0.2f) {
            float push = is_agent ? 0.22f : fminf(0.55f, est_r * 0.45f);
            cx += (vx / vlen) * push;
            cy += (vy / vlen) * push;
        }

        float h = (max_z - min_z) + (is_agent ? 0.45f : 1.6f);
        if (!is_agent && !is_dyn && h < 3.6f) h = 4.2f;

        ClusterOut c;
        c.cx = cx;
        c.cy = cy;
        c.cz = cz;
        c.radius = est_r;
        c.height = h;
        c.point_count = member_n;
        c.is_agent = is_agent;
        c.is_dynamic = is_dyn;
        out_clusters[n_clusters++] = c;
    }

    return n_clusters;
}
