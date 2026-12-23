#include "ccc/plugin_cpp.hpp"
#include "transform_tree.h"
#include "se3_c99.h"

#include <cstdint>

using namespace transform_tree::v1;

namespace {

constexpr uint32_t kMaxEdges = 64;
constexpr uint32_t kMaxDepth = 32;

inline Se3Vec3 to_se3(CccVec3f v) { return { v.x, v.y, v.z }; }
inline CccVec3f from_se3(Se3Vec3 v) { return { v.x, v.y, v.z }; }
inline Se3Quat to_se3(CccQuatf q) { return { q.w, q.x, q.y, q.z }; }
inline CccQuatf from_se3(Se3Quat q) { return { q.w, q.x, q.y, q.z }; }

struct TfEdge {
    bool used = false;
    uint32_t parent_frame = 0;
    uint32_t child_frame = 0;
    uint32_t is_static = 0;
    CccTimestampNs stamp = 0;
    Se3Transform tf{};
};

} // namespace

// Deterministic, zero-heap real-time coordinate frame transform tree (SE(3) TF).
// Supports arbitrary rooted trees / forests with O(depth) LCA lookup and cycle guards.
struct TfTreeRt {
    static constexpr const char* kName = "tf_tree_rt";
    static constexpr CccMemoryTier kTier = CCC_MEM_STATIC_ONLY;
    static constexpr CccDeterminismTier kDeterminism = CCC_DET_DETERMINISTIC;

    static constexpr auto interfaces() {
        return ccc::interfaces(
            ccc::provides("tf_api", TRANSFORM_TREE_V1_CONTRACT_REF)
        );
    }

    TfEdge edges[kMaxEdges]{};
    uint32_t edge_count = 0;

    bool init(ccc::Context& ctx, ccc::Config&) {
        return ctx.provide<ITransformTree>("tf_api", this);
    }

    int find_edge_by_child(uint32_t child_frame) const {
        for (uint32_t i = 0; i < edge_count; ++i) {
            if (edges[i].used && edges[i].child_frame == child_frame) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    // Build path from `frame` upward to its root.
    // chain_frames[0] = frame, chain_frames[len-1] = root.
    // chain_edges[k] is the edge index where child == chain_frames[k].
    uint32_t build_ancestor_chain(uint32_t frame, uint32_t* chain_frames, int* chain_edges) const {
        uint32_t len = 0;
        uint32_t cur = frame;
        while (len < kMaxDepth) {
            chain_frames[len] = cur;
            int eidx = find_edge_by_child(cur);
            chain_edges[len] = eidx;
            ++len;
            if (eidx < 0) break;
            uint32_t next = edges[eidx].parent_frame;
            // Cycle guard
            bool seen = false;
            for (uint32_t j = 0; j < len; ++j) {
                if (chain_frames[j] == next) { seen = true; break; }
            }
            if (seen) break;
            cur = next;
        }
        return len;
    }

    bool set_transform(TransformSample tf) {
        if (tf.parent_frame == tf.child_frame) return false;
        Se3Transform t{};
        t.p = to_se3(tf.pos);
        t.q = se3_quat_normalize(to_se3(tf.quat));

        int idx = find_edge_by_child(tf.child_frame);
        if (idx >= 0) {
            edges[idx].parent_frame = tf.parent_frame;
            edges[idx].is_static = tf.is_static;
            edges[idx].stamp = tf.stamp;
            edges[idx].tf = t;
            return true;
        }
        if (edge_count >= kMaxEdges) return false;
        TfEdge& e = edges[edge_count++];
        e.used = true;
        e.parent_frame = tf.parent_frame;
        e.child_frame = tf.child_frame;
        e.is_static = tf.is_static;
        e.stamp = tf.stamp;
        e.tf = t;
        return true;
    }

    bool lookup_transform(uint32_t target_frame, uint32_t source_frame, CccTimestampNs /*query_stamp*/, TransformResult* out_tf) {
        if (!out_tf) return false;
        out_tf->valid = 0;

        if (target_frame == source_frame) {
            out_tf->stamp = 0;
            out_tf->valid = 1;
            out_tf->is_static = 1;
            out_tf->pos = { 0.0f, 0.0f, 0.0f };
            out_tf->quat = { 1.0f, 0.0f, 0.0f, 0.0f };
            return true;
        }

        uint32_t tgt_frames[kMaxDepth]{};
        int tgt_edges[kMaxDepth]{};
        uint32_t src_frames[kMaxDepth]{};
        int src_edges[kMaxDepth]{};

        uint32_t tgt_len = build_ancestor_chain(target_frame, tgt_frames, tgt_edges);
        uint32_t src_len = build_ancestor_chain(source_frame, src_frames, src_edges);

        // Find Lowest Common Ancestor (LCA)
        int lca_tgt = -1;
        int lca_src = -1;
        for (uint32_t i = 0; i < tgt_len && lca_tgt < 0; ++i) {
            for (uint32_t j = 0; j < src_len; ++j) {
                if (tgt_frames[i] == src_frames[j]) {
                    lca_tgt = static_cast<int>(i);
                    lca_src = static_cast<int>(j);
                    break;
                }
            }
        }
        if (lca_tgt < 0 || lca_src < 0) return false;

        // Compute T_{lca <- source} by walking up from source to LCA:
        // T_{lca <- source} = T_{parent_k <- child_k} * ... * T_{parent_0 <- source}
        Se3Transform t_lca_src = se3_identity();
        uint32_t all_static = 1;
        CccTimestampNs newest_stamp = 0;
        for (int j = 0; j < lca_src; ++j) {
            const TfEdge& e = edges[src_edges[j]];
            t_lca_src = se3_compose(e.tf, t_lca_src);
            if (!e.is_static) {
                all_static = 0;
                if (e.stamp > newest_stamp) newest_stamp = e.stamp;
            }
        }

        // Compute T_{lca <- target} similarly
        Se3Transform t_lca_tgt = se3_identity();
        for (int i = 0; i < lca_tgt; ++i) {
            const TfEdge& e = edges[tgt_edges[i]];
            t_lca_tgt = se3_compose(e.tf, t_lca_tgt);
            if (!e.is_static) {
                all_static = 0;
                if (e.stamp > newest_stamp) newest_stamp = e.stamp;
            }
        }

        // T_{target <- source} = inv(T_{lca <- target}) * T_{lca <- source}
        Se3Transform t_tgt_src = se3_compose(se3_inverse(t_lca_tgt), t_lca_src);
        out_tf->stamp = newest_stamp;
        out_tf->valid = 1;
        out_tf->is_static = all_static;
        out_tf->pos = from_se3(t_tgt_src.p);
        out_tf->quat = from_se3(t_tgt_src.q);
        return true;
    }

    bool transform_point(uint32_t target_frame, uint32_t source_frame, CccVec3f pt_in, CccVec3f* out_pt) {
        if (!out_pt) return false;
        TransformResult r{};
        if (!lookup_transform(target_frame, source_frame, 0, &r)) return false;
        Se3Transform t{ to_se3(r.pos), to_se3(r.quat) };
        *out_pt = from_se3(se3_transform_point(t, to_se3(pt_in)));
        return true;
    }

    bool transform_vector(uint32_t target_frame, uint32_t source_frame, CccVec3f vec_in, CccVec3f* out_vec) {
        if (!out_vec) return false;
        TransformResult r{};
        if (!lookup_transform(target_frame, source_frame, 0, &r)) return false;
        Se3Transform t{ to_se3(r.pos), to_se3(r.quat) };
        *out_vec = from_se3(se3_transform_vector(t, to_se3(vec_in)));
        return true;
    }

    bool can_transform(uint32_t target_frame, uint32_t source_frame) {
        TransformResult r{};
        return lookup_transform(target_frame, source_frame, 0, &r);
    }

    uint32_t get_frame_count() {
        // Count unique frame IDs across all edges
        uint32_t ids[kMaxEdges * 2]{};
        uint32_t count = 0;
        auto add_id = [&](uint32_t id) {
            for (uint32_t k = 0; k < count; ++k) {
                if (ids[k] == id) return;
            }
            if (count < kMaxEdges * 2) ids[count++] = id;
        };
        for (uint32_t i = 0; i < edge_count; ++i) {
            if (!edges[i].used) continue;
            add_id(edges[i].parent_frame);
            add_id(edges[i].child_frame);
        }
        return count;
    }
};

CCC_REGISTER_PLUGIN(TfTreeRt)
