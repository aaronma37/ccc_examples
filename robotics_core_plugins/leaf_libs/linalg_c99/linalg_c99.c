#include "linalg_c99.h"

#include <math.h>
#include <string.h>

#define LA_MAX_SQ (LA_MAX_DIM * LA_MAX_DIM)

/* ---------------------------------------------------------------------------
 * Element-wise
 * ------------------------------------------------------------------------- */
void la_zero(float* a, uint32_t count) { memset(a, 0, (size_t)count * sizeof(float)); }

void la_copy(float* dst, const float* src, uint32_t count) {
    if (dst != src) memmove(dst, src, (size_t)count * sizeof(float));
}

void la_identity(float* a, uint32_t n) {
    uint32_t i;
    la_zero(a, n * n);
    for (i = 0; i < n; ++i) a[i * n + i] = 1.0f;
}

void la_add(float* c, const float* a, const float* b, uint32_t count) {
    uint32_t i;
    for (i = 0; i < count; ++i) c[i] = a[i] + b[i];
}

void la_sub(float* c, const float* a, const float* b, uint32_t count) {
    uint32_t i;
    for (i = 0; i < count; ++i) c[i] = a[i] - b[i];
}

void la_scale(float* a, float s, uint32_t count) {
    uint32_t i;
    for (i = 0; i < count; ++i) a[i] *= s;
}

void la_axpy(float* y, float alpha, const float* x, uint32_t count) {
    uint32_t i;
    for (i = 0; i < count; ++i) y[i] += alpha * x[i];
}

float la_dot(const float* a, const float* b, uint32_t n) {
    float s = 0.0f;
    uint32_t i;
    for (i = 0; i < n; ++i) s += a[i] * b[i];
    return s;
}

float la_norm2(const float* a, uint32_t n) { return sqrtf(la_dot(a, a, n)); }

int la_all_finite(const float* a, uint32_t count) {
    uint32_t i;
    for (i = 0; i < count; ++i) {
        float v = a[i];
        if (!(v == v)) return 0;              /* NaN */
        if (!((v - v) == 0.0f)) return 0;     /* +/-Inf */
    }
    return 1;
}

float la_wrap_pi(float rad) {
    const float two_pi = 6.28318530717958647692f;
    const float pi = 3.14159265358979323846f;
    if (rad >= -pi && rad <= pi) return rad;
    rad = fmodf(rad + pi, two_pi);
    if (rad < 0.0f) rad += two_pi;
    return rad - pi;
}

void la_wrap_mask(float* v, uint32_t n, uint32_t angle_mask) {
    uint32_t i;
    if (angle_mask == 0u) return;
    for (i = 0; i < n && i < 32u; ++i) {
        if (angle_mask & (1u << i)) v[i] = la_wrap_pi(v[i]);
    }
}

/* ---------------------------------------------------------------------------
 * Products
 * ------------------------------------------------------------------------- */
void la_matmul(float* c, const float* a, const float* b, uint32_t r, uint32_t k, uint32_t cc) {
    uint32_t i, j, t;
    for (i = 0; i < r; ++i) {
        for (j = 0; j < cc; ++j) {
            float s = 0.0f;
            for (t = 0; t < k; ++t) s += a[i * k + t] * b[t * cc + j];
            c[i * cc + j] = s;
        }
    }
}

void la_matmul_abt(float* c, const float* a, const float* b, uint32_t r, uint32_t k, uint32_t cc) {
    uint32_t i, j, t;
    for (i = 0; i < r; ++i) {
        for (j = 0; j < cc; ++j) {
            float s = 0.0f;
            for (t = 0; t < k; ++t) s += a[i * k + t] * b[j * k + t];
            c[i * cc + j] = s;
        }
    }
}

void la_matmul_atb(float* c, const float* a, const float* b, uint32_t k, uint32_t r, uint32_t cc) {
    uint32_t i, j, t;
    for (i = 0; i < r; ++i) {
        for (j = 0; j < cc; ++j) {
            float s = 0.0f;
            for (t = 0; t < k; ++t) s += a[t * r + i] * b[t * cc + j];
            c[i * cc + j] = s;
        }
    }
}

void la_matvec(float* y, const float* a, const float* x, uint32_t r, uint32_t c) {
    uint32_t i, j;
    for (i = 0; i < r; ++i) {
        float s = 0.0f;
        for (j = 0; j < c; ++j) s += a[i * c + j] * x[j];
        y[i] = s;
    }
}

void la_transpose(float* at, const float* a, uint32_t r, uint32_t c) {
    uint32_t i, j;
    for (i = 0; i < r; ++i)
        for (j = 0; j < c; ++j) at[j * r + i] = a[i * c + j];
}

float la_quadform(const float* x, const float* a, uint32_t n) {
    float s = 0.0f;
    uint32_t i, j;
    for (i = 0; i < n; ++i) {
        float row = 0.0f;
        for (j = 0; j < n; ++j) row += a[i * n + j] * x[j];
        s += x[i] * row;
    }
    return s;
}

void la_symmetrize(float* a, uint32_t n) {
    uint32_t i, j;
    for (i = 0; i < n; ++i) {
        for (j = i + 1; j < n; ++j) {
            float m = 0.5f * (a[i * n + j] + a[j * n + i]);
            a[i * n + j] = m;
            a[j * n + i] = m;
        }
    }
}

float la_trace(const float* a, uint32_t n) {
    float s = 0.0f;
    uint32_t i;
    for (i = 0; i < n; ++i) s += a[i * n + i];
    return s;
}

int la_cov_from_spec(float* out, const float* spec, uint32_t len, uint32_t n) {
    uint32_t i;
    if (len == n) {
        la_zero(out, n * n);
        for (i = 0; i < n; ++i) out[i * n + i] = spec[i];
        return 0;
    }
    if (len == n * n) {
        la_copy(out, spec, n * n);
        return 0;
    }
    return -1;
}

/* ---------------------------------------------------------------------------
 * Factorizations
 * ------------------------------------------------------------------------- */
int la_cholesky(float* l, const float* a, uint32_t n) {
    uint32_t i, j, k;
    if (n == 0u || n > LA_MAX_DIM) return -1;
    la_zero(l, n * n);
    for (j = 0; j < n; ++j) {
        float d = a[j * n + j];
        for (k = 0; k < j; ++k) d -= l[j * n + k] * l[j * n + k];
        if (!(d > 0.0f)) return -2; /* not SPD (also catches NaN) */
        d = sqrtf(d);
        l[j * n + j] = d;
        for (i = j + 1; i < n; ++i) {
            float s = a[i * n + j];
            for (k = 0; k < j; ++k) s -= l[i * n + k] * l[j * n + k];
            l[i * n + j] = s / d;
        }
    }
    return 0;
}

void la_chol_solve(const float* l, uint32_t n, float* b, uint32_t nrhs) {
    uint32_t c, i, k;
    for (c = 0; c < nrhs; ++c) {
        /* Forward: L y = b */
        for (i = 0; i < n; ++i) {
            float s = b[i * nrhs + c];
            for (k = 0; k < i; ++k) s -= l[i * n + k] * b[k * nrhs + c];
            b[i * nrhs + c] = s / l[i * n + i];
        }
        /* Backward: L^T x = y */
        for (i = n; i-- > 0;) {
            float s = b[i * nrhs + c];
            for (k = i + 1; k < n; ++k) s -= l[k * n + i] * b[k * nrhs + c];
            b[i * nrhs + c] = s / l[i * n + i];
        }
    }
}

int la_spd_inverse(float* ainv, const float* a, uint32_t n) {
    float l[LA_MAX_SQ];
    int rc = la_cholesky(l, a, n);
    if (rc != 0) return rc;
    la_identity(ainv, n);
    la_chol_solve(l, n, ainv, n);
    la_symmetrize(ainv, n);
    return 0;
}

int la_solve(const float* a, uint32_t n, float* b, uint32_t nrhs) {
    float m[LA_MAX_SQ];
    uint32_t col, row, k, piv;
    if (n == 0u || n > LA_MAX_DIM) return -1;
    la_copy(m, a, n * n);
    for (col = 0; col < n; ++col) {
        float best = fabsf(m[col * n + col]);
        piv = col;
        for (row = col + 1; row < n; ++row) {
            float v = fabsf(m[row * n + col]);
            if (v > best) { best = v; piv = row; }
        }
        if (!(best > 1e-12f)) return -2;
        if (piv != col) {
            for (k = 0; k < n; ++k) {
                float t = m[col * n + k]; m[col * n + k] = m[piv * n + k]; m[piv * n + k] = t;
            }
            for (k = 0; k < nrhs; ++k) {
                float t = b[col * nrhs + k]; b[col * nrhs + k] = b[piv * nrhs + k]; b[piv * nrhs + k] = t;
            }
        }
        {
            float inv = 1.0f / m[col * n + col];
            for (k = 0; k < n; ++k) m[col * n + k] *= inv;
            for (k = 0; k < nrhs; ++k) b[col * nrhs + k] *= inv;
        }
        for (row = 0; row < n; ++row) {
            float f;
            if (row == col) continue;
            f = m[row * n + col];
            if (f == 0.0f) continue;
            for (k = 0; k < n; ++k) m[row * n + k] -= f * m[col * n + k];
            for (k = 0; k < nrhs; ++k) b[row * nrhs + k] -= f * b[col * nrhs + k];
        }
    }
    return 0;
}

int la_inverse(float* ainv, const float* a, uint32_t n) {
    la_identity(ainv, n);
    return la_solve(a, n, ainv, n);
}

/* ---------------------------------------------------------------------------
 * Estimation / control helpers
 * ------------------------------------------------------------------------- */
int la_joseph_update(float* p, const float* k, const float* h, const float* r, uint32_t n, uint32_t pdim) {
    float ikh[LA_MAX_SQ];
    float tmp[LA_MAX_SQ];
    float kr[LA_MAX_SQ];
    uint32_t i;
    if (n == 0u || n > LA_MAX_DIM || pdim == 0u || pdim > LA_MAX_DIM) return -1;

    /* IKH = I - K H */
    la_matmul(ikh, k, h, n, pdim, n);
    la_scale(ikh, -1.0f, n * n);
    for (i = 0; i < n; ++i) ikh[i * n + i] += 1.0f;

    /* tmp = IKH * P ; P = tmp * IKH^T */
    la_matmul(tmp, ikh, p, n, n, n);
    la_matmul_abt(p, tmp, ikh, n, n, n);

    /* P += K R K^T */
    la_matmul(kr, k, r, n, pdim, pdim);
    la_matmul_abt(tmp, kr, k, n, pdim, n);
    la_add(p, p, tmp, n * n);
    la_symmetrize(p, n);
    return la_all_finite(p, n * n) ? 0 : -2;
}

int la_riccati_step(float* p_out, float* k, const float* p_next, const float* a, const float* b,
                    const float* q, const float* r, uint32_t n, uint32_t m) {
    float pb[LA_MAX_SQ];   /* P' B      (n x m) */
    float s[LA_MAX_SQ];    /* R + B^T P' B (m x m) */
    float pa[LA_MAX_SQ];   /* P' A      (n x n) */
    float bk[LA_MAX_SQ];   /* A - B K   (n x n) */
    float tmp[LA_MAX_SQ];
    int rc;
    if (n == 0u || n > LA_MAX_DIM || m == 0u || m > LA_MAX_DIM) return -1;

    la_matmul(pb, p_next, b, n, n, m);
    la_matmul_atb(s, b, pb, n, m, m);
    la_add(s, s, r, m * m);
    la_symmetrize(s, m);

    /* K = S^-1 (B^T P' A) */
    la_matmul(pa, p_next, a, n, n, n);
    la_matmul_atb(k, b, pa, n, m, n);
    rc = la_solve(s, m, k, n);
    if (rc != 0) return -2;

    /* P = Q + A^T P' (A - B K) */
    la_matmul(bk, b, k, n, m, n);
    la_sub(bk, a, bk, n * n);
    la_matmul(tmp, p_next, bk, n, n, n);
    la_matmul_atb(p_out, a, tmp, n, n, n);
    la_add(p_out, p_out, q, n * n);
    la_symmetrize(p_out, n);
    return la_all_finite(p_out, n * n) ? 0 : -3;
}

int la_dare(float* p, float* k, const float* a, const float* b, const float* q, const float* r,
            uint32_t n, uint32_t m, uint32_t max_iter, float tol) {
    float p_new[LA_MAX_SQ];
    uint32_t it, i;
    if (n == 0u || n > LA_MAX_DIM || m == 0u || m > LA_MAX_DIM) return -1;
    if (max_iter == 0u) max_iter = 1000u;
    for (it = 1; it <= max_iter; ++it) {
        float diff = 0.0f, scale = 1e-9f;
        int rc = la_riccati_step(p_new, k, p, a, b, q, r, n, m);
        if (rc != 0) return -2;
        for (i = 0; i < n * n; ++i) {
            float d = fabsf(p_new[i] - p[i]);
            float s = fabsf(p_new[i]);
            if (d > diff) diff = d;
            if (s > scale) scale = s;
        }
        la_copy(p, p_new, n * n);
        if (diff <= tol * scale) {
            /* Recompute K consistent with the converged P */
            if (la_riccati_step(p_new, k, p, a, b, q, r, n, m) != 0) return -2;
            return (int)it;
        }
    }
    return (int)max_iter;
}
