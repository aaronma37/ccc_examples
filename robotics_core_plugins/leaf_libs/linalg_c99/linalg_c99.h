#pragma once

/* linalg_c99 — Depth-1 zero-heap dense linear algebra for small robotics problems.
 *
 * Conventions:
 *   - All matrices are dense ROW-MAJOR float arrays. A (r x c) element (i, j) = A[i*c + j].
 *   - Output buffers MUST NOT alias inputs unless a function documents in-place use.
 *   - Dimensions are limited to LA_MAX_DIM for functions that need internal scratch.
 *   - Integer-returning functions return 0 on success, negative on failure.
 *   - No heap, no globals, no external dependencies beyond libm float intrinsics.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LA_MAX_DIM 24u

/* ---- Element-wise / BLAS-1 ---- */
void  la_zero(float* a, uint32_t count);
void  la_copy(float* dst, const float* src, uint32_t count);
void  la_identity(float* a, uint32_t n);
void  la_add(float* c, const float* a, const float* b, uint32_t count);
void  la_sub(float* c, const float* a, const float* b, uint32_t count);
void  la_scale(float* a, float s, uint32_t count);
void  la_axpy(float* y, float alpha, const float* x, uint32_t count); /* y += alpha * x */
float la_dot(const float* a, const float* b, uint32_t n);
float la_norm2(const float* a, uint32_t n);
int   la_all_finite(const float* a, uint32_t count);  /* 1 if no NaN/Inf */
float la_wrap_pi(float rad);
/* Wrap components i where bit i of mask is set (i < 32 and i < n). */
void  la_wrap_mask(float* v, uint32_t n, uint32_t angle_mask);

/* ---- Matrix products ---- */
/* C (r x c) = A (r x k) * B (k x c) */
void la_matmul(float* c, const float* a, const float* b, uint32_t r, uint32_t k, uint32_t cc);
/* C (r x c) = A (r x k) * B^T, where B is (c x k) */
void la_matmul_abt(float* c, const float* a, const float* b, uint32_t r, uint32_t k, uint32_t cc);
/* C (r x c) = A^T * B, where A is (k x r), B is (k x c) */
void la_matmul_atb(float* c, const float* a, const float* b, uint32_t k, uint32_t r, uint32_t cc);
/* y (r) = A (r x c) * x (c) */
void la_matvec(float* y, const float* a, const float* x, uint32_t r, uint32_t c);
/* AT (c x r) = A (r x c)^T */
void la_transpose(float* at, const float* a, uint32_t r, uint32_t c);
/* x^T A x for A (n x n) */
float la_quadform(const float* x, const float* a, uint32_t n);
/* A = 0.5 * (A + A^T), in place */
void la_symmetrize(float* a, uint32_t n);
float la_trace(const float* a, uint32_t n);

/* Expand a covariance spec: if len == n -> diagonal, if len == n*n -> full copy.
 * Returns 0 on success, -1 on bad length. */
int la_cov_from_spec(float* out, const float* spec, uint32_t len, uint32_t n);

/* ---- Factorizations & solves ---- */
/* Lower Cholesky L L^T = A (n x n SPD). Upper triangle of L is zeroed. */
int la_cholesky(float* l, const float* a, uint32_t n);
/* Solve (L L^T) X = B in place; B is (n x nrhs). */
void la_chol_solve(const float* l, uint32_t n, float* b, uint32_t nrhs);
/* Ainv = A^-1 for SPD A via Cholesky. */
int la_spd_inverse(float* ainv, const float* a, uint32_t n);
/* Ainv = A^-1 for general square A via Gauss-Jordan with partial pivoting. */
int la_inverse(float* ainv, const float* a, uint32_t n);
/* Solve A X = B for general A (n x n), B (n x nrhs) -> X written into B. A is preserved. */
int la_solve(const float* a, uint32_t n, float* b, uint32_t nrhs);

/* ---- Control / estimation helpers ---- */
/* Joseph-form covariance update: P = (I - K H) P (I - K H)^T + K R K^T.
 * P (n x n) in place, K (n x p), H (p x n), R (p x p). */
int la_joseph_update(float* p, const float* k, const float* h, const float* r, uint32_t n, uint32_t pdim);

/* Discrete algebraic Riccati equation by fixed-point iteration:
 *   P = Q + A^T P A - A^T P B (R + B^T P B)^-1 B^T P A
 * On entry P holds the initial guess (e.g. Q); on exit the converged solution.
 * K (m x n) = (R + B^T P B)^-1 B^T P A so that u = -K (x - x_ref).
 * Returns iterations used (> 0), or negative on numerical failure. */
int la_dare(float* p, float* k, const float* a, const float* b, const float* q, const float* r,
            uint32_t n, uint32_t m, uint32_t max_iter, float tol);

/* One backward Riccati step (finite horizon / iLQR helper):
 *   K = (R + B^T P' B)^-1 B^T P' A ;  P = Q + A^T P' (A - B K)
 * p_next is P' (n x n); writes p_out (n x n) and k (m x n). p_out may alias p_next. */
int la_riccati_step(float* p_out, float* k, const float* p_next, const float* a, const float* b,
                    const float* q, const float* r, uint32_t n, uint32_t m);

#ifdef __cplusplus
}
#endif
