/* The solver of fine_strength.py, which compiles it: matrix-free conjugate gradients with a Galerkin multigrid
   preconditioner, for cubes of one size and varying modulus. NR right-hand sides at once. */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <omp.h>
#ifndef NR
#define NR 8
#endif
typedef int64_t I;
typedef int32_t J;

/* slabs: elements are sorted by their first index; slab s holds elements cut[s]..cut[s+1], and two slabs of
   the same parity share no node. */
/* The cube's own stiffness splits, in sums and differences over its corners, into eight blocks of 3 x 3: k3[s][d][e]
   couples component d with corner pattern s ^ (1 << d) to component e with pattern s ^ (1 << e). fine_strength.split makes it. */
#define FINE(NAME, T)                                                                          \
void NAME(I ns, const I *cut, const J *el, const double *mod, const double *k3, I n, const uint8_t *fixed, const T *x, T *y) { \
  typedef T V __attribute__((vector_size(NR * sizeof(T)), aligned(sizeof(T))));                 \
  _Pragma("omp parallel for schedule(static)")                                                 \
  for (I i = 0; i < n; i++) for (int a = 0; a < 3 * NR; a++) y[3 * NR * i + a] = 0;             \
  T kc[72]; for (int a = 0; a < 72; a++) kc[a] = (T)k3[a];                                      \
  for (int par = 0; par < 2; par++) {                                                          \
    _Pragma("omp parallel for schedule(dynamic,1)")                                            \
    for (I s = par; s < ns; s += 2) for (I e = cut[s]; e < cut[s + 1]; e++) {                   \
      const J *v = el + 8 * e; V u[3][8], f[3][8]; T m = (T)mod[e]; const V zero = {0};          \
      static const int bit[8] = {0, 1, 3, 2, 4, 5, 7, 6}; /* CORNERS order to pattern x + 2y + 4z */ \
      for (int a = 0; a < 8; a++) { const V *xx = (const V *)(x + 3 * NR * v[a]);                \
        if (fixed[v[a]]) for (int d = 0; d < 3; d++) u[d][bit[a]] = zero;                       \
        else for (int d = 0; d < 3; d++) u[d][bit[a]] = xx[d]; }                                \
      for (int d = 0; d < 3; d++) for (int w = 1; w < 8; w <<= 1) for (int a = 0; a < 8; a++) if (!(a & w)) { \
        V p = u[d][a], q = u[d][a | w]; u[d][a] = p + q; u[d][a | w] = p - q; }                  \
      for (int g = 0; g < 8; g++) { V p = u[0][g ^ 1], q = u[1][g ^ 2], r = u[2][g ^ 4]; const T *k = kc + 9 * g; \
        f[0][g ^ 1] = m * (k[0] * p + k[1] * q + k[2] * r); f[1][g ^ 2] = m * (k[3] * p + k[4] * q + k[5] * r); f[2][g ^ 4] = m * (k[6] * p + k[7] * q + k[8] * r); } \
      for (int d = 0; d < 3; d++) for (int w = 1; w < 8; w <<= 1) for (int a = 0; a < 8; a++) if (!(a & w)) { \
        V p = f[d][a], q = f[d][a | w]; f[d][a] = p + q; f[d][a | w] = p - q; }                  \
      for (int a = 0; a < 8; a++) if (!fixed[v[a]]) { V *yy = (V *)(y + 3 * NR * v[a]);          \
        for (int d = 0; d < 3; d++) yy[d] += f[d][bit[a]]; }                                     \
    } } }
FINE(apply_fine_d, double)
FINE(apply_fine_f, float)

void apply_coarse_f(I ns, const I *cut, const J *el, const float *kk, I n, const uint8_t *fixed, const float *x, float *y) {
  typedef float V __attribute__((vector_size(NR * 4), aligned(4)));
#pragma omp parallel for schedule(static)
  for (I i = 0; i < n; i++) for (int a = 0; a < 3 * NR; a++) y[3 * NR * i + a] = 0;
  for (int par = 0; par < 2; par++) {
#pragma omp parallel for schedule(dynamic,1)
    for (I s = par; s < ns; s += 2) for (I e = cut[s]; e < cut[s + 1]; e++) {
      const J *v = el + 8 * e; V u[24], f[24]; const V zero = {0}; const float *k = kk + 576 * e;
      for (int a = 0; a < 8; a++) for (int d = 0; d < 3; d++) u[3 * a + d] = fixed[v[a]] ? zero : ((const V *)(x + 3 * NR * v[a]))[d];
      for (int b = 0; b < 24; b += 8) { /* the matrix is symmetric: read it by columns */
        V a0 = zero, a1 = zero, a2 = zero, a3 = zero, a4 = zero, a5 = zero, a6 = zero, a7 = zero;
        for (int j = 0; j < 24; j++) { const float *c = k + 24 * j + b; V q = u[j];
          a0 += c[0] * q; a1 += c[1] * q; a2 += c[2] * q; a3 += c[3] * q; a4 += c[4] * q; a5 += c[5] * q; a6 += c[6] * q; a7 += c[7] * q; }
        f[b] = a0; f[b + 1] = a1; f[b + 2] = a2; f[b + 3] = a3; f[b + 4] = a4; f[b + 5] = a5; f[b + 6] = a6; f[b + 7] = a7; }
      for (int a = 0; a < 8; a++) if (!fixed[v[a]]) { V *yy = (V *)(y + 3 * NR * v[a]); for (int d = 0; d < 3; d++) yy[d] += f[3 * a + d]; }
    } } }

void diag_fine(I ne, const J *el, const double *mod, const double *k0, I n, float *d) {
  double *t = calloc(3 * n, 8);
  for (I e = 0; e < ne; e++) for (int a = 0; a < 24; a++) t[3 * el[8 * e + a / 3] + a % 3] += mod[e] * k0[25 * a];
  for (I i = 0; i < 3 * n; i++) d[i] = (float)t[i];
  free(t);
}
void diag_coarse(I ne, const J *el, const float *kk, I n, float *d) {
  double *t = calloc(3 * n, 8);
  for (I e = 0; e < ne; e++) for (int a = 0; a < 24; a++) t[3 * el[8 * e + a / 3] + a % 3] += kk[576 * e + 25 * a];
  for (I i = 0; i < 3 * n; i++) d[i] = (float)t[i];
  free(t);
}
/* coarse element matrices: child c of coarse element owner[e], with precomputed interpolation P[c] (24x24) */
void galerkin_from_mod(I ne, const J *owner, const int8_t *child, const double *mod, const double *pkp, float *out) {
  /* elements sorted so that one owner may recur anywhere: atomic per owner by serial over colours is avoided, use locks by hashing */
  omp_lock_t lock[1024]; for (int i = 0; i < 1024; i++) omp_init_lock(lock + i);
#pragma omp parallel for schedule(static)
  for (I e = 0; e < ne; e++) { I o = owner[e]; const double *m = pkp + 576 * child[e]; float s = (float)mod[e];
    omp_set_lock(lock + (o & 1023)); float *k = out + 576 * o; for (int a = 0; a < 576; a++) k[a] += s * (float)m[a]; omp_unset_lock(lock + (o & 1023)); }
}
void galerkin_from_mat(I ne, const J *owner, const int8_t *child, const float *kk, const double *P, float *out) {
  omp_lock_t lock[1024]; for (int i = 0; i < 1024; i++) omp_init_lock(lock + i);
#pragma omp parallel for schedule(static)
  for (I e = 0; e < ne; e++) { const double *p = P + 576 * child[e]; double t[576], u[576];
    for (int i = 0; i < 24; i++) for (int j = 0; j < 24; j++) { double s = 0; for (int k = 0; k < 24; k++) s += kk[576 * e + 24 * i + k] * p[24 * k + j]; t[24 * i + j] = s; }
    for (int i = 0; i < 24; i++) for (int j = 0; j < 24; j++) { double s = 0; for (int k = 0; k < 24; k++) s += p[24 * k + i] * t[24 * k + j]; u[24 * i + j] = s; }
    I o = owner[e]; omp_set_lock(lock + (o & 1023)); float *k = out + 576 * o; for (int a = 0; a < 576; a++) k[a] += (float)u[a]; omp_unset_lock(lock + (o & 1023)); }
}

typedef struct { I n, ne, ns; const I *cut; const J *el; const float *kk; const double *mod, *k3; const uint8_t *fixed; float *dinv; double lam;
  /* transfer to this level's nodes from the coarser level: up to 8 parents each */
  const J *par; const float *w; float *x, *b, *r, *p; } Level;
#define MAXL 12
static Level L[MAXL]; static int nl; static const double *chol; static I ncoarse; static const I *cfree;

void set_level(int l, I n, I ne, I ns, const I *cut, const J *el, const float *kk, const double *mod, const double *k3,
               const uint8_t *fixed, float *dinv, const J *par, const float *w) {
  Level q = {n, ne, ns, cut, el, kk, mod, k3, fixed, dinv, 0, par, w, 0, 0, 0, 0};
  size_t b = (size_t)3 * NR * n * sizeof(float) + 64;
  q.x = aligned_alloc(64, (b + 63) / 64 * 64); q.b = aligned_alloc(64, (b + 63) / 64 * 64);
  q.r = aligned_alloc(64, (b + 63) / 64 * 64); q.p = aligned_alloc(64, (b + 63) / 64 * 64);
  L[l] = q; if (l + 1 > nl) nl = l + 1;
}
void set_direct(const double *inv, I nfree, const I *free_) { chol = inv; ncoarse = nfree; cfree = free_; }
void reset(void) { for (int l = 0; l < nl; l++) { free(L[l].x); free(L[l].b); free(L[l].r); free(L[l].p); } nl = 0; }

static void app(int l, const float *x, float *y) {
  Level *q = L + l;
  if (q->kk) apply_coarse_f(q->ns, q->cut, q->el, q->kk, q->n, q->fixed, x, y);
  else apply_fine_f(q->ns, q->cut, q->el, q->mod, q->k3, q->n, q->fixed, x, y);
}
double power(int l, int its) { /* largest eigenvalue of D^-1 A */
  Level *q = L + l; I m = 3 * q->n; double lam = 1; unsigned s = 7;
  for (I i = 0; i < m; i++) for (int r = 0; r < NR; r++) q->x[NR * i + r] = q->fixed[i / 3] ? 0 : (float)rand_r(&s) / RAND_MAX - .5f;
  for (int t = 0; t < its; t++) { app(l, q->x, q->r); double a = 0, b = 0;
#pragma omp parallel for reduction(+ : a, b)
    for (I i = 0; i < m; i++) { float z = q->dinv[i] * q->r[NR * i]; a += (double)z * z; b += (double)q->x[NR * i] * q->x[NR * i]; }
    lam = sqrt(a / b); float sc = 1 / sqrt(a);
#pragma omp parallel for
    for (I i = 0; i < m; i++) for (int r = 0; r < NR; r++) q->x[NR * i + r] = sc * q->dinv[i] * q->r[NR * i + r]; }
  q->lam = 1.1 * lam; return lam;
}
/* Chebyshev smoothing of degree deg on [lam/8, lam]; zero: x starts at 0 */
static void smooth(int l, int deg, int zero) {
  Level *q = L + l; I m = 3 * q->n; double hi = q->lam, lo = hi / 8, th = (hi + lo) / 2, de = (hi - lo) / 2, sg = th / de, rho = 1 / sg;
  if (zero) memset(q->x, 0, sizeof(float) * NR * m);
  for (int k = 0; k < deg; k++) {
    double rn = 1 / (2 * sg - rho), c1, c2;
    if (k == 0) { c1 = 0; c2 = 1 / th; } else { c1 = rn * rho; c2 = 2 * rn / de; rho = rn; }
    int skip = zero && k == 0; if (!skip) app(l, q->x, q->r);
#pragma omp parallel for schedule(static)
    for (I i = 0; i < m; i++) { float d = q->dinv[i];
      for (int r = 0; r < NR; r++) { I a = NR * i + r; float res = q->b[a] - (skip ? 0 : q->r[a]);
        q->p[a] = (k ? (float)c1 * q->p[a] : 0) + (float)c2 * d * res; q->x[a] += q->p[a]; } }
  }
}
static void vcycle(int l) {
  Level *q = L + l;
  if (l == nl - 1) { /* direct */
    I m = 3 * q->n; memset(q->x, 0, sizeof(float) * NR * m);
#pragma omp parallel for schedule(static)
    for (I i = 0; i < ncoarse; i++) { double acc[NR] = {0}; const double *row = chol + i * ncoarse;
      for (I j = 0; j < ncoarse; j++) { const float *b = q->b + NR * cfree[j]; for (int r = 0; r < NR; r++) acc[r] += row[j] * b[r]; }
      for (int r = 0; r < NR; r++) q->x[NR * cfree[i] + r] = (float)acc[r]; }
    return; }
  smooth(l, 3, 1);
  app(l, q->x, q->r); I m = 3 * q->n; Level *c = L + l + 1;
#pragma omp parallel for schedule(static)
  for (I a = 0; a < NR * m; a++) q->r[a] = q->b[a] - q->r[a];
  memset(c->b, 0, sizeof(float) * NR * 3 * c->n);
  int nt = omp_get_max_threads();
#pragma omp parallel num_threads(nt)
  { I me = omp_get_thread_num(), lo = c->n * me / nt, hi = c->n * (me + 1) / nt; /* each thread adds to its own coarse nodes */
    for (I i = 0; i < q->n; i++) { const J *pp = q->par + 8 * i; if (q->fixed[i] || pp[0] >= hi) continue;
      for (int k = 0; k < 8; k++) { float w = q->w[8 * i + k]; if (w == 0) break; if (pp[k] < lo || pp[k] >= hi) continue;
        float *t = c->b + 3 * NR * pp[k]; const float *s = q->r + 3 * NR * i; for (int a = 0; a < 3 * NR; a++) t[a] += w * s[a]; } } }
  for (I i = 0; i < c->n; i++) if (c->fixed[i]) for (int a = 0; a < 3 * NR; a++) c->b[3 * NR * i + a] = 0;
  vcycle(l + 1);
#pragma omp parallel for schedule(static)
  for (I i = 0; i < q->n; i++) if (!q->fixed[i]) for (int k = 0; k < 8; k++) { float w = q->w[8 * i + k]; if (w == 0) break;
      const float *t = c->x + 3 * NR * q->par[8 * i + k]; float *s = q->x + 3 * NR * i; for (int a = 0; a < 3 * NR; a++) s[a] += w * t[a]; }
  smooth(l, 3, 0);
}
/* solve A x = b, b and x are (3n, NR) doubles. Returns iterations; res holds the relative residuals. */
int solve(const double *b, double *x, double tol, int maxit, double *res) {
  Level *q = L; I m = 3 * q->n; size_t by = ((size_t)m * NR * 8 + 63) / 64 * 64;
  double *r = aligned_alloc(64, by), *p = aligned_alloc(64, by), *ap = aligned_alloc(64, by), bb[NR] = {0}, rz[NR] = {0}, one[NR];
#pragma omp parallel for reduction(+ : bb[:NR])
  for (I i = 0; i < m; i++) for (int k = 0; k < NR; k++) { r[NR * i + k] = q->fixed[i / 3] ? 0 : b[NR * i + k]; x[NR * i + k] = 0; p[NR * i + k] = 0; bb[k] += r[NR * i + k] * r[NR * i + k]; }
  for (int k = 0; k < NR; k++) one[k] = bb[k] > 0 ? 1 / sqrt(bb[k]) : 1;
  int it;
  for (it = 0; it < maxit; it++) {
#pragma omp parallel for
    for (I i = 0; i < m; i++) for (int k = 0; k < NR; k++) q->b[NR * i + k] = (float)(r[NR * i + k] * one[k]);
    vcycle(0);
    double nz[NR] = {0}, pap[NR] = {0}, rr[NR] = {0};
#pragma omp parallel for reduction(+ : nz[:NR])
    for (I i = 0; i < m; i++) for (int k = 0; k < NR; k++) nz[k] += r[NR * i + k] * q->x[NR * i + k];
#pragma omp parallel for
    for (I i = 0; i < m; i++) for (int k = 0; k < NR; k++) p[NR * i + k] = q->x[NR * i + k] + (it && rz[k] ? nz[k] / rz[k] : 0) * p[NR * i + k];
    memcpy(rz, nz, sizeof rz);
    apply_fine_d(q->ns, q->cut, q->el, q->mod, q->k3, q->n, q->fixed, p, ap);
#pragma omp parallel for reduction(+ : pap[:NR])
    for (I i = 0; i < m; i++) for (int k = 0; k < NR; k++) pap[k] += p[NR * i + k] * ap[NR * i + k];
#pragma omp parallel for reduction(+ : rr[:NR])
    for (I i = 0; i < m; i++) for (int k = 0; k < NR; k++) { double al = pap[k] > 0 ? rz[k] / pap[k] : 0; I a = NR * i + k; x[a] += al * p[a]; r[a] -= al * ap[a]; rr[k] += r[a] * r[a]; }
    double w = 0; for (int k = 0; k < NR; k++) { res[k] = sqrt(rr[k]) * one[k]; if (res[k] > w) w = res[k]; }
    if (w < tol) { it++; break; }
  }
  free(r); free(p); free(ap); return it;
}
