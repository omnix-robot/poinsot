/* Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
 * SPDX-License-Identifier: Apache-2.0 */
/* shape_ref 的 C 实现,见 shape_ref.h。与 poinsot/shape_ref.py 逐行对应。 */
#include "shape_ref.h"

#include <math.h>
#include <string.h>

#define N PIK_MAXN
#define MAXR (9 + N)                    /* 残差最多:u 3 + f 3 + 铰轴 3 + 上一帧项(肩肘,≤ N) */

/* pose_ik.c 导出的同一份 box_qp 与 so3_log */
void pik__box_qp(int n, const double H[PIK_MAXN][PIK_MAXN], const double *g, const double *lo, const double *hi, double *x);
void pik__so3_log(const double *R, double *w);

static void mat3_mul(const double *A, const double *B, double *C) {
    double t[9];
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            t[3 * r + c] = A[3 * r] * B[c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c];
    memcpy(C, t, sizeof t);
}
static void mat3_vec(const double *A, const double *v, double *o) {
    double t0 = A[0] * v[0] + A[1] * v[1] + A[2] * v[2];
    double t1 = A[3] * v[0] + A[4] * v[1] + A[5] * v[2];
    double t2 = A[6] * v[0] + A[7] * v[1] + A[8] * v[2];
    o[0] = t0; o[1] = t1; o[2] = t2;
}
static void axis_rot(const double *a, double q, double *R) {
    double s = sin(q), c = cos(q), v = 1.0 - c;
    double x = a[0], y = a[1], z = a[2];
    R[0] = c + x * x * v;     R[1] = x * y * v - z * s; R[2] = x * z * v + y * s;
    R[3] = y * x * v + z * s; R[4] = c + y * y * v;     R[5] = y * z * v - x * s;
    R[6] = z * x * v - y * s; R[7] = z * y * v + x * s; R[8] = c + z * z * v;
}
static void cross(const double *a, const double *b, double *o) {
    double t0 = a[1] * b[2] - a[2] * b[1], t1 = a[2] * b[0] - a[0] * b[2], t2 = a[0] * b[1] - a[1] * b[0];
    o[0] = t0; o[1] = t1; o[2] = t2;
}
static double dot3(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static double norm3(const double *a) { return sqrt(dot3(a, a)); }

/* 正运动学(与 FastArm.fk 相同):关节原点 O、轴 Z、末端姿态 Rt、肘点 E、腕心 W(基座系) */
static void fk_ext(const sr_arm *a, const double *q, double O[N][3], double Z[N][3], double Rt[9], double E[3], double W[3], double tip[3]) {
    const pik_model *m = &a->k;
    double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, p[3] = {0, 0, 0}, d[3], Rq[9];
    for (int i = 0; i < m->n; i++) {
        mat3_vec(R, m->org_p[i], d);
        p[0] += d[0]; p[1] += d[1]; p[2] += d[2];
        mat3_mul(R, m->org_R[i], R);
        O[i][0] = p[0]; O[i][1] = p[1]; O[i][2] = p[2];
        mat3_vec(R, m->axis[i], Z[i]);
        if (i == a->el) {                       /* E 在肘"转动前"系,W 在"转动后"系 */
            mat3_vec(R, a->E_loc, d);
            E[0] = p[0] + d[0]; E[1] = p[1] + d[1]; E[2] = p[2] + d[2];
        }
        axis_rot(m->axis[i], q[i], Rq);
        mat3_mul(R, Rq, R);
        if (i == a->el) {
            mat3_vec(R, a->W_loc, d);
            W[0] = p[0] + d[0]; W[1] = p[1] + d[1]; W[2] = p[2] + d[2];
        }
    }
    if (tip) {
        mat3_vec(R, m->tip_p, d);
        tip[0] = p[0] + d[0]; tip[1] = p[1] + d[1]; tip[2] = p[2] + d[2];
    }
    mat3_mul(R, m->tip_R, Rt);
}

void sr_fk(const sr_arm *a, const double *q, double tip[3], double R[9], double E[3], double W[3]) {
    double O[N][3], Z[N][3], Rt[9], Et[3], Wt[3];
    fk_ext(a, q, O, Z, Rt, Et, Wt, tip);
    if (R) memcpy(R, Rt, sizeof Rt);
    if (E) memcpy(E, Et, sizeof Et);
    if (W) memcpy(W, Wt, sizeof Wt);
}

void sr_geom(const sr_arm *a, const double *q, double u[3], double f[3], double h[3], double t[3]) {
    double O[N][3], Z[N][3], Rt[9], E[3], W[3];
    fk_ext(a, q, O, Z, Rt, E, W, NULL);
    const double *z = Z[a->el], *o = O[a->el];
    const double w[3] = {W[0] - o[0], W[1] - o[1], W[2] - o[2]};
    for (int r = 0; r < 3; r++) { u[r] = E[r] - a->S[r]; f[r] = W[r] - E[r]; h[r] = z[r]; }
    t[0] = z[1] * w[2] - z[2] * w[1];
    t[1] = z[2] * w[0] - z[0] * w[2];
    t[2] = z[0] * w[1] - z[1] * w[0];
}

/* ---------------------------------------------------------------- 两步的残差与雅可比 */
typedef struct {
    const sr_model *s;
    double ud[3], fd[3], hd[3];
    int use_h;
    double Rd[9];
    double qprev[N];                    /* 每拍第一层"离上一帧近"项的参照(上一拍构型参考) */
} ctx_t;

typedef int (*res_fn)(const ctx_t *c, const double *q, double *e, double J[MAXR][N]);

/* 第一步:上臂/前臂方向 + 肘铰轴,只与 J1..J肘 有关 */
static int arm_res(const ctx_t *c, const double *q, double *e, double J[MAXR][N]) {
    const sr_arm *f = &c->s->f;
    const int n = f->k.n, el = f->el;
    double O[N][3], Z[N][3], Rt[9], E[3], W[3];
    fk_ext(f, q, O, Z, Rt, E, W, NULL);
    double vE[3] = {E[0] - f->S[0], E[1] - f->S[1], E[2] - f->S[2]};
    double vF[3] = {W[0] - E[0], W[1] - E[1], W[2] - E[2]};
    double nE = norm3(vE), nF = norm3(vF), u[3], fv[3];
    for (int r = 0; r < 3; r++) { u[r] = vE[r] / nE; fv[r] = vF[r] / nF; }
    for (int j = 0; j < n; j++) {
        double dE[3] = {0, 0, 0}, dW[3] = {0, 0, 0}, t[3];
        if (j < el) { t[0] = E[0] - O[j][0]; t[1] = E[1] - O[j][1]; t[2] = E[2] - O[j][2]; cross(Z[j], t, dE); }
        if (j <= el) { t[0] = W[0] - O[j][0]; t[1] = W[1] - O[j][1]; t[2] = W[2] - O[j][2]; cross(Z[j], t, dW); }
        double dd[3] = {dW[0] - dE[0], dW[1] - dE[1], dW[2] - dE[2]};
        double pu = dot3(u, dE), pf = dot3(fv, dd);
        for (int r = 0; r < 3; r++) {           /* d(v/|v|) = (I - uu^T) dv / |v| */
            J[r][j] = (dE[r] - u[r] * pu) / nE;
            J[3 + r][j] = (dd[r] - fv[r] * pf) / nF;
        }
    }
    for (int r = 0; r < 3; r++) { e[r] = c->ud[r] - u[r]; e[3 + r] = c->fd[r] - fv[r]; }
    if (!c->use_h) return 6;
    const double w = c->s->w_hinge, *a = Z[el];   /* 铰轴 a = Z[el],只随 J1..J(肘-1) 转:da/dq_j = z_j × a */
    for (int j = 0; j < n; j++) {
        double t[3] = {0, 0, 0};
        if (j < el) cross(Z[j], a, t);
        for (int r = 0; r < 3; r++) J[6 + r][j] = w * t[r];
    }
    for (int r = 0; r < 3; r++) e[6 + r] = w * (c->hd[r] - a[r]);
    return 9;
}

/* 每拍第一层:形状残差 + w_prev·(qprev − q)(肩肘)。肩奇异(J1、J3 轴共线)时形状对"J1 正转、J3 反转"不敏感,
   没有这一项解会沿该方向滑动、翻到等价解;非奇异时形状项远大于它。与 Python ShapeRef._arm_residual_prev 一致 */
static int arm_res_prev(const ctx_t *c, const double *q, double *e, double J[MAXR][N]) {
    const int m = arm_res(c, q, e, J), n = c->s->f.k.n, el = c->s->f.el;
    const double w = c->s->w_prev;
    for (int i = 0; i <= el; i++) {
        for (int j = 0; j < n; j++) J[m + i][j] = 0.0;
        J[m + i][i] = w;
        e[m + i] = w * (c->qprev[i] - q[i]);
    }
    return m + el + 1;
}

/* 第二步:末端姿态 */
static int hand_res(const ctx_t *c, const double *q, double *e, double J[MAXR][N]) {
    const sr_arm *f = &c->s->f;
    double O[N][3], Z[N][3], Rt[9], E[3], W[3], Re[9];
    fk_ext(f, q, O, Z, Rt, E, W, NULL);
    for (int r = 0; r < 3; r++)                  /* Re = Rd · Rt^T */
        for (int k = 0; k < 3; k++)
            Re[3 * r + k] = c->Rd[3 * r] * Rt[3 * k] + c->Rd[3 * r + 1] * Rt[3 * k + 1] + c->Rd[3 * r + 2] * Rt[3 * k + 2];
    pik__so3_log(Re, e);
    for (int j = 0; j < f->k.n; j++)
        for (int r = 0; r < 3; r++) J[r][j] = Z[j][r];
    return 3;
}

/* 盒约束 LM(与 ShapeRef._lm 相同):H = J^T J + lam I,步长由 box_qp 在 [lo - q, hi - q] 内求 */
static double lm(int n, double *q, res_fn res, const ctx_t *c, const double *lo, const double *hi, int iters) {
    double e[MAXR], J[MAXR][N], en[MAXR], Jn[MAXR][N], qn[N];
    int m = res(c, q, e, J);
    double cost = 0.0, lam = 1e-4;
    for (int r = 0; r < m; r++) cost += e[r] * e[r];
    for (int it = 0; it < iters; it++) {
        double H[N][N], g[N], l[N], u[N], dq[N];
        for (int i = 0; i < n; i++) {
            double v = 0.0;
            for (int r = 0; r < m; r++) v += J[r][i] * e[r];
            g[i] = v;
            for (int j = i; j < n; j++) {
                double h = 0.0;
                for (int r = 0; r < m; r++) h += J[r][i] * J[r][j];
                H[i][j] = H[j][i] = h;
            }
            H[i][i] += lam;
            l[i] = lo[i] - q[i]; u[i] = hi[i] - q[i];
        }
        pik__box_qp(n, (const double (*)[N])H, g, l, u, dq);
        double step = 0.0;
        for (int i = 0; i < n; i++) { qn[i] = q[i] + dq[i]; if (fabs(dq[i]) > step) step = fabs(dq[i]); }
        res(c, qn, en, Jn);
        double cn = 0.0;
        for (int r = 0; r < m; r++) cn += en[r] * en[r];
        if (cn < cost) {
            memcpy(q, qn, sizeof(double) * n);
            memcpy(e, en, sizeof e);
            memcpy(J, Jn, sizeof J);
            cost = cn;
            lam = lam * 0.3 > 1e-8 ? lam * 0.3 : 1e-8;
            if (step < 1e-7) break;
        } else {
            lam = lam * 10.0 < 1e3 ? lam * 10.0 : 1e3;
        }
    }
    return cost;
}

static int arm_ok(const sr_arm *a) {
    return a->k.n >= 1 && a->k.n <= N && a->el >= 1 && a->el < a->k.n - 1;
}
static int finite_n(const double *v, int n) {
    for (int i = 0; i < n; i++) if (!isfinite(v[i])) return 0;
    return 1;
}

/* 加载时检查一次(模型是常量):关节数、肘下标;零位与限位中点处上臂/前臂长度(肩心、肘点、腕心不能重合) */
int sr_check(const sr_model *s) {
    if (!isfinite(s->w_prev) || s->w_prev < 0) return SR_ERR_MODEL;   /* 与 Python ShapeRef 构造时的校验一致 */
    const sr_arm *arms[2] = {&s->m, &s->f};
    for (int a = 0; a < 2; a++) {
        const sr_arm *A = arms[a];
        if (!arm_ok(A)) return SR_ERR_MODEL;
        double q[N], O[N][3], Z[N][3], Rt[9], E[3], W[3];
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < A->k.n; i++) q[i] = pass ? 0.5 * (A->k.lower[i] + A->k.upper[i]) : 0.0;
            fk_ext(A, q, O, Z, Rt, E, W, NULL);
            double v1[3] = {E[0] - A->S[0], E[1] - A->S[1], E[2] - A->S[2]}, v2[3] = {W[0] - E[0], W[1] - E[1], W[2] - E[2]};
            if (norm3(v1) < SR_MIN_SEG || norm3(v2) < SR_MIN_SEG) return SR_ERR_GEOM;
        }
    }
    return SR_OK;
}

int sr__step(const sr_model *s, sr_state *st, const double *qm, int iters, double max_step, double *q_out) {
    const sr_arm *M = &s->m, *F = &s->f;
    if (iters <= 0) return SR_ERR_ITERS;
    if (!finite_n(qm, M->k.n) || !finite_n(st->q, F->k.n)) return SR_ERR_INPUT;
    const int n = F->k.n, el = F->el;
    double O[N][3], Z[N][3], Rt[9], E[3], W[3], RbRt[9];
    ctx_t c;
    memset(&c, 0, sizeof c);
    c.s = s;
    /* 主臂方向(转到从臂基座系) */
    fk_ext(M, qm, O, Z, Rt, E, W, NULL);
    double vE[3] = {E[0] - M->S[0], E[1] - M->S[1], E[2] - M->S[2]};
    double vF[3] = {W[0] - E[0], W[1] - E[1], W[2] - E[2]};
    double nE = norm3(vE), nF = norm3(vF);
    for (int r = 0; r < 3; r++) { vE[r] /= nE; vF[r] /= nF; }
    mat3_vec(s->Rb, vE, c.ud);
    mat3_vec(s->Rb, vF, c.fd);
    mat3_mul(s->Rb, Rt, RbRt);                   /* 与 Python 相同的结合顺序:(R_b R_m) R_hand */
    mat3_mul(RbRt, s->Rhand, c.Rd);
    double am[3] = {0, 0, 0};
    int k = 0, lock = 0;
    if (s->w_hinge > 0) {
        mat3_vec(s->Rb, Z[M->el], am);
        k = st->k_hinge;
        if (k == 0) {                            /* 未锁定:取离当前构型近的符号 */
            double Of[N][3], Zf[N][3], Rtf[9], Ef[3], Wf[3];
            fk_ext(F, st->q, Of, Zf, Rtf, Ef, Wf, NULL);
            k = dot3(am, Zf[el]) >= 0 ? 1 : -1;
        }
        for (int r = 0; r < 3; r++) c.hd[r] = k * am[r];
        c.use_h = 1;
    }
    /* ① 肩肘对齐形状 + 离上一帧近(热启动先夹回真实限位内,也作为上一帧参照) */
    double q[N], lo[N], hi[N];
    for (int i = 0; i < n; i++) {
        lo[i] = F->k.lower[i];
        hi[i] = F->k.upper[i];
        q[i] = st->q[i] < lo[i] ? lo[i] : (st->q[i] > hi[i] ? hi[i] : st->q[i]);
        if (max_step > 0.0) {
            lo[i] = fmax(lo[i], q[i] - max_step);
            hi[i] = fmin(hi[i], q[i] + max_step);
        }
    }
    memcpy(c.qprev, q, sizeof(double) * n);
    const double c_aug = lm(n, q, arm_res_prev, &c, lo, hi, iters);
    double c_arm = 0.0;                              /* 报告的形状残差不含上一帧项 */
    {
        double ea[MAXR], Ja[MAXR][N];
        const int ma = arm_res(&c, q, ea, Ja);
        for (int r = 0; r < ma; r++) c_arm += ea[r] * ea[r];
    }
    if (c.use_h && st->k_hinge == 0 &&
        fabs(qm[M->el] - M->q_straight) > s->bend_lock && fabs(q[el] - F->q_straight) > s->bend_lock) {
        double Of[N][3], Zf[N][3], Rtf[9], Ef[3], Wf[3];
        fk_ext(F, q, Of, Zf, Rtf, Ef, Wf, NULL);
        double ud = dot3(am, Zf[el]) / (norm3(am) * norm3(Zf[el]));
        if (k * ud > 0.5) lock = k;
    }
    /* ② 在同一帧限位盒内固定肩肘,用腕对齐手部姿态。 */
    for (int i = 0; i <= el; i++) lo[i] = hi[i] = q[i];
    double c_hand = lm(n, q, hand_res, &c, lo, hi, iters);
    if (!finite_n(q, n) || !isfinite(c_aug) || !isfinite(c_arm) || !isfinite(c_hand)) return SR_ERR_SOLVE;   /* 不提交,保留上一拍 */
    memcpy(st->q, q, sizeof(double) * n);           /* 整拍成功才提交状态 */
    if (lock) st->k_hinge = lock;
    st->err_arm = sqrt(c_arm);
    st->err_hand = sqrt(c_hand);
    if (q_out && q_out != st->q) memcpy(q_out, q, sizeof(double) * n);
    return SR_OK;
}

int sr_step(const sr_model *s, sr_state *st, const double *qm, int iters, double *q_out) {
    return sr__step(s, st, qm, iters, 0.0, q_out);
}

/* 接合选支用:只解第一层(肩肘),不锁铰轴符号、不解腕(与 ShapeRef._arm_stage 相同)。q0 应已在限位内。 */
int sr_arm_stage(const sr_model *s, const double *qm, const double *q0, int iters, double *q_out, double *cost_out) {
    const sr_arm *M = &s->m, *F = &s->f;
    if (iters <= 0) return SR_ERR_ITERS;
    if (!finite_n(qm, M->k.n) || !finite_n(q0, F->k.n)) return SR_ERR_INPUT;
    const int n = F->k.n;
    double O[N][3], Z[N][3], Rt[9], E[3], W[3];
    ctx_t c;
    memset(&c, 0, sizeof c);
    c.s = s;
    fk_ext(M, qm, O, Z, Rt, E, W, NULL);
    double vE[3] = {E[0] - M->S[0], E[1] - M->S[1], E[2] - M->S[2]};
    double vF[3] = {W[0] - E[0], W[1] - E[1], W[2] - E[2]};
    double nE = norm3(vE), nF = norm3(vF);
    for (int r = 0; r < 3; r++) { vE[r] /= nE; vF[r] /= nF; }
    mat3_vec(s->Rb, vE, c.ud);
    mat3_vec(s->Rb, vF, c.fd);
    if (s->w_hinge > 0) {
        double am[3], Of[N][3], Zf[N][3], Rtf[9], Ef[3], Wf[3];
        mat3_vec(s->Rb, Z[M->el], am);
        fk_ext(F, q0, Of, Zf, Rtf, Ef, Wf, NULL);
        int k = dot3(am, Zf[F->el]) >= 0 ? 1 : -1;
        for (int r = 0; r < 3; r++) c.hd[r] = k * am[r];
        c.use_h = 1;
    }
    double q[N];
    memcpy(q, q0, sizeof(double) * n);
    double cost = lm(n, q, arm_res, &c, F->k.lower, F->k.upper, iters);
    if (!finite_n(q, n) || !isfinite(cost)) return SR_ERR_SOLVE;
    memcpy(q_out, q, sizeof(double) * n);
    if (cost_out) *cost_out = cost;
    return SR_OK;
}
