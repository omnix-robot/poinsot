/* Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
 * SPDX-License-Identifier: Apache-2.0 */
/* poinsot 的 C 实现,见 poinsot.h。 */
#include "poinsot.h"

#include <math.h>
#include <string.h>

#define N PIK_MAXN
#define MAX_SEEDS 5
#define ELBOW_WEIGHT 0.5
/* 接合选支常量,与 Python ShapeRef 一致 */
#define EQUIV_TOL 0.02  /* 两支上臂、前臂方向差都小于它 [rad] 才算同形状 */
#define ROOM_TOL  1e-6  /* 剩余行程差在此以内视为相同 [rad] */
#define FLEX_H    0.05  /* 弯肘时腕心运动方向的尺度 = 步长 FLEX_H 的中心差分 [rad] */
#define FWD_MIN   0.3   /* 腕心运动方向与身体前方夹角余弦 |cos| 小于它时判断不了"往前弯" */
#define TAN_MIN   0.9   /* 两支弯肘时腕心运动方向 |cos| >= 它才算同一物理弯曲方向 */
#define HINGE_MIN 0.9   /* 两支肘铰轴 cos <= -它才算镜像支 */

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

int sr__step(const sr_model *s, sr_state *st, const double *qm, int iters, double *q_out, int tracking);

double pik__solve(const pik_model *m, const double T[16], const double *q_seed, const double *q_ref,
                double continuity, const sr_arm *arm, double elbow_weight, int tracking,
                double *q_out, pik_info *info);

static double dot3(const double a[3], const double b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

int poinsot_check(const poinsot_model *m) {
    if (m->ik.n != m->sr.f.k.n || m->iters_ref <= 0 || m->iters_engage <= 0 || m->ik.iters <= 0) return SR_ERR_MODEL;
    if (!isfinite(m->engage_tol) || m->engage_tol < 0) return SR_ERR_MODEL;
    return sr_check(&m->sr);
}

void poinsot_target(const poinsot_model *m, const double *qm, const double *q_ref, double T[16]) {
    const sr_arm *M = &m->sr.m, *F = &m->sr.f;
    double Rm[9], Em[3], Wm[3], tip[3], Rf[9], Wf[3], Rd[9], t[9], d[3], v[3], Wd[3];
    double Ef0[3], Wf0[3], zero[N] = {0.0};
    sr_fk(M, qm, NULL, Rm, Em, Wm);
    sr_fk(F, q_ref, tip, Rf, NULL, Wf);
    sr_fk(F, zero, NULL, NULL, Ef0, Wf0);
    double upper[3], fore[3], upper_f[3], fore_f[3];
    for (int r = 0; r < 3; r++) {
        upper[r] = Em[r] - M->S[r];
        fore[r] = Wm[r] - Em[r];
        upper_f[r] = Ef0[r] - F->S[r];
        fore_f[r] = Wf0[r] - Ef0[r];
    }
    const double nu = sqrt(dot3(upper, upper)), nf = sqrt(dot3(fore, fore));
    if (nu > 1e-12 && nf > 1e-12) {
        const double su = sqrt(dot3(upper_f, upper_f)) / nu;
        const double sf = sqrt(dot3(fore_f, fore_f)) / nf;
        for (int r = 0; r < 3; r++) d[r] = su * upper[r] + sf * fore[r];
    } else {
        for (int r = 0; r < 3; r++) d[r] = m->k * (Wm[r] - M->S[r]);
    }
    for (int r = 0; r < 3; r++) Wd[r] = F->S[r] + dot3(m->sr.Rb + 3 * r, d);
    if (m->rot_from_ref) {
        memcpy(Rd, Rf, sizeof Rd);
    } else {                                    /* (R_b R_m) R_hand */
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                t[3 * r + c] = m->sr.Rb[3 * r] * Rm[c] + m->sr.Rb[3 * r + 1] * Rm[3 + c] + m->sr.Rb[3 * r + 2] * Rm[6 + c];
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                Rd[3 * r + c] = t[3 * r] * m->sr.Rhand[c] + t[3 * r + 1] * m->sr.Rhand[3 + c] + t[3 * r + 2] * m->sr.Rhand[6 + c];
    }
    /* p_d = W_d + R_d · R_fᵀ · (tip_f - W_f) */
    for (int r = 0; r < 3; r++) d[r] = tip[r] - Wf[r];
    for (int r = 0; r < 3; r++) v[r] = Rf[r] * d[0] + Rf[3 + r] * d[1] + Rf[6 + r] * d[2];
    for (int r = 0; r < 3; r++) {
        T[4 * r] = Rd[3 * r]; T[4 * r + 1] = Rd[3 * r + 1]; T[4 * r + 2] = Rd[3 * r + 2];
        T[4 * r + 3] = Wd[r] + Rd[3 * r] * v[0] + Rd[3 * r + 1] * v[1] + Rd[3 * r + 2] * v[2];
    }
    T[12] = T[13] = T[14] = 0.0; T[15] = 1.0;
}

/* 参考 -> 目标 -> 逆解,成功才提交 */
static int finish(const poinsot_model *m, poinsot_state *st, const sr_state *srs, const double *qm,
                  const double *seed, int engaging, double *q_out) {
    const int n = m->ik.n;
    double qc[N] = {0}, T[16], q[N] = {0};
    pik_info info;
    for (int i = 0; i < n; i++) qc[i] = clampd(srs->q[i], m->ik.lower[i], m->ik.upper[i]);
    poinsot_target(m, qm, qc, T);
    double cost = pik__solve(&m->ik, T, seed, srs->q, 0.0, &m->sr.f, ELBOW_WEIGHT, !engaging, q, &info);
    if (engaging) {
        /* 大角差时从当前位出发可能停在局部极小值。用同一分支的构型参考复核，仅接合时计算。 */
        double alt[N];
        pik_info other;
        const double c = pik__solve(&m->ik, T, qc, srs->q, 0., &m->sr.f, ELBOW_WEIGHT, 0, alt, &other);
        if (isfinite(c) && (!isfinite(cost) || c + 1e-12 < cost)) {
            memcpy(q, alt, n * sizeof(double));
            info = other;
            cost = c;
        }
    }
    if (!isfinite(cost)) return SR_ERR_SOLVE;
    for (int i = 0; i < n; i++) if (!isfinite(q[i])) return SR_ERR_SOLVE;
    st->sr = *srs;
    memcpy(st->q, q, sizeof(double) * n);
    memcpy(st->q_ref, srs->q, sizeof(double) * n);
    memcpy(st->T, T, sizeof T);
    st->info = info;
    st->engaged = 1;
    if (q_out) memcpy(q_out, q, sizeof(double) * n);
    return SR_OK;
}


/* 肩肘(J1..J肘)每轴取限位内的等价角(x、x - 2π、x + 2π),没有返回 0。腕关节不参与第一层,不检查(沿用种子) */
static int wrap_arm(const pik_model *k, int el, double *s) {
    for (int j = 0; j <= el; j++) {
        const double c[3] = {s[j], s[j] - 2 * M_PI, s[j] + 2 * M_PI};
        int ok = 0;
        for (int t = 0; t < 3 && !ok; t++)
            if (k->lower[j] <= c[t] && c[t] <= k->upper[j]) { s[j] = c[t]; ok = 1; }
        if (!ok) return 0;
    }
    return 1;
}

/* 肩肘候选加入列表:限位内、与已有候选的肩肘不重复才加(与 Python ShapeRef.engage.add 同规则) */
static int add_seed(const pik_model *k, int el, double seeds[][N], int *ns, double *c) {
    if (!wrap_arm(k, el, c)) return 0;
    for (int t = 0; t < *ns; t++) {
        double dm = 0.0;
        for (int i = 0; i <= el; i++) if (fabs(c[i] - seeds[t][i]) > dm) dm = fabs(c[i] - seeds[t][i]);
        if (dm <= 1e-3) return 0;
    }
    memcpy(seeds[(*ns)++], c, sizeof(double) * N);
    return 1;
}


/* 两向量夹角余弦写入 *c;任一范数过小或结果非有限返回 0(调用方据此不做判断)。与 Python _cos 一致 */
static int cos3(const double a[3], const double b[3], double *c) {
    const double na = sqrt(dot3(a, a)), nb = sqrt(dot3(b, b));
    if (!isfinite(na) || !isfinite(nb) || na < 1e-9 || nb < 1e-9) return 0;
    *c = dot3(a, b) / (na * nb);
    return isfinite(*c);
}

/* 选支用几何量(与 Python ShapeRef._geom 一致):上臂、前臂单位方向,肘铰轴,
   弯肘时腕心运动方向 t = 2 sin(FLEX_H)·h × (W − O肘)(= 步长 ±FLEX_H 的中心差分,保持退化门槛的尺度) */
static void cand_geom(const sr_arm *a, const double *q, double u[3], double f[3], double h[3], double t[3]) {
    sr_geom(a, q, u, f, h, t);
    const double nu = sqrt(dot3(u, u)), nf = sqrt(dot3(f, f)), k = 2.0 * sin(FLEX_H);
    for (int r = 0; r < 3; r++) { u[r] /= nu; f[r] /= nf; t[r] *= k; }
}

/* q 这一支的弯肘方向 ±1(与 Python ShapeRef._flex_sign 一致;t = 该支 J肘 正向转动时腕心速度方向):
   肘离伸直点 > bend_lock 时 = 当前弯的方向;否则取"往前弯",看 t 沿身体前方(a->fwd)的分量;
   分量太小或向量退化(含 fwd 缺失 / 非有限)返回 0(判断不了) */
static int flex_sign(const sr_arm *a, double bend_lock, const double *q, const double t[3]) {
    const double d = q[a->el] - a->q_straight;
    double c;
    if (fabs(d) > bend_lock) return d > 0 ? 1 : -1;
    if (!cos3(t, a->fwd, &c) || fabs(c) < FWD_MIN) return 0;
    return c > 0 ? 1 : -1;
}

/* 肘往 sgn 方向还剩的行程 [rad] */
static double elbow_room(const sr_arm *a, const double *q, int sgn) {
    return sgn > 0 ? a->k.upper[a->el] - q[a->el] : q[a->el] - a->k.lower[a->el];
}

int poinsot_engage(const poinsot_model *m, poinsot_state *st, const double *qm, const double *q_seed, double *q_out) {
    const sr_model *s = &m->sr;
    const pik_model *K = &s->f.k;
    int rc = poinsot_check(m);                           /* 先校验模型(el、n 合法)再按 el 读限位 */
    if (rc != SR_OK) return rc;
    const int n = K->n, el = s->f.el;
    const double qs = s->f.q_straight, lo = K->lower[el], hi = K->upper[el];
    if (!q_seed && st->engaged) q_seed = st->q;
    double base[N] = {0};
    for (int i = 0; i < n; i++) {
        double v = q_seed ? q_seed[i] : 0.0;
        if (!isfinite(v)) return SR_ERR_INPUT;
        base[i] = clampd(v, K->lower[i], K->upper[i]);
    }
    /* ① 种子 × {肘弯向伸直点两侧(限位与该侧有交集才生成)} × {J肘-1 转 0 / π};候选只含肩肘,腕角沿用种子 */
    double seeds[2 * MAX_SEEDS][N];
    int ns = 1;
    memcpy(seeds[0], base, sizeof base);
    double bend = fabs(qm[s->m.el] - s->m.q_straight);
    if (bend < 0.3) bend = 0.3;
    for (int side = 1; side >= -1; side -= 2) {
        if ((side > 0 && hi <= qs) || (side < 0 && lo >= qs)) continue;
        for (int flip = 0; flip < 2; flip++) {
            double c[N];
            memcpy(c, base, sizeof base);
            c[el] = clampd(qs + side * bend, lo, hi);
            c[el - 1] += flip * M_PI;
            add_seed(K, el, seeds, &ns, c);
        }
    }
    /* ② 每个候选解的同形状镜像支(J肘-1 转 π、肘关于伸直点取反),从解出发生成:从种子转 π 常会越限
       (如 NERO J3 ±158°:0+π 越限,而该支的解 J3 = -51°+180° 在限位内)。与 Python 同序 */
    double sol[2 * MAX_SEEDS][N], cost[2 * MAX_SEEDS];
    int okv[2 * MAX_SEEDS];
    const int n1 = ns;
    for (int t = 0; t < n1; t++)
        okv[t] = sr_arm_stage(s, qm, seeds[t], m->iters_engage, sol[t], &cost[t]) == SR_OK;
    for (int t = 0; t < 2 * MAX_SEEDS; t++) if (t >= n1) okv[t] = 0;
    for (int t = 0; t < n1; t++) {
        if (!okv[t] || !isfinite(cost[t])) continue;
        int fin = 1;
        for (int i = 0; i < n; i++) fin &= isfinite(sol[t][i]);
        if (!fin) continue;
        double c[N];
        memcpy(c, base, sizeof base);
        for (int i = 0; i <= el; i++) c[i] = sol[t][i];
        c[el - 1] += M_PI; c[el] = 2.0 * qs - sol[t][el];
        if (add_seed(K, el, seeds, &ns, c))
            okv[ns - 1] = sr_arm_stage(s, qm, seeds[ns - 1], m->iters_engage, sol[ns - 1], &cost[ns - 1]) == SR_OK;
    }
    for (int t = 0; t < ns; t++) {                       /* 只用成功且有限的解 */
        if (!okv[t] || !isfinite(cost[t])) { okv[t] = 0; continue; }
        for (int i = 0; i < n; i++) if (!isfinite(sol[t][i])) { okv[t] = 0; break; }
    }
    double c_min = INFINITY;
    for (int t = 0; t < ns; t++) if (okv[t] && cost[t] < c_min) c_min = cost[t];
    if (!isfinite(c_min)) return SR_ERR_SOLVE;
    /* 选支:代价在 engage_tol 以内的取离种子肩肘最近的(并列取先出现的) */
    int best = -1;
    double bd = INFINITY;
    for (int t = 0; t < ns; t++) {
        if (!okv[t] || cost[t] > c_min + m->engage_tol) continue;
        double dm = 0.0;
        for (int i = 0; i <= el; i++) if (fabs(sol[t][i] - base[i]) > dm) dm = fabs(sol[t][i] - base[i]);
        if (dm < bd) { bd = dm; best = t; }
    }
    if (best < 0) return SR_ERR_SOLVE;
    /* 原规则选出的支 b0:定弯肘方向 s0 与弯肘时腕心运动方向 t0 = s0·t(定不了就保持 b0)。其他候选须:与 b0 同形状、
       肘铰轴近似反向(镜像支)、t 与 t0 共线;按让腕心沿 t0 运动的一侧比剩余行程(同一物理弯肘方向)。
       任何方向向量退化都不换。与 Python ShapeRef._prefer_room 同序同规则;几何量每个候选一次正运动学(sr_geom) */
    {
        const int b0 = best;
        double u0[3], f0[3], a0[3], t0[3];
        cand_geom(&s->f, sol[b0], u0, f0, a0, t0);
        const int s0 = flex_sign(&s->f, s->bend_lock, sol[b0], t0);
        double r_best = s0 ? elbow_room(&s->f, sol[b0], s0) : 0.0;
        for (int r = 0; r < 3; r++) t0[r] *= s0;
        for (int t = 0; s0 && t < ns; t++) {
            if (!okv[t] || cost[t] > c_min + m->engage_tol) continue;
            double dm = 0.0;
            for (int i = 0; i <= el; i++) if (fabs(sol[t][i] - sol[b0][i]) > dm) dm = fabs(sol[t][i] - sol[b0][i]);
            if (dm <= 1e-3) continue;
            double u[3], f[3], a[3], tq[3], cu, cf, ca, c;
            cand_geom(&s->f, sol[t], u, f, a, tq);
            if (!cos3(u, u0, &cu) || !cos3(f, f0, &cf) || !cos3(a, a0, &ca) || !cos3(tq, t0, &c)) continue;
            if (acos(clampd(cu, -1.0, 1.0)) >= EQUIV_TOL || acos(clampd(cf, -1.0, 1.0)) >= EQUIV_TOL
                || ca > -HINGE_MIN || fabs(c) < TAN_MIN) continue;
            const double r = elbow_room(&s->f, sol[t], c > 0 ? 1 : -1);
            if (r > r_best + ROOM_TOL) { best = t; r_best = r; }
        }
    }
    /* 选定肩肘后按正常一拍(两步 + 铰轴符号锁定)以 iters_engage 收敛 */
    sr_state srs;
    memset(&srs, 0, sizeof srs);
    memcpy(srs.q, base, sizeof base);
    for (int i = 0; i <= el; i++) srs.q[i] = sol[best][i];
    rc = sr__step(s, &srs, qm, m->iters_engage, NULL, 0);
    if (rc != SR_OK) return rc;
    return finish(m, st, &srs, qm, base, 1, q_out);
}

int poinsot_step(const poinsot_model *m, poinsot_state *st, const double *qm, double *q_out) {
    if (!st->engaged) return POINSOT_ERR_NOT_ENGAGED;
    sr_state srs = st->sr;
    int rc = sr_step(&m->sr, &srs, qm, m->iters_ref, NULL);
    if (rc != SR_OK) return rc;
    return finish(m, st, &srs, qm, st->q, 0, q_out);
}
