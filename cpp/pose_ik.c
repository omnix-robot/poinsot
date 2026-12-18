/* Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
 * SPDX-License-Identifier: Apache-2.0 */
/* pose_ik 的 C 实现,见 pose_ik.h。 */
#include "shape_ref.h"

#include <math.h>
#include <string.h>

#define N PIK_MAXN
#define POSE_ROWS 6
#define MAX_ROWS 9

/* ---------------------------------------------------------------- 3x3 小工具(行优先) */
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
/* 绕单位轴 a 转 q 的旋转矩阵(Rodrigues) */
static void axis_rot(const double *a, double q, double *R) {
    double s = sin(q), c = cos(q), v = 1.0 - c;
    double x = a[0], y = a[1], z = a[2];
    R[0] = c + x * x * v;     R[1] = x * y * v - z * s; R[2] = x * z * v + y * s;
    R[3] = y * x * v + z * s; R[4] = c + y * y * v;     R[5] = y * z * v - x * s;
    R[6] = z * x * v - y * s; R[7] = z * y * v + x * s; R[8] = c + z * z * v;
}

/* 正运动学:各关节原点 O、世界系轴 Z、末端位置 tip、末端姿态 Rt */
static void fk_full(const pik_model *m, const double *q, double O[N][3], double Z[N][3], double tip[3], double Rt[9]) {
    double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, p[3] = {0, 0, 0}, d[3], Rq[9];
    for (int i = 0; i < m->n; i++) {
        mat3_vec(R, m->org_p[i], d);
        p[0] += d[0]; p[1] += d[1]; p[2] += d[2];
        mat3_mul(R, m->org_R[i], R);
        O[i][0] = p[0]; O[i][1] = p[1]; O[i][2] = p[2];
        mat3_vec(R, m->axis[i], Z[i]);
        axis_rot(m->axis[i], q[i], Rq);
        mat3_mul(R, Rq, R);
    }
    mat3_vec(R, m->tip_p, d);
    tip[0] = p[0] + d[0]; tip[1] = p[1] + d[1]; tip[2] = p[2] + d[2];
    mat3_mul(R, m->tip_R, Rt);
}

void pik_fk(const pik_model *m, const double *q, double T_out[16]) {
    double O[N][3], Z[N][3], tip[3], Rt[9];
    fk_full(m, q, O, Z, tip, Rt);
    for (int r = 0; r < 3; r++) {
        T_out[4 * r] = Rt[3 * r]; T_out[4 * r + 1] = Rt[3 * r + 1]; T_out[4 * r + 2] = Rt[3 * r + 2];
        T_out[4 * r + 3] = tip[r];
    }
    T_out[12] = T_out[13] = T_out[14] = 0.0; T_out[15] = 1.0;
}

/* 旋转对数(旋转向量),与 poinsot/geometry.py · so3_log 相同的分支 */
static void so3_log(const double *R, double *w) {
    double tr = R[0] + R[4] + R[8];
    double c = (tr - 1.0) * 0.5;
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    double th = acos(c);
    double wx = R[7] - R[5], wy = R[2] - R[6], wz = R[3] - R[1];
    if (th < 1e-6) { w[0] = 0.5 * wx; w[1] = 0.5 * wy; w[2] = 0.5 * wz; return; }
    if (th > M_PI - 1e-4) {
        double A[9];
        for (int i = 0; i < 9; i++) A[i] = 0.5 * (R[i] + ((i % 4) == 0 ? 1.0 : 0.0));
        int k = 0;
        if (A[4] > A[0]) k = 1;
        if (A[8] > A[4 * k]) k = 2;
        double v0 = A[k], v1 = A[3 + k], v2 = A[6 + k];
        double nv = sqrt(v0 * v0 + v1 * v1 + v2 * v2);
        if (nv < 1e-12) nv = 1e-12;
        w[0] = v0 / nv * th; w[1] = v1 / nv * th; w[2] = v2 / nv * th;
        return;
    }
    double f = th / (2.0 * sin(th));
    w[0] = f * wx; w[1] = f * wy; w[2] = f * wz;
}

typedef struct {
    const sr_arm *arm;
    double offset;
    double direction[3];
    double weight;
} elbow_task;

/* E_loc 在肘轴上，基座系肘心等于肘关节原点加上沿轴偏移。 */
static double upper_direction(const elbow_task *task, double O[N][3], double Z[N][3],
                              double E[3], double u[3]) {
    double norm2 = 0.0;
    for (int r = 0; r < 3; r++) {
        E[r] = O[task->arm->el][r] + task->offset * Z[task->arm->el][r];
        u[r] = E[r] - task->arm->S[r];
        norm2 += u[r] * u[r];
    }
    const double norm = sqrt(norm2);
    if (norm <= 1e-12) return 0.0;
    for (int r = 0; r < 3; r++) u[r] /= norm;
    return norm;
}

/* 末端位置、姿态，以及可选的上臂方向残差。 */
static void pose_eval(const pik_model *m, const double *q, const double *T, const elbow_task *task,
                      double e[MAX_ROWS], double J[MAX_ROWS][N]) {
    double O[N][3], Z[N][3], tip[3], Rt[9], Rd[9], Re[9];
    fk_full(m, q, O, Z, tip, Rt);
    double iL = 1.0 / m->L;
    e[0] = (T[3] - tip[0]) * iL; e[1] = (T[7] - tip[1]) * iL; e[2] = (T[11] - tip[2]) * iL;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) Rd[3 * r + c] = T[4 * r + c];
    /* Re = Rd * Rt^T */
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            Re[3 * r + c] = Rd[3 * r] * Rt[3 * c] + Rd[3 * r + 1] * Rt[3 * c + 1] + Rd[3 * r + 2] * Rt[3 * c + 2];
    so3_log(Re, e + 3);
    if (!J) return;
    for (int i = 0; i < m->n; i++) {
        double dx = tip[0] - O[i][0], dy = tip[1] - O[i][1], dz = tip[2] - O[i][2];
        const double *z = Z[i];
        J[0][i] = (z[1] * dz - z[2] * dy) * iL;
        J[1][i] = (z[2] * dx - z[0] * dz) * iL;
        J[2][i] = (z[0] * dy - z[1] * dx) * iL;
        J[3][i] = z[0]; J[4][i] = z[1]; J[5][i] = z[2];
    }
    if (!task->weight) return;
    double E[3], u[3];
    const double norm = upper_direction(task, O, Z, E, u);
    for (int r = 0; r < 3; r++) {
        e[POSE_ROWS + r] = norm ? task->weight * (task->direction[r] - u[r]) : 0.0;
        memset(J[POSE_ROWS + r], 0, sizeof J[0]);
    }
    if (!norm) return;
    for (int i = 0; i < task->arm->el; i++) {
        const double dx = E[0] - O[i][0], dy = E[1] - O[i][1], dz = E[2] - O[i][2];
        const double *z = Z[i];
        const double dE[3] = {z[1] * dz - z[2] * dy, z[2] * dx - z[0] * dz, z[0] * dy - z[1] * dx};
        const double projection = u[0] * dE[0] + u[1] * dE[1] + u[2] * dE[2];
        for (int r = 0; r < 3; r++) J[POSE_ROWS + r][i] = task->weight * (dE[r] - u[r] * projection) / norm;
    }
}

/* 解 k 阶对称正定方程 A x = b(Cholesky,A 为 k x k 行优先,原地破坏) */
static int chol_solve(double *A, double *b, int k) {
    for (int j = 0; j < k; j++) {
        double s = A[j * k + j];
        for (int t = 0; t < j; t++) s -= A[j * k + t] * A[j * k + t];
        if (s <= 0.0) return -1;
        double d = sqrt(s);
        A[j * k + j] = d;
        for (int i = j + 1; i < k; i++) {
            double v = A[i * k + j];
            for (int t = 0; t < j; t++) v -= A[i * k + t] * A[j * k + t];
            A[i * k + j] = v / d;
        }
    }
    for (int i = 0; i < k; i++) {                 /* L y = b */
        double v = b[i];
        for (int t = 0; t < i; t++) v -= A[i * k + t] * b[t];
        b[i] = v / A[i * k + i];
    }
    for (int i = k - 1; i >= 0; i--) {            /* L^T x = y */
        double v = b[i];
        for (int t = i + 1; t < k; t++) v -= A[t * k + i] * b[t];
        b[i] = v / A[i * k + i];
    }
    return 0;
}

/* min 1/2 x^T H x - g^T x,lo <= x <= hi(有效集,带乘子检查与释放;上下界重合的轴永久锁定) */
static void box_qp(int n, const double H[N][N], const double *g, const double *lo, const double *hi, double *x) {
    int fixed[N], eq[N], any_eq = 0;
    for (int i = 0; i < n; i++) {
        eq[i] = (hi[i] - lo[i] <= 1e-12);
        fixed[i] = eq[i];
        x[i] = eq[i] ? lo[i] : 0.0;
        any_eq |= eq[i];
    }
    double A[N * N], b[N];
    int idx[N];
    for (int round = 0; round < 3 * n; round++) {
        int k = 0;
        for (int i = 0; i < n; i++) if (!fixed[i]) idx[k++] = i;
        for (int a = 0; a < k; a++) {
            int i = idx[a];
            double v = g[i];
            for (int j = 0; j < n; j++) if (fixed[j]) v -= H[i][j] * x[j];
            b[a] = v;
            for (int c = 0; c < k; c++) A[a * k + c] = H[i][idx[c]];
        }
        if (k > 0 && chol_solve(A, b, k) == 0)
            for (int a = 0; a < k; a++) x[idx[a]] = b[a];
        if (round == 0 && !any_eq) {              /* 快速通道:无约束解在界内 */
            int in = 1;
            for (int i = 0; i < n; i++) if (x[i] < lo[i] || x[i] > hi[i]) { in = 0; break; }
            if (in) return;
        }
        int out = 0;
        for (int i = 0; i < n; i++)
            if (!fixed[i] && (x[i] < lo[i] || x[i] > hi[i])) {
                x[i] = x[i] < lo[i] ? lo[i] : hi[i];
                fixed[i] = 1; out = 1;
            }
        if (out) continue;
        int worst = -1; double wv = -1.0;           /* 钉住变量的乘子符号不对就释放(最大者) */
        for (int i = 0; i < n; i++) {
            if (!fixed[i] || eq[i]) continue;
            double gr = -g[i];
            for (int j = 0; j < n; j++) gr += H[i][j] * x[j];
            int bad = (x[i] <= lo[i] && gr < -1e-12) || (x[i] >= hi[i] && gr > 1e-12);
            if (bad && fabs(gr) > wv) { wv = fabs(gr); worst = i; }
        }
        if (worst < 0) return;
        fixed[worst] = 0;
    }
}

/* P = eps² (JᵀJ + eps² I)^(-1)，只取本层参与求解的列。
   从 I 逐行做 Sherman-Morrison 更新，调用方传入零矩阵。每层固定使用同一矩阵。 */
void pik__nullspace(int rows, double J[][N], int first, int end, double eps, double weight, double P[N][N]) {
    for (int i = first; i < end; i++) P[i][i] = 1.0;
    for (int r = 0; r < rows; r++) {
        double v[N] = {0}, denom = eps * eps;
        for (int i = first; i < end; i++) {
            for (int j = first; j < end; j++) v[i] += P[i][j] * J[r][j];
            denom += J[r][i] * v[i];
        }
        for (int i = first; i < end; i++)
            for (int j = first; j < end; j++)
                P[i][j] -= v[i] * v[j] / denom;
    }
    for (int i = first; i < end; i++)
        for (int j = first; j < end; j++) P[i][j] *= weight;
}

static double prior_cost(const pik_model *m, const double *q, const double *q_ref,
                         const double *q_seed, double continuity, double P[N][N]) {
    double s = 0.0;
    for (int i = 0; i < m->n; i++)
        for (int j = 0; j < m->n; j++)
            s += (q_ref[i] - q[i]) * P[i][j] * (q_ref[j] - q[j]);
    if (continuity) {
        double d2 = 0.0;
        for (int i = 0; i < m->n; i++) { double d = q_seed[i] - q[i]; d2 += d * d; }
        s += continuity * d2;
    }
    return s;
}

double pik__solve(const pik_model *m, const double T[16], const double *q_seed, const double *q_ref,
                double continuity, const sr_arm *arm, double elbow_weight, int tracking,
                double *q_out, pik_info *info) {
    const int n = m->n;
    double lo[N], hi[N], q[N], e[MAX_ROWS], J[MAX_ROWS][N], en[MAX_ROWS], Jn[MAX_ROWS][N], qn[N];
    elbow_task task = {0};
    if (arm && elbow_weight > 0.0) {
        double O[N][3], Z[N][3], tip[3], R[9], E[3];
        task.arm = arm;
        for (int r = 0; r < 3; r++) task.offset += arm->E_loc[r] * m->axis[arm->el][r];
        fk_full(m, q_ref, O, Z, tip, R);
        task.weight = upper_direction(&task, O, Z, E, task.direction) ? elbow_weight : 0.0;
    }
    const int rows = task.weight ? MAX_ROWS : POSE_ROWS;
    for (int i = 0; i < n; i++) {               /* 盒子 = 限位 ∩ [q_ref - b, q_ref + b];空交集取最近可行点 */
        lo[i] = m->lower[i]; hi[i] = m->upper[i];
        if (m->use_budget) {
            double l = q_ref[i] - m->budget[i], h = q_ref[i] + m->budget[i];
            if (l > lo[i]) lo[i] = l;
            if (h < hi[i]) hi[i] = h;
            if (lo[i] > hi[i]) {
                double c = q_ref[i] < m->lower[i] ? m->lower[i] : (q_ref[i] > m->upper[i] ? m->upper[i] : q_ref[i]);
                lo[i] = hi[i] = c;
            }
        }
        q[i] = q_seed[i] < lo[i] ? lo[i] : (q_seed[i] > hi[i] ? hi[i] : q_seed[i]);
    }
    /* 跟踪时只加强弱方向上对本拍参考的约束，不改变帧间连续项。 */
    double P[N][N] = {0};
    if (tracking) {
        pose_eval(m, q_ref, T, &task, e, J);
        pik__nullspace(rows, J, 0, n, 0.1, 0.1, P);
    }
    for (int i = 0; i < n; i++) P[i][i] += m->P[i];
    pose_eval(m, q, T, &task, e, J);
    double cost = 0.0;
    for (int r = 0; r < rows; r++) cost += e[r] * e[r];
    cost += prior_cost(m, q, q_ref, q_seed, continuity, P);
    double lam = 1e-4;
    int it = 0;
    for (; it < m->iters; it++) {
        double g[N], H[N][N], l[N], u[N], dq[N];
        for (int i = 0; i < n; i++) {             /* 末端、构型参考、帧间连续项的负梯度 */
            double v = 0.0;
            for (int j = 0; j < n; j++) v += P[i][j] * (q_ref[j] - q[j]);
            for (int r = 0; r < rows; r++) v += J[r][i] * e[r];
            if (continuity) v += continuity * (q_seed[i] - q[i]);
            g[i] = v;
        }
        for (int i = 0; i < n; i++) {             /* H = J^T J + P + (continuity + lam) I */
            for (int j = i; j < n; j++) {
                double v = 0.0;
                for (int r = 0; r < rows; r++) v += J[r][i] * J[r][j];
                H[i][j] = H[j][i] = v + P[i][j];
            }
            H[i][i] += continuity + lam;
            l[i] = lo[i] - q[i]; u[i] = hi[i] - q[i];
        }
        box_qp(n, H, g, l, u, dq);
        double step = 0.0;
        for (int i = 0; i < n; i++) { qn[i] = q[i] + dq[i]; if (fabs(dq[i]) > step) step = fabs(dq[i]); }
        pose_eval(m, qn, T, &task, en, Jn);
        double cn = 0.0;
        for (int r = 0; r < rows; r++) cn += en[r] * en[r];
        cn += prior_cost(m, qn, q_ref, q_seed, continuity, P);
        if (cn < cost) {                          /* LM:代价下降就接受并减小阻尼,否则增大阻尼重试 */
            memcpy(q, qn, sizeof(double) * n);
            memcpy(e, en, sizeof e[0] * rows);
            memcpy(J, Jn, sizeof J[0] * rows);
            cost = cn;
            lam = lam * 0.3 > 1e-8 ? lam * 0.3 : 1e-8;
            if (step < 1e-6 && lam < 1e-3) { it++; break; }
        } else {
            lam = lam * 10.0 < 1e3 ? lam * 10.0 : 1e3;
        }
    }
    memcpy(q_out, q, sizeof(double) * n);
    if (info) {
        info->pos_err = sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) * m->L;
        info->rot_err = sqrt(e[3] * e[3] + e[4] * e[4] + e[5] * e[5]);
        info->iters = it;
    }
    return cost;
}

void pik_solve(const pik_model *m, const double T[16], const double *q_seed, const double *q_ref,
               double *q_out, pik_info *info) {
    pik__solve(m, T, q_seed, q_ref, 0.0, NULL, 0.0, 0, q_out, info);
}

void pik_solve_with_continuity(const pik_model *m, const double T[16], const double *q_seed, const double *q_ref,
                               double continuity, double *q_out, pik_info *info) {
    pik__solve(m, T, q_seed, q_ref, continuity, NULL, 0.0, 0, q_out, info);
}

/* ---------------------------------------------------------------- 供 shape_ref.c 复用(不改变上面任何逻辑) */
void pik__box_qp(int n, const double H[PIK_MAXN][PIK_MAXN], const double *g, const double *lo, const double *hi, double *x) {
    box_qp(n, H, g, lo, hi, x);
}
void pik__so3_log(const double *R, double *w) { so3_log(R, w); }
