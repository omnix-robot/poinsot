/* Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
 * SPDX-License-Identifier: Apache-2.0 */
/* pose_ik:末端位姿优先 + 主臂构型先验 + 每轴补偿量的遥操作逆解(C99,无依赖,无动态内存)。
 *
 *   min_q  ||(p_d - p(q))/L||^2 + ||log(R_d R(q)^T)||^2 + mu ||W (q - q_ref)||^2
 *   s.t.   max(lower, q_ref - b) <= q <= min(upper, q_ref + b)
 *
 * 盒约束 Levenberg-Marquardt,热启动,每拍一次调用。算法与 poinsot/pose_ik.py 逐行对应。
 */
#ifndef POSE_IK_H
#define POSE_IK_H

#ifdef __cplusplus
extern "C" {
#endif

#define PIK_MAXN 8

typedef struct {
    int n;                              /* 关节数(<= PIK_MAXN) */
    double org_R[PIK_MAXN][9];          /* 第 i 关节固定变换:父系 -> 关节系,旋转(行优先) */
    double org_p[PIK_MAXN][3];          /* 第 i 关节固定变换:平移 */
    double axis[PIK_MAXN][3];           /* 关节系下的单位转轴 */
    double tip_R[9], tip_p[3];          /* 最后关节系 -> 末端 */
    double lower[PIK_MAXN], upper[PIK_MAXN];
    double budget[PIK_MAXN];            /* 每轴最大补偿量 [rad];use_budget = 0 时不限 */
    int use_budget;
    double L;                           /* 位置/姿态换算长度 [m](默认 0.14) */
    double P[PIK_MAXN];                 /* 先验权重 mu * w_i^2 */
    int iters;                          /* 迭代上限(默认 8) */
} pik_model;

typedef struct {
    double pos_err;                     /* 末端位置误差 [m] */
    double rot_err;                     /* 末端姿态误差 [rad] */
    int iters;                          /* 实际迭代次数 */
} pik_info;

/* 一次求解。T:4x4 行优先目标位姿(基座系);q_seed:热启动;q_ref:构型参考(shape_ref 输出);结果写入 q_out。 */
void pik_solve(const pik_model *m, const double T[16], const double *q_seed, const double *q_ref,
               double *q_out, pik_info *info);

/* 连续跟踪时,q_seed 为上一拍解,目标函数增加 continuity * ||q - q_seed||^2。continuity >= 0。 */
void pik_solve_with_continuity(const pik_model *m, const double T[16], const double *q_seed, const double *q_ref,
                               double continuity, double *q_out, pik_info *info);

/* 正运动学(末端 4x4 行优先),用于校验 */
void pik_fk(const pik_model *m, const double *q, double T_out[16]);

#ifdef __cplusplus
}
#endif
#endif
