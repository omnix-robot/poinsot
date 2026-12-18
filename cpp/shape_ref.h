/* Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
 * SPDX-License-Identifier: Apache-2.0 */
/* shape_ref:几何构型参考 q_ref(C99,无依赖,无动态内存)。与 poinsot/shape_ref.py · ShapeRef.__call__逐行对应。
 *
 * 让从臂的上臂、前臂方向(+ 肘铰轴)和手部姿态与主臂一致,分两步盒约束 LM(热启动,每拍一次):
 *   ① J1..J肘: min |u_f - R_b u_m|^2 + |f_f - R_b f_m|^2 + w_h^2 |a_f - k R_b a_m|^2
 *   ② 固定 J1..J肘,腕在真实限位内: min |log(R_b R_m R_hand R_f(q)^T)|^2
 *   u = (E - S)/|E - S|,f = (W - E)/|W - E|,a = 肘铰轴,R = 末端姿态;k = 铰轴对齐符号(两臂都明显弯肘时锁定)。
 * 跟踪时两步均使用本层起点雅可比，按阻尼零空间矩阵惩罚相对上一拍的关节运动。
 * 不需要关节对应表和示教:常量(S、E/W 局部坐标、伸直点、R_b、R_hand)都从两臂 URDF 与基座安装角求出。
 */
#ifndef SHAPE_REF_H
#define SHAPE_REF_H

#include "pose_ik.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    pik_model k;                        /* 运动学:org_R/org_p/axis/tip、lower/upper(其余字段不用) */
    int el;                             /* 肘关节下标 */
    double S[3];                        /* 肩心(基座系) */
    double E_loc[3];                    /* 肘点:肘关节"转动前"(origin 之后)系下坐标 */
    double W_loc[3];                    /* 腕心:肘关节"转动后"系下坐标 */
    double q_straight;                  /* 肘伸直点 [rad] */
    double fwd[3];                      /* 身体系前方在该臂基座系里的方向(接合选支判断"往前弯"用) */
} sr_arm;

typedef struct {
    sr_arm m, f;                        /* 主臂、从臂 */
    double Rb[9];                       /* 主物理基座系 -> 从物理基座系(行优先) */
    double Rhand[9];                    /* 手部约定(中立腕对齐时 C_m^T C_f,否则单位阵) */
    double w_hinge;                     /* 铰轴项权重(默认 0.3;0 = 不用) */
    double bend_lock;                   /* 两臂肘离伸直点都超过它才锁定铰轴符号(默认 10°) */
    double w_prev;                      /* 肩肘固定连续项权重，默认 0.1。跟踪另有阻尼零空间项。 */
} sr_model;

typedef struct {
    double q[PIK_MAXN];                 /* 上一拍的参考(热启动),输出也写在这里 */
    int k_hinge;                        /* 铰轴对齐符号:0 = 未锁定,±1 */
    double err_arm, err_hand;           /* 两步各自的残差范数 */
} sr_state;

#define SR_OK          0
#define SR_ERR_MODEL  -1                /* sr_check:关节数或肘下标非法(需 1 <= el < n-1 <= PIK_MAXN-1),或 w_prev 非有限 / 为负 */
#define SR_ERR_ITERS  -2                /* iters <= 0 */
#define SR_ERR_INPUT  -3                /* qm 或热启动含非有限值 */
#define SR_ERR_GEOM   -4                /* sr_check:上臂或前臂长度 < SR_MIN_SEG(肩心/肘点/腕心重合) */
#define SR_ERR_SOLVE  -5                /* 求解结果非有限 */
#define SR_MIN_SEG    1e-6              /* [m] */

/* 一拍:主臂关节角 qm -> 从臂构型参考。iters:每步 LM 迭代上限(稳态 10,接合 200)。
 * 返回 SR_OK 时才更新 st(q、k_hinge、误差)并写 q_out(q_out 可以就是 st->q);出错时 st 与 q_out 都不变。
 * 热启动 st->q 先夹回从臂真实限位内。 */
int sr_step(const sr_model *s, sr_state *st, const double *qm, int iters, double *q_out);

/* 模型检查(加载时调用一次;模型是常量,sr_step 不再逐帧检查):SR_OK / SR_ERR_MODEL / SR_ERR_GEOM。 */
int sr_check(const sr_model *s);

/* 接合选支用:从 q0(限位内)只解第一层(肩肘),铰轴符号按 q0 取、不锁定、不解腕;写 q_out 与第一层代价。 */
int sr_arm_stage(const sr_model *s, const double *qm, const double *q0, int iters, double *q_out, double *cost_out);

/* 正运动学:末端位置 tip、末端姿态 R(行优先)、肘点 E、腕心 W(基座系);不需要的输出传 NULL。 */
void sr_fk(const sr_arm *a, const double *q, double tip[3], double R[9], double E[3], double W[3]);

/* 接合选支用的几何量(一次正运动学,基座系,未归一化):上臂 u = E−S、前臂 f = W−E、肘铰轴 h,
   J肘 正向转动时腕心速度方向 t = h × (W − O肘) */
void sr_geom(const sr_arm *a, const double *q, double u[3], double f[3], double h[3], double t[3]);

#ifdef __cplusplus
}
#endif
#endif
