/* Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
 * SPDX-License-Identifier: Apache-2.0 */
/* poinsot:主从异构遥操作逆解(C99,无依赖,无动态内存)。与 python/teleop.py 对应。
 *
 * 每拍:主臂关节角 qm  ->  ① 构型参考 q_ref = shape_ref(qm)
 *                        ->  ② 目标 T:W_d = S_f + R_b (L1_f u_m + L2_f f_m),R_d = R_f(q_ref),p_d = W_d + (tip_f - W_f)|q_ref
 *                        ->  ③ q = pose_ik(T, q_prev, q_ref)，同时跟踪参考肘部方向
 * 常量(模型)全部由两臂 URDF 与基座安装角求出,用 Python 端 poinsot.export 生成,或用 _cbackend 现场填充。
 * 速度/加速度限制、通信超时、故障处理不在这里,由执行层负责。
 */
#ifndef POINSOT_H
#define POINSOT_H

#include "pose_ik.h"
#include "shape_ref.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    sr_model sr;                        /* 构型参考(主从两臂特征量、R_b、R_hand) */
    pik_model ik;                       /* 从臂逆解(L、先验权重、每轴补偿量、迭代次数) */
    double k;                           /* 主臂某段长度退化时使用的肩腕行程比 */
    int rot_from_ref;                   /* 1:目标姿态取 q_ref 处手部姿态(默认);0:照搬主臂姿态 R_b R_m R_hand */
    int iters_ref;                      /* 构型参考每步 LM 迭代上限(稳态,默认 10) */
    int iters_engage;                   /* 接合时构型参考迭代上限(默认 200) */
    double engage_tol;                  /* 接合选支:第一层代价差在此以内视为等价(默认 1e-4) */
} poinsot_model;

typedef struct {
    sr_state sr;                        /* 构型参考状态(热启动、铰轴符号) */
    double q[PIK_MAXN];                 /* 上一拍逆解(热启动) */
    double q_ref[PIK_MAXN];             /* 本拍构型参考(诊断用) */
    double T[16];                       /* 本拍末端目标(行优先,诊断用) */
    pik_info info;                      /* 本拍逆解误差 */
    int engaged;                        /* 0 = 尚未接合(必须先 poinsot_engage) */
} poinsot_state;

#define POINSOT_ERR_NOT_ENGAGED  -10

/* 加载检查(一次):返回 SR_OK 或 sr_check 的错误码。 */
int poinsot_check(const poinsot_model *m);

/* 接合(开始跟随或重新接合时调用一次):多分支候选选构型参考分支,再按 iters_engage 收敛,然后逆解一次。
 * 首次使用请将 st 清零。q_seed 为从臂当前关节角，用于选支和末端逆解初值。
 * NULL 表示沿用该状态上一拍的最终解，尚无解才用限位内零位。实机优先传入新鲜反馈。
 * 接合时用该支的参考解复核代价。结果写 q_out。失败时返回错误码,st 不变。 */
int poinsot_engage(const poinsot_model *m, poinsot_state *st, const double *qm, const double *q_seed, double *q_out);

/* 每拍以各自的上一拍解热启动构型参考与末端逆解。失败时返回错误码，st 与 q_out 不变。 */
int poinsot_step(const poinsot_model *m, poinsot_state *st, const double *qm, double *q_out);

/* 目标层(诊断/外部使用):主臂 qm 与限位内参考 q_ref -> 从臂末端目标 T(4x4 行优先)。 */
void poinsot_target(const poinsot_model *m, const double *qm, const double *q_ref, double T[16]);

#ifdef __cplusplus
}
#endif
#endif
