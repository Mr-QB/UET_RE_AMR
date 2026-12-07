/*
 * File: BLDC_controller.h
 *
 * This file is part of the hoverboard-firmware-hack project, derived from
 * EFeru/hoverboard-firmware-hack-FOC (https://github.com/EFeru/hoverboard-firmware-hack-FOC)
 * and EFeru/bldc-motor-control-FOC (https://github.com/EFeru/bldc-motor-control-FOC).
 *
 * Copyright (C) 2019-2022 Emanuel FERU <aerdronix@gmail.com>
 * Copyright (C) 2026 phucnv126 <phucnv126@gmail.com>
 *
 * Modified 2026 by phucnv126 <phucnv126@gmail.com>:
 *   Pruned to FOC Speed Mode (Vq PI + iq current limit protection + Id PI),
 *   Hall speed/angle estimation, Diagnostics, OPEN_MODE safe ramp-down,
 *   low-speed 6-step startup fallback, and closed-loop PI_id phase lock.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef RTW_HEADER_BLDC_controller_h_
#define RTW_HEADER_BLDC_controller_h_

#include "rtwtypes.h"

typedef struct tag_RTM RT_MODEL;

/* Counter state (signed 16-bit, speed estimation) */
typedef struct {
  int16_T UnitDelay_DSTATE;
} DW_Counter;

/* 2-channel dq current low-pass filter state */
typedef struct {
  int32_T UnitDelay1_DSTATE[2];
} DW_Low_Pass_Filter;

/* Counter state (unsigned 16-bit, diagnostics debounce) */
typedef struct {
  uint16_T UnitDelay_DSTATE;
} DW_Counter_b;

/* Edge detector state */
typedef struct {
  boolean_T UnitDelay_DSTATE;
} DW_either_edge;

/* Diagnostics debounce filter state */
typedef struct {
  DW_either_edge either_edge_p;
  DW_Counter_b   Counter_e;
  DW_Counter_b   Counter_n1;
  boolean_T      UnitDelay_DSTATE;
} DW_Debounce_Filter;

/* Clamped fixed-point PI controller state (shared by Speed PI and Id PI) */
typedef struct {
  int32_T   ResettableDelay_DSTATE;
  uint8_T   icLoad;
  boolean_T UnitDelay1_DSTATE;
} DW_PI_clamp_fixdt;

/* Controller internal states */
typedef struct {
  DW_PI_clamp_fixdt  PI_speed;                /* Speed PI -> Vq */
  DW_PI_clamp_fixdt  PI_id;                   /* Id=0 PI  -> Vd */
  DW_either_edge     either_edge_i;           /* Diagnostics edge detector */
  DW_Debounce_Filter Debounce_Filter_k;       /* Diagnostics debounce */
  DW_Low_Pass_Filter Low_Pass_Filter_m;       /* dq current LPF */
  DW_Counter         Counter_e;               /* Hall edge interval counter */

  int32_T  Divide1;                           /* Speed-mode iq limit protection integral feedback */
  int32_T  UnitDelay_DSTATE;                  /* OPEN_MODE ramp-down integrator */

  int16_T  Gain4_e[3];                        /* SVPWM 3-phase voltage outputs */
  int16_T  DataTypeConversion[2];             /* Filtered [0]=iq, [1]=id */
  int16_T  z_counterRawPrev;                  /* Last Hall interval count */
  int16_T  Merge;                             /* Commanded Vq (fixdt 4 frac bits) */
  int16_T  Switch1;                           /* Commanded Vd (fixdt 4 frac bits) */
  int16_T  Vd_max1;                           /* +Vd_max */
  int16_T  Gain3;                             /* -Vd_max */
  int16_T  Vq_max_M1;                         /* +Vq_max(|Vd|) */
  int16_T  Gain5;                             /* -Vq_max(|Vd|) */
  int16_T  Merge1;                            /* Speed target (SPD_MODE) or ramp voltage (OPEN_MODE) */
  int16_T  Divide11;                          /* Signed raw speed estimate */
  int16_T  r_sin_M1;                          /* sin(a_elecAngle) Q14 */
  int16_T  r_cos_M1;                          /* cos(a_elecAngle) Q14 */
  int16_T  lock_sin;                          /* Latched sin(theta) for stationary Vd phase lock */
  int16_T  lock_cos;                          /* Latched cos(theta) for stationary Vd phase lock */

  int16_T  UnitDelay3_DSTATE;                 /* Previous Hall counter */
  int16_T  UnitDelay4_DSTATE;                 /* Previous z_counterRawPrev (transient detect) */
  int16_T  UnitDelay2_DSTATE;                 /* 4-sample Hall interval history [n-3] */
  int16_T  UnitDelay3_DSTATE_o;               /* 4-sample Hall interval history [n-2] */
  int16_T  UnitDelay5_DSTATE;                 /* 4-sample Hall interval history [n-1] */
  int16_T  UnitDelay4_DSTATE_e;               /* Previous |n_mot| */
  int16_T  UnitDelay4_DSTATE_eu;              /* Previous Vq (for bumpless init & stall diag) */

  int8_T   Switch2_e;                         /* Detected Hall direction (+1 / -1) */
  int8_T   UnitDelay2_DSTATE_b;               /* Previous Hall sector [0..5] */
  int8_T   SwitchCase_ActiveSubsystem;        /* Active FOC mode subsystem (SPD vs OPEN) */
  int8_T   If1_ActiveSubsystem_a;             /* Active Id PI subsystem */
  int8_T   If2_ActiveSubsystem_f;             /* Active target synthesis subsystem */
  int8_T   If2_ActiveSubsystem_a;             /* Active current filter subsystem */

  uint8_T  z_ctrlMod;                         /* Active control mode: OPEN_MODE (0) or SPD_MODE (2) */
  uint8_T  UnitDelay3_DSTATE_fy;              /* Prev hallA */
  uint8_T  UnitDelay1_DSTATE;                 /* Prev hallB */
  uint8_T  UnitDelay2_DSTATE_f;               /* Prev hallC */
  uint8_T  UnitDelay_DSTATE_e;                /* Latched error code */

  boolean_T Merge_p;                          /* Debounced fault flag */
  boolean_T dz_cntTrnsDet;                    /* Hall speed transient detected */
  boolean_T UnitDelay2_DSTATE_c;              /* 3-slot scheduler: Slot 1 (Diag + ModeMgr) */
  boolean_T UnitDelay5_DSTATE_m;              /* 3-slot scheduler: Slot 2 (Motor Limits) */
  boolean_T UnitDelay6_DSTATE;                /* 3-slot scheduler: Slot 3 (FOC PI) */
  boolean_T UnitDelay_DSTATE_b;               /* OPEN_MODE rising-edge init */
  boolean_T UnitDelay1_DSTATE_n;              /* Direction change flag */
  boolean_T n_commDeacv_Mode;                 /* Hysteresis: true = FOC, false = low-speed 6-step */
  boolean_T dz_cntTrnsDet_Mode;               /* Hysteresis: Hall interval transient */
  boolean_T lock_active;                      /* Standstill Vd phase lock currently active */
} DW;

/* Constant lookup tables */
typedef struct {
  int16_T r_sin_M1_Table[181];
  int16_T r_cos_M1_Table[181];
  int8_T  z_commutMap_M1_table[18];           /* Low-speed 6-step startup commutation map */
  int8_T  vec_hallToPos_Value[8];             /* Hall 3-bit code -> electrical sector [0..5] */
} ConstP;

/* External inputs */
typedef struct {
  boolean_T b_motEna;
  uint8_T   z_ctrlModReq;                     /* OPEN_MODE (0) or SPD_MODE (2) */
  int16_T   r_inpTgt;                         /* Speed target [-1000, 1000] */
  uint8_T   b_hallA;
  uint8_T   b_hallB;
  uint8_T   b_hallC;
  int16_T   i_phaAB;
  int16_T   i_phaBC;
} ExtU;

/* External outputs */
typedef struct {
  int16_T DC_phaA;
  int16_T DC_phaB;
  int16_T DC_phaC;
  uint8_T z_errCode;
  int16_T n_mot;                              /* Measured mechanical speed [rpm] */
  int16_T a_elecAngle;                        /* Electrical angle [deg] */
  int16_T iq;                                 /* Filtered q-axis current */
  int16_T id;                                 /* Filtered d-axis current */
} ExtY;

/* Tunable parameters */
struct P_ {
  int32_T   dV_openRate;                      /* OPEN_MODE voltage ramp-down rate */
  int16_T   dz_cntTrnsDetHi;                  /* Hall transient hysteresis high */
  int16_T   dz_cntTrnsDetLo;                  /* Hall transient hysteresis low */
  int16_T   z_maxCntRst;                      /* Max Hall counter before speed = 0 */
  uint16_T  cf_speedCoef;                     /* Speed calculation scaling constant */
  uint16_T  t_errDequal;                      /* Fault dequalification time */
  uint16_T  t_errQual;                        /* Fault qualification time */
  int16_T   Vd_max;                           /* Max d-axis voltage */
  int16_T   Vq_max_M1[46];                    /* Vq_max(|Vd|) voltage circle LUT */
  int16_T   Vq_max_XA[46];                    /* |Vd| breakpoints for Vq_max_M1 */
  int16_T   i_max;                            /* Max motor current (fixdt 4 frac bits) */
  int16_T   n_commAcvLo;                      /* Low-speed 6-step activation threshold (fixdt4) */
  int16_T   n_commDeacvHi;                    /* FOC activation threshold (fixdt4) */
  int16_T   n_max;                            /* Max motor speed (fixdt 4 frac bits) */
  int16_T   n_stdStillDet;                    /* Standstill detection threshold (fixdt4) */
  int16_T   r_errInpTgtThres;                 /* Stall diagnostic voltage threshold */
  uint16_T  cf_idKp;                          /* d-axis current PI Kp */
  uint16_T  cf_nKp;                           /* Speed PI Kp */
  uint16_T  cf_currFilt;                      /* dq current low-pass filter coef */
  uint16_T  cf_idKi;                          /* d-axis current PI Ki */
  uint16_T  cf_iqKiLimProt;                   /* Speed-mode iq current limit protection Ki */
  uint16_T  cf_nKi;                           /* Speed PI Ki */
  uint8_T   z_selPhaCurMeasABC;               /* 0 = phases A,B (Left); 1 = phases B,C (Right) */
  boolean_T b_diagEna;                        /* Diagnostics enable */
  int16_T   i_lockId;                         /* [USER] Standstill phase-lock d-axis current ref (fixdt4), 0 = off */
  int16_T   Vd_lockMax;                       /* [USER] Hard Vd safety ceiling during phase lock */
};

typedef struct P_ P;

struct tag_RTM {
  P    *defaultParam;
  ExtU *inputs;
  ExtY *outputs;
  DW   *dwork;
};

extern const ConstP rtConstP;

extern void BLDC_controller_initialize(RT_MODEL *const rtM);
extern void BLDC_controller_step(RT_MODEL *const rtM);

#endif /* RTW_HEADER_BLDC_controller_h_ */
