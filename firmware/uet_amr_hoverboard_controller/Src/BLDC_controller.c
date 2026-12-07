/*
 * File: BLDC_controller.c
 *
 * This file is part of the hoverboard-firmware-hack project, derived from
 * EFeru/hoverboard-firmware-hack-FOC (https://github.com/EFeru/hoverboard-firmware-hack-FOC)
 * and EFeru/bldc-motor-control-FOC (https://github.com/EFeru/bldc-motor-control-FOC).
 *
 * Copyright (C) 2019-2022 Emanuel FERU <aerdronix@gmail.com>
 * Copyright (C) 2026 phucnv126 <phucnv126@gmail.com>
 *
 * Modified 2026 by phucnv126 <phucnv126@gmail.com>:
 *   Pruned to FOC Speed Mode while preserving fixed-point arithmetic,
 *   3-slot task scheduler (5.33 kHz PI/diag), Hall angle interpolation,
 *   low-speed 6-step startup fallback, iq current limiting, OPEN_MODE
 *   safe ramp-down, and standstill closed-loop PI_id d-axis phase lock.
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

#include "BLDC_controller.h"

#define OPEN_MODE                      ((uint8_T)0U)
#define SPD_MODE                       ((uint8_T)2U)

static uint8_T plook_u8s16_evencka(int16_T u, int16_T bp0, uint16_T bpSpace, uint32_T maxIndex)
{
  uint8_T bpIndex;
  uint16_T fbpIndex;

  if (u <= bp0) {
    bpIndex = 0U;
  } else {
    fbpIndex = (uint16_T)((uint32_T)(uint16_T)(u - bp0) / bpSpace);
    if (fbpIndex < maxIndex) {
      bpIndex = (uint8_T)fbpIndex;
    } else {
      bpIndex = (uint8_T)maxIndex;
    }
  }
  return bpIndex;
}

static void Counter_Init(DW_Counter *localDW, int16_T rtp_z_cntInit)
{
  localDW->UnitDelay_DSTATE = rtp_z_cntInit;
}

static int16_T Counter(int16_T rtu_inc, int16_T rtu_max, boolean_T rtu_rst, DW_Counter *localDW)
{
  int16_T rtu_rst_0 = rtu_rst ? 0 : localDW->UnitDelay_DSTATE;
  int16_T rty_cnt_0 = (int16_T)(rtu_inc + rtu_rst_0);

  if (rty_cnt_0 < rtu_max) {
    localDW->UnitDelay_DSTATE = rty_cnt_0;
  } else {
    localDW->UnitDelay_DSTATE = rtu_max;
  }
  return rty_cnt_0;
}

static void Low_Pass_Filter_Reset(DW_Low_Pass_Filter *localDW)
{
  localDW->UnitDelay1_DSTATE[0] = 0;
  localDW->UnitDelay1_DSTATE[1] = 0;
}

static void Low_Pass_Filter(const int16_T rtu_u[2], uint16_T rtu_coef, int16_T rty_y[2],
                            DW_Low_Pass_Filter *localDW)
{
  int32_T rtb_Sum3_g;

  rtb_Sum3_g = rtu_u[0] - (localDW->UnitDelay1_DSTATE[0] >> 16);
  if (rtb_Sum3_g > 32767) {
    rtb_Sum3_g = 32767;
  } else if (rtb_Sum3_g < -32768) {
    rtb_Sum3_g = -32768;
  }
  rtb_Sum3_g = rtu_coef * rtb_Sum3_g + localDW->UnitDelay1_DSTATE[0];
  rty_y[0] = (int16_T)(rtb_Sum3_g >> 16);
  localDW->UnitDelay1_DSTATE[0] = rtb_Sum3_g;

  rtb_Sum3_g = rtu_u[1] - (localDW->UnitDelay1_DSTATE[1] >> 16);
  if (rtb_Sum3_g > 32767) {
    rtb_Sum3_g = 32767;
  } else if (rtb_Sum3_g < -32768) {
    rtb_Sum3_g = -32768;
  }
  rtb_Sum3_g = rtu_coef * rtb_Sum3_g + localDW->UnitDelay1_DSTATE[1];
  rty_y[1] = (int16_T)(rtb_Sum3_g >> 16);
  localDW->UnitDelay1_DSTATE[1] = rtb_Sum3_g;
}

static void Counter_b_Init(DW_Counter_b *localDW, uint16_T rtp_z_cntInit)
{
  localDW->UnitDelay_DSTATE = rtp_z_cntInit;
}

static void Counter_n(uint16_T rtu_inc, uint16_T rtu_max, boolean_T rtu_rst,
                      uint16_T *rty_cnt, DW_Counter_b *localDW)
{
  uint16_T rtu_rst_0 = rtu_rst ? 0U : localDW->UnitDelay_DSTATE;
  *rty_cnt = (uint16_T)((uint32_T)rtu_inc + rtu_rst_0);

  if (*rty_cnt < rtu_max) {
    localDW->UnitDelay_DSTATE = *rty_cnt;
  } else {
    localDW->UnitDelay_DSTATE = rtu_max;
  }
}

static void either_edge(boolean_T rtu_u, boolean_T *rty_y, DW_either_edge *localDW)
{
  *rty_y = (rtu_u != localDW->UnitDelay_DSTATE);
  localDW->UnitDelay_DSTATE = rtu_u;
}

static void Debounce_Filter_Init(DW_Debounce_Filter *localDW)
{
  Counter_b_Init(&localDW->Counter_n1, 0U);
  Counter_b_Init(&localDW->Counter_e, 0U);
}

static void Debounce_Filter(boolean_T rtu_u, uint16_T rtu_tAcv, uint16_T rtu_tDeacv,
                            boolean_T *rty_y, DW_Debounce_Filter *localDW)
{
  uint16_T rtb_Sum1_n;
  boolean_T rtb_RelationalOperator_g;

  either_edge(rtu_u, &rtb_RelationalOperator_g, &localDW->either_edge_p);

  if (rtu_u && (!localDW->UnitDelay_DSTATE)) {
    Counter_n(1U, rtu_tAcv, rtb_RelationalOperator_g, &rtb_Sum1_n, &localDW->Counter_n1);
    *rty_y = ((rtb_Sum1_n > rtu_tAcv) || localDW->UnitDelay_DSTATE);
  } else if ((!rtu_u) && localDW->UnitDelay_DSTATE) {
    Counter_n(1U, rtu_tDeacv, rtb_RelationalOperator_g, &rtb_Sum1_n, &localDW->Counter_e);
    *rty_y = ((!(rtb_Sum1_n > rtu_tDeacv)) && localDW->UnitDelay_DSTATE);
  } else {
    *rty_y = localDW->UnitDelay_DSTATE;
  }

  localDW->UnitDelay_DSTATE = *rty_y;
}

static void PI_clamp_fixdt_Init(DW_PI_clamp_fixdt *localDW)
{
  localDW->icLoad = 1U;
}

static void PI_clamp_fixdt_Reset(DW_PI_clamp_fixdt *localDW)
{
  localDW->UnitDelay1_DSTATE = false;
  localDW->icLoad = 1U;
}

/* Clamped fixed-point PI controller with external limit protection anti-windup */
static void PI_clamp_fixdt(int16_T rtu_err, uint16_T rtu_P, uint16_T rtu_I,
                           int32_T rtu_init, int16_T rtu_satMax, int16_T rtu_satMin,
                           int32_T rtu_ext_limProt, int16_T *rty_out,
                           DW_PI_clamp_fixdt *localDW)
{
  boolean_T rtb_LowerRelop1;
  boolean_T rtb_UpperRelop;
  int32_T rtb_Sum1;
  int32_T q0;
  int32_T tmp;
  int16_T tmp_0;

  q0 = rtu_err * rtu_I;
  if ((q0 < 0) && (rtu_ext_limProt < MIN_int32_T - q0)) {
    q0 = MIN_int32_T;
  } else if ((q0 > 0) && (rtu_ext_limProt > MAX_int32_T - q0)) {
    q0 = MAX_int32_T;
  } else {
    q0 += rtu_ext_limProt;
  }

  if (localDW->icLoad != 0) {
    localDW->ResettableDelay_DSTATE = rtu_init;
  }

  tmp = localDW->UnitDelay1_DSTATE ? 0 : q0;
  rtb_Sum1 = tmp + localDW->ResettableDelay_DSTATE;

  tmp = (rtu_err * rtu_P) >> 11;
  if (tmp > 32767) {
    tmp = 32767;
  } else if (tmp < -32768) {
    tmp = -32768;
  }

  tmp = (((rtb_Sum1 >> 16) << 1) + tmp) >> 1;
  if (tmp > 32767) {
    tmp = 32767;
  } else if (tmp < -32768) {
    tmp = -32768;
  }

  rtb_LowerRelop1 = ((int16_T)tmp > rtu_satMax);
  rtb_UpperRelop  = ((int16_T)tmp < rtu_satMin);

  if (rtb_LowerRelop1) {
    *rty_out = rtu_satMax;
  } else if (rtb_UpperRelop) {
    *rty_out = rtu_satMin;
  } else {
    *rty_out = (int16_T)tmp;
  }

  if (q0 < 0) {
    q0 = -1;
  } else {
    q0 = (q0 > 0);
  }

  if ((int16_T)tmp < 0) {
    tmp_0 = -1;
  } else {
    tmp_0 = (int16_T)((int16_T)tmp > 0);
  }

  localDW->UnitDelay1_DSTATE = ((q0 == tmp_0) && (rtb_LowerRelop1 || rtb_UpperRelop));
  localDW->icLoad = 0U;
  localDW->ResettableDelay_DSTATE = rtb_Sum1;
}

/* =========================================================================
 * Model Step Function (16 kHz)
 * ========================================================================= */
void BLDC_controller_step(RT_MODEL *const rtM)
{
  P    *rtP  = (P *)rtM->defaultParam;
  DW   *rtDW = (DW *)rtM->dwork;
  ExtU *rtU  = (ExtU *)rtM->inputs;
  ExtY *rtY  = (ExtY *)rtM->outputs;

  boolean_T rtb_LogicalOperator;
  int8_T    rtb_Sum2_h;
  boolean_T rtb_RelationalOperator4_d;
  boolean_T rtb_UnitDelay5_e;
  uint8_T   rtb_a_elecAngle_XA_g;
  boolean_T rtb_RelationalOperator1_mv;
  int16_T   rtb_Switch1_l;
  int16_T   rtb_Saturation;
  int16_T   rtb_Saturation1;
  int32_T   rtb_Sum1_jt;
  int16_T   rtb_Merge_m;
  int16_T   rtb_Merge1;
  int16_T   rtb_TmpSignalConversionAtLow_Pa[2];
  int32_T   rtb_Switch1;
  int32_T   rtb_Sum1;
  int32_T   rtb_Gain3;
  uint8_T   Sum;
  int16_T   Switch2;
  int16_T   Abs5;
  int16_T   DataTypeConversion2;
  int8_T    UnitDelay3;

  /* ==================== F01: Hall Speed & Angle Estimation ==================== */
  Sum = (uint8_T)((uint32_T)(uint8_T)((uint32_T)(uint8_T)(rtU->b_hallA << 2) +
        (uint8_T)(rtU->b_hallB << 1)) + rtU->b_hallC);

  /* Hall edge detection */
  rtb_LogicalOperator = (boolean_T)(((rtU->b_hallA != 0) ^ (rtU->b_hallB != 0) ^
    (rtU->b_hallC != 0) ^ (rtDW->UnitDelay3_DSTATE_fy != 0) ^
    (rtDW->UnitDelay1_DSTATE != 0)) ^ (rtDW->UnitDelay2_DSTATE_f != 0));

  if (rtb_LogicalOperator) {
    /* F01_03: Direction detection */
    UnitDelay3 = rtDW->Switch2_e;
    rtb_Sum2_h = (int8_T)(rtConstP.vec_hallToPos_Value[Sum] - rtDW->UnitDelay2_DSTATE_b);
    if ((rtb_Sum2_h == 1) || (rtb_Sum2_h == -5)) {
      rtDW->Switch2_e = 1;
    } else {
      rtDW->Switch2_e = -1;
    }
    rtDW->UnitDelay2_DSTATE_b = rtConstP.vec_hallToPos_Value[Sum];

    /* F01_04: Raw motor speed estimation */
    rtDW->z_counterRawPrev = rtDW->UnitDelay3_DSTATE;
    Switch2 = (int16_T)(rtDW->z_counterRawPrev - rtDW->UnitDelay4_DSTATE);
    rtb_Switch1_l = (Switch2 < 0) ? (int16_T)(-Switch2) : Switch2;

    if (rtb_Switch1_l >= rtP->dz_cntTrnsDetHi) {
      rtDW->dz_cntTrnsDet_Mode = true;
    } else if (rtb_Switch1_l <= rtP->dz_cntTrnsDetLo) {
      rtDW->dz_cntTrnsDet_Mode = false;
    }
    rtDW->dz_cntTrnsDet = rtDW->dz_cntTrnsDet_Mode;

    rtb_RelationalOperator4_d = (rtDW->Switch2_e != UnitDelay3);

    if (rtb_RelationalOperator4_d && rtDW->UnitDelay1_DSTATE_n) {
      rtb_Switch1_l = 0;
    } else if (rtb_RelationalOperator4_d) {
      rtb_Switch1_l = rtDW->UnitDelay4_DSTATE_e;
    } else if (rtDW->dz_cntTrnsDet) {
      rtb_Switch1_l = (int16_T)((rtP->cf_speedCoef << 4) / rtDW->z_counterRawPrev);
    } else {
      rtb_Switch1_l = (int16_T)(((uint16_T)(rtP->cf_speedCoef << 2) << 4) /
        (int16_T)(((rtDW->UnitDelay2_DSTATE + rtDW->UnitDelay3_DSTATE_o) +
                   rtDW->UnitDelay5_DSTATE) + rtDW->z_counterRawPrev));
    }

    rtDW->Divide11            = (int16_T)(rtb_Switch1_l * rtDW->Switch2_e);
    rtDW->UnitDelay4_DSTATE   = rtDW->z_counterRawPrev;
    rtDW->UnitDelay2_DSTATE   = rtDW->UnitDelay3_DSTATE_o;
    rtDW->UnitDelay3_DSTATE_o = rtDW->UnitDelay5_DSTATE;
    rtDW->UnitDelay5_DSTATE   = rtDW->z_counterRawPrev;
    rtDW->UnitDelay1_DSTATE_n = rtb_RelationalOperator4_d;
  }

  /* Hall period counter & zero-speed timeout */
  rtb_Switch1_l = Counter(1, rtP->z_maxCntRst, rtb_LogicalOperator, &rtDW->Counter_e);
  Switch2 = (rtb_Switch1_l > rtP->z_maxCntRst) ? 0 : rtDW->Divide11;
  Abs5    = (Switch2 < 0) ? (int16_T)(-Switch2) : Switch2;

  /* Hysteresis between low-speed 6-step startup (<15..30 rpm) and smooth FOC */
  if (Abs5 >= rtP->n_commDeacvHi) {
    rtDW->n_commDeacv_Mode = true;
  } else if (Abs5 <= rtP->n_commAcvLo) {
    rtDW->n_commDeacv_Mode = false;
  }
  rtb_LogicalOperator = (rtDW->n_commDeacv_Mode && (!rtDW->dz_cntTrnsDet));

  /* 3-slot scheduler state capture */
  rtb_RelationalOperator4_d = rtDW->UnitDelay2_DSTATE_c;
  rtb_UnitDelay5_e          = rtDW->UnitDelay5_DSTATE_m;

  /* Target & phase current fixed-point conversion (4 frac bits) */
  DataTypeConversion2 = (int16_T)(rtU->r_inpTgt << 4);

  rtb_Gain3 = rtU->i_phaAB << 4;
  if (rtb_Gain3 >= 27200) {
    rtb_Saturation = 27200;
  } else if (rtb_Gain3 <= -27200) {
    rtb_Saturation = -27200;
  } else {
    rtb_Saturation = (int16_T)rtb_Gain3;
  }

  rtb_Gain3 = rtU->i_phaBC << 4;
  if (rtb_Gain3 >= 27200) {
    rtb_Saturation1 = 27200;
  } else if (rtb_Gain3 <= -27200) {
    rtb_Saturation1 = -27200;
  } else {
    rtb_Saturation1 = (int16_T)rtb_Gain3;
  }

  /* F01_05: Electrical angle interpolation from Hall sector */
  if (rtb_LogicalOperator) {
    rtb_Merge_m = (rtb_Switch1_l < rtDW->z_counterRawPrev) ? rtb_Switch1_l : rtDW->z_counterRawPrev;
    rtb_Sum2_h  = (rtDW->Switch2_e == 1) ? rtConstP.vec_hallToPos_Value[Sum]
                                         : (int8_T)(rtConstP.vec_hallToPos_Value[Sum] + 1);
    rtb_Merge_m = (int16_T)(((int16_T)((int16_T)((rtb_Merge_m << 14) /
      rtDW->z_counterRawPrev) * rtDW->Switch2_e) + (rtb_Sum2_h << 14)) >> 2);
  } else {
    rtb_Sum2_h  = (rtDW->Switch2_e == 1) ? rtConstP.vec_hallToPos_Value[Sum]
                                         : (int8_T)(rtConstP.vec_hallToPos_Value[Sum] + 1);
    rtb_Merge_m = (int16_T)(rtb_Sum2_h << 12);
  }
  if (rtb_Merge_m < 0) {
    rtb_Merge_m = 0;
  }
  rtb_Merge_m = (int16_T)((15 * rtb_Merge_m) >> 4);

  /* ==================== Forward Clarke & Park Transform ======================= */
  if (rtP->z_selPhaCurMeasABC == 0U) {
    /* Left motor: phases A, B */
    rtb_Gain3   = 18919 * rtb_Saturation;
    rtb_Sum1_jt = 18919 * rtb_Saturation1;
    rtb_Gain3   = (((rtb_Gain3 < 0 ? 32767 : 0) + rtb_Gain3) >> 15) +
                  (int16_T)(((rtb_Sum1_jt < 0 ? 16383 : 0) + rtb_Sum1_jt) >> 14);
    if (rtb_Gain3 > 32767) {
      rtb_Gain3 = 32767;
    } else if (rtb_Gain3 < -32768) {
      rtb_Gain3 = -32768;
    }
    rtb_Merge1 = (int16_T)rtb_Gain3;
  } else {
    /* Right motor: phases B, C */
    rtb_Gain3 = rtb_Saturation - rtb_Saturation1;
    if (rtb_Gain3 > 32767) {
      rtb_Gain3 = 32767;
    } else if (rtb_Gain3 < -32768) {
      rtb_Gain3 = -32768;
    }
    rtb_Gain3 *= 18919;
    rtb_Merge1 = (int16_T)(((rtb_Gain3 < 0 ? 32767 : 0) + rtb_Gain3) >> 15);

    rtb_Gain3 = -rtb_Saturation - rtb_Saturation1;
    if (rtb_Gain3 > 32767) {
      rtb_Gain3 = 32767;
    } else if (rtb_Gain3 < -32768) {
      rtb_Gain3 = -32768;
    }
    rtb_Saturation = (int16_T)rtb_Gain3;
  }

  /* sin / cos lookup (overridden with latched stationary angle while Vd phase lock is active) */
  rtb_a_elecAngle_XA_g = plook_u8s16_evencka(rtb_Merge_m, 0, 128U, 180U);
  rtDW->r_sin_M1 = rtConstP.r_sin_M1_Table[rtb_a_elecAngle_XA_g];
  rtDW->r_cos_M1 = rtConstP.r_cos_M1_Table[rtb_a_elecAngle_XA_g];

  if ((rtP->i_lockId > 0) && rtU->b_motEna) {
    if (!rtDW->lock_active) {
      int8_T sector = rtConstP.vec_hallToPos_Value[Sum];
      if (sector > 5) {
        sector = 5;
      } else if (sector < 0) {
        sector = 0;
      }
      uint8_T lock_idx  = (uint8_T)((uint8_T)sector * 30U);
      rtDW->lock_sin    = rtConstP.r_sin_M1_Table[lock_idx];
      rtDW->lock_cos    = rtConstP.r_cos_M1_Table[lock_idx];
      rtDW->lock_active = true;
      PI_clamp_fixdt_Reset(&rtDW->PI_speed);
      PI_clamp_fixdt_Reset(&rtDW->PI_id);
    }
    rtDW->r_sin_M1 = rtDW->lock_sin;
    rtDW->r_cos_M1 = rtDW->lock_cos;
  } else if (rtDW->lock_active) {
    rtDW->lock_active = false;
    rtDW->Switch1     = 0;
    rtDW->Merge       = 0;
    PI_clamp_fixdt_Reset(&rtDW->PI_speed);
    PI_clamp_fixdt_Reset(&rtDW->PI_id);
  }

  /* Park transform + dq current low-pass filtering when enabled */
  rtb_Sum2_h = rtDW->If2_ActiveSubsystem_a;
  UnitDelay3 = rtU->b_motEna ? 0 : -1;
  rtDW->If2_ActiveSubsystem_a = UnitDelay3;

  if ((rtb_Sum2_h != UnitDelay3) && (rtb_Sum2_h == 0)) {
    rtDW->DataTypeConversion[0] = 0;
    rtDW->DataTypeConversion[1] = 0;
  }

  if (UnitDelay3 == 0) {
    if (0 != rtb_Sum2_h) {
      Low_Pass_Filter_Reset(&rtDW->Low_Pass_Filter_m);
    }

    /* iq */
    rtb_Gain3 = (int16_T)((rtb_Merge1 * rtDW->r_cos_M1) >> 14) -
                (int16_T)((rtb_Saturation * rtDW->r_sin_M1) >> 14);
    if (rtb_Gain3 > 32767) {
      rtb_Gain3 = 32767;
    } else if (rtb_Gain3 < -32768) {
      rtb_Gain3 = -32768;
    }
    rtb_TmpSignalConversionAtLow_Pa[0] = (int16_T)rtb_Gain3;

    /* id */
    rtb_Gain3 = (int16_T)((rtb_Saturation * rtDW->r_cos_M1) >> 14) +
                (int16_T)((rtb_Merge1 * rtDW->r_sin_M1) >> 14);
    if (rtb_Gain3 > 32767) {
      rtb_Gain3 = 32767;
    } else if (rtb_Gain3 < -32768) {
      rtb_Gain3 = -32768;
    }
    rtb_TmpSignalConversionAtLow_Pa[1] = (int16_T)rtb_Gain3;

    Low_Pass_Filter(rtb_TmpSignalConversionAtLow_Pa, rtP->cf_currFilt,
                    rtDW->DataTypeConversion, &rtDW->Low_Pass_Filter_m);
  }

  /* ==================== 3-Slot Task Scheduler (5.33 kHz/slot) ================= */
  if (rtDW->UnitDelay2_DSTATE_c) {
    /* ---------- Slot 1: F02 Diagnostics & F03 Control Mode Manager ---------- */
    if (rtP->b_diagEna) {
      if ((rtDW->UnitDelay_DSTATE_e & 4U) != 0U) {
        rtb_RelationalOperator1_mv = true;
      } else {
        rtb_Saturation1 = (rtDW->UnitDelay4_DSTATE_eu < 0)
                          ? (int16_T)(-rtDW->UnitDelay4_DSTATE_eu)
                          : rtDW->UnitDelay4_DSTATE_eu;
        rtb_RelationalOperator1_mv = (rtU->b_motEna && (Abs5 < rtP->n_stdStillDet) &&
                                      (rtb_Saturation1 > rtP->r_errInpTgtThres));
      }

      rtb_a_elecAngle_XA_g = (uint8_T)(((uint32_T)((Sum == 7U) << 1) + (Sum == 0U)) +
                             ((uint32_T)rtb_RelationalOperator1_mv << 2));

      Debounce_Filter(rtb_a_elecAngle_XA_g != 0U, rtP->t_errQual, rtP->t_errDequal,
                      &rtDW->Merge_p, &rtDW->Debounce_Filter_k);
      either_edge(rtDW->Merge_p, &rtb_RelationalOperator1_mv, &rtDW->either_edge_i);

      rtY->z_errCode = rtb_RelationalOperator1_mv ? rtb_a_elecAngle_XA_g
                                                  : rtDW->UnitDelay_DSTATE_e;
      rtDW->UnitDelay_DSTATE_e = rtY->z_errCode;
    }

    /* Mode manager: OPEN_MODE (fault / disabled / timeout) vs SPD_MODE */
    rtb_RelationalOperator1_mv = (rtDW->Merge_p || (!rtU->b_motEna) ||
                                  (rtU->z_ctrlModReq == OPEN_MODE));
    if (rtb_RelationalOperator1_mv) {
      rtDW->z_ctrlMod = OPEN_MODE;
    } else if (rtU->z_ctrlModReq == SPD_MODE) {
      rtDW->z_ctrlMod = SPD_MODE;
    }

    /* Scale input target [-16000, 16000] -> speed target [-n_max, +n_max] */
    if (DataTypeConversion2 > 16000) {
      DataTypeConversion2 = 16000;
    } else if (DataTypeConversion2 < -16000) {
      DataTypeConversion2 = -16000;
    }

    if (rtU->z_ctrlModReq == SPD_MODE) {
      rtb_Saturation = (int16_T)(((uint16_T)((rtP->n_max << 5) / 125) * DataTypeConversion2) >> 12);
    } else {
      rtb_Saturation = 0;
    }

    /* OPEN_MODE voltage ramp-down vs direct speed target */
    rtb_Sum2_h = rtDW->If2_ActiveSubsystem_f;
    UnitDelay3 = (int8_T)(rtDW->z_ctrlMod != OPEN_MODE);
    rtDW->If2_ActiveSubsystem_f = UnitDelay3;

    if (UnitDelay3 == 0) {
      if (UnitDelay3 != rtb_Sum2_h) {
        rtDW->UnitDelay_DSTATE_b = true;
        rtDW->UnitDelay_DSTATE   = 0;
      }

      rtb_Gain3   = rtDW->UnitDelay4_DSTATE_eu << 12;
      rtb_Sum1_jt = (rtb_Gain3 & 134217728) != 0 ? rtb_Gain3 | -134217728 : rtb_Gain3 & 134217727;

      rtb_RelationalOperator1_mv = rtDW->UnitDelay_DSTATE_b;
      rtDW->UnitDelay_DSTATE_b   = false;

      rtb_Switch1 = rtb_RelationalOperator1_mv ? rtb_Sum1_jt : rtDW->UnitDelay_DSTATE;

      rtb_Gain3 = -rtb_Switch1;
      rtb_Sum1  = (rtb_Gain3 & 134217728) != 0 ? rtb_Gain3 | -134217728 : rtb_Gain3 & 134217727;

      if (rtb_Sum1 > rtP->dV_openRate) {
        rtb_Sum1 = rtP->dV_openRate;
      } else {
        rtb_Gain3 = -rtP->dV_openRate;
        rtb_Gain3 = (rtb_Gain3 & 134217728) != 0 ? rtb_Gain3 | -134217728 : rtb_Gain3 & 134217727;
        if (rtb_Sum1 < rtb_Gain3) {
          rtb_Sum1 = rtb_Gain3;
        }
      }

      rtb_Gain3   = rtb_Sum1 + rtb_Switch1;
      rtb_Switch1 = (rtb_Gain3 & 134217728) != 0 ? rtb_Gain3 | -134217728 : rtb_Gain3 & 134217727;

      rtDW->UnitDelay_DSTATE = rtb_RelationalOperator1_mv ? rtb_Sum1_jt : rtb_Switch1;
      rtDW->Merge1           = (int16_T)(rtb_Switch1 >> 12);
    } else {
      rtDW->Merge1 = rtb_Saturation;
    }
  } else if (rtDW->UnitDelay5_DSTATE_m) {
    /* ---------- Slot 2: Motor Voltage Circle & Speed-Mode iq Limit ---------- */
    rtDW->Vd_max1 = rtP->Vd_max;
    rtDW->Gain3   = (int16_T)(-rtDW->Vd_max1);

    rtb_Saturation1 = (rtDW->Switch1 < 0) ? (int16_T)(-rtDW->Switch1) : rtDW->Switch1;
    rtDW->Vq_max_M1 = rtP->Vq_max_M1[plook_u8s16_evencka(
      rtb_Saturation1, rtP->Vq_max_XA[0], (uint16_T)(rtP->Vq_max_XA[1] - rtP->Vq_max_XA[0]), 45U)];
    rtDW->Gain5     = (int16_T)(-rtDW->Vq_max_M1);

    if (rtDW->z_ctrlMod == SPD_MODE) {
      int16_T iq_max = rtP->i_max;
      int16_T iq_min = (int16_T)(-rtP->i_max);

      if (rtDW->DataTypeConversion[0] > iq_max) {
        rtb_Saturation1 = iq_max;
      } else if (rtDW->DataTypeConversion[0] < iq_min) {
        rtb_Saturation1 = iq_min;
      } else {
        rtb_Saturation1 = rtDW->DataTypeConversion[0];
      }

      rtDW->Divide1 = (int16_T)(rtb_Saturation1 - rtDW->DataTypeConversion[0]) * rtP->cf_iqKiLimProt;
    }
  } else if (rtDW->UnitDelay6_DSTATE) {
    /* ---------- Slot 3: FOC Speed PI (Vq) & d-Axis Current PI (Vd) ---------- */
    if (rtDW->lock_active) {
      /* Closed-loop d-axis holding current (id_ref = i_lockId -> Vd), Vq = 0 */
      int16_T id_ref = (rtP->i_lockId > rtP->i_max) ? rtP->i_max : rtP->i_lockId;
      int16_T vd_lim = (rtP->Vd_lockMax < rtP->Vd_max) ? rtP->Vd_lockMax : rtP->Vd_max;

      rtDW->SwitchCase_ActiveSubsystem = -1;
      rtDW->If1_ActiveSubsystem_a      = -1;
      rtDW->Merge                      = 0;

      rtb_Gain3 = id_ref - rtDW->DataTypeConversion[1];
      if (rtb_Gain3 > 32767) {
        rtb_Gain3 = 32767;
      } else if (rtb_Gain3 < -32768) {
        rtb_Gain3 = -32768;
      }

      PI_clamp_fixdt((int16_T)rtb_Gain3, rtP->cf_idKp, rtP->cf_idKi, 0,
                     vd_lim, (int16_T)(-vd_lim), 0, &rtDW->Switch1, &rtDW->PI_id);
    } else {
      rtb_Sum2_h = rtDW->SwitchCase_ActiveSubsystem;
      UnitDelay3 = (rtDW->z_ctrlMod == SPD_MODE) ? 1 : 0;
      rtDW->SwitchCase_ActiveSubsystem = UnitDelay3;

      if (UnitDelay3 == 1) {
        /* Speed Mode: closed-loop Speed PI -> Vq */
        if (UnitDelay3 != rtb_Sum2_h) {
          PI_clamp_fixdt_Reset(&rtDW->PI_speed);
        }

        rtb_Gain3 = rtDW->Merge1 - Switch2;
        if (rtb_Gain3 > 32767) {
          rtb_Gain3 = 32767;
        } else if (rtb_Gain3 < -32768) {
          rtb_Gain3 = -32768;
        }

        PI_clamp_fixdt((int16_T)rtb_Gain3, rtP->cf_nKp, rtP->cf_nKi,
                       (int32_T)rtDW->UnitDelay4_DSTATE_eu << 16,
                       rtDW->Vq_max_M1, rtDW->Gain5, rtDW->Divide1,
                       &rtDW->Merge, &rtDW->PI_speed);
      } else {
        /* Open Mode: pass ramp-down voltage directly to Vq */
        rtDW->Merge = rtDW->Merge1;
      }

      /* d-axis current PI (id_ref = 0 -> Vd), active when FOC angle is valid */
      rtb_Sum2_h = rtDW->If1_ActiveSubsystem_a;
      UnitDelay3 = rtb_LogicalOperator ? 0 : -1;
      rtDW->If1_ActiveSubsystem_a = UnitDelay3;

      if (UnitDelay3 == 0) {
        if (0 != rtb_Sum2_h) {
          PI_clamp_fixdt_Reset(&rtDW->PI_id);
        }

        rtb_Gain3 = -rtDW->DataTypeConversion[1];
        if (rtb_Gain3 > 32767) {
          rtb_Gain3 = 32767;
        } else if (rtb_Gain3 < -32768) {
          rtb_Gain3 = -32768;
        }

        PI_clamp_fixdt((int16_T)rtb_Gain3, rtP->cf_idKp, rtP->cf_idKi, 0,
                       rtDW->Vd_max1, rtDW->Gain3, 0, &rtDW->Switch1, &rtDW->PI_id);
      }
    }
  }

  /* Phase lock guard: keep Vq = 0 while locked */
  if (rtDW->lock_active) {
    rtDW->Merge = 0;
  }

  /* ==================== Inverse Park & SVPWM (Inverse Clarke) ================= */
  rtb_Saturation = rtDW->Merge;

  /* V_alpha */
  rtb_Gain3 = (int16_T)((rtDW->Switch1 * rtDW->r_cos_M1) >> 14) -
              (int16_T)((rtDW->Merge * rtDW->r_sin_M1) >> 14);
  if (rtb_Gain3 > 32767) {
    rtb_Gain3 = 32767;
  } else if (rtb_Gain3 < -32768) {
    rtb_Gain3 = -32768;
  }

  /* V_beta */
  rtb_Sum1_jt = (int16_T)((rtDW->Switch1 * rtDW->r_sin_M1) >> 14) +
                (int16_T)((rtDW->Merge * rtDW->r_cos_M1) >> 14);
  if (rtb_Sum1_jt > 32767) {
    rtb_Sum1_jt = 32767;
  } else if (rtb_Sum1_jt < -32768) {
    rtb_Sum1_jt = -32768;
  }

  /* Inverse Clarke -> Vb, Vc */
  rtb_Sum1_jt *= 14189;
  rtb_Sum1_jt = (((rtb_Sum1_jt < 0 ? 16383 : 0) + rtb_Sum1_jt) >> 14) -
                ((int16_T)(((int16_T)rtb_Gain3 < 0) + (int16_T)rtb_Gain3) >> 1);
  if (rtb_Sum1_jt > 32767) {
    rtb_Sum1_jt = 32767;
  } else if (rtb_Sum1_jt < -32768) {
    rtb_Sum1_jt = -32768;
  }

  rtb_Switch1 = -(int16_T)rtb_Gain3 - (int16_T)rtb_Sum1_jt;
  if (rtb_Switch1 > 32767) {
    rtb_Switch1 = 32767;
  } else if (rtb_Switch1 < -32768) {
    rtb_Switch1 = -32768;
  }

  /* Min/Max zero-sequence injection (SVPWM) */
  DataTypeConversion2 = (int16_T)rtb_Gain3;
  if ((int16_T)rtb_Sum1_jt < DataTypeConversion2) {
    DataTypeConversion2 = (int16_T)rtb_Sum1_jt;
  }
  if ((int16_T)rtb_Switch1 < DataTypeConversion2) {
    DataTypeConversion2 = (int16_T)rtb_Switch1;
  }

  rtb_Saturation1 = (int16_T)rtb_Gain3;
  if ((int16_T)rtb_Sum1_jt > rtb_Saturation1) {
    rtb_Saturation1 = (int16_T)rtb_Sum1_jt;
  }
  if ((int16_T)rtb_Switch1 > rtb_Saturation1) {
    rtb_Saturation1 = (int16_T)rtb_Switch1;
  }

  rtb_Sum1 = DataTypeConversion2 + rtb_Saturation1;
  if (rtb_Sum1 > 32767) {
    rtb_Sum1 = 32767;
  } else if (rtb_Sum1 < -32768) {
    rtb_Sum1 = -32768;
  }
  rtb_Merge1 = (int16_T)(rtb_Sum1 >> 1);

  /* Phase A */
  rtb_Gain3 = (int16_T)rtb_Gain3 - rtb_Merge1;
  if (rtb_Gain3 > 32767) {
    rtb_Gain3 = 32767;
  } else if (rtb_Gain3 < -32768) {
    rtb_Gain3 = -32768;
  }
  rtDW->Gain4_e[0] = (int16_T)((18919 * rtb_Gain3) >> 14);

  /* Phase B */
  rtb_Gain3 = (int16_T)rtb_Sum1_jt - rtb_Merge1;
  if (rtb_Gain3 > 32767) {
    rtb_Gain3 = 32767;
  } else if (rtb_Gain3 < -32768) {
    rtb_Gain3 = -32768;
  }
  rtDW->Gain4_e[1] = (int16_T)((18919 * rtb_Gain3) >> 14);

  /* Phase C */
  rtb_Gain3 = (int16_T)rtb_Switch1 - rtb_Merge1;
  if (rtb_Gain3 > 32767) {
    rtb_Gain3 = 32767;
  } else if (rtb_Gain3 < -32768) {
    rtb_Gain3 = -32768;
  }
  rtDW->Gain4_e[2] = (int16_T)((18919 * rtb_Gain3) >> 14);

  /* ==================== Output: FOC SVPWM vs Low-Speed 6-Step Fallback ======== */
  if (rtb_LogicalOperator || rtDW->lock_active) {
    DataTypeConversion2 = rtDW->Gain4_e[0];
    rtb_Saturation1     = rtDW->Gain4_e[1];
    rtb_Merge1          = rtDW->Gain4_e[2];
  } else {
    rtb_Sum2_h = rtConstP.vec_hallToPos_Value[Sum];
    if (rtb_Sum2_h > 5) {
      rtb_Sum2_h = 5;
    } else if (rtb_Sum2_h < 0) {
      rtb_Sum2_h = 0;
    }
    rtb_Sum1_jt         = rtb_Sum2_h * 3;
    DataTypeConversion2 = (int16_T)(rtb_Saturation * rtConstP.z_commutMap_M1_table[rtb_Sum1_jt]);
    rtb_Saturation1     = (int16_T)(rtb_Saturation * rtConstP.z_commutMap_M1_table[1 + rtb_Sum1_jt]);
    rtb_Merge1          = (int16_T)(rtb_Saturation * rtConstP.z_commutMap_M1_table[2 + rtb_Sum1_jt]);
  }

  /* ==================== Outputs & State Updates =============================== */
  rtY->DC_phaA     = (int16_T)(DataTypeConversion2 >> 4);
  rtY->DC_phaB     = (int16_T)(rtb_Saturation1 >> 4);
  rtY->DC_phaC     = (int16_T)(rtb_Merge1 >> 4);
  rtY->n_mot       = (int16_T)(Switch2 >> 4);
  rtY->a_elecAngle = (int16_T)(rtb_Merge_m >> 6);
  rtY->iq          = rtDW->DataTypeConversion[0];
  rtY->id          = rtDW->DataTypeConversion[1];

  rtDW->UnitDelay3_DSTATE_fy = rtU->b_hallA;
  rtDW->UnitDelay1_DSTATE    = rtU->b_hallB;
  rtDW->UnitDelay2_DSTATE_f  = rtU->b_hallC;
  rtDW->UnitDelay3_DSTATE    = rtb_Switch1_l;
  rtDW->UnitDelay4_DSTATE_e  = Abs5;
  rtDW->UnitDelay2_DSTATE_c  = rtDW->UnitDelay6_DSTATE;
  rtDW->UnitDelay5_DSTATE_m  = rtb_RelationalOperator4_d;
  rtDW->UnitDelay6_DSTATE    = rtb_UnitDelay5_e;
  rtDW->UnitDelay4_DSTATE_eu = rtb_Saturation;
}

/* =========================================================================
 * Model Initialize Function
 * ========================================================================= */
void BLDC_controller_initialize(RT_MODEL *const rtM)
{
  P  *rtP  = (P *)rtM->defaultParam;
  DW *rtDW = (DW *)rtM->dwork;

  rtDW->If2_ActiveSubsystem_a      = -1;
  rtDW->If2_ActiveSubsystem_f      = -1;
  rtDW->SwitchCase_ActiveSubsystem = -1;
  rtDW->If1_ActiveSubsystem_a      = -1;

  rtDW->z_ctrlMod           = OPEN_MODE;
  rtDW->UnitDelay3_DSTATE   = rtP->z_maxCntRst;
  rtDW->UnitDelay2_DSTATE_c = true;
  rtDW->z_counterRawPrev    = rtP->z_maxCntRst;
  rtDW->UnitDelay_DSTATE_b  = true;

  Counter_Init(&rtDW->Counter_e, rtP->z_maxCntRst);
  Debounce_Filter_Init(&rtDW->Debounce_Filter_k);

  rtDW->Vd_max1     = rtP->Vd_max;
  rtDW->Gain3       = (int16_T)(-rtP->Vd_max);
  rtDW->Vq_max_M1   = rtP->Vd_max;
  rtDW->Gain5       = (int16_T)(-rtP->Vd_max);
  rtDW->lock_sin    = 0;
  rtDW->lock_cos    = 0;
  rtDW->lock_active = false;

  PI_clamp_fixdt_Init(&rtDW->PI_speed);
  PI_clamp_fixdt_Init(&rtDW->PI_id);
}
