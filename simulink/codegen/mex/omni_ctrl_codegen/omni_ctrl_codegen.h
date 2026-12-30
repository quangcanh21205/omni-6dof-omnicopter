/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * omni_ctrl_codegen.h
 *
 * Code generation for function 'omni_ctrl_codegen'
 *
 */

#pragma once

/* Include files */
#include "rtwtypes.h"
#include "emlrt.h"
#include "mex.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Function Declarations */
emlrtCTX emlrtGetRootTLSGlobal(void);

void emlrtLockerFunction(EmlrtLockeeFunction aLockee, emlrtConstCTX aTLS,
                         void *aData);

void omni_ctrl_codegen(const emlrtStack *sp, const real_T p_ref[3],
                       const real_T v_ref[3], const real_T a_ref[3],
                       const real_T q_ref[4], const real_T w_ref[3],
                       const real_T xm[13], real_T F_b[3], real_T tau_b[3]);

void omni_ctrl_codegen_init(void);

/* End of code generation (omni_ctrl_codegen.h) */
