//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// _coder_omni_ctrl_codegen_api.h
//
// Code generation for function 'omni_ctrl_codegen'
//

#ifndef _CODER_OMNI_CTRL_CODEGEN_API_H
#define _CODER_OMNI_CTRL_CODEGEN_API_H

// Include files
#include "emlrt.h"
#include "mex.h"
#include "tmwtypes.h"
#include <algorithm>
#include <cstring>

// Variable Declarations
extern emlrtCTX emlrtRootTLSGlobal;
extern emlrtContext emlrtContextGlobal;

// Function Declarations
void omni_ctrl_codegen(real_T p_ref[3], real_T v_ref[3], real_T a_ref[3],
                       real_T q_ref[4], real_T w_ref[3], real_T xm[13],
                       real_T F_b[3], real_T tau_b[3]);

void omni_ctrl_codegen_api(const mxArray *const prhs[6], int32_T nlhs,
                           const mxArray *plhs[2]);

void omni_ctrl_codegen_atexit();

void omni_ctrl_codegen_initialize();

void omni_ctrl_codegen_terminate();

void omni_ctrl_codegen_xil_shutdown();

void omni_ctrl_codegen_xil_terminate();

#endif
// End of code generation (_coder_omni_ctrl_codegen_api.h)
