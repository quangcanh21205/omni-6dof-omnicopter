/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * omni_ctrl_codegen_initialize.c
 *
 * Code generation for function 'omni_ctrl_codegen_initialize'
 *
 */

/* Include files */
#include "omni_ctrl_codegen_initialize.h"
#include "_coder_omni_ctrl_codegen_mex.h"
#include "omni_ctrl_codegen.h"
#include "omni_ctrl_codegen_data.h"
#include "rt_nonfinite.h"

/* Function Declarations */
static void omni_ctrl_codegen_once(void);

/* Function Definitions */
static void omni_ctrl_codegen_once(void)
{
  mex_InitInfAndNan();
  omni_ctrl_codegen_init();
}

void omni_ctrl_codegen_initialize(void)
{
  static const volatile char_T *emlrtBreakCheckR2012bFlagVar = NULL;
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtBreakCheckR2012bFlagVar = emlrtGetBreakCheckFlagAddressR2022b(&st);
  emlrtClearAllocCountR2012b(&st, false, 0U, NULL);
  emlrtEnterRtStackR2012b(&st);
  if (emlrtFirstTimeR2012b(emlrtRootTLSGlobal)) {
    omni_ctrl_codegen_once();
  }
}

/* End of code generation (omni_ctrl_codegen_initialize.c) */
