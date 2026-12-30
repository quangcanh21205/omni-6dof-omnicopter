//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// omni_ctrl_codegen.h
//
// Code generation for function 'omni_ctrl_codegen'
//

#ifndef OMNI_CTRL_CODEGEN_H
#define OMNI_CTRL_CODEGEN_H

// Include files
#include "rtwtypes.h"
#include <cstddef>
#include <cstdlib>

// Function Declarations
extern void omni_ctrl_codegen(const double p_ref[3], const double v_ref[3],
                              const double a_ref[3], const double q_ref[4],
                              const double w_ref[3], const double xm[13],
                              double F_b[3], double tau_b[3]);

void omni_ctrl_codegen_init();

#endif
// End of code generation (omni_ctrl_codegen.h)
