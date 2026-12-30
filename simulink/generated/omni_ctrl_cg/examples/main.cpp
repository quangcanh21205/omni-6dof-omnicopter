//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// main.cpp
//
// Code generation for function 'main'
//

/*************************************************************************/
/* This automatically generated example C++ main file shows how to call  */
/* entry-point functions that MATLAB Coder generated. You must customize */
/* this file for your application. Do not modify this file directly.     */
/* Instead, make a copy of this file, modify it, and integrate it into   */
/* your development environment.                                         */
/*                                                                       */
/* This file initializes entry-point function arguments to a default     */
/* size and value before calling the entry-point functions. It does      */
/* not store or use any values returned from the entry-point functions.  */
/* If necessary, it does pre-allocate memory for returned values.        */
/* You can use this file as a starting point for a main function that    */
/* you can deploy in your application.                                   */
/*                                                                       */
/* After you copy the file, and before you deploy it, you must make the  */
/* following changes:                                                    */
/* * For variable-size function arguments, change the example sizes to   */
/* the sizes that your application requires.                             */
/* * Change the example values of function arguments to the values that  */
/* your application requires.                                            */
/* * If the entry-point functions return values, store these values or   */
/* otherwise use them as required by your application.                   */
/*                                                                       */
/*************************************************************************/

// Include files
#include "main.h"
#include "omni_ctrl_codegen.h"
#include "omni_ctrl_codegen_initialize.h"
#include "omni_ctrl_codegen_terminate.h"
#include "rt_nonfinite.h"

// Function Declarations
static void argInit_13x1_real_T(double result[13]);

static void argInit_3x1_real_T(double result[3]);

static void argInit_4x1_real_T(double result[4]);

static double argInit_real_T();

// Function Definitions
static void argInit_13x1_real_T(double result[13])
{
  // Loop over the array to initialize each element.
  for (int idx0{0}; idx0 < 13; idx0++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    result[idx0] = argInit_real_T();
  }
}

static void argInit_3x1_real_T(double result[3])
{
  // Loop over the array to initialize each element.
  for (int idx0{0}; idx0 < 3; idx0++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    result[idx0] = argInit_real_T();
  }
}

static void argInit_4x1_real_T(double result[4])
{
  // Loop over the array to initialize each element.
  for (int idx0{0}; idx0 < 4; idx0++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    result[idx0] = argInit_real_T();
  }
}

static double argInit_real_T()
{
  return 0.0;
}

int main(int, char **)
{
  // Initialize the application.
  // You do not need to do this more than one time.
  omni_ctrl_codegen_initialize();
  // Invoke the entry-point functions.
  // You can call entry-point functions multiple times.
  main_omni_ctrl_codegen();
  // Terminate the application.
  // You do not need to do this more than one time.
  omni_ctrl_codegen_terminate();
  return 0;
}

void main_omni_ctrl_codegen()
{
  double dv1[13];
  double dv[4];
  double F_b[3];
  double p_ref_tmp[3];
  double tau_b[3];
  // Initialize function 'omni_ctrl_codegen' input arguments.
  // Initialize function input argument 'p_ref'.
  argInit_3x1_real_T(p_ref_tmp);
  // Initialize function input argument 'v_ref'.
  // Initialize function input argument 'a_ref'.
  // Initialize function input argument 'q_ref'.
  // Initialize function input argument 'w_ref'.
  // Initialize function input argument 'xm'.
  // Call the entry-point 'omni_ctrl_codegen'.
  argInit_4x1_real_T(dv);
  argInit_13x1_real_T(dv1);
  omni_ctrl_codegen(p_ref_tmp, p_ref_tmp, p_ref_tmp, dv, p_ref_tmp, dv1, F_b,
                    tau_b);
}

// End of code generation (main.cpp)
