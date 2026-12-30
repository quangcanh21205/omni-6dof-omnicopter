//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// sign.cpp
//
// Code generation for function 'sign'
//

// Include files
#include "sign.h"
#include "rt_nonfinite.h"
#include <cmath>

// Function Definitions
namespace coder {
void b_sign(double x[3])
{
  if (std::isnan(x[0])) {
    x[0] = rtNaN;
  } else if (x[0] < 0.0) {
    x[0] = -1.0;
  } else {
    x[0] = (x[0] > 0.0);
  }
  if (std::isnan(x[1])) {
    x[1] = rtNaN;
  } else if (x[1] < 0.0) {
    x[1] = -1.0;
  } else {
    x[1] = (x[1] > 0.0);
  }
  if (std::isnan(x[2])) {
    x[2] = rtNaN;
  } else if (x[2] < 0.0) {
    x[2] = -1.0;
  } else {
    x[2] = (x[2] > 0.0);
  }
}

} // namespace coder

// End of code generation (sign.cpp)
