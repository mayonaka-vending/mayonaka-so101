#ifndef SO101_SIM_IK_H
#define SO101_SIM_IK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
// NumPy's bundled ILP64 OpenBLAS, already loaded in the test interpreter.
typedef int64_t BlasInt;
void scipy_cblas_dgemv64_(int, int, BlasInt, BlasInt, double, const double *,
                         BlasInt, const double *, BlasInt, double, double *, BlasInt);
void scipy_cblas_dgemm64_(int, int, int, BlasInt, BlasInt, BlasInt, double,
                         const double *, BlasInt, const double *, BlasInt,
                         double, double *, BlasInt);
void scipy_dgelsd_64_(const BlasInt *, const BlasInt *, const BlasInt *, double *,
                      const BlasInt *, double *, const BlasInt *, double *,
                      const double *, BlasInt *, double *, const BlasInt *, BlasInt *, BlasInt *);
// model has six row-major (offset[3], rotation[9]) pairs. All numbers are f64.
// A is the weighted 6x5 Jacobian in Fortran layout, x and R in C layout.
void forward(const double *model, const double *q, double *x, double *R, double *A);
void forward_with_axes(const double *model, const double *q, double *x, double *R, double *A, double *angular);
// q[6] is in/out. If supplied, trace[250][6] records every actual update.
// Returns number of updates, or a negative error for Python to retry from q0.
int native_ik(const double *model, const double *target, const double *side,
              const double *down, const double *lo, const double *hi,
              double *q, int preview, double *trace);
#ifdef __cplusplus
}
#endif
#endif
