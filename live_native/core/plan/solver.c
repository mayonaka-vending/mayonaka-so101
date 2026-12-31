// Offline SO-101 twin only. Same operation order as Arm.kinematics and Link.ik.
#include "abi.h"
#include <math.h>
#include <string.h>

static void mul(const double *a, const double *b, double *r) {
    // CblasRowMajor, CblasNoTrans, CblasNoTrans
    scipy_cblas_dgemm64_(101, 111, 111, 3, 3, 3, 1., a, 3, b, 3, 0., r, 3);
}

static void offset(const double *R, const double *v, double *x) {
    double d[3];
    scipy_cblas_dgemv64_(101, 111, 3, 3, 1., R, 3, v, 1, 0., d, 1);
    for (int j=0; j<3; ++j) x[j] += d[j];
}

static void cross(const double *a, const double *b, double *r) {
    r[0] = a[1]*b[2] - a[2]*b[1];
    r[1] = a[2]*b[0] - a[0]*b[2];
    r[2] = a[0]*b[1] - a[1]*b[0];
}

void forward_with_axes(const double *model, const double *q, double *x, double *R, double *A, double *angular) {
    double frame[9]={1,0,0,0,1,0,0,0,1}, pivots[5][3], axes[5][3];
    x[0]=x[1]=x[2]=0.;
    for (int i=0; i<5; ++i, model+=12) {
        double fixed[9];
        offset(frame,model,x);
        mul(frame,model+3,fixed);
        for (int j=0; j<3; ++j) {
            pivots[i][j]=x[j];
            axes[i][j]=fixed[3*j+2];
        }
        // Rotation.from_euler("z", ...).as_matrix() uses the half angle.
        double s=sin(.5*q[i]), c=cos(.5*q[i]), a=c*c-s*s, b=2.*s*c;
        double rot[9]={a,-b,0,b,a,0,0,0,c*c+s*s};
        mul(fixed,rot,frame);
    }
    offset(frame,model,x);
    mul(frame,model+3,R);
    for (int i=0; i<5; ++i) {
        double d[3];
        for (int j=0; j<3; ++j) {
            d[j]=x[j]-pivots[i][j];
            A[6*i+j+3]=.1*axes[i][j];
            if (angular) angular[3*i+j]=axes[i][j];
        }
        cross(axes[i],d,A+6*i);
    }
}

void forward(const double *model, const double *q, double *x, double *R, double *A) {
    forward_with_axes(model, q, x, R, A, NULL);
}

static double clip(double x, double lo, double hi) {
    return x<lo ? lo : (x>hi ? hi : x);
}

int native_ik(const double *model, const double *target, const double *side,
              const double *down, const double *lo, const double *hi,
              double *q, int preview, double *trace) {
    double history[250][6], work[4096], A[30], rhs[6], sv[5];
    const BlasInt m=6,n=5,nrhs=1;
    const double rcond=.001;
    BlasInt rank, info, iwork[128], lwork=-1;
    scipy_dgelsd_64_(&m,&n,&nrhs,A,&m,rhs,&m,sv,&rcond,&rank,work,&lwork,iwork,&info);
    if (info || !(work[0]>=1 && work[0]<=4096) || iwork[0]>128) return -1;
    lwork=(BlasInt)work[0];
    for (int i=0; i<250; ++i) {
        if (preview) {
            for (int start=0; start<i; ++start)
                if (!memcmp(q,history[start],6*sizeof(double))) {
                    memcpy(q,history[start+(250-start)%(i-start)],6*sizeof(double));
                    return i;
                }
            memcpy(history[i],q,6*sizeof(double));
        }
        double x[3], R[9];
        forward(model,q,x,R,A);
        double axis[3]={R[2],R[5],R[8]}, w[3];
        cross(axis,down,w);
        double twist=R[0]*side[1]-R[3]*side[0];
        for (int j=0; j<3; ++j) {
            rhs[j]=target[j]-x[j];
            rhs[3+j]=.1*(w[j]+(j==2 ? 1. : 0.)*twist);
        }
        scipy_dgelsd_64_(&m,&n,&nrhs,A,&m,rhs,&m,sv,&rcond,&rank,work,&lwork,iwork,&info);
        if (info) return -2;
        for (int j=0; j<5; ++j) {
            if (!isfinite(rhs[j])) return -3;
            q[j]=clip(q[j]+clip(rhs[j],-.12,.12),lo[j],hi[j]);
        }
        if (trace) memcpy(trace+6*i,q,6*sizeof(double));
    }
    return 250;
}
