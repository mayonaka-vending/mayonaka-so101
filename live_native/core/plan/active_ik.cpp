#include <algorithm>
#include <cmath>
#include <cstring>

struct Geometry {            // from the arm's own drawing, in metres
    double offset[5][3], fixed[5][9], tip_offset[3], tip_fixed[9];
};

static void mul(const double* a, const double* b, double* o) {
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) o[3*i+j] = a[3*i]*b[j] + a[3*i+1]*b[3+j] + a[3*i+2]*b[6+j];
}
static void cross(const double* a, const double* b, double* o) {
    o[0] = a[1]*b[2]-a[2]*b[1]; o[1] = a[2]*b[0]-a[0]*b[2]; o[2] = a[0]*b[1]-a[1]*b[0];
}

static void hand(const Geometry& g, const double* q, double* p, double* R, double J[6][5]) {
    double A[9] = {1,0,0, 0,1,0, 0,0,1}, B[9], pivot[5][3], axis[5][3];
    p[0] = p[1] = p[2] = 0;
    for (int k = 0; k < 5; ++k) {
        for (int i = 0; i < 3; ++i) p[i] += A[3*i]*g.offset[k][0] + A[3*i+1]*g.offset[k][1] + A[3*i+2]*g.offset[k][2];
        mul(A, g.fixed[k], B);
        for (int i = 0; i < 3; ++i) { pivot[k][i] = p[i]; axis[k][i] = B[3*i+2]; }
        const double c = std::cos(q[k]), s = std::sin(q[k]), turn[9] = {c,-s,0, s,c,0, 0,0,1};
        mul(B, turn, A);
    }
    for (int i = 0; i < 3; ++i) p[i] += A[3*i]*g.tip_offset[0] + A[3*i+1]*g.tip_offset[1] + A[3*i+2]*g.tip_offset[2];
    for (int k = 0; k < 5; ++k) {
        const double d[3] = {p[0]-pivot[k][0], p[1]-pivot[k][1], p[2]-pivot[k][2]}; double v[3]; cross(axis[k], d, v);
        for (int i = 0; i < 3; ++i) { J[i][k] = v[i]; J[3+i][k] = axis[k][i]; }
    }
    mul(A, g.tip_fixed, R);
}

// smallest least-squares step, directions weaker than rcond times the strongest are left out (as numpy.linalg.lstsq does). One-sided Jacobi
static void lstsq(double A[6][5], const double* b, double rcond, double* x) {
    double V[5][5] = {}; for (int i = 0; i < 5; ++i) V[i][i] = 1;
    for (int sweep = 0; sweep < 40; ++sweep) {
        double worst = 0;
        for (int i = 0; i < 4; ++i) for (int j = i+1; j < 5; ++j) {
            double a = 0, c = 0, d = 0; for (int r = 0; r < 6; ++r) { a += A[r][i]*A[r][i]; c += A[r][j]*A[r][j]; d += A[r][i]*A[r][j]; }
            if (d == 0 || a == 0 || c == 0) continue;
            worst = std::max(worst, std::fabs(d)/std::sqrt(a*c)); if (std::fabs(d) <= 1e-16*std::sqrt(a*c)) continue;
            const double z = (c-a)/(2*d), t = (z >= 0 ? 1. : -1.)/(std::fabs(z)+std::sqrt(1+z*z)), cs = 1/std::sqrt(1+t*t), sn = cs*t;
            for (int r = 0; r < 6; ++r) { const double u = A[r][i], w = A[r][j]; A[r][i] = cs*u-sn*w; A[r][j] = sn*u+cs*w; }
            for (int r = 0; r < 5; ++r) { const double u = V[r][i], w = V[r][j]; V[r][i] = cs*u-sn*w; V[r][j] = sn*u+cs*w; }
        }
        if (worst < 1e-15) break;
    }
    double s2[5], top = 0; for (int k = 0; k < 5; ++k) { s2[k] = 0; for (int r = 0; r < 6; ++r) s2[k] += A[r][k]*A[r][k]; top = std::max(top, s2[k]); }
    for (int i = 0; i < 5; ++i) x[i] = 0;
    for (int k = 0; k < 5; ++k) {
        if (std::sqrt(s2[k]) <= rcond*std::sqrt(top)) continue;
        double d = 0; for (int r = 0; r < 6; ++r) d += A[r][k]*b[r];
        for (int i = 0; i < 5; ++i) x[i] += V[i][k]*d/s2[k];
    }
}

// q: six joint angles, start in, answer out. P: goal in metres. D: where the hand points. side: along the fingers. out: p, R of the answer
extern "C" void arm_ik(const Geometry* g, double* q, const double* P, const double* D, const double* side, const double* lo, const double* hi, int rounds, double* p, double* R) {
    double J[6][5], A[6][5], b[6], step[5];
    for (int n = 0; n < rounds; ++n) {
        hand(*g, q, p, R, J);
        const double z[3] = {R[2], R[5], R[8]}, x[3] = {R[0], R[3], R[6]}; double w[3], v[3];
        cross(z, D, w); cross(x, side, v); w[2] += v[2];
        for (int i = 0; i < 3; ++i) { b[i] = P[i]-p[i]; b[3+i] = .1*w[i]; }
        for (int i = 0; i < 3; ++i) for (int k = 0; k < 5; ++k) { A[i][k] = J[i][k]; A[3+i][k] = .1*J[3+i][k]; }
        lstsq(A, b, 1e-3, step);
        double old[5]; std::memcpy(old, q, sizeof old);
        for (int k = 0; k < 5; ++k) q[k] = std::min(std::max(q[k]+std::min(std::max(step[k], -.12), .12), lo[k]), hi[k]);
        if (!std::memcmp(old, q, sizeof old)) break;      // stands still to the last digit: more rounds change nothing
    }
    hand(*g, q, p, R, J);
}

// The sorter used this Jacobi solver in its compiled motion planner. Using
// the reference LAPACK solver here can change ceil(distance / step) by one.
extern "C" void current_arm_ik(const double* model,double* q,const double* p,
                                const double* down,const double* side,
                                const double* lo,const double* hi,double* end,double* R) {
    static_assert(sizeof(Geometry)==72*sizeof(double));
    Geometry g;
    for(int i=0;i<5;++i) {
        std::copy_n(model+12*i,3,g.offset[i]);
        std::copy_n(model+12*i+3,9,g.fixed[i]);
    }
    std::copy_n(model+60,3,g.tip_offset);
    std::copy_n(model+63,9,g.tip_fixed);
    arm_ik(&g,q,p,down,side,lo,hi,250,end,R);
}
