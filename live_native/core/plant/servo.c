#include "abi.h"
#include <math.h>

static double clip(double v, double limit) {
    return v < -limit ? -limit : v > limit ? limit : v;
}

int plant_advance(const void *model, void *data, Batch *b, const int *ids) {
    Frame f;
    int rc = plant_bind(&f, model, data, ids);
    if (rc) return rc;
    int integrate = 0;
    for (int j = 0; j < 6; ++j) {
        integrate |= b->ig[j] != 0;
        b->force[j] = 0.0;
    }
    b->contacts = 0;
    for (int k = 0; k < ids[7]; ++k) {
        for (int j = 0; j < 6; ++j) {
            const double angle = f.qpos[ids[j]] + b->cal[j];
            if (integrate) {
                const double err = b->req[j] - angle, last = f.force[j];
                const double inc = b->ig[j] * err * b->dt;
                const int saturated = fabs(last) > 0.9799 && err * last > 0.0;
                b->integral[j] = clip(b->integral[j] + (saturated ? 0.0 : inc), 0.01);
            }
            f.ctrl[j] = b->req[j] + b->integral[j] - b->cal[j];
            const double e = nearbyint((b->req[j] + 0.0 + b->integral[j] - angle) / b->quantum);
            const double drive = fabs(e) > 1.0
                ? copysign(1.0, e) * (b->step[j] + b->slope[j] * b->p[j] * fabs(e)) : 0.0;
            f.ctrl[j] = b->stall * clip(drive, 1.0);
        }
        int n = plant_step(&f);
        if (n < 0) return n;
        b->contacts += n;
        double peak = 0;
        for (int j = 0; j < 6; ++j) {
            b->force[j] += f.force[j];
            double a = fabs(f.force[j]);
            if (a > peak || isnan(a)) peak = a;
        }
        if (peak > b->peak) b->peak = peak;
        if (*f.height < b->zmin) b->zmin = *f.height;
    }
    for (int j = 0; j < 6; ++j)
        b->force[j] /= ids[7];
    return 0;
}
