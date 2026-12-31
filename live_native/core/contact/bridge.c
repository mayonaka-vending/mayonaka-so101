#include "abi.h"
#include <mujoco/mujoco.h>
_Static_assert(sizeof(mjtNum) == sizeof(double) && sizeof(int) == 4, "wrong ABI");

int validate_contacts(const void *model, const void *data, int ngeom, int capacity) {
    const mjModel *m = model;
    const mjData *d = data;
    if (!m || !d || mj_version() != mjVERSION_HEADER || m->ngeom != ngeom ||
        d->ncon < 0 || d->ncon > capacity) return -1;
    return d->ncon;
}

const int *contact_geoms(const void *data, int k) {
    return ((const mjData *)data)->contact[k].geom;
}

double contact_normal(const void *model, const void *data, int k) {
    mjtNum f[6] = {0};
    mj_contactForce(model, data, k, f);
    return f[0];
}
