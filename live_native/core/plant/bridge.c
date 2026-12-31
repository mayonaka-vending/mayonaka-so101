#include "abi.h"
#include <mujoco/mujoco.h>

_Static_assert(sizeof(Batch) == 54 * sizeof(double), "wrong Batch size");
_Static_assert(sizeof(mjtNum) == sizeof(double) && sizeof(int) == 4, "wrong precision");

int plant_bind(Frame *f, const void *model, void *data, const int *ids) {
    const mjModel *m = model;
    mjData *d = data;
    if (mj_version() != mjVERSION_HEADER || !m || !d || m->nu != 6 || m->nout != 6)
        return -1;
    if (ids[6] < 0 || ids[6] >= m->nsite || ids[7] <= 0)
        return -2;
    for (int j = 0; j < 6; ++j) {
        if (ids[j] < 0 || ids[j] >= m->nq)
            return -3;
    }
    *f = (Frame){m, d, d->qpos, d->actuator_force, d->site_xpos + 3*ids[6]+2, d->ctrl};
    return 0;
}

int plant_step(const Frame *f) {
    const mjModel *m = f->model;
    mjData *d = f->data;
    mj_step(m, d);
    /* run_physics.contact_names for the only specialized mode ("empty"):
     * the monitored part id is -1. Visit all active pairs. A match would
     * contradict the fixture, and must never go silently unreported.
     * Object forces and the actual TC body are still read by the recorder. */
    for (int k = 0; k < d->ncon; ++k) {
        const mjContact *c = d->contact + k;
        if (c->efc_address < 0) continue;
        for (int i = 0; i < 2; ++i) {
            int g = c->geom[i];
            if (g < 0 || g >= m->ngeom || m->geom_bodyid[g] == -1) return -4;
        }
    }
    return d->ncon;
}
