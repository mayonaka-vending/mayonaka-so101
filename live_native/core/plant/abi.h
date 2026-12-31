#pragma once

/* The Python side fills a contiguous 9 x 6 float64 buffer per Sim.
 * IDs are six qpos addresses, TCP site id and substeps in this call.
 * The bridge is the sole translation unit that needs MuJoCo's struct layouts. */
typedef struct {
    double req[6], cal[6], ig[6], p[6], step[6], slope[6];
    double integral[6], force[6];
    double dt, quantum, stall, peak, zmin, contacts;
} Batch;

typedef struct {
    const void *model;
    void *data;
    const double *qpos, *force, *height;
    double *ctrl;
} Frame;

#ifdef __cplusplus
extern "C" {
#endif
int plant_bind(Frame *f, const void *model, void *data, const int *ids);
int plant_step(const Frame *f);
int plant_advance(const void *model, void *data, Batch *b, const int *ids);
#ifdef __cplusplus
}
#endif
