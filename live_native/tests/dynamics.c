/* Exercise the stock discrete drive law and contact classifier with known
 * feedback. The functions below supply a test double for the physics engine. */
#include "plant/abi.h"
#include "contact/abi.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>

typedef struct {
    double q[6], force[6], ctrl[6], height;
    int steps;
} Fixture;

int plant_bind(Frame *f, const void *model, void *data, const int *ids) {
    Fixture *p = data;
    if (!p || ids[7] < 1) return -1;
    *f = (Frame){model, data, p->q, p->force, &p->height, p->ctrl};
    return 0;
}

int plant_step(const Frame *f) {
    Fixture *p = f->data;
    p->steps++;
    p->height = 1.0 / p->steps;
    for (int j = 0; j < 6; ++j) p->force[j] = p->ctrl[j];
    return 1;
}

static const int pairs[][2] = {{1, 0}, {0, 2}, {1, 2}, {3, 2}};
int validate_contacts(const void *m, const void *d, int n, int capacity) {
    (void)m;
    (void)d;
    return capacity >= 4 ? 4 : -1;
}
const int *contact_geoms(const void *d, int k) {
    return pairs[k];
}
double contact_normal(const void *m, const void *d, int k) {
    return k + 0.5;
}

int main(void) {
    Fixture plant = {0};
    Batch b = {.dt = 0.01, .quantum = 1, .stall = 1, .zmin = 2,
               .req = {0, 1, -1, 2, -2, 80},
               .slope = {.1, .1, .1, .1, .1, .1}, .p = {1, 1, 1, 1, 1, 1}};
    int ids[] = {0, 1, 2, 3, 4, 5, 0, 2};
    assert(plant_advance(NULL, NULL, &b, ids) == -1);
    assert(plant_advance(NULL, &plant, &b, ids) == 0);
    assert(plant.steps == 2 && b.contacts == 2 && b.zmin == 0.5);
    assert(b.force[0] == 0 && b.force[1] == 0 && b.force[2] == 0);
    assert(fabs(b.force[3] - 0.2) < 1e-12 && b.force[4] == -b.force[3]);
    assert(b.force[5] == 1 && b.peak == 1);
    b.ig[5] = 0.01;
    assert(plant_advance(NULL, &plant, &b, ids) == 0);
    assert(b.integral[5] == 0);  /* no wind-up while saturated */

    const int tags[] = {0, 1, 1, -1};
    int labels[4] = {0};
    double forces[4] = {0};
    assert(collect(NULL, NULL, tags, 4, labels, forces, 3) == -1);
    assert(collect(NULL, NULL, tags, 3, labels, forces, 4) == -2);
    assert(collect(NULL, NULL, tags, 4, labels, forces, 4) == 2);
    assert(labels[0] == 1 && labels[1] == 2);
    assert(forces[0] == 0.5 && forces[1] == 1.5);
    return 0;
}
