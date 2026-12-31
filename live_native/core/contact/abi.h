#pragma once
/* tags by geometry: 1 monitored, 0 unmonitored, -1 unmonitored on base/world.
   A match requires a monitored geom and unmonitored, non-base/world counterpart.
   Output arrays each hold capacity elements, in original contact order. */
#ifdef __cplusplus
extern "C" {
#endif
int validate_contacts(const void *model, const void *data, int ngeom, int capacity);
const int *contact_geoms(const void *data, int k);
double contact_normal(const void *model, const void *data, int k);
int collect(const void *model, const void *data, const int *tags, int ngeom,
            int *labels, double *forces, int capacity);
#ifdef __cplusplus
}
#endif
