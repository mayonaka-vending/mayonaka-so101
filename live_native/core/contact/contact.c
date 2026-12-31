#include "abi.h"

int collect(const void *m, const void *d, const int *tags, int ngeom,
            int *labels, double *forces, int capacity) {
    int n = validate_contacts(m, d, ngeom, capacity);
    if (n < 0) return n;
    int used = 0;
    for (int k = 0; k < n; ++k) {
        const int *g = contact_geoms(d, k);
        int a = g[0], b = g[1];
        if (a < 0 || a >= ngeom || b < 0 || b >= ngeom) return -2;
        if (tags[a] == 1 && tags[b] == 0) labels[used] = a;
        else if (tags[b] == 1 && tags[a] == 0) labels[used] = b;
        else continue;
        forces[used++] = contact_normal(m, d, k);
    }
    return used;
}
