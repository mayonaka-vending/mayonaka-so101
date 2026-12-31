#ifndef SO101_PACKETS_H
#define SO101_PACKETS_H

#include "so101_feedback.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    SO101_SPEED = 120,
    SO101_FASTCAP = 1600,
    SO101_CHECKS = 3 + 3 * SO101_MOTORS,
    SO101_PACKET_CAP = 9
};

typedef struct {
    const char *name;
    int low, high, offset, limit, air_limit;
} so101_motor;
extern const so101_motor so101_profile[SO101_MOTORS];

typedef struct {
    uint8_t bytes[SO101_PACKET_CAP];
    size_t size;  /* Zero for a rejected request. */
} so101_frame;

so101_frame so101_read_frame(int id, int address, int count);
so101_frame so101_write_frame(int id, int address, int value, int air);
/* Isolated speed-test ladder values, never used for normal movement. */
so101_frame so101_ladder_frame(int id, int address, int value);
int so101_valid_reply(const uint8_t *bytes, size_t size, int id, int expected);

/* Advance the checks in their original insertion order and stop at the
 * first third consecutive strike. Returns the check index, or -1. */
int so101_monitor(const so101_sample *samples, const so101_summary *summary,
                  const double *sent, const double *lag, const double *trail,
                  int *strikes, int *populated);

#ifdef __cplusplus
}
#endif
#endif
