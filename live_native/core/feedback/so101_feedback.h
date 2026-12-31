#ifndef SO101_FEEDBACK_H
#define SO101_FEEDBACK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { SO101_MOTORS = 6, SO101_STATE_BYTES = 37 };

/* Register 40, 31-byte read. Diagnostic compatibility with armio.py.
 * Only OK and LENGTH_FIELD contain a sample. This is not a motion permit. */
typedef enum {
    SO101_OK,
    SO101_LENGTH_FIELD,
    SO101_EMPTY,
    SO101_SIZE,
    SO101_HEADER,
    SO101_ID,
    SO101_CHECKSUM,
    SO101_ARGUMENT
} so101_result;

typedef struct {
    int32_t load;
    uint32_t current_half_ma; /* one unit is 0.5 mA */
    uint16_t position;
    uint8_t motor_id;         /* 1..6, zero on failure */
    uint8_t status;
    uint8_t alarm;
    uint8_t on;
    uint8_t voltage_tenths;
    uint8_t temperature_c;
} so101_sample;

typedef struct {
    uint32_t total_half_ma;
    uint8_t min_voltage_tenths;
    uint8_t max_temperature_c;
} so101_summary;

/* Caller owns all memory. Non-null input spans must be readable for their stated
 * size. Supply a separate writable output object. No pointers are retained.
 * An empty span may have a null data pointer. Other null arguments are invalid.
 * Output is reset on every failure. Keep the original reply for diagnostics. */
so101_result so101_decode(uint8_t requested_id, const uint8_t *bytes,
                          size_t count, so101_sample *out);

/* Supply only fresh samples from one poll, in motor order. The caller handles
 * poll boundaries and retries. Return 1 for a complete poll, otherwise 0.
 * A summary is diagnostic data and never decides whether to continue motion. */
int so101_summarize(const so101_sample *samples, size_t count, so101_summary *out);

#ifdef __cplusplus
}
#endif
#endif
