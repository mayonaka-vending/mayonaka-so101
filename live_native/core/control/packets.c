#include "packets.h"

#include <math.h>

static so101_frame request(int id, int op, int address, int value, int width)
{
    so101_frame frame = {{0xff, 0xff, (uint8_t)id, (uint8_t)(width + 3),
                          (uint8_t)op, (uint8_t)address, (uint8_t)value}, 0};
    if (width == 2)
        frame.bytes[7] = (uint8_t)(value >> 8);
    frame.size = 7U + (size_t)width;
    unsigned sum = 0;
    for (size_t i = 2; i + 1 < frame.size; ++i)
        sum += frame.bytes[i];
    frame.bytes[frame.size - 1] = (uint8_t)~sum;
    return frame;
}

so101_frame so101_read_frame(int id, int address, int count)
{
    if (id < 1 || id > SO101_MOTORS || address < 0 || address > 71 ||
        count < 0 || count > 71 - address)
        return (so101_frame){0};
    return request(id, 2, address, count, 1);
}

so101_frame so101_write_frame(int id, int address, int value, int air)
{
    if (id < 1 || id > SO101_MOTORS)
        return (so101_frame){0};
    const so101_motor *m = &so101_profile[id - 1];
    /* Flight raises only the five named power settings. It never changes
     * a shared limit or widens the normal write path. */
    if (air && (address != 48 || id == 6 || value != m->air_limit))
        return (so101_frame){0};
    const int allowed =
        (address == 40 && (value == 0 || value == 1)) ||
        (address == 42 && value >= m->low && value <= m->high) ||
        (address == 46 && value > 0 && value <= SO101_FASTCAP) ||
        (address == 48 && value >= 0 && value <= (air ? m->air_limit : m->limit));
    if (!allowed)
        return (so101_frame){0};
    return request(id, 3, address, value, address == 40 ? 1 : 2);
}

so101_frame so101_ladder_frame(int id, int address, int value)
{
    if (id < 1 || id > 5)
        return (so101_frame){0};
    if ((address == 46 && value == 3400) ||
        (address == 48 && (value == 450 || value == 600 || value == 800 || value == 1000)))
        return request(id, 3, address, value, 2);
    return (so101_frame){0};
}

int so101_valid_reply(const uint8_t *bytes, size_t size, int id, int expected)
{
    if (!bytes || id < 1 || id > SO101_MOTORS || expected < 6 ||
        size != (size_t)expected || bytes[0] != 0xff || bytes[1] != 0xff ||
        bytes[2] != id)
        return 0;
    /* As in Servos.ask, byte 3 is included in the checksum but does not
     * veto a correctly sized reply by itself. */
    unsigned sum = 0;
    for (size_t i = 2; i < size; ++i)
        sum += bytes[i];
    return (sum & 255U) == 255U;
}

int so101_monitor(const so101_sample *samples, const so101_summary *summary,
                  const double *sent, const double *lag, const double *trail,
                  int *strikes, int *populated)
{
    int bad[SO101_CHECKS] = {summary->total_half_ma > 2400U,
                            summary->max_temperature_c > 50,
                            summary->min_voltage_tenths < 108};
    for (int j = 0; j < SO101_MOTORS; ++j) {
        const so101_sample *s = samples + j;
        const double margin = j == 5 ? 30. : 75. + trail[j];
        bad[3 + 3 * j] = s->on != 1;
        bad[4 + 3 * j] = s->status || s->alarm;
        bad[5 + 3 * j] = fabs(sent[j] - s->position) > margin || fabs(lag[j]) > margin;
    }
    for (int i = 0; i < SO101_CHECKS; ++i) {
        if (*populated <= i)
            *populated = i + 1;
        strikes[i] = bad[i] ? strikes[i] + 1 : 0;
        if (strikes[i] >= 3)
            return i;
    }
    return -1;
}
