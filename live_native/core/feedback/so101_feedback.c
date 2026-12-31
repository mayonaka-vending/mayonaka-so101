#include "so101_feedback.h"

static uint16_t little_word(const uint8_t *bytes)
{
    return (uint16_t)((uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8));
}

so101_result so101_decode(uint8_t requested_id, const uint8_t *bytes,
                          size_t count, so101_sample *out)
{
    if (out == NULL)
        return SO101_ARGUMENT;
    *out = (so101_sample){0};
    if (requested_id == 0 || requested_id > SO101_MOTORS || (bytes == NULL && count != 0))
        return SO101_ARGUMENT;
    if (count == 0)
        return SO101_EMPTY;
    if (count != SO101_STATE_BYTES)
        return SO101_SIZE;
    if (bytes[0] != 0xffU || bytes[1] != 0xffU)
        return SO101_HEADER;
    if (bytes[2] != requested_id)
        return SO101_ID;

    uint32_t sum = 0;
    for (size_t i = 2; i < count; ++i)
        sum += bytes[i];
    if ((sum & 255U) != 255U)
        return SO101_CHECKSUM;

    /* armio.sg uses sign and magnitude, not two's complement. Preserve the
     * original positive branch including any unexpected upper load bits. */
    const uint16_t load = little_word(bytes + 25);
    const uint16_t current = little_word(bytes + 34);
    out->motor_id = requested_id;
    out->status = bytes[4];
    out->on = bytes[5];
    out->position = little_word(bytes + 21);
    out->load = (load & 1024U) ? -(int32_t)(load & 1023U) : (int32_t)load;
    out->voltage_tenths = bytes[27];
    out->temperature_c = bytes[28];
    out->alarm = bytes[30];
    out->current_half_ma = (current & 32767U) * 13U;

    /* Match the existing acceptance rule and expose the length anomaly.
     * Never change, filter or clamp sensor values in the decoder. */
    return bytes[3] == 33U ? SO101_OK : SO101_LENGTH_FIELD;
}

int so101_summarize(const so101_sample *samples, size_t count, so101_summary *out)
{
    if (out == NULL)
        return 0;
    *out = (so101_summary){0};
    if (samples == NULL || count != SO101_MOTORS)
        return 0;
    so101_summary next = {0, UINT8_MAX, 0};
    for (size_t i = 0; i < SO101_MOTORS; ++i) {
        const so101_sample *s = samples + i;
        /* Six maximum currents sum to 2,555,826 half-mA units. */
        if (s->motor_id != i + 1U || s->current_half_ma > 32767U * 13U)
            return 0;
        next.total_half_ma += s->current_half_ma;
        if (s->voltage_tenths < next.min_voltage_tenths)
            next.min_voltage_tenths = s->voltage_tenths;
        if (s->temperature_c > next.max_temperature_c)
            next.max_temperature_c = s->temperature_c;
    }
    *out = next;
    return 1;
}
