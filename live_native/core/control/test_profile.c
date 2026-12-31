/* Artificial register ranges for offline loopback only. Never use on a device. */
#include "packets.h"

#ifdef SO101_ENABLE_HARDWARE
#error "Test fixture cannot be used with a device adapter"
#endif

const so101_motor so101_profile[SO101_MOTORS] = {
    {"shoulder_pan",   900, 3300, 0, 200, 300},
    {"shoulder_lift",  900, 3100, 0, 200, 300},
    {"elbow_flex",     900, 3000, 0, 200, 300},
    {"wrist_flex",    1000, 3200, 0, 200, 300},
    {"wrist_roll",     100, 4000, 0, 200, 300},
    {"gripper",       2100, 2200, 0, 100, 100},
};
