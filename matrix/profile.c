/* Virtual motor register bounds and boot values for frozen simulation cases.
 * Never install these constants on a device. No transport is built here. */
#include "control/packets.h"
#ifdef SO101_ENABLE_HARDWARE
#error "Simulation fixture only"
#endif
const so101_motor so101_profile[SO101_MOTORS] = {
    {"shoulder_pan",   795, 3424, -1841, 250, 450},
    {"shoulder_lift",  876, 3240,  -882, 400, 500},
    {"elbow_flex",     824, 3008,  1456, 400, 600},
    {"wrist_flex",     948, 3244, -1976, 300, 500},
    {"wrist_roll",       0, 4094, -1934, 250, 450},
    {"gripper",       2048, 2290,  1932, 150, 150},
};
