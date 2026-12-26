#ifndef C10B_SERIAL_GUARD_H
#define C10B_SERIAL_GUARD_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Only for Normal / ROS / Ackermann. Zero-initialize before enabling IRQs.
 * Serialize both calls (including publishing or clearing the command).
 * All time units below are control timer updates, not serial bytes. */
enum { GUARD_EXPIRY = 36, GUARD_OFF_COUNT = 10, GUARD_ZERO_SPACING = 5, GUARD_ZERO_COUNT = 3 };
typedef struct {
    uint8_t state;
    uint8_t age;
    uint8_t zeros;
} serial_guard;

/* Only a true return allows the decoded command to replace the target. */
bool serial_guard_receive(serial_guard *guard, const uint8_t *bytes, size_t size);

/* Call on EVERY control update. False requires clearing targets, PI and
 * filter history, zero motor drive and neutral steering in this update.
 * hardware_inhibit includes existing safety checks, e.g. undervoltage. */
bool serial_guard_tick(serial_guard *guard, bool switch_off, bool hardware_inhibit);

#ifdef __cplusplus
}
#endif
#endif
