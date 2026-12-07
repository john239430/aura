/* SPDX-License-Identifier: MIT */
#ifndef HV_WINDOWS_MTP_HANDOFF_H
#define HV_WINDOWS_MTP_HANDOFF_H

#include "types.h"

bool hv_windows_mtp_prepare(void);
bool hv_windows_mtp_map_guest(void);
bool hv_windows_mtp_stop(void);
void hv_windows_mtp_poll(void);
void hv_windows_mtp_report(void);

/* Mirror the guest's HID keyboard LED state (bit0 NumLock, bit1 CapsLock, bit2 ScrollLock)
 * onto the real internal keyboard over DockChannel. Called from the emulated xHCI when
 * Windows sends the LED output report. */
void hv_windows_mtp_set_kbd_leds(u8 leds);

/* Host-service request (hv_hostsvc.c): drive the real keyboard's LEDs without Windows. `pulse` lights Caps Lock for
 * `ms` milliseconds and then restores the guest's own LED state; otherwise `leds` is held (and becomes the state). */
void hv_windows_mtp_kbd_led_host(bool pulse, u8 leds, u32 ms);

#endif
