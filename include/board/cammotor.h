/*
 * The pop-up front camera's stepper motor (TI DRV8846, STEP clock from PM6150L LPG/PWM channel at
 * 0xbc00/0xbd00, microstep mode pins M0/M1 on TLMM) and the RGB LED of its light ring (PM6150L LPG1-3
 * in direct PWM mode, tri-led current-source enables at 0xd000).
 *
 * Called from a kernel thread (the functions sleep and use mutexes; never from hardirq).
 * Boot-args (drivers/board/cammotor.c): cammotor=0 disabled (open returns -1), cammotor=1 (default)
 * ready without moving the motor at boot, cammotor=2 also runs one delayed self-test. /dev/hakios-cammotor
 * takes "up\n", "down\n", "led RRGGBB\n", "rgb R G B\n", "off\n", "stop\n"; reading it prints status.
 */
#ifndef _HAKIOS_CAMMOTOR_H
#define _HAKIOS_CAMMOTOR_H

#include <stdint.h>

void hakios_cammotor_init(void);
int hakios_cammotor_open(void);
int hakios_cammotor_close(void);
void hakios_cammotor_led(uint32_t rgb);            /* 0xRRGGBB, 0 puts the ring out */

#endif /* _HAKIOS_CAMMOTOR_H */
