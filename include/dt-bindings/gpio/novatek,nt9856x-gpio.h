/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Copyright (C) 2026 Evan Zane <evan.zean@fastmail.com>
 */

#ifndef _DT_BINDINGS_GPIO_NOVATEK_NT9856X_GPIO_H
#define _DT_BINDINGS_GPIO_NOVATEK_NT9856X_GPIO_H

#include <dt-bindings/gpio/gpio.h>

#define CGPIO(pin)		(pin)
#define PGPIO(pin)		((pin) + 0x20)
#define SGPIO(pin)		((pin) + 0x40)
#define LGPIO(pin)		((pin) + 0x60)
#define DGPIO(pin)		((pin) + 0x80)
#define HGPIO(pin)		((pin) + 0xa0)
#define AGPIO(pin)		((pin) + 0xc0)
#define DSIGPIO(pin)		((pin) + 0xe0)

#define CGPIO_NUM_PINS		23
#define PGPIO_NUM_PINS		26
#define SGPIO_NUM_PINS		9
#define LGPIO_NUM_PINS		10
#define DGPIO_NUM_PINS		8
#define HGPIO_NUM_PINS		12
#define AGPIO_NUM_PINS		3
#define DSIGPIO_NUM_PINS	11

#endif
