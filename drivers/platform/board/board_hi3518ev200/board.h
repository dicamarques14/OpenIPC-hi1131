/*
 * Board support for Hi1131C behind a power MCU on Hi3518EV200 (OpenIPC).
 *
 * The WiFi chip's power and reset lines belong to a small MCU, reached over
 * UART2. The SoC itself only has the SDIO1 bus and two GPIOs.
 *
 * SPDX-License-Identifier: GPL-2.0
 */
#ifndef __BOARD_H__
#define __BOARD_H__

#include <linux/types.h>
#include "plat_type.h"

#define BOARD_SUCC                  (0)
#define BOARD_FAIL                  (-1)

#define GPIO_LOWLEVEL               (0)
#define GPIO_HIGHLEVEL              (1)

/* pl061 banks are numbered from the DT "gpioN" aliases: bank * 8 + pin */
#define BOARD_GPIO_HOST2DEV         (5 * 8 + 7)
#define BOARD_GPIO_DATA_INTR        (6 * 8 + 1)

typedef struct {
    int32  wlan_host_to_device;
    int32  wlan_data_intr;
    uint32 wlan_irq;
    int32  is_asic;
    int32  need_power_prepare;
} BOARD_INFO;

extern BOARD_INFO *get_board_info(void);
extern int32 hi110x_board_init(void);
extern void hi110x_board_exit(void);
extern void board_power_on(void);
extern void board_power_off(void);
extern void wlan_rst(void);
extern int board_get_wlan_wkup_gpio_val(void);
extern int board_get_wlan_h2d_pm_state(void);
extern void board_set_wlan_h2d_pm_state(unsigned int ul_value);
extern void board_set_host_to_dev_gpio_val_high(void);
extern void board_sdio_card_detect_change(void);
extern void board_sdio_card_remove(void);

#endif
