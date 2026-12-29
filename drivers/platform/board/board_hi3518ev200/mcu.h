/*
 * UART2 link to the power MCU, shared by board.c (transmit, WiFi power) and
 * mcu.c (receive, sysfs).
 *
 * SPDX-License-Identifier: GPL-2.0
 */
#ifndef __MCU_H__
#define __MCU_H__

#include <linux/types.h>

#define MCU_UART_NODE           "/soc/uart@200a0000"

#define UART_DR                 0x00
#define UART_FR                 0x18
#define UART_FR_BUSY            (1 << 3)
#define UART_FR_RXFE            (1 << 4)
#define UART_FR_TXFF            (1 << 5)
#define UART_IMSC               0x38

/* 0x7B | total length | command | payload | NOT(XOR of all previous bytes) */
#define MCU_FRAME_HEAD          0x7b
#define MCU_FRAME_OVERHEAD      4

/* board.c */
extern int mcu_send(unsigned char cmd, const unsigned char *payload, int len);
extern void board_mcu_pins(void);

/* mcu.c */
extern int hi1131_mcu_init(void __iomem *uart);
extern void hi1131_mcu_exit(void);

#endif
