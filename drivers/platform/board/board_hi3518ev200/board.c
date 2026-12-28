/*
 * Board support for Hi1131C behind a power MCU on Hi3518EV200 (OpenIPC).
 *
 * Sequence, pins and MCU frames were recovered from the stock LiteOS firmware
 * of the doorbell and checked on the hardware from U-Boot and from Linux.
 *
 * SPDX-License-Identifier: GPL-2.0
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mmc/host.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "board.h"

#define PINMUX_PHYS             0x200f0000
#define PINMUX_SIZE             0x900
#define PADCTRL                 0x800

#define MUX_SDIO1_CLK           0x010
#define MUX_SDIO1_DETECT        0x014
#define MUX_SDIO1_CWPR          0x018
#define MUX_SDIO1_DATA1         0x01c
#define MUX_SDIO1_DATA0         0x020
#define MUX_SDIO1_DATA3         0x024
#define MUX_SDIO1_CMD           0x028
#define MUX_SDIO1_POWER_EN      0x02c
#define MUX_SDIO1_DATA2         0x034
#define MUX_UART2_RXD           0x088
#define MUX_UART2_TXD           0x094

/* What the detect pin was parked on in the hardware tests */
#define MUX_FUNC_PARKED         1
#define MUX_FUNC_SDIO1          4
#define MUX_FUNC_UART2          4

#define SDIO1_COMPATIBLE        "hisilicon,hi3518ev20x-himci"
#define SDIO1_PHYS              0x10030000

#define SDIO_UHS_CAPS           (MMC_CAP_UHS_SDR12 | MMC_CAP_UHS_SDR25 | \
                                 MMC_CAP_UHS_SDR50 | MMC_CAP_UHS_SDR104 | \
                                 MMC_CAP_UHS_DDR50)

#define MCU_UART_NODE           "/soc/uart@200a0000"
#define MCU_UART_PHYS           0x200a0000
#define MCU_UART_BAUD           9600

#define UART_DR                 0x00
#define UART_FR                 0x18
#define UART_FR_BUSY            (1 << 3)
#define UART_FR_TXFF            (1 << 5)
#define UART_IBRD               0x24
#define UART_FBRD               0x28
#define UART_LCRH               0x2c
#define UART_LCRH_8N1_FIFO      0x70
#define UART_CR                 0x30
#define UART_CR_TX_ONLY         0x101
#define UART_IMSC               0x38

#define MCU_FRAME_HEAD          0x7b
#define MCU_CMD_READY           0xee
#define MCU_CMD_WLAN_RST        0x88
#define MCU_CMD_WLAN_POWER      0x8a
#define MCU_FRAME_GAP_MS        20
#define MCU_POWER_GAP_MS        100

/* himci polls the detect pin every 500 ms (its detect_time parameter) */
#define CARD_REMOVE_MS          1200

static BOARD_INFO g_board_info;
static void __iomem *g_pinmux;
static void __iomem *g_uart;
static struct clk *g_uart_clk;
static struct platform_device *g_sdio_pdev;
static DEFINE_MUTEX(g_mcu_lock);

BOARD_INFO *get_board_info(void)
{
    return &g_board_info;
}

static void board_mux(unsigned int reg, unsigned int func)
{
    writel(func, g_pinmux + reg);
}

static void board_sdio_pins(void)
{
    static const unsigned short mux[] = {
        MUX_SDIO1_CLK, MUX_SDIO1_CWPR, MUX_SDIO1_DATA1, MUX_SDIO1_DATA0,
        MUX_SDIO1_DATA3, MUX_SDIO1_CMD, MUX_SDIO1_POWER_EN, MUX_SDIO1_DATA2,
    };
    static const unsigned short pad[] = {
        MUX_SDIO1_DATA1, MUX_SDIO1_DATA0, MUX_SDIO1_DATA3, MUX_SDIO1_CMD,
        MUX_SDIO1_DATA2,
    };
    int i;

    for (i = 0; i < ARRAY_SIZE(mux); i++)
        board_mux(mux[i], MUX_FUNC_SDIO1);

    writel(0x40, g_pinmux + PADCTRL + MUX_SDIO1_CLK);
    for (i = 0; i < ARRAY_SIZE(pad); i++)
        writel(0xd0, g_pinmux + PADCTRL + pad[i]);
}

static int mcu_uart_wait(unsigned int mask)
{
    unsigned long timeout = jiffies + msecs_to_jiffies(100);

    while (readl(g_uart + UART_FR) & mask) {
        if (time_after(jiffies, timeout))
            return -ETIMEDOUT;
        usleep_range(100, 200);
    }
    return 0;
}

/* 0x7B | total length | command | payload | NOT(XOR of all previous bytes) */
static int mcu_send(unsigned char cmd, const unsigned char *payload, int len)
{
    unsigned char frame[8];
    unsigned char sum = 0;
    int total = len + 4;
    int ret = 0;
    int i;

    /* A frame always fits the 16-byte FIFO */
    if (total > (int)sizeof(frame))
        return -EINVAL;

    frame[0] = MCU_FRAME_HEAD;
    frame[1] = total;
    frame[2] = cmd;
    for (i = 0; i < len; i++)
        frame[3 + i] = payload[i];
    for (i = 0; i < total - 1; i++)
        sum ^= frame[i];
    frame[total - 1] = ~sum;

    mutex_lock(&g_mcu_lock);
    /* The sensor setup in load_hisilicon takes these two pins away */
    board_mux(MUX_UART2_RXD, MUX_FUNC_UART2);
    board_mux(MUX_UART2_TXD, MUX_FUNC_UART2);
    /* Separates the frames, and lets the line settle after the mux change */
    msleep(MCU_FRAME_GAP_MS);

    for (i = 0; i < total; i++) {
        ret = mcu_uart_wait(UART_FR_TXFF);
        if (ret)
            break;
        writel(frame[i], g_uart + UART_DR);
    }
    if (!ret)
        ret = mcu_uart_wait(UART_FR_BUSY);
    mutex_unlock(&g_mcu_lock);

    if (ret)
        pr_err("hi1131: MCU command 0x%02x not sent: %d\n", cmd, ret);
    return ret;
}

static void mcu_wlan_power(unsigned char on)
{
    mcu_send(MCU_CMD_WLAN_POWER, &on, 1);
}

static void mcu_wlan_rst(unsigned char level)
{
    mcu_send(MCU_CMD_WLAN_RST, &level, 1);
}

static int mcu_uart_init(void)
{
    struct device_node *np;
    unsigned long rate;
    unsigned int div;
    int ret;

    np = of_find_node_by_path(MCU_UART_NODE);
    if (!np) {
        pr_err("hi1131: no %s in the device tree\n", MCU_UART_NODE);
        return -ENODEV;
    }
    /* A bound pl011 driver would fight over the registers */
    if (of_device_is_available(np)) {
        pr_err("hi1131: %s is enabled, it must be left to this driver\n",
               MCU_UART_NODE);
        of_node_put(np);
        return -EBUSY;
    }
    g_uart_clk = of_clk_get(np, 0);
    of_node_put(np);
    if (IS_ERR(g_uart_clk)) {
        pr_err("hi1131: no UART2 clock\n");
        return PTR_ERR(g_uart_clk);
    }

    ret = clk_prepare_enable(g_uart_clk);
    if (ret)
        goto err_put;

    rate = clk_get_rate(g_uart_clk);
    /* baud divisor in 1/64 units: rate * 64 / (16 * baud) */
    div = DIV_ROUND_CLOSEST(rate * 4, MCU_UART_BAUD);
    if (rate == 0 || (div >> 6) == 0 || (div >> 6) > 0xffff) {
        pr_err("hi1131: unusable UART2 clock rate %lu\n", rate);
        ret = -EINVAL;
        goto err_disable;
    }

    g_uart = ioremap(MCU_UART_PHYS, 0x1000);
    if (!g_uart) {
        ret = -ENOMEM;
        goto err_disable;
    }

    writel(0, g_uart + UART_CR);
    writel(0, g_uart + UART_IMSC);
    writel(div >> 6, g_uart + UART_IBRD);
    writel(div & 0x3f, g_uart + UART_FBRD);
    writel(UART_LCRH_8N1_FIFO, g_uart + UART_LCRH);
    writel(UART_CR_TX_ONLY, g_uart + UART_CR);
    return 0;

err_disable:
    clk_disable_unprepare(g_uart_clk);
err_put:
    clk_put(g_uart_clk);
    return ret;
}

static void mcu_uart_exit(void)
{
    /*
     * The pin stays muxed to the UART, because a floating TXD could look like
     * data. mcu_send() waited for the last frame to end, so the line is idle
     * (high), and gating the clock freezes it there: only a reset, which is a
     * separate bit nobody touches, would change the output.
     */
    iounmap(g_uart);
    g_uart = NULL;
    clk_disable_unprepare(g_uart_clk);
    clk_put(g_uart_clk);
}

int board_get_wlan_wkup_gpio_val(void)
{
    return gpio_get_value(g_board_info.wlan_data_intr);
}

int board_get_wlan_h2d_pm_state(void)
{
    return gpio_get_value(g_board_info.wlan_host_to_device);
}

void board_set_wlan_h2d_pm_state(unsigned int ul_value)
{
    gpio_set_value(g_board_info.wlan_host_to_device,
                   ul_value ? GPIO_HIGHLEVEL : GPIO_LOWLEVEL);
}

void board_set_host_to_dev_gpio_val_high(void)
{
    board_set_wlan_h2d_pm_state(GPIO_HIGHLEVEL);
}

/* The chip samples host-to-device while it powers up, so hold it low */
void board_power_on(void)
{
    int h2d = board_get_wlan_h2d_pm_state();

    board_sdio_pins();
    board_set_wlan_h2d_pm_state(GPIO_LOWLEVEL);
    mcu_wlan_power(0);
    msleep(MCU_POWER_GAP_MS);
    mcu_wlan_power(1);
    msleep(MCU_POWER_GAP_MS);
    mcu_wlan_rst(1);
    msleep(MCU_POWER_GAP_MS);
    board_set_wlan_h2d_pm_state(h2d);
}

void board_power_off(void)
{
    mcu_wlan_power(0);
    msleep(20);
}

void wlan_rst(void)
{
    mcu_wlan_rst(0);
    msleep(5);
    mcu_wlan_rst(1);
    msleep(50);
}

/* The mmc_host of SDIO1, with its device locked so that it cannot go away */
static struct mmc_host *board_sdio_host_lock(void)
{
    struct mmc_host *mmc = NULL;

    device_lock(&g_sdio_pdev->dev);
    if (g_sdio_pdev->dev.driver)
        mmc = platform_get_drvdata(g_sdio_pdev);
    if (!mmc)
        device_unlock(&g_sdio_pdev->dev);
    return mmc;
}

static void board_sdio_host_unlock(void)
{
    device_unlock(&g_sdio_pdev->dev);
}

/*
 * The device tree offers UHS modes on SDIO1. The card then negotiates SDR104,
 * for which himci finds no valid clock phase. Without these capabilities the
 * core never asks for a voltage switch and stops at high speed (50 MHz).
 * himci reads them from the device tree only when it probes.
 */
static int board_sdio_limit_speed(void)
{
    struct device_node *np;
    struct resource res;
    struct mmc_host *mmc;

    for_each_compatible_node(np, NULL, SDIO1_COMPATIBLE) {
        if (of_device_is_available(np) &&
            !of_address_to_resource(np, 0, &res) && res.start == SDIO1_PHYS)
            break;
    }
    if (!np) {
        pr_err("hi1131: no SDIO1 controller in the device tree\n");
        return -ENODEV;
    }
    g_sdio_pdev = of_find_device_by_node(np);
    of_node_put(np);
    if (!g_sdio_pdev) {
        pr_err("hi1131: SDIO1 controller has no device\n");
        return -ENODEV;
    }

    mmc = board_sdio_host_lock();
    if (!mmc) {
        pr_err("hi1131: SDIO1 controller has no driver\n");
        put_device(&g_sdio_pdev->dev);
        g_sdio_pdev = NULL;
        return -ENODEV;
    }
    /* Claimed, so as not to change them in the middle of an enumeration */
    mmc_claim_host(mmc);
    mmc->caps &= ~SDIO_UHS_CAPS;
    mmc_release_host(mmc);
    pr_info("hi1131: %s limited to 3.3 V signalling, high speed\n",
            mmc_hostname(mmc));
    board_sdio_host_unlock();
    return 0;
}

static bool board_sdio_card_present(void)
{
    struct mmc_host *mmc = board_sdio_host_lock();
    bool present;

    if (!mmc)
        return false;
    present = mmc->card != NULL;
    board_sdio_host_unlock();
    return present;
}

/* Take the detect pin away and wait until the MMC core dropped the card */
void board_sdio_card_remove(void)
{
    int i;

    board_mux(MUX_SDIO1_DETECT, MUX_FUNC_PARKED);
    msleep(CARD_REMOVE_MS);
    for (i = 0; i < 20 && board_sdio_card_present(); i++)
        msleep(100);
    if (i == 20)
        pr_warn("hi1131: the old SDIO card is still registered\n");
}

/*
 * The detect pin has no switch behind it; it reads "card present" once muxed
 * to SDIO1. Take it away long enough for himci to see a removal, then give it
 * back, and himci enumerates the card again.
 */
void board_sdio_card_detect_change(void)
{
    board_sdio_card_remove();
    board_sdio_pins();
    board_mux(MUX_SDIO1_DETECT, MUX_FUNC_SDIO1);
}

int32 hi110x_board_init(void)
{
    int ret;

    g_pinmux = ioremap(PINMUX_PHYS, PINMUX_SIZE);
    if (!g_pinmux)
        return BOARD_FAIL;

    /* A card enumerated before this module loaded must not meet the driver */
    board_mux(MUX_SDIO1_DETECT, MUX_FUNC_PARKED);
    ret = board_sdio_limit_speed();
    if (ret)
        goto err_unmap;

    ret = mcu_uart_init();
    if (ret)
        goto err_sdio;

    /* gpio_request also muxes both pins to GPIO, through gpio-ranges */
    g_board_info.wlan_host_to_device = BOARD_GPIO_HOST2DEV;
    ret = gpio_request_one(BOARD_GPIO_HOST2DEV, GPIOF_OUT_INIT_HIGH,
                           "hi1131_host2dev");
    if (ret) {
        pr_err("hi1131: host2dev gpio: %d\n", ret);
        goto err_uart;
    }

    g_board_info.wlan_data_intr = BOARD_GPIO_DATA_INTR;
    ret = gpio_request_one(BOARD_GPIO_DATA_INTR, GPIOF_IN,
                           "hi1131_data_intr");
    if (ret) {
        pr_err("hi1131: data interrupt gpio: %d\n", ret);
        goto err_host2dev;
    }

    ret = gpio_to_irq(BOARD_GPIO_DATA_INTR);
    if (ret <= 0) {
        pr_err("hi1131: data interrupt irq: %d\n", ret);
        goto err_data_intr;
    }
    g_board_info.wlan_irq = ret;
    g_board_info.is_asic = 1;

    /* What the stock firmware says to the MCU before anything else */
    mcu_send(MCU_CMD_READY, NULL, 0);

    board_sdio_card_remove();
    return BOARD_SUCC;

err_data_intr:
    gpio_free(BOARD_GPIO_DATA_INTR);
err_host2dev:
    gpio_free(BOARD_GPIO_HOST2DEV);
err_uart:
    mcu_uart_exit();
err_sdio:
    put_device(&g_sdio_pdev->dev);
    g_sdio_pdev = NULL;
err_unmap:
    iounmap(g_pinmux);
    g_pinmux = NULL;
    return BOARD_FAIL;
}

void hi110x_board_exit(void)
{
    board_mux(MUX_SDIO1_DETECT, MUX_FUNC_PARKED);
    gpio_free(BOARD_GPIO_DATA_INTR);
    gpio_free(BOARD_GPIO_HOST2DEV);
    mcu_uart_exit();
    put_device(&g_sdio_pdev->dev);
    g_sdio_pdev = NULL;
    iounmap(g_pinmux);
    g_pinmux = NULL;
}
