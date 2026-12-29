/*
 * Messages from the power MCU on Hi3518EV200 (OpenIPC): button, battery,
 * external power and PIR, in /sys/kernel/hi1131_mcu/.
 *
 *   button          presses reported since the module was loaded
 *   pir             PIR triggers reported since the module was loaded
 *   battery_raw     battery ADC value
 *   battery_mv      the same in millivolts
 *   external_power  1 or 0
 *   wake_flags      flags of the MCU's ready reply, in hexadecimal
 *
 * A value the MCU has not sent yet reads as ENODATA. All files support poll();
 * the battery files wake it only for what the MCU sends by itself, not for the
 * answer to a read.
 *
 * The messages were recovered from the stock LiteOS firmware of the doorbell.
 *
 * SPDX-License-Identifier: GPL-2.0
 */
#include <linux/bitops.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/ratelimit.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#include "mcu.h"

#define UART_DR_FE              (1 << 8)
#define UART_DR_PE              (1 << 9)
#define UART_DR_BE              (1 << 10)
#define UART_DR_BAD             (UART_DR_FE | UART_DR_PE | UART_DR_BE)
#define UART_MIS                0x40
#define UART_ICR                0x44
#define UART_ICR_ALL            0x7ff
#define UART_INT_RX             (1 << 4)
#define UART_INT_RT             (1 << 6)
#define UART_INT_FE             (1 << 7)
#define UART_INT_PE             (1 << 8)
#define UART_INT_BE             (1 << 9)
#define UART_INT_OE             (1 << 10)
#define UART_INT_RECEIVE        (UART_INT_RX | UART_INT_RT | UART_INT_FE | \
                                 UART_INT_PE | UART_INT_BE | UART_INT_OE)
/* Four times the FIFO; at 9600 baud it cannot refill while it is emptied */
#define UART_DRAIN_MAX          64

#define MCU_CMD_BATTERY         0x90
#define MCU_MSG_BATTERY         0x91
#define MCU_MSG_BATTERY_LOW     0x97
#define MCU_MSG_BUTTON          0x99
#define MCU_MSG_READY           0x9d
#define MCU_MSG_EXT_POWER       0xa1
#define MCU_MSG_PIR             0xad

/* Offsets in the payload of the ready reply */
#define MCU_READY_FLAGS         1
#define MCU_READY_BATTERY       2
#define MCU_READY_LEN           4
#define MCU_FLAG_EXT_POWER      0x20

/* The receive buffer of the stock firmware has this size */
#define MCU_FRAME_MAX           50
#define MCU_FRAME_TIMEOUT_MS    100

#define MCU_BATTERY_PERIOD_MS   2000
#define MCU_BATTERY_WAIT_MS     500
#define MCU_PINS_PERIOD_MS      1000

enum {
    MCU_EV_BUTTON,
    MCU_EV_PIR,
    MCU_EV_BATTERY,
    MCU_EV_EXT_POWER,
    MCU_EV_WAKE_FLAGS,
};

static void __iomem *g_uart;
static unsigned int g_irq;
static struct kobject *g_kobj;

/* Protects the receive buffer and the values below it */
static DEFINE_SPINLOCK(g_rx_lock);
static unsigned char g_rx[MCU_FRAME_MAX];
static unsigned int g_rx_len;
static unsigned int g_button;
static unsigned int g_pir;
static unsigned int g_battery;
static int g_battery_err = -ENODATA;
static int g_ext_power = -ENODATA;
static int g_wake_flags = -ENODATA;

static unsigned long g_events;
static DECLARE_COMPLETION(g_battery_done);
/* Serialises the battery requests, not the transmitter */
static DEFINE_MUTEX(g_battery_lock);
static u64 g_battery_next;

static void mcu_notify_work(struct work_struct *work);
static DECLARE_WORK(g_notify_work, mcu_notify_work);
static void mcu_pins_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(g_pins_work, mcu_pins_work);
static void mcu_rx_timeout(unsigned long data);
static DEFINE_TIMER(g_rx_timer, mcu_rx_timeout, 0, 0);

static void mcu_event(int event)
{
    set_bit(event, &g_events);
    schedule_work(&g_notify_work);
}

static void mcu_set_battery(const unsigned char *adc)
{
    g_battery = adc[0] << 8 | adc[1];
    g_battery_err = 0;
}

static void mcu_handle_frame(unsigned char cmd, const unsigned char *payload,
                             unsigned int len)
{
    switch (cmd) {
    case MCU_MSG_BUTTON:
        g_button++;
        mcu_event(MCU_EV_BUTTON);
        break;
    case MCU_MSG_PIR:
        g_pir++;
        mcu_event(MCU_EV_PIR);
        break;
    case MCU_MSG_BATTERY:
        if (len < 2)
            break;
        mcu_set_battery(payload);
        complete(&g_battery_done);
        break;
    case MCU_MSG_BATTERY_LOW:
        if (len < 2)
            break;
        mcu_set_battery(payload);
        mcu_event(MCU_EV_BATTERY);
        break;
    case MCU_MSG_EXT_POWER:
        if (len < 1)
            break;
        g_ext_power = !!payload[0];
        mcu_event(MCU_EV_EXT_POWER);
        break;
    case MCU_MSG_READY:
        if (len < MCU_READY_LEN)
            break;
        g_wake_flags = payload[MCU_READY_FLAGS];
        g_ext_power = !!(g_wake_flags & MCU_FLAG_EXT_POWER);
        mcu_set_battery(payload + MCU_READY_BATTERY);
        mcu_event(MCU_EV_WAKE_FLAGS);
        mcu_event(MCU_EV_EXT_POWER);
        mcu_event(MCU_EV_BATTERY);
        break;
    default:
        pr_info_ratelimited("hi1131: MCU message 0x%02x ignored\n", cmd);
        break;
    }
}

/* Drop n bytes, and what follows them up to the next possible frame */
static void mcu_rx_drop(unsigned int n)
{
    while (n < g_rx_len && g_rx[n] != MCU_FRAME_HEAD)
        n++;
    g_rx_len -= n;
    memmove(g_rx, g_rx + n, g_rx_len);
}

/*
 * Handle the complete frames in the buffer. A bad one loses only its first
 * byte, because a good one may start inside it. What is left is shorter than
 * its length byte says, so the buffer always has room for the next byte.
 */
static void mcu_rx_scan(void)
{
    unsigned int total, i;
    unsigned char sum;

    while (g_rx_len >= 2) {
        total = g_rx[1];
        if (total < MCU_FRAME_OVERHEAD || total > MCU_FRAME_MAX) {
            mcu_rx_drop(1);
            continue;
        }
        if (g_rx_len < total)
            break;

        sum = 0;
        for (i = 0; i < total; i++)
            sum ^= g_rx[i];
        if (sum != 0xff) {
            mcu_rx_drop(1);
            continue;
        }
        mcu_handle_frame(g_rx[2], g_rx + 3, total - MCU_FRAME_OVERHEAD);
        mcu_rx_drop(total);
    }
}

static void mcu_rx_byte(unsigned char byte)
{
    if (g_rx_len == 0 && byte != MCU_FRAME_HEAD)
        return;
    g_rx[g_rx_len++] = byte;
    mcu_rx_scan();
}

/* The rest of the frame will not come: look for others behind its start */
static void mcu_rx_flush(void)
{
    while (g_rx_len) {
        mcu_rx_drop(1);
        mcu_rx_scan();
    }
}

static void mcu_rx_timeout(unsigned long data)
{
    unsigned long flags;

    spin_lock_irqsave(&g_rx_lock, flags);
    mcu_rx_flush();
    spin_unlock_irqrestore(&g_rx_lock, flags);
}

static irqreturn_t mcu_irq(int irq, void *dev_id)
{
    unsigned int status = readl(g_uart + UART_MIS);
    unsigned long flags;
    unsigned int data;
    int i;

    if (!status)
        return IRQ_NONE;
    /* Before the FIFO is emptied, so as not to lose a later one */
    writel(status, g_uart + UART_ICR);

    spin_lock_irqsave(&g_rx_lock, flags);
    for (i = 0; i < UART_DRAIN_MAX; i++) {
        if (readl(g_uart + UART_FR) & UART_FR_RXFE)
            break;
        data = readl(g_uart + UART_DR);
        if (data & UART_DR_BAD)
            mcu_rx_flush();
        else
            mcu_rx_byte(data & 0xff);
    }
    /* An overrun loses the bytes that follow the full FIFO */
    if (status & UART_INT_OE)
        mcu_rx_flush();

    if (g_rx_len)
        mod_timer(&g_rx_timer,
                  jiffies + msecs_to_jiffies(MCU_FRAME_TIMEOUT_MS));
    else
        del_timer(&g_rx_timer);
    spin_unlock_irqrestore(&g_rx_lock, flags);
    return IRQ_HANDLED;
}

static void mcu_notify_work(struct work_struct *work)
{
    if (test_and_clear_bit(MCU_EV_BUTTON, &g_events))
        sysfs_notify(g_kobj, NULL, "button");
    if (test_and_clear_bit(MCU_EV_PIR, &g_events))
        sysfs_notify(g_kobj, NULL, "pir");
    if (test_and_clear_bit(MCU_EV_BATTERY, &g_events)) {
        sysfs_notify(g_kobj, NULL, "battery_raw");
        sysfs_notify(g_kobj, NULL, "battery_mv");
    }
    if (test_and_clear_bit(MCU_EV_EXT_POWER, &g_events))
        sysfs_notify(g_kobj, NULL, "external_power");
    if (test_and_clear_bit(MCU_EV_WAKE_FLAGS, &g_events))
        sysfs_notify(g_kobj, NULL, "wake_flags");
}

/*
 * load_hisilicon runs after the WiFi start-up and gives both pins to the
 * sensor. mcu_send() takes them back, but the MCU also talks unasked.
 */
static void mcu_pins_work(struct work_struct *work)
{
    board_mcu_pins();
    schedule_delayed_work(&g_pins_work, msecs_to_jiffies(MCU_PINS_PERIOD_MS));
}

static int mcu_get_battery(unsigned int *adc)
{
    static const unsigned char arg;
    int ret;

    ret = mutex_lock_interruptible(&g_battery_lock);
    if (ret)
        return ret;

    if (time_after_eq64(get_jiffies_64(), g_battery_next)) {
        spin_lock_irq(&g_rx_lock);
        g_battery_err = -ETIMEDOUT;
        reinit_completion(&g_battery_done);
        spin_unlock_irq(&g_rx_lock);

        ret = mcu_send(MCU_CMD_BATTERY, &arg, 1);
        g_battery_next = get_jiffies_64() +
                         msecs_to_jiffies(MCU_BATTERY_PERIOD_MS);
        if (!ret)
            wait_for_completion_timeout(&g_battery_done,
                                        msecs_to_jiffies(MCU_BATTERY_WAIT_MS));
    }

    spin_lock_irq(&g_rx_lock);
    *adc = g_battery;
    ret = g_battery_err;
    spin_unlock_irq(&g_rx_lock);
    mutex_unlock(&g_battery_lock);
    return ret;
}

static ssize_t button_show(struct kobject *kobj, struct kobj_attribute *attr,
                           char *buf)
{
    return sprintf(buf, "%u\n", READ_ONCE(g_button));
}

static ssize_t pir_show(struct kobject *kobj, struct kobj_attribute *attr,
                        char *buf)
{
    return sprintf(buf, "%u\n", READ_ONCE(g_pir));
}

static ssize_t battery_raw_show(struct kobject *kobj,
                                struct kobj_attribute *attr, char *buf)
{
    unsigned int adc;
    int ret = mcu_get_battery(&adc);

    return ret ? ret : sprintf(buf, "%u\n", adc);
}

/* The stock firmware takes ADC * 100 / 273 for a third of the voltage in mV */
static ssize_t battery_mv_show(struct kobject *kobj,
                               struct kobj_attribute *attr, char *buf)
{
    unsigned int adc;
    int ret = mcu_get_battery(&adc);

    return ret ? ret : sprintf(buf, "%u\n", adc * 300 / 273);
}

static ssize_t external_power_show(struct kobject *kobj,
                                   struct kobj_attribute *attr, char *buf)
{
    int val = READ_ONCE(g_ext_power);

    return val < 0 ? val : sprintf(buf, "%d\n", val);
}

static ssize_t wake_flags_show(struct kobject *kobj,
                               struct kobj_attribute *attr, char *buf)
{
    int val = READ_ONCE(g_wake_flags);

    return val < 0 ? val : sprintf(buf, "0x%02x\n", val);
}

static struct kobj_attribute g_button_attr = __ATTR_RO(button);
static struct kobj_attribute g_pir_attr = __ATTR_RO(pir);
static struct kobj_attribute g_battery_raw_attr = __ATTR_RO(battery_raw);
static struct kobj_attribute g_battery_mv_attr = __ATTR_RO(battery_mv);
static struct kobj_attribute g_ext_power_attr = __ATTR_RO(external_power);
static struct kobj_attribute g_wake_flags_attr = __ATTR_RO(wake_flags);

static struct attribute *g_attrs[] = {
    &g_button_attr.attr,
    &g_pir_attr.attr,
    &g_battery_raw_attr.attr,
    &g_battery_mv_attr.attr,
    &g_ext_power_attr.attr,
    &g_wake_flags_attr.attr,
    NULL,
};

static const struct attribute_group g_attr_group = {
    .attrs = g_attrs,
};

static void mcu_rx_stop(void)
{
    writel(0, g_uart + UART_IMSC);
    free_irq(g_irq, NULL);
    del_timer_sync(&g_rx_timer);
    cancel_work_sync(&g_notify_work);
}

/* The UART is set up already. After an error, only sending works. */
int hi1131_mcu_init(void __iomem *uart)
{
    struct device_node *np;
    int ret;
    int i;

    /* The node is disabled, but its interrupt can still be mapped */
    np = of_find_node_by_path(MCU_UART_NODE);
    g_irq = irq_of_parse_and_map(np, 0);
    of_node_put(np);
    if (!g_irq) {
        pr_warn("hi1131: no UART2 interrupt\n");
        return -EINVAL;
    }

    g_uart = uart;
    g_battery_next = get_jiffies_64();
    g_kobj = kobject_create_and_add("hi1131_mcu", kernel_kobj);
    if (!g_kobj) {
        pr_warn("hi1131: no sysfs directory for the MCU\n");
        return -ENOMEM;
    }

    for (i = 0; i < UART_DRAIN_MAX; i++) {
        if (readl(g_uart + UART_FR) & UART_FR_RXFE)
            break;
        readl(g_uart + UART_DR);
    }
    writel(UART_ICR_ALL, g_uart + UART_ICR);
    ret = request_irq(g_irq, mcu_irq, 0, "hi1131_mcu", NULL);
    if (ret) {
        pr_warn("hi1131: UART2 interrupt %u: %d\n", g_irq, ret);
        goto err_kobj;
    }
    writel(UART_INT_RECEIVE, g_uart + UART_IMSC);

    ret = sysfs_create_group(g_kobj, &g_attr_group);
    if (ret) {
        pr_warn("hi1131: MCU sysfs files: %d\n", ret);
        goto err_rx;
    }

    schedule_delayed_work(&g_pins_work, msecs_to_jiffies(MCU_PINS_PERIOD_MS));
    return 0;

err_rx:
    mcu_rx_stop();
err_kobj:
    kobject_put(g_kobj);
    g_kobj = NULL;
    return ret;
}

void hi1131_mcu_exit(void)
{
    if (!g_kobj)
        return;

    cancel_delayed_work_sync(&g_pins_work);
    /* Waits for the readers, so that none is left waiting for the battery */
    sysfs_remove_group(g_kobj, &g_attr_group);
    mcu_rx_stop();
    kobject_put(g_kobj);
    g_kobj = NULL;
}
