# Hi1131C WiFi driver for OpenIPC

HiSilicon's SDIO WiFi driver for the Hi1131C (Fn-Link 3131A-S module), ported to Linux 4.9.37 for Hi3518EV200 cameras and doorbells running [OpenIPC](https://github.com/OpenIPC/firmware).

**This repository is required for WiFi on these boards.** OpenIPC has no driver for this chip.

## Getting WiFi to work

You need all three:

1. **This driver.** The `hi1131-openipc` package in the [`hi1131-wifi` branch of openipc-firmware](https://github.com/dicamarques14/openipc-firmware/tree/hi1131-wifi) downloads it during the build. To build from your own copy instead, clone it:

   ```sh
   git clone https://github.com/dicamarques14/OpenIPC-hi1131
   ```

   and add `HI1131_OPENIPC_OVERRIDE_SRCDIR=/path/to/OpenIPC-hi1131` to the `local.mk` that Buildroot reads.

2. **The chip firmware**, `firmware/RW_asic_3516.bin` in this repository (161520 bytes, SHA256 `9be6e2ca3b9a774181be66ff85f0d072fd2891ff814c363595e5712ecc7cc457`). The `hi1131-openipc` package installs it to `/lib/firmware/hi1131/`. The `RW.bin` from the SDK is not included, because it starts on this board but receives nothing.

3. **The device setting and your network**, on the camera:

   ```sh
   echo hi1131-hi3518ev200-mcu > /etc/wlandev
   fw_setenv wlanssid 'YOUR_NETWORK'
   fw_setenv wlanpass 'YOUR_PASSWORD'
   reboot
   ```

   `hi1131-hi3518ev200-mcu` is handled by `etc/wireless/sdio` in the [`hi1131-doorbell` branch of openipc-builder](https://github.com/dicamarques14/openipc-builder/tree/hi1131-doorbell). That profile sets `/etc/wlandev` already.

## Status

Tested on one camera: a Hi3518EV200 doorbell with an OV9732 sensor and 8 MB flash.

- Joins a WPA network at boot and gets an address by DHCP.
- 100 of 100 pings answered. 5.9 Mbit/s from the camera and 14.3 Mbit/s to it, close to the access point.

Not tested: range, long-term stability, access point mode, and any other board. The tested build had the driver source inside the firmware tree. A build that downloads it from here has not been made yet.

## Button, battery and power

The power MCU also reports the doorbell button and the battery. While the driver is loaded, `/sys/kernel/hi1131_mcu/` has:

| File | Value |
|---|---|
| `button` | presses since the driver was loaded |
| `battery_raw`, `battery_mv` | battery ADC value, and the same in millivolts by the factory firmware's scale |
| `external_power` | 1 or 0 |
| `wake_flags` | why the MCU started the camera |
| `pir` | motion triggers |

A value that the MCU has not sent yet reads as "No data available". All files support `poll()`.

Tested on the camera: battery readings, without a battery connected. Not tested: `button`, because the test camera's button is broken, and `external_power`, `wake_flags` and `pir`, which have shown no data yet. The MCU probably reports motion only by waking the camera.

## Limits

Loading the driver on a board without the UART2 power MCU will not power the chip. Do not unload it with `rmmod` on a running camera; that is not safe yet.

## Source and licence

- The first commit is the driver from the HiSTB SDK (`source/component/wifi/drv/sdio_hi1131c`, [mirror](https://github.com/JasonFreeLab/HiSTBLinuxV100R005C00SPC050)). The second commit is the port.
- The modules declare `MODULE_LICENSE("GPL")`. The file headers carry a HiSilicon/Huawei copyright, and the SDK mirror has no licence file.
- `firmware/RW_asic_3516.bin` is HiSilicon's binary, extracted from the factory firmware of the tested camera. It has no source and came with no licence. The GPL declaration above does not cover it.
- The pins, the MCU messages and the calibration values were worked out from the camera's factory firmware.
