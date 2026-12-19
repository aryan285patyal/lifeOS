# Wired Rig Camera bandwidth

Ticket: #4 "Wired Rig Camera bandwidth: how fast can video go over the cable?" (map #3). Researched 2026-12-19.

## Question

How much bandwidth can the Rig Camera's video get over a wired link? CH343 USB-UART bridge plus the ESP32-S3 UART, compared against the S3's native USB port as USB CDC or as a UVC webcam.

Load to carry: OV3660 JPEG at VGA, quality 12, is about 10 KB per frame (measured in V1, designDecisions §18). Telemetry today is about 50 Hz × ~120 B ≈ 6 KB/s of ASCII.

## Findings

### 1. CH343 bridge (the board's "COM" USB-C port)

- The WCH CH343 datasheet (v1E) rates the UART at **50 bps to 6 Mbps**, with independent transmit and receive buffers. It sits on full-speed USB 2.0. Source: [CH343 datasheet](https://static.chipdip.ru/lib/163/DOC045163990.pdf).
- FreeBSD's `uchcom` driver notes say the CH343 supports any baud up to 6 Mbps, versus 2 Mbps for the older CH340/CH341. Source: [FreeBSD commit 1395712cab8e](https://lists.freebsd.org/archives/dev-commits-src-all/2025-June/056626.html).
- Windows loads the CDC driver for the CH343 by default; a vendor VCP driver is optional. Source: [Waveshare CH343 wiki](https://waveshare.com/wiki/CH343_USB_UART_Board).

**The bridge is not the bottleneck.**

### 2. ESP32-S3 UART

- Espressif staff on the ESP32 forum give **5 Mbps** as the UART maximum. A user reports 2, 2.5, 3, 3.5 and 4 Mbps working on an ESP32 with an FTDI bridge. Source: [esp32.com thread](https://esp32.com/viewtopic.php?p=35339). This is first-party staff, but forum-grade and for the original ESP32. The S3 UART block is configured through the same driver API ([ESP-IDF S3 UART docs](https://docs.espressif.com/projects/esp-idf/en/v5.2.2/esp32s3/api-reference/peripherals/uart.html)).
- An arduino-esp32 maintainer reports Serial working at 2 Mbps. Source: [arduino-esp32 #10103](https://github.com/espressif/arduino-esp32/discussions/10103).
- Not verified for this exact board: the trace between the S3 and the CH343, and error rates above 2 Mbps. **That needs a bench test** (see Recommendation).

### 3. Native USB as USB CDC (the board's "USB"/"OTG" port, GPIO19/20)

- In theory, full-speed CDC tops out around 1 MiB/s. One ESP-IDF 5.2 user measured under 50 KiB/s on reads (PC to S3) using TinyUSB CDC. Source: [idf-extra-components #311](https://www.github.com/espressif/idf-extra-components/issues/311). Note that video travels the other way.
- Arduino core v3.1 USBCDC drops data and hangs on large transmits, and downgrading to 2.0.17 fixed it. Source: [arduino-esp32 #10836](https://github.com/espressif/arduino-esp32/issues/10836).

**Possible, but known to be flaky in the Arduino core, and it adds a second cable.**

### 4. Native USB as a UVC webcam

- Espressif's `usb_device_uvc` component turns an ESP32-S2 or S3 into a standard UVC camera that streams **MJPEG only**. Measured throughput is **~512 KB/s in isochronous mode** (Windows, Linux and macOS) and **~1216 KB/s in bulk mode** (Windows and macOS, with some Linux compatibility issues). Source: [usb_webcam example](https://components.espressif.com/components/espressif/usb_device_uvc/examples/usb_webcam), [component docs](https://docs.espressif.com/projects/esp-iot-solution/en/latest/usb/usb_device/usb_device_uvc.html).
- It is an **ESP-IDF** component built with `idf.py`. The example documents no Arduino path, so this would mean porting `lifeOs.ino` to ESP-IDF or a hybrid build.
- The PC would see a normal webcam, so `cv2.VideoCapture` reads it with no custom receiver. Telemetry would still need its own link, either the CH343 port or a composite CDC interface, which means two cables or a composite device.

## Arithmetic

8N1 framing puts 10 bits on the wire per byte.

| Link | Usable bytes/s | VGA q12 JPEG (~10 KB) fps ceiling, after ~6 KB/s telemetry |
| --- | --- | --- |
| CH343 @ 921600 (today) | ~92 KB/s | ~8 fps |
| CH343 @ 2 Mbaud | ~200 KB/s | ~19 fps |
| CH343 @ 3 Mbaud | ~300 KB/s | ~29 fps |
| UVC isochronous | ~512 KB/s | ~50 fps (sensor-limited first) |

The camera itself streamed ~10 fps in V1. Above ~20 fps the OV3660's frame rate and JPEG size become the limit, not the link. QVGA frames are about a quarter the size and would roughly quadruple these ceilings.

## Recommendation

1. **Use the CH343 "COM" port at 2 Mbaud** for both telemetry and Rig Camera JPEG chunks, in the framed binary protocol (ticket "V2 wire protocol"). It needs no second cable, keeps the Arduino core, and gives ~19 fps of VGA headroom, which meets the map's 20 fps target once QVGA or a lower JPEG quality is allowed.
2. **Bench-test it first** with a throwaway firmware that streams a counter pattern with a CRC at 2, 3 and 4 Mbaud for about 5 minutes each, logging error counts on the PC. Keep the highest rate with zero CRC errors. That rate becomes the protocol's baud.
3. **UVC is the fallback**, only if the UART can't reach the fps target. It costs a port to ESP-IDF and a second data path for telemetry.
4. **Skip native USB CDC under Arduino**: it adds a cable and has the open data-loss bug above.
