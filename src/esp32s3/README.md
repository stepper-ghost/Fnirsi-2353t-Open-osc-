# FNIRSI 2C53T wireless coprocessor

This ESP-IDF project supports the Waveshare ESP32-S3-Zero-N8R8 (SKU 33879) and the standard Seeed Studio XIAO ESP32-S3. Both use 8 MB flash and 8 MB octal PSRAM. INFO returns the usable volatile allocation in bytes, or zero when PSRAM is unavailable. SPI DMA uses separate, word-aligned internal buffers. [Waveshare specifications](https://www.waveshare.com/esp32-s3-zero.htm?sku=33879) · [Seeed specifications and pin map](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/#hardware-overview)

## Build

Activate ESP-IDF 5.5.5 or later in the 5.x series and build from the repository root.

```sh
idf.py -C src/esp32s3 -B build/fnirsi-esp32s3-waveshare -D OPENOSC_FNIRSI_ESP_BOARD=waveshare build
idf.py -C src/esp32s3 -B build/fnirsi-esp32s3-xiao -D OPENOSC_FNIRSI_ESP_BOARD=xiao build
```

The default profile is `waveshare`. Each build directory contains `openosc_fnirsi_companion.bin`, the ESP bootloader, the ESP partition table and flash arguments for that profile. Use the build directory for the selected board when programming its USB interface. The ESP boot log prints the board name and GPIO mapping.

## SPI

| Signal | Waveshare GPIO | XIAO edge pad (GPIO) | Direction at ESP |
|---|---:|---|---|
| CS, active low | 10 | D3 (GPIO4) | Input |
| MOSI | 11 | D10 (GPIO9) | Input |
| SCK | 12 | D8 (GPIO7) | Input |
| MISO | 13 | D9 (GPIO8) | Output |
| READY, active high | 9 | D4 (GPIO5) | Output |

The XIAO mapping uses the standard board without the Sense expansion attached. Connect the XIAO antenna to its U.FL socket for wireless operation. [Seeed hardware overview](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/#hardware-overview)

These are firmware assignments on the ESP module. See the [integration notes](../../docs/SPI-COPROCESSOR.md) for the AT32 side and the required checks for bus isolation and power. Use SPI mode 0, MSB first, with 1 MHz as the initial bring-up clock. [Espressif SPI slave timing and DMA requirements](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/api-reference/peripherals/spi_slave.html)

The slave queues one 1048-byte FSP1 slot and raises READY from the setup callback. After each slot the master must observe READY low before waiting for it high again. The slave holds READY low for at least one full millisecond. Use one CS assertion for the entire slot.

A command takes one request slot and one response slot. The master transmits zero bytes during the response slot. A full slot of all-zero MOSI is inert in the request phase and consumes the pending response in the response phase. This lets the master reestablish the request phase after an interrupted exchange. After a timeout, check application state before retrying a memory write.

## Wireless SCPI

FSP1 opcode 4 at address zero encapsulates one short OpenOSC Companion COBS frame, including both delimiters. Hello sends `OSC1`. The bridge supports Status, Mode, Scan, Network, Join, Bluetooth, Tcp, Idle, WifiPower, Clock, Exchange and Sleep. Use a longer READY timeout for commands that initialize radio hardware or update NVS. A retransmission of the most recent radio request with the same outer sequence and frame receives the cached reply.

Wi-Fi supports access-point and station modes. Status returns the AP password, BLE pairing PIN and address. The module generates and saves its own AP password in NVS. When enabled with Tcp, OpenOSC serves plaintext SCPI on TCP 5025 and on WebSocket 5026 at `/scpi`. BLE uses bonded Nordic UART Service with an authenticated RX characteristic.

The ESP relays SCPI bytes over SPI. When a client is connected, Status requested with `IncludeScpiSession` sets the `ScpiSession` bit. Exchange carries the session ID, receive allowance, abort flag and instrument output on requests, and result, session ID, available output credit and client input on replies. The AT32 OpenOSC application executes the instrument commands. Sleep stops the radio services and leaves the SPI store available until the ESP loses power.
