# FNIRSI SPI coprocessor

The AT32 is the SPI2 master. The slave can use the Waveshare ESP32-S3-Zero-N8R8 (SKU 33879) or standard Seeed Studio XIAO ESP32-S3 profile. The module uses its octal PSRAM for volatile measurement records and internal aligned SRAM for SPI DMA.

| Signal | AT32 | Waveshare | XIAO edge pad (GPIO) |
|---|---|---|---|
| SCK | PB13 | GPIO12 | D8 (GPIO7) |
| MOSI | PB15 | GPIO11 | D10 (GPIO9) |
| MISO | PB14 | GPIO13 | D9 (GPIO8) |
| CS (active low) | Board-review pending | GPIO10 | D3 (GPIO4) |
| READY (active high) | Board-review pending | GPIO9 | D4 (GPIO5) |
| W25Q128 CS (active low) | PB12 | Dedicated to NOR | Dedicated to NOR |

PB12 stays high throughout a coprocessor transaction. The on-board NOR and coprocessor take turns on SPI2. Verify that ESP MISO releases at CS high before wiring these pins in parallel with NOR, or provide a qualified tri-state buffer. Confirm the power rail and startup current, the behavior when either side is unpowered, and the FPGA and measurement operation with radio traffic. Existing board functions reserve PB1, PB8, PB9, PC2, PC3 and PD6.

On an electrically verified assembly, pass the CS and READY port/pin pairs as `OPENOSC_FNIRSI_SPI_CS_PORT`, `OPENOSC_FNIRSI_SPI_CS_PIN`, `OPENOSC_FNIRSI_SPI_READY_PORT` and `OPENOSC_FNIRSI_SPI_READY_PIN` C++ defines, for example through PlatformIO's `PLATFORMIO_BUILD_FLAGS` environment variable. Port numbers are 0 for A through 4 for E, and pins are 0–15. Leaving both port defines unset keeps normal builds electrically inactive. The AT32 starts at 937.5 kHz with the 120 MHz APB1 clock divided by 128.

FSP1 uses fixed 1048-byte SPI mode 0 packets, explicit little-endian fields, CRC32 and a sequence. Each request and response takes a separate slot. READY goes high when a slot is queued, drops after it clocks out and stays low long enough for the master to observe it. A zero slot resynchronizes an interrupted two-slot exchange. The master verifies the response sequence, operation and address and avoids automatic write retries after a timeout.

`INFO` returns the allocated PSRAM size. `READ` and `WRITE` access byte ranges of up to 1024 bytes. Operation 4 carries one existing OpenOSC Companion frame for radio control and SCPI streaming. The ESP uses a dedicated network stack and relays the bytes to the OpenOSC guest. The AT32 runs independent OpenOSC SCPI sessions for radio, USB CDC and USBTMC.

The [ESP32-S3 firmware guide](../src/esp32s3/README.md) lists the build profiles and radio interface. [Waveshare SKU 33879](https://www.waveshare.com/esp32-s3-zero.htm?sku=33879) · [Seeed pin map](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/#hardware-overview)

Host codec test: `c++ -std=c++17 -Wall -Wextra -Werror -Iinclude tests/test_spi_protocol.cpp -o spi-test`.
