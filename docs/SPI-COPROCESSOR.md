# SPI coprocessor v1 (prototype)

Hardware: Waveshare ESP32-S3-Zero-N8R8. AT32 SPI2 master; ESP SPI slave. Separate CS and active-high READY (one transaction queued); verify MISO isolation from the existing NOR before electrical connection. ESP slave DMA buffers must be aligned internal DMA-capable RAM unless the specific SDK and configuration qualify PSRAM DMA. Allocate data store from PSRAM dynamically; report actual usable capacity, not nominal 8 MiB.

Protocol prototype in coprocessor/protocol.hpp: fixed 1048-byte SPI mode 0 packets, explicit little-endian fields, CRC32, sequence, bounds checking. Header 24 bytes, payload 1024 bytes. Request and response use separate transactions, with READY gating each. During request phase slave TX is dummy; during response phase master TX is dummy. After invalid requests return an invalid packet and reset to request phase. Master must resynchronize after timeout; physical reset or a defined recovery handshake is not yet implemented. No blind write retries across sessions. INFO reports allocated capacity; READ/WRITE address byte offsets, responses echo sequence and address, opcode bit 7 set. No persistence promised.

Next implementation: ESP-IDF project and slave driver, AT32 SPI2 arbitration (NOR and coprocessor), timeout/recovery, buffer ownership and OpenOSC record adapters, then SCPI/WLAN/BLE and DSP. Host tests exercise codec, store bounds and integrity. Hardware and target builds not yet performed. Start SPI at 1 MHz and characterize before raising clock. ESP has a separate power budget; preserve isolation and measurement accuracy. No flashable firmware yet.

Host test: `c++ -std=c++17 -Wall -Wextra -Werror tests/test_spi_protocol.cpp -o /tmp/fnirsi-spi-test && /tmp/fnirsi-spi-test`.
