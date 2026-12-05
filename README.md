# FNIRSI 2C53T – OpenOSC / OpenScope Integration

Alternative Open-Source-Firmware für das FNIRSI 2C53T (Oszilloskop, Multimeter und Signalgenerator).

**Status: Projektplanung. Noch keine eigene lauffähige Firmware oder Hardwarevalidierung.**

## Ziel

OpenOSC vollständig als Hauptfirmware auf das FNIRSI 2C53T portieren. OpenScope-2C53T dient als Hardware- und Reverse-Engineering-Referenz und als Quelle geeigneter AT32-Treiber. OpenOSC-Anwendung, LVGL, Decoder, SCPI und Companion bleiben die Basis. Keine ungeprüfte Übernahme von ZOYI-Hardwaretreibern.

## Upstream-Projekte und Quellen

| Quelle | Verwendung |
|---|---|
| [OpenScope-2C53T – DavidClawson](https://github.com/DavidClawson/OpenScope-2C53T) | Native Hardwarebasis, Firmware, Reverse Engineering, Emulator |
| [OpenOSC – bve](https://github.com/bve/OpenOSC) | Funktionsumfang, Decoder, SCPI, Bedienoberfläche |
| [OpenOSC Wiki](https://github.com/bve/OpenOSC/wiki) | Bedienung und Funktionsreferenz |
| [OpenOSC SCPI](https://github.com/bve/OpenOSC/blob/main/docs/SCPI_DESKTOP.md) | PC-Fernsteuerung; Pfad beim Import prüfen |
| [OpenScope Dokumentation](https://github.com/DavidClawson/OpenScope-2C53T/tree/main/docs) | Entwicklungsstand, Versuche, Roadmap |
| [Hardwarearchitektur](https://github.com/DavidClawson/OpenScope-2C53T/blob/main/reverse_engineering/ARCHITECTURE.md) | Systemaufbau |
| [Pinbelegung](https://github.com/DavidClawson/OpenScope-2C53T/blob/main/reverse_engineering/HARDWARE_PINOUT.md) | MCU-Anschlüsse |
| [FPGA-Protokoll](https://github.com/DavidClawson/OpenScope-2C53T/blob/main/reverse_engineering/FPGA_PROTOCOL_COMPLETE.md) | Messdatenerfassung |
| [Platinenrevisionen](https://github.com/DavidClawson/OpenScope-2C53T/blob/main/docs/board_revisions.md) | Hardwarevarianten |
| [Kalibrierungsproblem #38](https://github.com/DavidClawson/OpenScope-2C53T/issues/38) | Schutz individueller Werkskalibrierung |
| [FPGA-Konfiguration #18](https://github.com/DavidClawson/OpenScope-2C53T/issues/18) | Hardwareerfassung und Cold Boot |
| [AT32 Firmware Library](https://github.com/ArteryTek/AT32F403A_407_Firmware_Library) | MCU-Treiber |
| [FreeRTOS Kernel](https://github.com/FreeRTOS/FreeRTOS-Kernel) | Echtzeitbetriebssystem |
| [Renode](https://renode.io/) | Emulator und automatisierte Tests |
| [Ghidra](https://ghidra-sre.org/) | Ergänzende Hardware- und Firmwareanalyse |

## Architektur

- **Hauptprojekt:** OpenOSC; **Hardware-Referenz:** OpenScope-2C53T, AT32F403A, Cortex-M4F, 240 MHz, 224 KiB SRAM im erweiterten Speichermodus, Gowin FPGA.
- **Anwendung:** Hardwareunabhängige Messalgorithmen, Decoder, SCPI und Logger aus OpenOSC nach Quellcodeprüfung übernehmen oder adaptieren.
- **HAL:** Einheitliche Schnittstellen für Samples, Zeitbasis, Trigger, Multimeter, Generator, Speicher, USB und Eingaben.
- **UI:** OpenOSC-LVGL-Oberfläche mit partiellen RGB565-Puffern und Software-Rendering; kein STM32-DMA2D.
- **Build:** Eigenes AT32-Target für OpenOSC; OpenScope-Makefile nur als Referenz für Toolchain, Startup und Guest-Image.

OpenOSC ist für ZT703S/ZT706S entwickelt. Deren Firmware, Recovery-Bootloader und Flash-Adressen sind nicht direkt kompatibel.

## Funktionsmatrix / Roadmap

Alle folgenden Punkte sind Ziele dieses neuen Projekts, keine Zusicherung bereits funktionierender Features.

| Priorität | Funktion | Aufgabe |
|---|---|---|
| P0 | Referenzbuild, Emulator, CI | Upstream-Versionen und Abhängigkeiten auf Commit-SHAs fixieren |
| P0 | Backup, Recovery, Werkskalibrierung | Individuelle Kalibrierdaten sichern, Rückkehr zur Originalfirmware prüfen |
| P0 | Zweikanal-Oszilloskop | Live-Erfassung, Zeitbasis, Trigger, Eingangsstufen und Skalierung validieren |
| P0 | Multimeter und Generator | Alle Messbereiche, Einheiten, Überlastanzeigen und Ausgangsparameter prüfen |
| P1 | UART, RS-232, RS-485, Modbus RTU | Decoder an echte Samples anbinden, Polarität, Baudrate und CRC testen |
| P1 | CAN, ISO CAN FD, LIN | Frame- und Fehlerdekodierung, Hardwaregrenzen und Timing prüfen |
| P1 | SPI, I²C | Kanalzuordnung und Zweikanalgrenzen berücksichtigen |
| P2 | 1-Wire, WS2812, DMX512, NEC IR, MDIO | Portierbarkeit je Protokoll nachweisen |
| P1 | SCPI über USB | USB CDC/USBTMC prüfen; kompatible PC-Steuerung und Live-Messdaten |
| P2 | Datenlogger | CSV/RAW-Export, Min/Max/AVG, Trends, Ah/Wh-Zähler |
| P2 | DSP | FFT, XY, MATH, Referenzkurven, Persistenz, Bode-Analyse |
| P2 | UI | Deutsch/Englisch, moderne Layouts, Farbschemata, Decoder-Splitview |
| P3 | Erweiterte Trigger, AWG, tiefer Messspeicher | FPGA-, ADC-, DAC-, RAM- und Flash-Grenzen zunächst messen |
| P3 | WLAN/BLE | Interner ESP32-S3-Zero-N8R8 als SPI-Coprozessor; siehe Hardwareentscheidung |
| P3 | Dual-Boot | Nur nach belastbarem Flashlayout- und Recovery-Nachweis |

Hinweis: RS-485 ist eine elektrische Schnittstelle, kein eigenes Anwendungsprotokoll. UART/Modbus werden aus geeigneten Signalen dekodiert. Bei SPI sind mit zwei Kanälen nicht alle Signale gleichzeitig erfassbar.

## SPI-Coprozessor – verbindliche Entwurfsentscheidung

Waveshare ESP32-S3-Zero-N8R8 (8 MiB Flash, 8 MiB PSRAM), interner Einbau. Ersetzt die frühere C3/UART- und separate APS6404L-Planung. OpenOSC bleibt Hauptfirmware. Der ESP übernimmt WLAN/BLE, blockweisen Messdatenspeicher und später DSP/Decoder. Der AT32 bleibt für Messhardware und LVGL verantwortlich.

Geplanter gemeinsamer SPI2-Bus mit NOR: PB13 SCK -> GPIO12, PB15 MOSI -> GPIO11, PB14 MISO <- GPIO13; eigener CS -> GPIO10 und READY <- GPIO9. AT32-CS/READY-Pins noch nicht freigegeben. PC2 ist belegt; PB12 bleibt NOR-CS. SWD und isolierte DMM-Verbindung erhalten. 3,3 V/GND nur nach Messung der Stromreserve, keine Rückspeisung. MISO muss bei inaktivem CS hochohmig sein; vor Anschluss an den NOR-Bus elektrisch verifizieren oder separat puffern. SPI zunächst langsam, danach Benchmark. Keine direkt adressierbare RAM-Erweiterung und keine Zusicherung tiefer FPGA-Aufzeichnungen.

Das ursprüngliche OpenOSC-Netzwerkverhalten (AP/STA, SCPI TCP 5025, WebSocket, BLE, Panel) bleibt Ziel. Der ursprüngliche UART-Transport wird durch SPI ersetzt, nicht die Anwendung. Basisgerät muss ohne Coprozessor funktionieren.

[Protokoll und Implementierungsstand](docs/SPI-COPROCESSOR.md)

Quellen: [Waveshare](https://www.waveshare.com/wiki/ESP32-S3-Zero), [ESP-IDF SPI Slave](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/spi_slave.html), [OpenOSC Companion](https://github.com/bve/OpenOSC/tree/main/src/esp32c3), [OpenScope Guest-Linker](https://github.com/DavidClawson/OpenScope-2C53T/blob/main/firmware/ld/at32f403a_guest.ld).

## Entwicklungsregeln

1. Beide Upstreams analysieren und unveränderte Referenzbuilds dokumentieren. Eine Feature- und Dateimatrix mit Quellpfaden, Lizenz, Abhängigkeiten und Status erstellen.
2. OpenOSC-Decoder und ihre Tests beibehalten; OpenScope nur als Hardware-Referenz nutzen.
3. Hardwareunabhängige Module mit synthetischen Testvektoren testen; anschließend reale Busaufzeichnungen vergleichen.
4. Keine Messwerte, unterstützten Abtastraten oder Kalibrierparameter erfinden. Unbekannte Werte ausdrücklich kennzeichnen.
5. RAM, Flash, Stack, CPU-Last und Display-Performance für jeden Build erfassen.
6. Hardwaretests und Emulatorergebnisse getrennt dokumentieren. Ein grüner Build ist kein Nachweis korrekter Messwerte.
7. Keine automatische Installation auf dem Gerät. Flashen erst nach geprüftem Backup, eindeutigem Modell und Freigabe.
8. Upstream-Herkunft und Lizenzhinweise bei jeder Codeübernahme erhalten.

## Bekannte Einschränkungen der Basis

Laut OpenScope-Upstream ist der Build `guest-coldtrace` der Pfad für reale FPGA-Erfassung. Standard- und einfache Guest-Builds zeigen synthetische Demodaten. Zeitbasis, absolute Amplitudenkalibrierung und Anbindung weiterer Messfunktionen sind noch nicht vollständig validiert.

Daher hat die zuverlässige Messfunktion Vorrang vor neuen Features. Die nominellen Herstellerdaten sind keine Garantie für die alternative Firmware.

## Referenzbuild (Upstream, nicht dieses Repository)

Siehe [OpenScope README](https://github.com/DavidClawson/OpenScope-2C53T#readme) für die jeweils gültigen Abhängigkeiten und Buildanweisungen.

```bash
git clone https://github.com/DavidClawson/OpenScope-2C53T.git
cd OpenScope-2C53T/firmware
git clone https://github.com/ArteryTek/AT32F403A_407_Firmware_Library.git at32f403a_lib
git clone https://github.com/FreeRTOS/FreeRTOS-Kernel.git FreeRTOS
make guest-coldtrace
```

Dieser Build ist hier noch nicht ausgeführt worden. Die Befehle installieren keine Firmware auf dem Gerät.

## Sicherheit und Recovery

**Keine Firmware dieses Projekts für sicherheitskritische oder Netzspannungsmessungen verwenden, solange Messgenauigkeit, Eingangsbereiche und Schutzfunktionen nicht validiert sind.**

- Nur FNIRSI 2C53T; keine Images für 2C23T, ZT703S oder ZT706S verwenden.
- Individuelle 4096-Byte-Werkskalibrierung gemäß Upstream-Anleitung sichern und Backup prüfen.
- Zunächst den originalen FNIRSI-IAP-Bootloader erhalten (Guest-Image).
- Keine Option-Bytes verändern, keinen Mass-Erase und kein `make flash-all` im normalen Entwicklungsablauf.
- Originalfirmware, Wiederherstellungsverfahren und Prüfsummen dokumentieren.
- Keine fremden Kalibrierdaten auf das eigene Gerät übertragen.

## Geplante Repository-Struktur

```text
firmware/       Native FNIRSI-Firmware
docs/           Architektur, Quellen, Entscheidungen, Portierungsmatrix
tests/          Unit-, Protokoll- und Regressionstests
tools/          Build-, Analyse- und PC-Werkzeuge
emulator/       Hardwarefreie UI- und Funktionstests
```

## Abschlusskriterien für eine erste stabile Version

Reproduzierbarer Build, validierte Backup-/Recovery-Prozedur, real gemessene Scope-/DMM-/Generator-Funktionen, dokumentierte Abweichungen zur Originalfirmware, getestete Decoder, vollständige Lizenz- und Quellenangaben. Erst danach als stabile Firmware veröffentlichen.

## Lizenz und Danksagung

Geplante Lizenz: GPL-3.0, entsprechend den beiden Upstream-Projekten. Vor dem Import sind die konkreten Lizenzdateien aller Komponenten, deren Kompatibilität und etwaige separate Rechte an FPGA-Bitstreams zu prüfen. Keine proprietären Firmwarebestandteile ohne entsprechende Erlaubnis veröffentlichen.

Dieses Projekt ist unabhängig von FNIRSI, OpenOSC und OpenScope. Dank an bve, DavidClawson und die jeweiligen Mitwirkenden für ihre Vorarbeiten.
