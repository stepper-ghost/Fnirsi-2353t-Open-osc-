# OpenOSC auf dem FNIRSI 2C53T

Dieser Entwicklungsstand ergänzt OpenOSC um ein AT32F403A-Gastimage für das FNIRSI 2C53T und um ein separates ESP32-S3-Projekt. Die Bedienoberfläche ist eine Kompaktansicht mit dem bestehenden LVGL. Aufnahme, Auswertung und SCPI-Befehle laufen auf dem AT32. Der ESP betreibt WLAN, BLE und den flüchtigen PSRAM-Speicher.

**Entwicklungsstand.** Die Hardwarefreigabe steht aus. Die Referenz betrifft insbesondere Platinenrevision V1.4. Erfasst werden bis zu 1.024 ADC-Codes je Kanal. Die Spannungsskalierung und die Bereiche des Analog-Frontends sind noch offen. Die Zeitbasis übernimmt aus der Referenz gemessene Werte. Die Firmware markiert die Zeit eines Records nur bei erkanntem Trigger-Handover und für bestätigte Codes als verifiziert. Generatorpegel werden in DAC-Codes angegeben. Der DMM-Modus zeigt Referenz-seitig dokumentierte Digitalsegmente und Einheiten des isolierten Messchips. Messgenauigkeit, Eingangsgrenzen und Ausgangspegel sind am Zielgerät zu prüfen.

## Bauen

Im Repository-Stamm mit PlatformIO Core:

```sh
pio run -e fnirsi_2c53t
pio test -e native_fnirsi
```

Der erste Befehl erzeugt `.pio/build/fnirsi_2c53t/OpenOSC-FNIRSI-2C53T-guest.bin`. Für die FPGA-Kaltinitialisierung vor dem erneuten Build `OPENOSC_FNIRSI_STOCK` auf die lokal entpackte offizielle Datei `APP_2C53T_V1.2.0_251015.bin` setzen. Das Extraktionsskript verifiziert den SHA-256 der vollständigen Datei und des FPGA-Abschnitts. Der Build ohne diese Eingabe zeigt keine Live-Aufnahmen. Das daraus lokal erzeugte Image enthält den FPGA-Abschnitt der Originalfirmware. [FNIRSI-Download](https://fnirsi.com.cn/firmware/p/5.html)

Der [ESP-Build](../src/esp32s3/README.md) nutzt ESP-IDF und ist unabhängig vom AT32-Build. Die AT32-Funkintegration ist im Standardbuild elektrisch inaktiv, weil eigene AT32-Pins für CS und READY noch auf der tatsächlichen Platine validiert werden müssen. Details stehen in den [SPI-Integrationshinweisen](SPI-COPROCESSOR.md).

## Installation und Werksdaten

Den 4-KiB-Kalibrierbereich ab `0x08006000` gerätespezifisch bytegenau sichern und den Dump mit einer zweiten Auslesung verifizieren. Eine CRC oder ein Foto allein ersetzt die Sicherung nicht. Die OpenScope-Referenz beschreibt die Auslesung per `caldump` und die Wiederherstellung der Originalanwendung über den FNIRSI-IAP. Die Originalfirmware separat aufbewahren. [OpenScope-Anleitung für Werkskalibrierung und IAP](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee0/README.md)

Das Linkerskript startet bei `0x08007000`, begrenzt das Image auf Adressen unter `0x080F0000` und reserviert 32 Byte am oberen RAM-Ende. Der Build prüft zusätzlich die Binärgröße und die Startvektoren. Er setzt den 224-KiB-SRAM-Modus eines zuvor mit Originalfirmware betriebenen Geräts voraus. Die Firmware enthält keine Routinen zum Schreiben von internem Flash, Option Bytes oder externem FNIRSI-NOR. Der ESP darf separat über seinen USB-Anschluss programmiert werden. [Referenz-Flashlayout](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee0/firmware/ld/at32f403a_app.ld)

## Bedienung und SCPI

Die Scope-Ansicht zeigt beide Kanäle als vorzeichenbehaftete ADC-Codes. Im Menü stehen FFT, Decoder, DMM, Generator und Funk zur Verfügung. Beim Wechsel in DMM oder Generator pausiert die Erfassung. Speichern legt einen Record im ESP-PSRAM ab. Der Link überträgt abgeschlossene Records und vergrößert die einzelne FPGA-Aufnahme nicht.

Der ESP stellt bei aktivierter Funkverbindung TCP 5025, WebSocket 5026 (`/scpi`) und den BLE Nordic UART Service bereit. Netzwerk-, Panel- und Pairing-Details stehen in der [ESP-Dokumentation](../src/esp32s3/README.md). Der FNIRSI-Port implementiert den folgenden Ausschnitt des OpenOSC-SCPI-Befehlssatzes. Texteingaben sind in Großschreibung zu senden und mit LF abzuschließen.

| Befehle | Ergebnis |
|---|---|
| `*IDN?`, `*OPC?`, `*CLS`, `SYST:ERR?` | Identifikation, synchroner Abschluss, Fehlerspeicher |
| `RUN`, `STOP`, `ACQ:STATE?` | Erfassung starten, anhalten, Status abfragen |
| `WAV:PRE?`, `WAV:DATA? <Index>`, `WAV:SOUR CH1\|CH2` | Metadaten und bis zu 24 Codes ab Index des gewählten Kanals. Für mehrere Blöcke desselben Records zuerst `STOP` senden. |
| `WAV:TIME <Code>`, `TRIG:LEV <Code>` | Zeitbasis 13 bis 20 und Triggerschwelle −127 bis 126 als ADC-Code |
| `FFT:STATE 0\|1`, `FFT:PEAK?` | 1.024-Punkte-FFT. Spitzenfrequenz in Hz bei verifizierter Zeitbasis. |
| `DEC:MODE <Protokoll>`, `DEC:BAUD <Baud>`, `DEC:STAT?`, `DEC:EVEN? <Index>`, `DEC:DATA? <Index>,<Offset>` | Decoder-Auswahl, UART-Baudrate, Status, Event-Metadaten, bis zu 64 Nutzdatenbytes als Hex. Für Single-ended-Signale bestimmt OpenOSC die Logikschwellen aus dem beobachteten Code-Hub. Differenzielle Spannungsdekodierung benötigt kalibrierte Kanäle. |
| `MEM:SAVE [Adresse]`, `MEM:LAST?`, `MEM:CAP?`, `MEM:DATA? <Adresse>` | Record ablegen, Startadresse und Kapazität abrufen, 32 PSRAM-Bytes als Hex lesen |
| `DMM:FUNC <Index>`, `DMM:READ?` | Einen belegten Messmodus wählen und die Anzeige des DMM abfragen. Die Indizes stehen im Typ `MeterFunction`. |
| `GEN:FREQ <Hz>`, `GEN:FREQ?`, `GEN:FUNC SIN\|SQU\|TRI\|SAW`, `GEN:OUTP ON\|OFF` | Frequenz und Wellenform konfigurieren und die Ausgabe schalten. Der Generator nutzt 64 Tabellenpunkte und maximal 250 kSamples/s. |
| `INST:SCOPE` | Zum Scope-Modus zurückkehren |

`WAV:PRE?` liefert Anzahl, Zähler und Nenner der Abtastrate, ein Flag für verifizierte Zeitbasis und `ADC_CODES`. `DEC:EVEN?` liefert Start- und Endindex, Ereignistyp, protokollspezifisches Feld und Zusatzfeld, Flags und Elementzahl.

Ein gespeicherter Record beginnt mit vier ASCII-Bytes `OSC1`. Es folgen fünf vorzeichenlose 32-Bit-Werte in Little Endian für Sequenz, Samplezahl, Zähler und Nenner der Abtastrate und das Zeitbasisflag. Anschließend kommen die Paare als je ein vorzeichenbehaftetes Byte CH1 und CH2 in Aufnahme-Reihenfolge. Der AT32 schreibt den Header zuletzt. Ohne explizite Adresse rückt die nächste Ablageposition pro erfolgreichem Record vor. Die PSRAM-Daten bleiben bis zum Abschalten oder Reset des Coprozessors erhalten.

## Quellen und offene Verifikation

- Firmwarebasis ist [OpenOSC 5a849fc](https://github.com/bve/OpenOSC/commit/5a849fc). Die frühere Projektplanung steht in [FNIRSI-PROJECT.md](FNIRSI-PROJECT.md).
- Hardwareinformationen und FPGA-Aufnahme orientieren sich an [OpenScope-2C53T e5fdee0](https://github.com/DavidClawson/OpenScope-2C53T/tree/e5fdee0). Hierzu zählen die FPGA-Sequenzen im `guest-coldtrace`-Pfad, die Display- und Tastenbelegung sowie die Reverse-Engineering-Notizen zu DMM und DAC.
- Auf dem Zielgerät sind Kaltstart, FPGA-Datenpfad, analoge Pegel, DMM-Modi, Generatorausgang, Rückkehr zur Originalanwendung und Erhalt der Kalibrierung zu prüfen. Für den Funkumbau kommen Stromreserve, Antennenlage, SPI-READY-Timing und hochohmiges MISO hinzu.
- ZOYI-spezifische Recovery, USB-Geräteklassen, lokale FAT-Dateien und alle Bedienelemente der vollständigen OpenOSC-Oberfläche sind vom FNIRSI-Gastimage noch nicht abgedeckt.
