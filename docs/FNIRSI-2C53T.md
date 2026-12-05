# OpenOSC auf dem FNIRSI 2C53T

OpenOSC läuft als AT32F403A-Gastimage für das FNIRSI 2C53T. Der AT32 übernimmt Aufnahme, OpenOSC-Kurvenanzeige, Auswertung und SCPI. Der separate ESP32-S3 betreibt WLAN, BLE und den flüchtigen Messdatenspeicher im PSRAM.

**Entwicklungsstand.** Die Hardwarefreigabe steht aus. Die Referenz betrifft insbesondere Platinenrevision V1.4. Der Erfassungspfad übernimmt bis zu 1.024 ADC-Codes je Kanal, 21 belegte Zeitbasiscodes, sechs Frontend-Bereichscodes und AC/DC-Kopplung. Die kürzesten Zeitbasiscodes verwenden im Zweikanalmodus 125 MSa/s je Kanal. Der Zeitmaßstab einer Aufnahme gilt bei erkanntem Trigger-Handover und qualifiziertem Trigger als verifiziert. Eine manuelle Zweipunkt-Kalibrierung im RAM gilt für Kanal, Bereich, Kopplung und Offset-Code. Die Firmware liest belegte Werks-Trimmwerte für den vertikalen Offset zu Diagnosezwecken. Eine automatische Skalierung in Volt aus den Werksdaten erfordert weitere Messbelege. Generatorpegel werden in DAC-Codes angegeben. Messgenauigkeit, Eingangsgrenzen und Ausgangspegel sind am Zielgerät zu prüfen. [Zeitbasis-Messungen der Referenz](https://github.com/DavidClawson/OpenScope-2C53T/pull/75)

## Bauen

Im Repository-Stamm mit PlatformIO Core:

```sh
pio run -e fnirsi_2c53t
pio test -e native_fnirsi
```

Der erste Befehl erzeugt `.pio/build/fnirsi_2c53t/OpenOSC-FNIRSI-2C53T-guest.bin`. Für die FPGA-Kaltinitialisierung vor dem erneuten Build `OPENOSC_FNIRSI_STOCK` auf die lokal entpackte offizielle Datei `APP_2C53T_V1.2.0_251015.bin` setzen. Das Extraktionsskript verifiziert den SHA-256 der vollständigen Datei und des FPGA-Abschnitts. Der Build ohne diese Eingabe zeigt keine Live-Aufnahmen. Das daraus lokal erzeugte Image enthält den FPGA-Abschnitt der Originalfirmware. [FNIRSI-Download](https://fnirsi.com.cn/firmware/p/5.html)

Der ESP-Build nutzt ESP-IDF und ist unabhängig vom AT32-Build. Für den Seeed XIAO ESP32-S3 `idf.py -C src/esp32s3 -D OPENOSC_FNIRSI_ESP_BOARD=xiao build` verwenden. Der Standardwert `waveshare` baut für den Waveshare ESP32-S3-Zero-N8R8. Die AT32-Funkintegration bleibt bis zur Validierung der CS- und READY-Lötpunkte inaktiv. [ESP-Build](../src/esp32s3/README.md) · [SPI-Pinbelegung](SPI-COPROCESSOR.md)

## Installation und Werksdaten

Den 4-KiB-Kalibrierbereich ab `0x08006000` gerätespezifisch bytegenau sichern und den Dump mit einer zweiten Auslesung verifizieren. Eine CRC oder ein Foto allein ersetzt die Sicherung nicht. Die OpenScope-Referenz beschreibt die Auslesung per `caldump` und die Wiederherstellung der Originalanwendung über den FNIRSI-IAP. Die Originalfirmware separat aufbewahren. [OpenScope-Anleitung für Werkskalibrierung und IAP](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee0/README.md)

Das Linkerskript startet bei `0x08007000`, begrenzt das Image auf Adressen unter `0x080F0000` und reserviert 32 Byte am oberen RAM-Ende sowie mindestens 8 KiB für den Stack. Der Build prüft die Binärgröße und die Startvektoren. Er setzt den 224-KiB-SRAM-Modus eines zuvor mit Originalfirmware betriebenen Geräts voraus. Der AT32 liest den Werksblock für die Scope-Trimmwertdiagnose und die Sicherung über USB CDC. Lokale Aufnahmen schreibt er in das separate W25Q128-Nutzervolumen. Der ESP kann separat über seinen USB-Anschluss programmiert werden. [Referenz-Flashlayout](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee0/firmware/ld/at32f403a_app.ld)

Nach der Installation liest `python scripts/backup_fnirsi_calibration.py COM5 fnirsi-nachher.bin --compare fnirsi-vorher.bin` den Werksblock zweimal über USB aus und prüft Prüfsumme und Dateivergleich. Das Programm benötigt Python mit `pyserial` sowie eine laufende Gastfirmware und ein erkanntes USB-Gerät. Für die Sicherung vor der Erstinstallation das oben verlinkte Referenzverfahren verwenden.

## Bedienung und SCPI

Die Scope-Ansicht nutzt den OpenOSC-Renderer für Kurven, Zoom, Verschieben, Cursor, XY und FFT. Die Eingangseinstellungen umfassen Bereich, Kopplung und für CH1 die Trigger-Betriebsarten Auto, Normal und Single mit steigender, fallender oder beliebiger Flanke. Beim Wechsel in DMM oder Generator pausiert die Erfassung. Die OpenOSC-Multimeteranzeige bietet MIN/MAX/AVG, Verlauf, REL sowie manuelles, verzögertes, stabiles und automatisches HOLD. Messmodi umfassen Gleich- und Wechselspannung, Gleich- und Wechselstrom, Widerstand, Durchgang, Diodentest, Kapazität, den internen Temperatursensor und die Auto-Funktion des Geräts.

Bei verbundenem ESP speichert SAVE eine fertige Aufnahme im PSRAM. Ohne verbundenen ESP speichert die Taste im lokalen Benutzervolumen, sofern ein unterstütztes Volume vorliegt. `Recall last` lädt die letzte erreichbare Aufnahme. Run/Stop kehrt zur Live-Anzeige zurück. Das gespeicherte Format enthält Zeitbasis und Rohcodes. Für wieder geladene Aufnahmen fehlen darin Spannungs-Kalibrierkoeffizienten und Triggerposition.

Der Signalgenerator öffnet mit abgeschaltetem Ausgang. Die Bedienseite bietet eine Kurvenvorschau, Frequenz bzw. AWG-Abtastrate, Tastgrad für Rechteck und Ausgangspegel in DAC-Codes. Run/Stop schaltet die Ausgabe. Die Bode-Funktion kann zwischen 5 Hz und 3.906,25 Hz bis zu 64 Punkte aufnehmen. Für Verstärkung und Phase verwendet sie die beiden manuell kalibrierten Kanäle. Der Bode-Hardwarepfad mit gleichzeitiger Erfassung und DAC-Ausgabe ist am Gerät zu prüfen.

Die Decoder-Ergebnisansicht verwendet die OpenOSC-Tabelle mit protokollspezifischen Details. Up/Down wählt ein Ereignis, Left/Right blättert und Select öffnet die Details.

USB CDC ACM, USBTMC und Funk verwenden getrennte Sitzungen des OpenOSC-SCPI-Kerns. Die USB-Entwicklungskennung lautet `CAFE:4011`. Über CDC den virtuellen COM-Port mit DTR öffnen und `*IDN?\n` senden. Über USBTMC können Geräteanfragen mit EOM abgeschlossen werden. Der ESP stellt bei aktivierter Funkverbindung TCP 5025, WebSocket 5026 (`/scpi`) und den BLE Nordic UART Service bereit. Die USB-Erkennung am Gerät steht aus. [ESP-Dokumentation](../src/esp32s3/README.md)

| Befehle | Ergebnis |
|---|---|
| `*IDN?`, `*OPC?`, `*CLS`, `SYST:ERR?` | Identifikation, synchroner Abschluss, Fehlerspeicher |
| `RUN`, `STOP`, `ACQ:STATE?` | Erfassung starten, anhalten, Status abfragen |
| `WAV:PRE?`, `WAV:DATA?`, `WAV:SOUR CH1\|CH2` | OpenOSC-Wellenformmetadaten und binärer Kurvenblock. `WAV:LEG:PRE?` und `WAV:DATA? <Index>` liefern das frühere Textformat und bis zu 24 Codes pro Anfrage. |
| `CHAN1:CODE 4` … `9`, `CHAN2:CODE?`, `CHAN1:COUP AC`, `TRIG:EDGE:SLOP POS\|NEG\|EITH` | FNIRSI-Bereichscode und Kopplung wählen, CH1-Triggerflanke setzen. `CHANx:SCAL?` liefert Volt pro Division aus der Zweipunkt-Kalibrierung. |
| `WAV:TIME <Code>`, `TRIG:LEV <Code>`, `TRIG:LEV?` | Zeitbasis 0 bis 20 und Triggerschwelle −127 bis 126 als ADC-Code |
| `MEAS:RAW?`, `MEAS:VOLT?` | Rohmesswerte bzw. Minimum, Maximum und Spitze–Spitze in Volt bei vorhandener Kalibrierung |
| `CAL:USER <Code1>,<V1>,<Code2>,<V2>`, `CAL:USER?`, `CAL:USER:CLE` | Manuelle Zweipunkt-Kalibrierung im RAM. Kanal am Bedienfeld oder über `WAV:LEG:SOUR CH1\|CH2` auswählen. |
| `CAL:FACT:CRC?`, `CAL:FACT:DATA? <Offset>`, `CAL:FACT:TRIM?` | Werksblock-Prüfsumme, bis zu 64 Bytes als Hex und die beiden vertikalen Offset-Trimmwerte für den gewählten Kanal und Bereich. Nur über USB CDC. |
| `CAL:REF:RAW?`, `CAL:REF:RAW <Code>`, `CAL:REF:DEF` | Aktuellen Offset-DAC/PWM-Code und Override-Flag lesen, DC-Offset im RAM setzen oder zurücksetzen. Nur über USB CDC. Zum Abgleich den Eingang mit einem bekannten ruhigen Signal oder Masse verbinden. |
| `FFT:STATE 0\|1`, `FFT:PEAK?` | 1.024-Punkte-FFT. Spitzenfrequenz in Hz bei verifizierter Zeitbasis. |
| `DEC:MODE <Protokoll>`, `DEC:BAUD <Baud>`, `DEC:STAT?`, `DEC:EVEN? <Index>`, `DEC:DATA? <Index>,<Offset>` | Decoder-Auswahl, UART-Baudrate, Status, Event-Metadaten, bis zu 64 Nutzdatenbytes als Hex. Für Single-ended-Signale bestimmt OpenOSC die Logikschwellen aus dem beobachteten Code-Hub. Differenzielle Spannungsdekodierung benötigt kalibrierte Kanäle. |
| `MEM:SAVE [Adresse]`, `MEM:LAST?`, `MEM:CAP?`, `MEM:DATA? <Adresse>` | Record ablegen, Startadresse und Kapazität abrufen, 32 PSRAM-Bytes als Hex lesen |
| `MEM:LOG 0\|1`, `MEM:LOG?` | Fertige Aufnahmen automatisch im PSRAM ablegen. Abfrage liefert Aktiv-Flag und Anzahl seit Start. |
| `MEM:RECALL [Adresse]`, `FILE:RECALL [Name]` | Eine Aufnahme aus PSRAM oder FAT in die Scope-Ansicht laden. Ohne Argument die zuletzt bekannte PSRAM-Adresse bzw. den größten vorhandenen FAT-Aufnahmenamen verwenden. |
| `FILE:SAVE`, `FILE:CAT? [Index]`, `FILE:DATA? <Name>,<Offset>`, `FILE:DEL <Name>` | Lokale Aufnahme im Ordner `OPENOSC` speichern, auflisten, blockweise auslesen oder löschen. |
| `DMM:FUNC <Index>`, `DMM:READ?`, `SYST:DMM:PACK?`, `SYST:DMM:STAT?` | Messmodus wählen, Anzeige abfragen, bestätigten Rohreport auslesen oder Statistik abrufen. Die Indizes stehen im Typ `MeterFunction`. |
| `SYST:DISP:BRIG?`, `SYST:DISP:BRIG <25…100>`, `SYST:BATT:RAW?` | Displayhelligkeit lesen oder setzen, rohen Batterie-ADC-Code für die Diagnose lesen. Eine belegte Umrechnung in Prozent oder Ladestatus fehlt. |
| `SYST:MEM:SRAM?` | Fünf Werte in Bytes: überwachte Stackreserve, seit dem Start unberührter Teil, freier LVGL-Heap, größter freier Heapblock und maximal belegter LVGL-Heap. Den Wert nach Grafik-, FFT-, Decoder- und USB-Aktivität abfragen. Die Stackmarkierung erfasst beschriebene Adressen und kann einen unbeschriebenen Teil eines Stackframes übersehen. |
| `BODE:CONF <Start-Hz>,<Stopp-Hz>`, `BODE:ACT START\|CANC`, `BODE:STAT?`, `BODE:DATA?` | Frequenzgang mit DAC-Ausgang und zwei kalibrierten Live-Kanälen messen. CH1 misst am DUT-Eingang, CH2 am Ausgang. Die Funktion beendet die DAC-Ausgabe und stellt die Scope-Einstellungen nach Abschluss oder Abbruch wieder her. |
| `SOUR:FREQ <Hz>`, `SOUR:FUNC`, `OUTP ON\|OFF`, `SOUR:ARB:DATA` | Frequenz und Wellenform konfigurieren, Ausgabe schalten oder einen binären AWG-Block mit DAC-Codes in den RAM laden. Standardformen nutzen 64 Tabellenpunkte. Der Gastbuild begrenzt den DAC auf 250 kSamples/s. |
| `INST:SCOPE` | Zum Scope-Modus zurückkehren |

`WAV:LEG:PRE?` liefert Anzahl, Zähler und Nenner der Abtastrate, ein Flag für verifizierte Zeitbasis und `ADC_CODES`. `MEAS:RAW?` liefert Anzahl, Minimum, Maximum, Spitze–Spitze, Mittelwert und Effektivwert. Die letzten zwei Werte sind in Tausendstel ADC-Code. `DEC:EVEN?` liefert Start- und Endindex, Ereignistyp, protokollspezifisches Feld und Zusatzfeld, Flags und Elementzahl.

Ein gespeicherter Record beginnt mit vier ASCII-Bytes `OSC1`. Es folgen fünf vorzeichenlose 32-Bit-Werte in Little Endian für Sequenz, Samplezahl, Zähler und Nenner der Abtastrate und das Zeitbasisflag. Anschließend kommen die Paare als je ein vorzeichenbehaftetes Byte CH1 und CH2 in Aufnahme-Reihenfolge. Beim PSRAM schreibt der AT32 den Header zuletzt. Die PSRAM-Daten bleiben bis zum Abschalten oder Reset des Coprozessors erhalten. Auch beim automatischen Speichern sind die Records einzelne Aufnahmen mit möglicherweise zeitlichen Lücken dazwischen.

Lokale Dateien verwenden das vorhandene 14-MiB-FAT12-Nutzervolumen des Winbond W25Q128. Die Firmware prüft Geräte-ID und Volumengeometrie und formatiert den Datenträger nicht. Sie legt vollständige Aufnahmen als `CAP00000.BIN` und folgende im eigenen Unterverzeichnis ab. Das Fabrik-Asset-Volume unterhalb von `0x200000` und der Bootsektor des Nutzervolumens sind vom Schreibpfad ausgeschlossen. Dieser FAT-Pfad ist mit einem synthetischen Datenträger getestet. Die NOR-Schreibvorgänge am Gerät sind noch zu prüfen. [Referenz zum W25Q128-Layout](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee0/reverse_engineering/analysis_v120/w25q128_flash_map_2026-06-13.md)

## Quellen und offene Verifikation

- Firmwarebasis ist [OpenOSC 5a849fc](https://github.com/bve/OpenOSC/commit/5a849fc). Die frühere Projektplanung steht in [FNIRSI-PROJECT.md](FNIRSI-PROJECT.md).
- Hardwareinformationen und FPGA-Aufnahme orientieren sich an [OpenScope-2C53T e5fdee0](https://github.com/DavidClawson/OpenScope-2C53T/tree/e5fdee0). Hierzu zählen die FPGA-Sequenzen im `guest-coldtrace`-Pfad, die Display- und Tastenbelegung sowie die Reverse-Engineering-Notizen zu DMM und DAC.
- Auf dem Zielgerät sind Kaltstart, FPGA-Datenpfad, analoge Pegel, DMM-Modi, Generatorausgang, Rückkehr zur Originalanwendung und Erhalt der Kalibrierung zu prüfen. Für den Funkumbau kommen Stromreserve, Antennenlage, SPI-READY-Timing und hochohmiges MISO hinzu.
- Offen bleiben unter anderem die automatische werkseitige Spannungsskalierung, zusätzliche Analogbereiche, manuelle DMM-Bereichswahl und tiefere FPGA-Aufnahmen. Die Rückkehr zur Originalanwendung verwendet den originalen IAP-Bootloader.
