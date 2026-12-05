# Messhardware des FNIRSI 2C53T

Der AT32-Treiber liefert zwei Kanäle mit je 1.024 ADC-Codes an OpenOSCs bestehendes `FrameView`. Die SPI3-Lesezugriffe verwenden die in OpenScope gemessene Rahmenlänge und prüfen den PC0-Übergabeimpuls. Ein Datensatz wird erst dann für zeitabhängige Messungen freigegeben, wenn der Treiber den Puffer ordnen und die CH1-Triggerkreuzung im erwarteten Bereich erkennen kann. Freilaufende Datensätze bleiben als ADC-Codes sichtbar. [OpenScope-2C53T FPGA-Treiber](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee06679deaed0de69b648381786263055cce/firmware/src/drivers/fpga.c)

Die Zeitbasis verwendet die gemessenen Codes `0x0e` bis `0x14` mit etwa 49,9 kS/s bis 500 S/s. `0x0d` ist für die Anzeige als vorläufige Zeitbasis verfügbar. Der Treiber schaltet beide Kanäle auf DC-Kopplung und die Relaisstellung 5. Die Umrechnung in Volt erfordert eine verifizierte vertikale Kalibrierung pro Gerät. [OpenScope-Zeitbasisdaten](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee06679deaed0de69b648381786263055cce/firmware/src/ui/scope_timebase.c)

Der FPGA benötigt nach einem Kaltstart die Konfigurationsdaten aus `APP_2C53T_V1.2.0_251015.bin`. Der Build übernimmt sie lokal aus dem über `OPENOSC_FNIRSI_STOCK` angegebenen Pfad. Das Extraktionsskript vergleicht die SHA-256-Prüfsumme der gesamten Herstellerdatei und der enthaltenen FPGA-Daten. Ein Build ohne Herstellerdatei meldet die Erfassung als unverfügbar. Die FPGA-Konfiguration berührt weder den internen AT32-Flash noch die individuelle Werkskalibrierung. [FNIRSI-Firmware V1.2.0](https://fnirsi.com.cn/firmware/p/5.html)

Der Signalgenerator spielt bis zu 1.024 DAC-Codes zyklisch über DAC2 (PA5), Timer 7 und DMA2-Kanal 4. Diese Belegung ist aus dem Stock-Code rekonstruiert. Die Aktualisierungsrate ist auf 250 kS/s begrenzt, passend zur maximalen Einschwingzeit des DAC unter den im Datenblatt genannten Prüfbedingungen. Frequenz und Ausgangsamplitude am Geräteanschluss brauchen einen Prüfstandtest. [OpenScope-Rekonstruktion](https://github.com/DavidClawson/OpenScope-2C53T/blob/e5fdee06679deaed0de69b648381786263055cce/reverse_engineering/analysis_v120/FUN_08022d40_ripcord_reconcile_2026-06-13.md) [AT32F403A-Datenblatt](https://arterychip.com/download/DS/DS_AT32F403A_V2.04_EN.pdf#page=79)

Die Host-Prüfung deckt die gemessene Zeitbasistabelle, den Betrieb ohne eingebettete FPGA-Daten und unveränderte ADC-Codes in OpenOSCs Einzel- und Zweikanal-Lesepfaden ab.

```sh
g++ -std=c++17 -DOPENOSC_FNIRSI_2C53T -Iinclude tests/test_fnirsi_measurement.cpp src/fnirsi/measurement.cpp src/acquisition/frame.cpp -o test-fnirsi-measurement
./test-fnirsi-measurement
```
