# FC-Parameter (ArduPilot, Drohne 2)

## Dateien

| Datei | Inhalt |
|---|---|
| `Drohne2_Parameter_Original_2026-10-25.param` | Parameterstand vom 25.10.2026 ("Original", vor den Aenderungen fuer die Halle) |
| `Drohne2_Parameter_Halle_2026-11-03.param` | Stand 03.11.2026 fuer die Halle: Failsafe Land, Akku-Warnung, Notlandung, Akku-Kapazitaet (laut Commit-Nachricht) |

## Soll-Liste fuer Pi-Anbindung und Indoor-Betrieb

Diese Parameter muessen fuer den Betrieb mit dem Pi (`relay.py`) und ohne GPS festgelegt und geprueft
werden. Werte stehen hier bewusst noch nicht drin: Sie werden vom Team festgelegt und erst nach einem
Test mit FC und Pi eingetragen.

| Parameter | Zweck | Soll-Wert |
|---|---|---|
| `SERIAL1_PROTOCOL`, `SERIAL1_BAUD` | UART zum Raspberry Pi (MAVLink) | offen |
| `SR1_*` (z. B. `SR1_POSITION`, `SR1_EXTRA1`, `SR1_EXTRA2`, `SR1_EXT_STAT`) | Telemetrie-Raten auf SERIAL1 zum Pi | offen |
| `EK3_SRC1_*`, `EK3_SRC2_*`, `EK3_SRC3_*`, `EK3_SRC_OPTIONS` | Positions-, Geschwindigkeits- und Gier-Quellen des EKF3 (Optical Flow, Hoehe) | offen |
| `RC8_OPTION` (und `RC8_MIN`, `RC8_MAX`) | Schalterfunktion auf Kanal 8 der Fernsteuerung | offen |

**SERIAL6** ist vom Prof so gesetzt und wird nicht geaendert.

Parameter am FC nur nach Absprache im Team aendern und danach eine neue `.param`-Datei mit Datum ablegen.
