# Schedule & Milestones

## Stand bis 09.12.2026

Quellen: Git-History des Repos, Dateidaten und die Tests vom 09.12.2026.

| Datum | Ergebnis |
|---|---|
| 18.10.2026 | Repo angelegt |
| 24.-26.10.2026 | erster Entwurf der Systemarchitektur (Diagramm), ROS 2 ergaenzt |
| 25.10.2026 | FC-Parameter gesichert (`parameter/Drohne2_Parameter_Original_2026-10-25.param`) |
| 03.11.2026 | FC-Parameter fuer die Halle (Failsafe Land, Akku-Warnung, Notlandung, Kapazitaet) |
| 10.-11.11.2026 | Doku-Struktur mit MkDocs, Veroeffentlichung per GitHub Actions |
| 12.11.2026 | erste Kartierungsdateien (ROS 2) im Repo |
| 21.11.2026 | erste Karte `maps/raum1` |
| 06.12.2026 | Kartierung mit LiDAR am Laptop: Launch (T-mini Plus, RF2O, slam_toolbox), Profile, Scan-Filter, Karten-Tools, Rosbag-Workflow mit synthetischen Testdaten |
| 09.12.2026 | Startcheck `tools/check_mapping.sh`, erster Test mit echtem LiDAR (`stuhl_test`): neue Konfiguration deutlich besser als die alte, siehe [2D-Kartierung](../software/mapping.md) |

**Aktuell**: FC und Pi fallen aus. Die Kartierung laeuft nur mit dem LiDAR am Laptop, Flugtests sind
derzeit nicht moeglich.

## Naechste Schritte bis zur Demo am 27.01.2027

Vorschlag, mit dem Team abzustimmen. Reihenfolge nach Abhaengigkeit, ohne feste Termine:

1. **Kartierung am Laptop absichern** (unabhaengig von FC und Pi)
    - Massband-Messungen und Vergleich mit `tools/map/measure_map.py`
    - weitere Aufnahmen: zweiter Raum, Gang oder Tuerdurchgang
    - sporadischen Treiber-Absturz beim Start untersuchen
2. **FC und Pi wieder in Betrieb nehmen**
    - Ursache des Ausfalls klaeren
    - `relay.py` ins Repo uebernehmen
    - Soll-Werte fuer SERIAL1, SR1, EKF-Quellen und RC8 festlegen (`parameter/README.md`)
3. **FC-Daten in die Kartierung**
    - `fc_odom_bridge` mit echtem FC testen und in den Launch einbinden
    - Vergleich RF2O gegen FC-Odometrie
4. **LiDAR auf der Drohne**
    - Montage, Profil `drone` mit echten Fluegen pruefen (Neigung, Doppelwaende)
5. **Demo-Vorbereitung**
    - Ablauf festlegen, Generalprobe, Karten und Messwerte fuer die Praesentation

**27.01.2027**: Demo
