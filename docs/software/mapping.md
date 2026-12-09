# 2D-Kartierung mit LiDAR (Handheld / Drohne)

YDLIDAR T-mini Plus am Laptop, RF2O-Laser-Odometrie und slam_toolbox (online_async) unter ROS 2 Jazzy.
Kein Flugcontroller, kein Pi: FC und Pi fallen derzeit aus, deshalb laeuft die Kartierung nur mit dem
LiDAR per USB am Laptop. Die Odometrie kommt aus den Scans (RF2O), nicht vom FC.

```
/scan --(scan_filter)--> /scan_filtered --> RF2O ---------> TF odom -> base_footprint
                                       \--> slam_toolbox --> TF map -> odom, /map
static TF: base_footprint -> laser_frame (Montage des LiDAR)
```

Frames: `map`, `odom`, `base_footprint`, `laser_frame`. Nicht gleichzeitig `fc_odom_bridge` oder
`mapper_node` starten: beide publizieren konkurrierende TFs.

## Einmalig einrichten

```bash
# USB-Port ohne sudo: Benutzer in die Gruppe dialout, danach ab- und wieder anmelden
sudo usermod -aG dialout $USER
groups | grep dialout

# Workspace: ydlidar_ros2_driver und rf2o_laser_odometry liegen in ~/drone_ws (Underlay).
# drone_mapper aus dem Repo als Overlay bauen (ueberschreibt die Kopie in ~/drone_ws):
source /opt/ros/jazzy/setup.bash
source ~/drone_ws/install/setup.bash
cd <repo>/ros2_ws
colcon build --symlink-install --allow-overriding drone_mapper
source install/setup.bash
```

Reihenfolge beim Sourcen in jedem Terminal: Jazzy, dann `~/drone_ws`, dann `<repo>/ros2_ws`.

### Fremdpakete (Underlay `~/drone_ws`)

Nicht im Repo, nur diese Stände sind getestet:

| Paket | Quelle | Commit | Aenderung |
|---|---|---|---|
| YDLidar-SDK | github.com/YDLIDAR/YDLidar-SDK | `e008f32` | keine, nach `/usr/local` installiert |
| ydlidar_ros2_driver | github.com/YDLIDAR/ydlidar_ros2_driver | `6b9f249` | Jazzy-Patch `ros2_ws/patches/ydlidar_ros2_driver_jazzy.patch` |
| rf2o_laser_odometry | github.com/MAPIRlab/rf2o_laser_odometry (Branch `ros2`) | `b38c68e` | keine |
| slam_toolbox, nav2_map_server | apt (`ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-map-server`) | 2.8.5 / 1.3.14 | keine |

```bash
# SDK
git clone https://github.com/YDLIDAR/YDLidar-SDK.git ~/YDLidar-SDK
cd ~/YDLidar-SDK && git checkout e008f32 && mkdir -p build && cd build
cmake .. && make && sudo make install

# Treiber und RF2O
mkdir -p ~/drone_ws/src && cd ~/drone_ws/src
git clone https://github.com/YDLIDAR/ydlidar_ros2_driver.git
git -C ydlidar_ros2_driver checkout 6b9f249
git -C ydlidar_ros2_driver apply <repo>/ros2_ws/patches/ydlidar_ros2_driver_jazzy.patch
git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git
git -C rf2o_laser_odometry checkout b38c68e
cd ~/drone_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

# nur fuer fc_odom_bridge (spaeter mit FC)
pip install --user pymavlink
```

**Treiber-Fix fuer Jazzy**: Der Treiber ruft `declare_parameter("name")` ohne Typ und ohne Standardwert
auf. Diese Ueberladung gibt es im rclcpp von Jazzy nicht mehr, der Treiber kompiliert so nicht. Der Patch gibt jedem Parameter
seinen Typ mit (`PARAMETER_STRING`, `_INTEGER`, `_BOOL`, `_DOUBLE`). Fuer `intensity_bit`, `debug`,
`invalid_range_is_inf` und `m1_mode`..`m3_mode` wird stattdessen `dynamic_typing` gesetzt, weil
deren Typ in den YAML-Dateien uneinheitlich ist. Der Patch aendert nur `src/ydlidar_ros2_driver_node.cpp`.

## Startcheck: ein Befehl

`tools/check_mapping.sh` startet den Launch selbst, prueft alle Teile und gibt eine Ergebnistabelle aus.
Die ROS-Umgebung (Jazzy, `~/drone_ws`, `ros2_ws/install`) sourct es bei Bedarf selbst.

```bash
tools/check_mapping.sh              # pruefen, danach alles beenden
tools/check_mapping.sh --keep       # pruefen und weiterlaufen lassen, direkt in RViz kartieren
```

| Option | Bedeutung |
|---|---|
| `--port DEV` | serieller Port (Standard `/dev/ttyUSB0`) |
| `--profile NAME` | `handheld` (Standard), `slow_indoor`, `drone` |
| `--config DATEI` | eigene slam_toolbox-Config statt Profil |
| `--no-filter` | ohne Scan-Filter (`scan_filter:=false`) |
| `--seconds N` | maximale Wartezeit auf den Start (Standard 30 s) |
| `--no-rviz` | RViz nicht starten |
| `--keep` | Launch nach dem Check weiterlaufen lassen; PID und Befehl zum Beenden werden ausgegeben |
| `--bag PFAD` | Test ohne LiDAR: `/scan` aus einem Bag (z. B. von `make_synthetic_bag.py`) |
| `-- ARGS` | weitere Launch-Argumente, z. B. `-- laser_yaw:=3.1416` |

Ablauf:

1. **Vorab-Checks**, bei Problemen Abbruch mit Loesung (Exit 3): Overlay gebaut, Port vorhanden,
   Gruppe dialout aktiv, Port nicht von einem anderen Programm belegt, keine alten Mapping-Prozesse,
   keine fremden Nodes in derselben `ROS_DOMAIN_ID`.
2. **Launch** in eigener Prozessgruppe, Log unter `logs/check_<Datum>_<Zeit>.log`.
3. **Messung** ueber 6 s, sobald slam_toolbox aktiv ist und RF2O den ersten Scan hat (spaetestens
   nach `--seconds`). Stirbt der Treiber vorher, geht es sofort weiter.
   - Treiber: Node laeuft, `/scan` 10 Hz (+-15 %), gueltige Messungen pro Scan (Fehler unter 50,
     Warnung unter 150 von 430), kein Bind-/Permission-Fehler, kein Absturz
   - scan_filter: `/scan_filtered` kommt, Verwurfsrate berechnet und laut Log (Warnung ueber 50 %)
   - RF2O: `/odom_rf2o` kommt (Warnung unter 6 Hz), Pose nicht eingefroren, keine Spruenge ueber 2 m/s
   - slam_toolbox: Lifecycle `active`, `/map` vorhanden und aktualisiert, Groesse, Anteil belegt/frei
   - TF: `map -> odom -> base_footprint -> laser_frame` vollstaendig, dynamische TFs juenger als 0.5 s
4. **Log-Auswertung**: ERROR, WARN, dropped, Message Filter, extrapolation, Failed, cannot, Abstuerze.
   Gleiche Meldungen werden zusammengefasst (Anzahl, erste Zeile). Bekannt harmlose Meldungen werden
   nur grau als "ignoriert" gelistet: RF2O `Waiting for laser_scans`, RF2O doppelter Node-Name,
   bis zu 30 Checksum-Fehler beim Hochlaufen des Treibers, einzelne RViz-Extrapolationen und
   einzelne `Message Filter dropping` beim Start.
5. **Ergebnistabelle** (Treiber, scan_filter, RF2O, slam_toolbox, TF, Logs) mit OK / WARNUNG / FEHLER
   und Grund, danach `BEREIT zum Kartieren`, `BEREIT mit Warnungen` oder `NICHT BEREIT` mit Fix.

Exit-Code: 0 alles OK, 2 nur Warnungen, 1 Fehler, 3 Vorab-Check gescheitert, 130 Abbruch.
Bei Ctrl+C, geschlossenem Terminal oder Fehlern werden alle gestarteten Prozesse beendet (INT, dann
TERM, dann KILL fuer die ganze Prozessgruppe). Nur mit `--keep` und abgeschlossenem Check bleibt der
Launch stehen; beenden mit dem ausgegebenen `kill -INT -- -<PID>`.
Die Live-Messung und Log-Auswertung macht `tools/check_mapping_probe.py` (wird vom Skript aufgerufen).

## Startablauf (live)

Empfohlen: `tools/check_mapping.sh --keep` (Abschnitt oben) startet den Launch, prueft ihn und laesst
ihn fuer das Kartieren laufen. Von Hand:

```bash
ls -l /dev/ttyUSB0                                  # LiDAR da? Gruppe dialout?
ros2 launch drone_mapper mapping.launch.py          # Profil handheld, Filter an, RViz
#   port:=/dev/ttyUSB1   profile:=slow_indoor|drone   rviz:=false
#   slam_params_file:=/pfad/eigene.yaml   ignore_array:="160,180,-180,-160"
#   laser_yaw:=3.1416 (LiDAR verdreht montiert)     scan_filter:=false (Vergleich)
```

Der Launch startet LiDAR-Treiber, static TF und Scan-Filter sofort, RF2O nach 2 s und slam_toolbox
nach 3 s (Begruendung unter "Bekannte Probleme"). In RViz sollten nach etwa 5 s Scan (rot), TF-Achsen
und die Karte erscheinen. 10 s stillhalten, dann langsam losgehen.

Separates Terminal, waehrend der Launch laeuft:

```bash
tools/bag/record_bag.sh raum1_0109 -m "Raum 1, Stuhl, LiDAR vorn"    # Rohdaten mitschneiden
tools/map/save_map.sh maps/raum1_0109                                # Karte speichern
python3 tools/map/map_to_png.py maps/raum1_0109.yaml                 # PNG fuer Doku
python3 tools/map/measure_map.py maps/raum1_0109.yaml --csv eval/raum1.csv --ask-tape
```

`save_map.sh` legt `.pgm/.yaml` (map_saver_cli), `.posegraph/.data` (slam_toolbox, zum
Weiterkartieren) und `_slam_params.yaml` (verwendete Parameter) ab.

## Rosbag-Workflow

Aufnehmen mit `record_bag.sh` (roher `/scan`, `/tf`, `/tf_static`). Neu berechnen:

```bash
tools/bag/replay_bag.sh bags/raum1_0109 -p handheld          # -> maps/replay/raum1_0109_handheld.*
tools/bag/replay_bag.sh bags/raum1_0109 -p drone
tools/bag/replay_bag.sh bags/raum1_0109 -c meine.yaml -n     # eigene Config, ohne Filter
python3 tools/map/map_stats.py maps/replay/raum1_0109_*.yaml # Vergleichstabelle
```

Beim Replay wird nur `/scan` abgespielt, RF2O und slam_toolbox rechnen mit Simulationszeit neu.
Die aufgezeichnete `/tf` wuerde mit den neu berechneten Transformationen kollidieren.
Abspielrate 1.0 lassen: RF2O laeuft mit fester Wanduhr-Rate und verpasst bei schnellerem Abspielen Scans.

Testdaten ohne Hardware: `python3 tools/bag/make_synthetic_bag.py bags/sim` erzeugt einen L-foermigen
Raum (8 x 6 m) mit bekannter Geometrie. `map_stats.py --truth bags/sim_truth.json` misst dann die
Abweichung der Karte zu den echten Waenden.

## Profile

Auswahl mit `profile:=` (Launch) bzw. `--profile` (`check_mapping.sh`). Gemeinsam: resolution 0.05 m,
min_laser_range 0.15 m, Loop Closure an.

| Profil | Datei | minimum_travel (m / rad) | max_laser_range | Suchfenster Scan Matching | Einsatz |
|---|---|---|---|---|---|
| `handheld` (Standard) | `config/slam_handheld.yaml` | 0.3 / 0.3 | 12 m | 0.5 m | LiDAR in der Hand oder auf dem Stuhl |
| `slow_indoor` | `config/slam_slow_indoor.yaml` | 0.2 / 0.2 | 12 m | 0.3 m | enge Raeume, langsam |
| `drone` | `config/slam_drone.yaml` | 0.3 / 0.3 | 10 m | 0.8 m | spaeter auf der Drohne (Neigung, Vibration) |

## Parameter und Begruendung

Gemessen auf synthetischen Bags (Handheld 0.3 m/s, 2 Runden, Rauschen 1.5 cm, 1 % Ausreisser,
2 % Aussetzer, Mischpixel, Halterung 0.10 m hinter dem Sensor; Drohne 0.8 m/s, 12 Grad Gierpendeln,
Rauschen 2.5 cm, 3 Runden). Kennzahlen nach ICP-Ausrichtung auf die echte Geometrie. Wiederholte
Laeufe derselben Config wichen um etwa 1 mm in der mittleren Abweichung voneinander ab.

| Variante (Handheld-Bag) | Abw. mittel | Abw. p95 | fehlbelegt | Wanddicke |
|---|---|---|---|---|
| alte Config (travel 0.02, min_range 0, kein Filter) | 7.3 cm | 17.4 cm | 9.3 % | 3.6 |
| travel 0.2, ohne Filter | 5.4 cm | 9.6 cm | 2.2 % | 1.9 |
| travel 0.2 + Filter min_range 0.15 | 3.5 cm | 7.6 cm | 0 % | 2.0 |
| travel 0.2 + Filter, ohne Loop Closure | 5.6 cm | 13.9 cm | 3.8 % | 2.1 |
| travel 0.2 + Filter inkl. Einzelpunkt-Test | 4.5-5.8 cm | 11-16 cm | 0.4-6.7 % | 2.8-3.0 |
| **handheld (final): travel 0.3 + Filter** | **2.6 cm** | **5.5 cm** | **0 %** | **1.8** |
| slow_indoor (final) | 3.6 cm | 8.0 cm | 0 % | 2.1 |

| Variante (Drohnen-Bag) | Abw. mittel | Abw. p95 | fehlbelegt |
|---|---|---|---|
| alte Config | 13.7 cm | 39.4 cm | 31.6 % |
| **drone (final)** | **3.8 cm** | **8.7 cm** | **0 %** |

Aenderungen gegenueber der alten `slam_handheld.yaml`:

- **resolution 0.05 m** (unveraendert): passt zu ca. 2 cm Messrauschen und 0.9 Grad Strahlabstand
  (400 Punkte pro Umdrehung). Feiner bringt nur Rauschen, groeber verliert Tueren und Kanten.
- **minimum_travel_distance / heading 0.02 -> 0.3 m / 0.3 rad**: Bei 0.02 wird fast jeder Scan ein
  Knoten im Pose-Graph. Jeder Knoten traegt seinen eigenen kleinen Posenfehler in die Karte ein, das
  ergibt dicke, ausgefranste Waende. 0.1 und 0.15 waren messbar schlechter, 0.4 nur noch minimal besser.
  `slow_indoor` nimmt 0.2 fuer mehr Ueberlappung in engen Raeumen.
- **min_laser_range 0.0 -> 0.15 m**: Der Treiber liefert ungueltige Messungen als 0.0. Mit
  Minimum 0.0 werden sie als Punkte im Sensorursprung verwendet. Ausserdem fallen Hand, Halterung
  und Stuhl heraus.
- **max_laser_range 12 m**: Messbereich des T-mini Plus. Im Profil `drone` 10 m, weil ferne Strahlen
  bei Neigung Boden oder Decke treffen (im 2D-Test nicht messbar).
- **Loop Closure an** (Standardwerte): ohne Loop Closure 5.6 statt 3.5 cm.
- **Scan Matching** (correlation_search_space_dimension): 0.5 m beibehalten. 0.3 war im Handheld-Test
  minimal besser (3.1 statt 3.5 cm) und wird in `slow_indoor` genutzt. Im Drohnen-Test waren 0.3, 0.5
  und 0.8 gleich gut, `drone` nimmt 0.8 als Reserve fuer Vibration.
- **throttle_scans 1**: Jeder Scan wird angenommen, ausgeduennt wird ueber minimum_travel.
- **map_update_interval 5 -> 2 s**: nur fuer schnellere Rueckmeldung in RViz.
- **RF2O freq 10 -> 20 Hz**: RF2O ist timergesteuert und haelt nur den letzten Scan. Bei Timer-Rate
  gleich Scanrate gehen durch Phasenversatz Scans verloren.

### Scan-Filter (`config/scan_filter.yaml`)

| Stufe | Ergebnis | Status |
|---|---|---|
| min_range 0.15 m | RF2O ohne Filter: Gierfehler -50 Grad, max. 3.5 m Positionsfehler; mit Filter: -0.9 Grad, 0.36 m. Karte 5.4 -> 3.5 cm | **an** |
| Winkelsektoren | nur fuer eine konkrete Halterung sinnvoll, sonst ohne Wirkung | Parameter vorhanden, leer |
| Einzelpunkt-Test | entfernt rund 10 % der Punkte, darunter streifende Wandpunkte; Karte schlechter und weniger reproduzierbar | **aus** (window: 0) |

Warum der Bereichsfilter so viel bringt: Punkte der Halterung bewegen sich mit dem Sensor mit. RF2O
haelt sie fuer statische Umgebung und unterschaetzt dadurch die eigene Bewegung. Der Filter laeuft als
eigener Node statt ueber `range_min` im Treiber. So bleibt `/scan` im Bag roh, und der Filter laesst sich
beim Replay aendern.

**Grenzen der Messung**: Die Testraeume sind synthetisch und eben, ohne Neigung, Glas oder Menschen.
Die Reihenfolge der Varianten ist belastbar, die absoluten Werte gelten nur fuer den Testraum.
Endgueltig entscheiden Bags aus der Halle (Replay mit `-n` gegen den Standard vergleichen).

## Test mit echtem LiDAR (stuhl_test)

Erster Vergleich der Konfigurationen auf einer echten Aufnahme statt auf synthetischen Bags (09.12.2026).

**Aufbau**: ein Raum, T-mini Plus auf dem Stuhl, ein Lauf mit Rueckkehr zum Start. Live-Kartierung mit
Profil `handheld` (Scan-Filter an). Bag `bags/stuhl_test`: 51 s, 499 Scans. Laut RF2O-Odometrie im Replay
10.1 m Weg, 603 Grad Drehung insgesamt, maximal 2.1 m vom Start entfernt, Endpunkt 0.5 m vom Start.

**Vorgehen**: Replay mit `tools/bag/replay_bag.sh`, jede Variante zweimal (Replays auf echten Daten sind
nicht exakt reproduzierbar), Kennzahlen mit `tools/map/map_stats.py`.

- **alt**: `slam_handheld.yaml` aus Commit 4612c07 (travel 0.02 / 0.02 rad, min_laser_range 0.0),
  ohne Scan-Filter (`-n`): `git show 4612c07:ros2_ws/src/drone_mapper/config/slam_handheld.yaml`
- **travel 0.2**: aktuelles `slam_handheld.yaml`, nur `minimum_travel_distance` 0.3 -> 0.2, mit Filter
- **travel 0.3**: aktuelles Profil `handheld`, mit Filter

| Variante | belegt (Zellen) | frei (m²) | vereinzelt | Flecken | Wanddicke |
|---|---|---|---|---|---|
| alt (Lauf 1 / 2) | 5536 / 5514 | 79.0 / 79.0 | 2.2 / 1.9 % | 156 / 137 | 0.89 / 0.92 |
| travel 0.2 (Lauf 1 / 2) | 2817 / 2819 | 73.9 / 73.9 | 2.1 / 2.7 % | 81 / 92 | 1.20 / 1.19 |
| **travel 0.3** (Lauf 1 / 2) | **1739 / 1739** | 73.0 / 73.0 | 2.5 / 2.5 % | 68 / 68 | 1.04 / 1.04 |
| Live-Karte (handheld) | 1773 | 72.7 | 2.8 % | 79 | 1.10 |

![Vergleich der Rohkarten: alt, travel 0.2, travel 0.3, Live-Karte](../assets/stuhl_test_vergleich.png)

*Rohkarten ohne Bereinigung, gemeinsamer Ausschnitt, Gitter 1 m. Von links: alt, travel 0.2, travel 0.3, Live-Karte.*

**Ergebnis fuer diese Aufnahme**:

- Die bekannte freie Flaeche ist bei allen Varianten fast gleich (73-79 m²), alle Karten decken also
  denselben Raum ab. Die alte Config braucht dafuer gut dreimal so viele belegte Zellen wie travel 0.3:
  Im Bild sind die Waende doppelt bis dreifach und ausgefranst, die Einbuchtungen der linken Wand
  sind kaum zu erkennen.
- travel 0.2 hat 62 % mehr belegte Zellen als travel 0.3. Sichtbar doppelt sind die Einbuchtungen der
  linken Wand und die obere Wand. Mit travel 0.3 sind die Waende einfach und die Ecken scharf. Die
  Live-Karte sieht fast gleich aus.
- Die Wiederholungen weichen kaum ab (travel 0.3 identisch, travel 0.2 um 2 Zellen, alt um 22 Zellen).
  Die Unterschiede zwischen den Varianten sind also deutlich groesser als die Streuung der Replays.
- Die rechte Wand ist in allen Varianten zerfasert, liegt also nicht an der Config.
- Die Kennzahl **Wanddicke** passt hier nicht zum Bild: Die schlechteste Karte (alt) hat den kleinsten
  Wert, weil zerfaserte, einzelne Linien beidseitig an freie Zellen grenzen. Auf echten Daten sind die
  belegten Zellen bei gleicher freier Flaeche und das Bild aussagekraeftiger.

**Einschraenkungen**: ein Raum, ein Lauf von 51 s, noch keine Massband-Werte. Die Kennzahlen bewerten
nur Schaerfe und Rauschen der Karte, nicht ob die Masse stimmen. Die Aussage "travel 0.3 ist besser als
0.2" gilt fuer diese Aufnahme, nicht allgemein. Insbesondere ist nicht geprueft, ob 0.2 in engen Raeumen
hilft (Begruendung des Profils `slow_indoor`).

**Offene Punkte**:

- Massband-Messung markanter Strecken und Vergleich mit `tools/map/measure_map.py --csv`
- zweiter Raum
- Gang oder Tuerdurchgang (wenig Struktur, Raumwechsel)

## Bekannte Probleme

- **QoS Best Effort / Reliable**: Der Treiber publiziert `/scan` mit SensorDataQoS (Best Effort).
  Ein Reliable-Abonnent bekommt nichts, ohne Fehlermeldung. In RViz die LaserScan-Anzeige auf Best Effort
  stellen (in `rviz/mapping.rviz` bereits so). `/map` ist Transient Local: mit "Volatile" erscheint die
  Karte in RViz erst beim naechsten Update. Pruefen mit `ros2 topic info -v /scan`.
- **Doppelwaende bei Neigung**: Kippt der LiDAR (Hand, Drohne beim Beschleunigen), schneidet die
  Scanebene die Wand in anderer Hoehe bzw. trifft weit entfernt Boden oder Decke. Gegenmittel:
  waagerecht halten, langsam beschleunigen, Profil `drone` mit `max_laser_range` 10 m. Eine echte
  Korrektur braeuchte Roll/Pitch aus einer IMU (spaeter vom FC).
- **Drift**: RF2O integriert Fehler auf. Lange Gaenge ohne Struktur und schnelles Drehen sind am
  schlimmsten. slam_toolbox korrigiert mit Loop Closure, deshalb Runden schliessen und an den Start
  zurueckkehren. Sichtbar als versetzte Wand beim Wiedereintritt in einen Raum.
- **dialout**: `Error, cannot bind to the specified [serial port:/dev/ttyUSB0]` heisst meistens fehlende
  Rechte (Gruppe dialout, neu anmelden) oder falscher Port (`ls /dev/ttyUSB*`, `dmesg | tail`).
- **RF2O-Start**: RF2O liest die Laser-TF genau einmal beim ersten Scan. Fehlt sie, rechnet es mit einer
  ungueltigen Transformation weiter (Odometrie unbrauchbar, kein Fehler danach). Deshalb startet RF2O
  2 s verzoegert. Falls die Odometrie sofort wegdreht: Launch neu starten.
- RF2O meldet fortlaufend `Waiting for laser_scans....`, vor dem ersten Scan und danach bei jedem
  zweiten Timer-Durchlauf (freq 20 Hz bei 10 Hz Scanrate). Das ist normal.
- **Treiber-Absturz beim Start** (sporadisch, 1 von 5 Starts am 09.12.2026): waehrend der automatischen
  Intensitaets-Erkennung (Checksum-Fehler, "intensity adjusted to 16/8/0 bit") bricht der Treiber mit
  `std::out_of_range: YdDataStream: read past end of buffer` ab (exit code -6). `check_mapping.sh` meldet
  das als "Treiber abgestuerzt". Neu starten hilft. Ursache im YDLidar-SDK noch nicht untersucht.
- `measure_map.py` ohne GUI: negative Koordinaten als `--points=-1.2,0.4,...` angeben.

## Spaeter mit FC: fc_odom_bridge

`ros2 run drone_mapper fc_odom_bridge` liest per pymavlink `LOCAL_POSITION_NED` und `ATTITUDE` vom FC
(Parameter `connection`, Standard `udpin:0.0.0.0:14551`) und publiziert daraus `odom -> base_footprint`
(NED nach ENU, Startpunkt = Nullpunkt). Ersetzt dann RF2O als Odometrie-Quelle, nie beide zugleich
starten. Mit dem aktuellen Launch noch nicht verbunden und mangels FC seit dem Ausfall nicht getestet.

## Hinweise fuer saubere Aufnahmen

1. LiDAR waagerecht und fest montieren (Stuhl oder Stativ besser als Hand), Kabel nicht im Sichtfeld.
2. Halterung im Scan? Mit `ros2 topic echo --once /scan` oder in RViz pruefen und bei Bedarf
   `ignore_array` (Treiber) oder `ignore_sectors_deg` (Filter) setzen.
3. 10 s stillstehen vor dem Start, damit die erste Pose sauber ist.
4. Langsam gehen (Handheld ca. 0.3 m/s), langsam drehen, keine ruckartigen Schwenks.
5. Abstand zu Waenden mindestens 0.5 m, Glas und Spiegel meiden (Fehlmessungen).
6. Runden schliessen, am Ende zum Startpunkt zurueck (Loop Closure).
7. Keine Personen im Raum bewegen lassen, die werden als Wand eingetragen.
8. Immer zusaetzlich einen Bag aufnehmen (`record_bag.sh -m "..."`), dann laesst sich jeder Lauf
   spaeter mit besseren Parametern neu rechnen.
9. Fuer die Evaluation: markante Strecken (Raumbreite, Tuer zu Tuer) mit dem Massband messen und mit
   `measure_map.py --csv` vergleichen. Unsicherheit der Messung in der Karte: +-1 Zelle (5 cm).

## Offene Punkte

- Massband-Messung markanter Strecken und Vergleich mit `tools/map/measure_map.py --csv`
- weitere Aufnahmen: zweiter Raum, Gang oder Tuerdurchgang; erst danach die Profile allgemein bewerten
- Ursache des sporadischen Treiber-Absturzes beim Start (`YdDataStream: read past end of buffer`)
- nach Reparatur von FC und Pi: `fc_odom_bridge` testen und in den Launch einbinden (Auswahl RF2O oder FC)
- LiDAR auf der Drohne: Profil `drone` mit echten Fluegen pruefen (Neigung, Doppelwaende)
