# Live-Test: Explorer mit echtem LiDAR

Ziel: Eine Person trägt das LiDAR durch den Raum. Die [Kartierung](mapping.md) erstellt live die Karte, und der
[Explorer](exploration.md) zeigt an, wohin es als Nächstes gehen soll. **Es fliegt nichts, und es werden keine
Befehle an eine Drohne gesendet.**

Dauer: etwa 30 Minuten. Alles läuft auf dem Laptop, auf dem die Kartierung schon eingerichtet ist.
`<repo>` steht für den Projektordner auf diesem Laptop.

> **Stand:** Beide Teile liefen bereits zusammen, aber nur mit künstlichen LiDAR-Daten
> (`make_synthetic_bag.py`). Mit dem echten LiDAR ist dies der erste gemeinsame Test.

## 1. Einmal vorbereiten

Der Explorer kommt in einen eigenen Ordner `explorer_test`. So bleibt der Branch der Kartierung unverändert.

```bash
cd <repo>
git fetch origin
git worktree add ../explorer_test origin/wiam-exploration
cd ../explorer_test/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select drone_explorer
```

**Richtig, wenn:** am Ende `1 package finished` steht.

## 2. Terminal 1: Kartierung starten

LiDAR per USB anschließen und zuerst prüfen:

```bash
cd <repo>
tools/check_mapping.sh
```

**Richtig, wenn:** am Ende `BEREIT zum Kartieren` oder `BEREIT mit Warnungen` steht. Dann starten, mit der RViz-Ansicht des Explorers:

```bash
source /opt/ros/jazzy/setup.bash
source ~/drone_ws/install/setup.bash
source <repo>/ros2_ws/install/setup.bash
cd <repo>/../explorer_test
ros2 launch drone_mapper mapping.launch.py rviz_config:=$PWD/ros2_ws/src/drone_explorer/rviz/explorer.rviz
```

**Richtig, wenn:** in RViz nach etwa 5 Sekunden die Karte erscheint. Das LiDAR 10 Sekunden still halten.

## 3. Terminal 2: Explorer starten

Die Stelle, an der das LiDAR jetzt ist, merkt sich der Explorer als Startpunkt.

```bash
cd <repo>/../explorer_test
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/local_setup.bash
ros2 run drone_explorer explorer --ros-args -p robot_frame:=base_footprint -p plan_path:=false
```

**Richtig, wenn:** im Terminal `naechstes Ziel: x=... y=...` steht.

`plan_path:=false` heißt: nur Ziele anzeigen, ohne Weg. Dadurch erscheinen auch hinter engen Stellen Ziele.

## 4. Durch den Raum gehen

| Farbe in RViz | Bedeutung |
|---|---|
| blau | Grenze zum unbekannten Bereich |
| rot | nächstes Ziel |
| grün | Startpunkt |

1. Das LiDAR waagerecht halten und langsam gehen, etwa 0,3 m/s.
2. Zum **roten Punkt** gehen. Die Karte wächst, und der rote Punkt springt weiter.
3. Wiederholen, bis im Terminal `zurueck zum Start` steht.
4. Zum grünen Punkt zurückgehen, bis `Am Startpunkt angekommen` erscheint.

Die Meldung „jetzt landen“ ist nur Text, es wird nichts gesteuert. Danach ist der Explorer fertig. Für einen neuen
Durchgang erst die Kartierung, dann den Explorer neu starten.

## 5. Zweiter Durchgang mit Wegplanung

Wie Schritt 3, aber ohne `-p plan_path:=false`. Zusätzlich erscheint in Orange der geplante Weg mit 40 cm Abstand zu
Hindernissen. Findet der Explorer in engen Räumen keinen Weg, mit weniger Abstand vergleichen:

```bash
ros2 run drone_explorer explorer --ros-args -p robot_frame:=base_footprint -p wall_dist:=0.3
```

Der kleinere Wert dient nur dem Vergleich am Bildschirm. Zum Fliegen muss er zur ausgemessenen Drohne passen.

## 6. Ergebnisse festhalten

Karte speichern, solange die Kartierung noch läuft (neues Terminal):

```bash
cd <repo>
source /opt/ros/jazzy/setup.bash
tools/map/save_map.sh maps/explorer_test1
```

| Was | Durchgang 1 | Durchgang 2 |
|---|---|---|
| Raum | | |
| Dauer in Minuten | | |
| Wurden alle Bereiche besucht? | | |
| Lagen Ziele an unsinnigen Stellen? Wo? | | |
| `zurueck zum Start` erst am Ende? | | |
| Screenshot von RViz gemacht? | | |

**Außerdem messen und klären:**

- [ ] Größte Diagonale der Drohne mit Propellerschutz: ______ cm
- [ ] Schmalste Tür im Vorführraum: ______ cm
- [ ] Gibt es dort Glas, Tische oder lange leere Gänge?
- [ ] Funktionieren Flugcontroller und Raspberry Pi wieder?

## Wenn etwas nicht klappt

| Problem | Lösung |
|---|---|
| `Keine Position (TF map -> base_link)` | `-p robot_frame:=base_footprint` fehlt |
| `warte auf /map` und sonst nichts | Kartierung läuft nicht. Prüfen mit `ros2 topic hz /map` |
| Karte da, aber keine blauen Linien und kein roter Punkt | RViz mit der Ansicht aus Schritt 2 starten |
| `Noch kein erlaubtes Ziel` | ein paar Schritte gehen, damit die Karte wächst |
| `zurueck zum Start` kommt zu früh | Screenshot machen, dann `-p wall_dist:=0.3` probieren |
| Karte verschmiert oder doppelt | langsamer gehen, LiDAR waagerecht halten, Kartierung neu starten |

Beenden mit `Strg+C`, zuerst Terminal 2, dann Terminal 1. Den Testordner entfernt später
`git worktree remove --force ../explorer_test`, ausgeführt in `<repo>`.
