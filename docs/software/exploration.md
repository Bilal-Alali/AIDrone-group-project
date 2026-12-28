# Autonomous Exploration

Dieser Teil des Projekts entscheidet, **wohin die Drohne als Nächstes fliegt und auf welchem Weg**.
Die Drohne kennt den Raum am Anfang nicht. Sie soll ihn ohne GPS selbstständig erkunden, dabei
keine Hindernisse berühren und am Ende zum Startpunkt zurückkehren.

Der Code liegt im ROS-2-Paket `ros2_ws/src/drone_explorer`.

> **Stand:** Der vollständige Ablauf wurde bisher in der Simulation geflogen (Gazebo und ArduPilot SITL).
> Zielwahl und Wegplanung wurden zusätzlich mit gespeicherten Karten des echten LiDAR geprüft.
> Mit der echten Drohne wurde noch nicht autonom geflogen.

## Überblick

Der Explorer wiederholt etwa einmal pro Sekunde diese Schritte:

1. **Karte lesen:** SLAM liefert die aktuelle Karte und die Position der Drohne.
2. **Grenzen suchen:** Wo grenzt freier Bereich an unbekannten Bereich? Diese Grenzen heißen *Frontiers*.
3. **Ziel wählen:** Bevorzugt werden Grenzen, die nah und groß sind.
4. **Weg planen:** Der Weg führt nur durch bekannten freien Bereich und hält Abstand zu Hindernissen.

Der Wegfolger lässt die simulierte Drohne diesen Weg abfliegen. Dabei sieht das LiDAR neue Bereiche,
die Karte wächst, und der Ablauf beginnt von vorn. Gibt es kein erreichbares Ziel mehr, fliegt die
Drohne zum Startpunkt zurück und landet.

```
LiDAR --> SLAM --> Karte + Position --> Explorer --> Weg --> Wegfolger --> Drohne
  ^                                                                          |
  +------------------- Drohne bewegt sich, LiDAR sieht Neues <---------------+
```

![Karte mit Frontiers, Ziel und geplantem Weg](../assets/exploration_ziel_und_weg.png)

*Aufgezeichnete Karte aus der Simulation, Ziel und Weg nachträglich mit dem Code des Explorers
berechnet. Weiß ist frei, schwarz ist Hindernis, grau ist unbekannt.*

## Die Bausteine

| Datei | Aufgabe |
|---|---|
| `frontiers.py` | Frontiers suchen, zu Gruppen zusammenfassen, Ziel wählen |
| `planner.py` | sicheren Weg zum Ziel berechnen (Dijkstra) |
| `explorer_node.py` | ROS-2-Knoten: liest die Karte, ruft die beiden Dateien oben auf, veröffentlicht Ziel und Weg |
| `path_follower_node.py` | ROS-2-Knoten: lässt die simulierte Drohne den Weg abfliegen |
| `test_map_node.py` | künstliche Testkarte, zum Testen ohne Simulation |
| `maze_sim.launch.py` | startet die gesamte Simulation mit einem Befehl |

## Entwicklung Schritt für Schritt

Jeder Schritt beschreibt, was gebaut wurde, welches Problem sich im Test zeigte und wie es gelöst wurde.

### Schritt 1: Frontiers finden

Die Karte ist ein Raster aus kleinen Zellen. In der Simulation ist eine Zelle 5 cm groß.
Jede Zelle ist *frei*, *Hindernis* oder *unbekannt*.

Eine **Frontier-Zelle** ist eine freie Zelle, die direkt an eine unbekannte Zelle grenzt. Dort hört
das Wissen der Drohne auf. Benachbarte Frontier-Zellen werden zu einer Gruppe zusammengefasst. Sehr
kleine Gruppen (unter 10 Zellen) werden ignoriert, weil sie meist nur Messrauschen sind.

Zuerst wurde das mit einer künstlichen Testkarte geprüft.

### Schritt 2: Test mit der Live-Karte aus der Simulation

Danach lief der Explorer mit einer Karte, die während des Flugs entsteht: Gazebo simuliert ein
Labyrinth und das LiDAR, Cartographer erstellt daraus die Karte.

- **Problem:** Es wurden keine Frontiers gefunden. Cartographer speichert für jede Zelle eine
  Wahrscheinlichkeit von 0 (frei) bis 100 (Hindernis). Neu gesehene freie Zellen haben dort etwa den
  Wert 48, der Explorer akzeptierte aber nur Werte unter 25.
- **Lösung:** Die Grenze wurde auf 50 angehoben.

### Schritt 3: Test mit Karten des echten LiDAR

Die gespeicherten Karten aus der [Kartierung](mapping.md) zeigen echte Räume mit Möbeln und Rauschen.

- **Problem:** Manche Ziele lagen nur 14 bis 16 cm neben einer Wand. Dort würde die Drohne anstoßen.
- **Lösung:** Ein Ziel muss mindestens 40 cm Abstand zu Hindernissen haben (`wall_dist`), gemessen
  ab der Mitte der Drohne.
  Dieser Wert ist geschätzt, die Drohne muss noch ausgemessen werden.

### Schritt 4: Nicht zu früh aufhören

- **Problem:** Beim Start ist die Karte noch fast leer. Der Explorer fand kein Ziel und hielt die
  Erkundung für beendet.
- **Lösung:** Die Erkundung darf erst enden, wenn es schon einmal ein Ziel gab und danach zehnmal
  hintereinander keines gefunden wurde. Taucht auf dem Rückweg ein neues Ziel auf, geht die Erkundung weiter.

### Schritt 5: Bessere Ziele wählen

Das nächstgelegene Ziel ist nicht immer das beste. Hinter einer großen Öffnung liegt wahrscheinlich
mehr Unbekanntes als hinter einem kleinen Spalt. Jede Gruppe bekommt deshalb eine Bewertung:

```
Bewertung = Weglänge - 0.5 * Länge der Frontier      (der kleinste Wert gewinnt)
```

**Beispiel:** Ziel A ist 3 m entfernt und 1 m breit: 3 - 0,5 = 2,5. Ziel B ist 4 m entfernt und 5 m
breit: 4 - 2,5 = 1,5. Ziel B gewinnt, obwohl es weiter weg ist.

### Schritt 6: Den Weg planen

Eine gerade Linie zum Ziel würde oft durch Wände führen. Der Explorer sucht deshalb mit dem
**Dijkstra-Verfahren** den kürzesten sicheren Weg:

1. Alle Zellen sperren, die unbekannt sind, ein Hindernis enthalten oder näher als 40 cm an einem Hindernis liegen.
2. Von der Drohne aus Zelle für Zelle nach außen gehen und für jede Zelle die kürzeste Weglänge merken.
3. Vom Ziel aus rückwärts gehen: Das ergibt den kürzesten Weg.
4. Unnötige Zwischenpunkte weglassen, solange die gerade Linie dazwischen sicher bleibt.

Dijkstra passt hier gut, weil **eine** Suche die Wege zu **allen** möglichen Zielen liefert. Ziele
ohne sicheren Weg werden übersprungen. Der Weg wird laufend neu berechnet. Steht ein neues Hindernis
in der Karte, führt der nächste Weg darum herum.

### Schritt 7: Den Weg abfliegen

Der Wegfolger steuert die simulierte Drohne über MAVLink im Modus `GUIDED`:

| Phase | Was passiert |
|---|---|
| `WAIT` | warten, bis Karte, Position und Laser da sind |
| `ARM` | Motoren starten |
| `TAKEOFF` | auf 1,2 m steigen |
| `FOLLOW` | dem Weg mit höchstens 0,5 m/s folgen |
| `LAND` | am Startpunkt landen |
| `STOPPED` | fertig, es werden keine Befehle mehr gesendet |

Die Drohne zielt dabei immer auf einen Punkt, der 20 cm vor ihr auf dem Weg liegt. Mit 40 cm hat sie
in Kurven zu stark abgekürzt und kam den Ecken zu nah.

### Schritt 8: Fehler aus den Testflügen beheben

| Beobachtung | Ursache | Lösung |
|---|---|---|
| Drohne schwebte und fand keinen Weg | unsichere Zellen (Wert um 50) galten als Wand | Werte von 50 bis 54 gelten als unbekannt, erst ab 55 als Hindernis |
| Ziel sprang hin und her | zwei Ziele waren fast gleich gut | das bisherige Ziel bekommt einen Bonus von 1 m (`keep_goal`) |
| Drohne pendelte endlos im Gang | eine offene Stelle am Rand des Labyrinths bleibt immer unbekannt | um erreichte Ziele wird im Umkreis von 1 m kein neues gesetzt (`visited_radius`) |
| Wände doppelt in der Karte, Fehler etwa 2 m | Cartographer verwechselte ähnliche Gänge (falsche Schleifenschlüsse) | Schleifenschluss ausgeschaltet, Einstellungen angepasst |

Die Cartographer-Einstellung gilt **nur für dieses Labyrinth in der Simulation**. Sie ist keine
Empfehlung für die echte Drohne.

## Ergebnis in der Simulation

Mit allen Änderungen hat die Drohne das Labyrinth vollständig selbstständig erkundet: Start,
Erkundung, Rückkehr und Landung ohne manuellen Eingriff.

![Fertige Karte des Labyrinths](../assets/exploration_karte_labyrinth.png)

| Messwert (ein Flug) | Ergebnis |
|---|---|
| kartierte Fläche | 397 m² |
| geflogene Strecke | etwa 183 m |
| Flugdauer | etwa 6,5 Minuten Simulationszeit |
| kleinster Abstand zu einem Hindernis | 0,32 m (geplant waren 0,40 m) |
| größter Fehler der Position in der Karte | 0,21 m |
| Landung neben dem Startpunkt | 0,13 m |
| manuelle Eingriffe | 0 |

Der Abstand ist ab der Mitte der Drohne gemessen. Der geplante Wert wurde zeitweise um 8 cm
unterschritten. Ein Anstoßen war in den Messdaten nicht zu erkennen.

## Sicherheit

- **Nur Simulation:** Der Wegfolger sendet erst Flugbefehle, wenn er die ArduPilot-Simulation erkannt
  hat (Parameter `SIM_SPEEDUP`).
- **Daten fehlen:** Die Drohne hält an und schwebt, wenn Laser oder Position älter als 0,7 Sekunden sind
  oder der Weg älter als 3 Sekunden ist. Der Weg wird nur etwa einmal pro Sekunde berechnet, deshalb ist
  die Grenze dort höher. Kommen die Daten zurück, fliegt sie weiter. Fehlen sie 10 Sekunden lang, landet sie.
- **Hindernis in der Nähe:** Je näher ein Hindernis ist, desto langsamer darf die Drohne darauf zufliegen.
  Das gilt in alle Richtungen und unabhängig von der Karte. Bei 40 cm ab der Mitte der Drohne ist Schluss,
  noch näher weicht sie zurück. An einer Wand entlang darf sie weiterfliegen.
- **Mensch hat Vorrang:** Ändert jemand den Flugmodus, sendet der Wegfolger nichts mehr.

### Geprüfte Fehlerfälle

Jeder Fehler wurde in der Simulation einmal während des Flugs absichtlich ausgelöst. Die Drohne flog dabei
etwa 0,3 bis 0,5 m/s.

| Fehler | Verhalten der Drohne | Weg bis zum Stillstand | Landung beginnt nach |
|---|---|---|---|
| Laser fällt kurz aus | hält an, fliegt danach weiter | nicht gemessen | keine Landung |
| Laser fällt dauerhaft aus | hält an, landet | 0,65 m | 10,8 s |
| Position fällt aus (Cartographer beendet) | hält an, landet | 0,68 m | 10,9 s |
| Explorer stürzt ab | hält an, landet | 1,71 m | 13,0 s |
| Wegfolger wird mit `Strg+C` beendet | landet | nicht gemessen | sofort |
| Mensch schaltet auf `LAND` | Wegfolger sendet nichts mehr, Drohne landet | nicht gemessen | sofort |
| Mensch unterbricht die automatische Landung | Wegfolger sendet nichts mehr | nicht gemessen | keine erneute Landung |

Im ersten Test galt für alle Daten die Grenze von 3 Sekunden. Nach einem Ausfall von Laser oder Position
flog die Drohne noch etwa 1,8 m weiter. Deshalb wurde die Grenze für beide auf 0,7 Sekunden gesenkt. Stürzt nur
der Explorer ab, ist der Weg länger, aber Laser und Position funktionieren dabei noch.

### Plötzliche Hindernisse

In der Simulation erschien während des Flugs eine Kiste (50 x 50 cm) direkt auf dem geplanten Weg.

- **Erster Versuch:** Eine Kiste in 2 m Entfernung wurde umflogen. Mit einer zweiten in 1,2 m Entfernung stieß
  die Drohne zusammen und blieb hängen. Sie bremste erst 35 cm vor dem Hindernis und achtete nur auf die
  Flugrichtung.
- **Lösung:** Der Wegfolger bremst jetzt stufenlos und beachtet Hindernisse rundherum.
- **Zweiter Versuch:** Vier Kisten in einem Flug wurden umflogen. Danach erkundete die Drohne das restliche
  Labyrinth, kehrte zurück und landete selbstständig (397 m² kartiert, etwa 176 m Strecke).

| Kiste | Abstand der Kiste beim Erscheinen | kleinster Abstand beim Umfliegen |
|---|---|---|
| 1 | 1,64 m | 0,51 m |
| 2 | 0,80 m | 0,32 m |
| 3 | 0,71 m | 0,33 m |
| 4 | 0,81 m | 0,43 m |

Alle Abstände gelten ab der Mitte der Drohne. Die simulierte Drohne reicht an den Ecken etwa 0,36 m weit. Bei den
Kisten 2 und 3 blieb also praktisch keine Reserve. Für Räume mit Personen muss die Drohne langsamer
fliegen oder mehr Abstand halten.

![Karte mit den vier plötzlichen Hindernissen](../assets/exploration_hindernisse.png)

> **Noch nicht geprüft:** Hindernisse, die sich bewegen, und eine Karte, die stehen bleibt, während die
> Position weiterläuft. Alle Tests fanden nur in der Simulation statt und ersetzen nicht den Not-Aus der
> echten Drohne.

## Simulation starten

Voraussetzungen: Ubuntu 24.04, ROS 2 Jazzy, `cartographer_ros`, `pymavlink` und ein gebauter Workspace
`~/ardu_ws` mit ArduPilot SITL und Gazebo Harmonic. `<repo>` steht für den Ordner dieses Projekts.

Einmalig bauen:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ardu_ws/install/setup.bash
cd <repo>/ros2_ws
colcon build --packages-select drone_explorer
```

Starten:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ardu_ws/install/setup.bash
source <repo>/ros2_ws/install/local_setup.bash
cd ~/ardu_ws
ros2 launch drone_explorer maze_sim.launch.py
```

Mit `fly:=false` am Ende läuft alles ohne den selbstständigen Flug. Beendet wird mit `Strg+C`.

**Farben in RViz:** blau = Frontiers, rot = aktuelles Ziel, orange = geplanter Weg, grün = Startpunkt.

### Nur den Explorer starten

Für eine Karte vom echten LiDAR, das von Hand getragen wird. Der Explorer zeigt dann nur Ziele an und steuert nichts:

```bash
ros2 run drone_explorer explorer --ros-args -p robot_frame:=base_footprint -p plan_path:=false
```

Die vollständige Anleitung steht unter [Live-Test mit echtem LiDAR](exploration_live_test.md).

### Wichtige Einstellungen

| Parameter | Standard | Bedeutung |
|---|---|---|
| `wall_dist` | 0.4 m | Mindestabstand zu Hindernissen |
| `min_frontier_size` | 10 Zellen | kleinere Gruppen werden ignoriert |
| `size_gain` | 0.5 | wie stark große Öffnungen bevorzugt werden |
| `keep_goal` | 1.0 m | Bonus für das bisherige Ziel |
| `visited_radius` | 1.0 m | kein neues Ziel in der Nähe erreichter Ziele |
| `plan_path` | `true` | `false`: nur Ziele anzeigen, ohne Wegplanung |
| `robot_frame` | `base_link` | Name des Drohnen-Koordinatensystems |

## Grenzen

- Ein 2D-LiDAR sieht nur eine Ebene. Hindernisse darüber oder darunter, etwa Tischplatten, bleiben unsichtbar.
- Glas wird oft nicht erkannt.
- Der Explorer unterscheidet nicht zwischen Wand, Möbel und Person. Alles ist ein Hindernis.
- Enge Durchgänge: Bei 40 cm Abstand muss ein Durchgang in der Karte breiter als 80 cm sein. In drei der
  vier Testkarten war deshalb kein sicherer Weg zu einem Ziel möglich.
- Die Drohne fliegt manche Gänge doppelt, der Gesamtweg ist nicht optimal.

## Nächste Schritte

1. Restliche Fälle in der Simulation testen (bewegte Hindernisse, stehende Karte)
2. Explorer mit der Live-Karte des echten LiDAR testen
3. Drohne ausmessen und `wall_dist` anpassen
4. Autonomer Flug mit der echten Drohne, erst wenn sie ohne GPS stabil schwebt und der Not-Aus getestet ist
