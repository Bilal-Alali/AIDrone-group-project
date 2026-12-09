# Karten

Brauchbare Ergebnisse der 2D-Kartierung (Format von `map_saver_cli`, trinary, 0.05 m pro Zelle).
Oeffnen: `.yaml` mit Nav2/`map_server` oder `tools/map/measure_map.py`, `.png` zum Ansehen.
Bags, Pose-Graphen (`.posegraph`, `.data`), Replay-Ausgaben und Logs bleiben lokal (`.gitignore`).

| Karte | Datum | Raum | Profil / Konfiguration | Aufbau |
|---|---|---|---|---|
| `raum1` | 21.11.2026 (Dateidatum) | ein Raum mit Flur (Kartenausschnitt mit Rand 5.3 x 6.8 m) | nicht dokumentiert (Stand vor dem Mapping-Launch vom 06.12.2026) | nicht dokumentiert |
| `stuhl_test` | 09.12.2026 | ein Raum ("Raum X" laut Bag-Notiz) | `handheld` (travel 0.3, Scan-Filter an), live erstellt | T-mini Plus auf dem Stuhl, ein Lauf mit Rueckkehr zum Start |

Zu `stuhl_test` gibt es einen Vergleich der Konfigurationen per Replay:
[docs/software/mapping.md, Abschnitt "Test mit echtem LiDAR (stuhl_test)"](../docs/software/mapping.md).
Fuer keine der Karten liegen bisher Massband-Messungen vor.
