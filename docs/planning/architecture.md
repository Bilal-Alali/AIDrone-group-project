# System Architecture

![System Architecture Diagram](../assets/Architektur_v1.svg)

!!! warning "Diagramm teilweise veraltet"
    Das Bild zeigt noch `mavlink-routerd` auf dem Pi und `MAVROS 2` an der Bodenstation. Tatsaechlich
    laufen `relay.py` mit pymavlink auf dem Pi und pymavlink an der Bodenstation. Der Quelltext des
    Diagramms (`docs/assets/Architektur_code.txt`, Mermaid) ist korrigiert, das Bild muss daraus neu
    erzeugt werden (z. B. mit mermaid.live oder `mmdc`).

## Schichten

1. **Flugcontroller** (MicoAir743 V2, ArduPilot): Sensoren (IMU, MTF-01P Optical Flow und Z-LiDAR,
   MT-06 horizontale LiDARs), EKF3, Schwebe-Regelung, RC-Override und Notaus.
2. **Raspberry Pi Zero 2** auf der Drohne: `relay.py` mit pymavlink leitet MAVLink zwischen UART
   (SERIAL1 am FC) und WLAN (UDP) weiter. Der Code liegt auf dem Pi und ist noch nicht im Repo.
3. **Bodenstation / Laptop**: ROS 2 Jazzy, Kartierung (slam_toolbox), Auswertung. MAVLink kommt per
   pymavlink an, z. B. in `fc_odom_bridge` (`ros2_ws/src/drone_mapper`).

## Aktueller Stand (09.12.2026)

FC und Pi fallen derzeit aus. Die Kartierung laeuft deshalb nur mit dem YDLIDAR T-mini Plus per USB
am Laptop, mit RF2O als Odometrie statt der FC-Position. Ablauf und Messwerte:
[2D-Kartierung](../software/mapping.md).
