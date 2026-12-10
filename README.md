# Microservizio: `mar-lidar-service`

**Percezione perimetrale 2D**, segmentazione a 8 settori, trigger di saccade e **SLAM 2D**.

Primo anello della Active Perception: monitora 360° a basso costo e pubblica alert verso `mar-decision-engine`.  
Specifica di sistema: [`../ARCHITECTURE.md`](../ARCHITECTURE.md) §5.3 §7 §9.

---

## Ruolo

1. Driver LiDAR (LD06-family tipicamente **230400** baud / RPLidar USB) con offset di montaggio.
2. Filtri IQR + EMA (α tipico ~0.45) e segmentazione a **8 settori da 45°**.
3. Alert di prossimità per saccade / emergenza.
4. Scan compressa per radar UI (`mar/lidar/scan`).
5. Motore SLAM (`slam_engine.py`) → pose e mappa occupancy.
6. Modalità simulata (`LIDAR_SIMULATE=true`) senza hardware.

Può consumare `mar/imu/telemetry` come prior di yaw per SLAM (età max tipica 0.5 s).

---

## Settori

Ordine orario tipico:

`Fronte` → `Front-DX` → `Destra` → `Retro-DX` → `Retro` → `Retro-SX` → `Sinistra` → `Front-SX`

Alias EN nei payload: es. `FRONT_RIGHT` per Front-DX.

### Soglie alert (`sector_analyzer`)

| Condizione | Soglia tipica |
| :--- | :--- |
| `has_alert` | min globale &lt; **1.2 m** |
| `is_emergency` | min globale &lt; **0.35 m** |
| Settore “clear” | dopo ~3 sweep vuoti |

---

## Topic MQTT

| Topic | Dir | Descrizione |
| :--- | :--- | :--- |
| `mar/lidar/alert` | pub | Trigger saccade: `theta`, `sector`, `dist_m`, `is_emergency`, `sector_mins`, … |
| `mar/lidar/telemetry` | pub | Stesso schema aggregato per scan |
| `mar/lidar/scan` | pub | `points[[angle,dist]]`, sector mins, eventuale `slam` embedded |
| `mar/lidar/status` | pub | connected, driver, port, scan_hz, probe (~1 Hz + heartbeat offline) |
| `mar/slam/pose` | pub | `x_m`, `y_m`, `theta_deg`, velocità, qualità ICP, … |
| `mar/slam/map` | pub | pose + cloud downsampled (~2.5 Hz) |
| `mar/imu/telemetry` | sub | Prior yaw SLAM |

Esempio alert:

```json
{
  "has_alert": true,
  "theta": 45.0,
  "sector": "Front-DX",
  "sector_en": "FRONT_RIGHT",
  "dist_m": 0.85,
  "front_distance_m": 1.4,
  "is_emergency": false
}
```

Forme complete: [`../ARCHITECTURE.md` §7](../ARCHITECTURE.md).

---

## Variabili d’ambiente

| Env | Tipico | Note |
| :--- | :--- | :--- |
| `MQTT_BROKER` / `MQTT_PORT` | mar-mosquitto / 1883 | |
| `LIDAR_PORT` | `/dev/ttyUSB0` o `/dev/ttyAMA0` | K8s configmap usa spesso `ttyAMA0` |
| `LIDAR_BAUD` | 230400 | LD06-family |
| `LIDAR_SIMULATE` | false | true per lab senza hardware |
| `LIDAR_OFFSET_DEG` | 0.0 | offset montaggio |

---

## Struttura

```text
mar-lidar-service/
├── main.py
├── lidar_driver.py
├── sector_analyzer.py
├── slam_engine.py
├── requirements.txt
├── Dockerfile
└── README.md
```

---

## Avvio

```bash
pip install -r requirements.txt
LIDAR_PORT=/dev/ttyUSB0 python main.py

LIDAR_SIMULATE=true python main.py
```

In Compose root: `LIDAR_SIMULATE=false` e mount `/dev`.

### Verifica

```bash
mosquitto_sub -t 'mar/lidar/status' -v
mosquitto_sub -t 'mar/lidar/alert' -v
mosquitto_sub -t 'mar/slam/pose' -v
```
