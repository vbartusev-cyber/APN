# APN — AegisPNT

AegisPNT is a dependency-free Python 3.10+ demonstrator for multi-antenna GNSS integrity monitoring in telematics, maritime, and corridor scenarios. It combines antenna-layout geometry, C/N0 trend monitoring, simulated/input Galileo OSNMA and SAS status, a speed/heading motion cross-check, and an optional spoofing-risk bubble.

> **Important:** This is a prototype and educational demonstrator, not a certified navigation or safety system. It does not itself authenticate Galileo signals: OSNMA/SAS values are consumed as telemetry flags from an upstream receiver. Validate algorithms, receiver mappings, and operational procedures before real-world use.

## Run

Interactive startup opens a setup wizard when run in a terminal:

```bash
python3 aegis_pnt.py
```

Run the built-in scenario without prompts, use the custom epoch prompt, or read live telemetry as JSON Lines from standard input:

```bash
python3 aegis_pnt.py --no-wizard --mode demo
python3 aegis_pnt.py --no-wizard --mode custom
python3 aegis_pnt.py --no-wizard --mode live < telemetry.jsonl
```

`--mode` chooses the execution mode; with the wizard enabled it preselects that mode. Non-interactive startup uses three example nodes and the demo mode by default.

## Setup wizard

The wizard configures 2–4 nodes and their names; manual pairwise baseline distances or clean-epoch auto-calibration (median baseline); optional fallback baselines; baseline tolerance; each of the five verification phases; C/N0 thresholds; and execution mode (`demo`, `custom`, or `live`). The auto-calibration buffer is learned only on epochs the engine considers clean. Manual fallback values are used as configured baselines when auto-calibration is selected; they remain available if learning cannot complete.

## Modes

- **demo** runs clean calibration epochs followed by a single-node signal drop, pending authentication, spoof/collapse, and recovery scenarios.
- **custom** prompts for timestamp, speed (m/s), heading (degrees clockwise from north), then latitude, longitude, C/N0 (dB-Hz), OSNMA state (`ok`, `pending`, `fail`), and SAS state (`1`, `0`, `-`) for each node.
- **live** reads one JSON object per line from stdin. Feed normalized telemetry from your receiver/ingestion system; the app does not open a device socket.

Live JSONL example (one object per epoch):

```json
{"timestamp_sec":1764348000,"speed_mps":4.2,"heading_deg":90,"nodes":[{"node_id":"front","lat":54.9,"lon":23.9,"cn0_dbhz":39.5,"osnma_state":"ok","sas_verified":true},{"node_id":"mid","lat":54.90009,"lon":23.9,"cn0_dbhz":40.0,"osnma_state":"ok","sas_verified":true},{"node_id":"rear","lat":54.90018,"lon":23.9,"cn0_dbhz":39.0,"osnma_state":"ok","sas_verified":true}]}
```

Each configured node must appear in every epoch. `timestamp_sec`, `speed_mps`, `heading_deg`, `cn0_dbhz`, `osnma_state`, and `sas_verified` have defaults where omitted, except for node ID and coordinates.

## Simplified assumptions

- Local distance uses a flat-grid approximation of 111,320 m/degree latitude and 63,800 m/degree longitude around 55°N; it is not suitable as a general geodesic model.
- The demo's OSNMA/SAS states are synthetic. Live mode expects upstream-decoded values and does not implement OSNMA cryptography or receiver-specific parsing.
- C/N0 is compared to per-node EWMA history. A local drop is reported as multipath-like, not proof of multipath; synchronized spikes, geometry residuals, authentication flags, and motion divergence contribute heuristic risk scores.
- Dead reckoning is a simple constant-speed/heading projection and does not replace an inertial navigation system.
