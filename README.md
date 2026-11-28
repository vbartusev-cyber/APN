# APN

AegisPNT implementation for receiving Teltonika Codec 8/8 Extended AVL data and evaluating GNSS spoofing resilience.

## What it does

- Parses Teltonika Codec 8 and Codec 8 Extended TCP AVL packets.
- Verifies packet CRC-16/IBM and uses the Teltonika IMEI handshake and ACK protocol.
- Compares pairwise node distances against calibrated or configured baselines.
- Detects synchronized C/N0 spikes, single-node C/N0 drops, and multipath-like events.
- Tracks Galileo OSNMA and SAS authentication status.
- Uses dead reckoning from the last verified position when spoofing is detected.
- Tracks a wide-area spoof-risk bubble and nearby at-risk nodes.
- Includes a built-in seven-step demonstration.

## Run the demo

```bash
python3 aegis_pnt.py --demo
```

## Run the TCP listener

```bash
python3 aegis_pnt.py --host 0.0.0.0 --port 5027
``

## I/O IDs

The example AVL mapping uses these IDs:

| ID | Meaning |
|---:|---|
| 200 | Node role |
| 201 | C/N0, scaled by 10 |
| 202 | OSNMA state: 0 fail, 1 OK, 2 pending TESLA key |
| 203 | SAS state: 0 fail, 1 verified, 255 not evaluated |
