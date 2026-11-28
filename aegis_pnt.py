import argparse
import asyncio
import math
import struct
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

# ~55°N (Lithuania / Baltic Sea) flat-grid meters-per-degree approximations
LAT_METERS_PER_DEG = 111_320.0
LON_METERS_PER_DEG_55N = 63_800.0

CODEC_8 = 0x08
CODEC_8_EXT = 0x8E

# Example custom/mapped I/O IDs (adjust to match your Teltonika configurator / AVL mapping)
IO_ID_NODE_ROLE = 200       # e.g., 1=master/bow, 2=mid, 3=stern/rear
IO_ID_CN0_DBHZ = 201        # scaled x10 (e.g., 415 -> 41.5 dB-Hz)
IO_ID_OSNMA_STATE = 202     # 0=fail, 1=ok, 2=pending_tesla_key
IO_ID_SAS_STATE = 203       # 0=fail, 1=verified, 255=not_evaluated


def crc16_ibm(data: bytes) -> int:
    """Standard Teltonika CRC-16/IBM (poly 0xA001 reflected, init 0x0000)."""
    crc = 0x0000
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


@dataclass
class AvlRecord:
    imei: str
    timestamp_ms: int
    priority: int
    lon: float
    lat: float
    altitude_m: int
    angle_deg: int
    satellites: int
    speed_kmh: int
    io: Dict[int, int]


class TeltonikaCodecParser:
    """Parses Teltonika Codec 8 and Codec 8 Extended binary TCP AVL packets."""

    @staticmethod
    def _read_u8(buf: bytes, pos: int) -> Tuple[int, int]:
        return buf[pos], pos + 1

    @staticmethod
    def _read_u16(buf: bytes, pos: int) -> Tuple[int, int]:
        return struct.unpack_from(">H", buf, pos)[0], pos + 2

    @staticmethod
    def _read_u32(buf: bytes, pos: int) -> Tuple[int, int]:
        return struct.unpack_from(">I", buf, pos)[0], pos + 4

    @staticmethod
    def _read_i32(buf: bytes, pos: int) -> Tuple[int, int]:
        return struct.unpack_from(">i", buf, pos)[0], pos + 4

    @staticmethod
    def _read_u64(buf: bytes, pos: int) -> Tuple[int, int]:
        return struct.unpack_from(">Q", buf, pos)[0], pos + 8

    @staticmethod
    def _read_i16(buf: bytes, pos: int) -> Tuple[int, int]:
        return struct.unpack_from(">h", buf, pos)[0], pos + 2

    @classmethod
    def parse_avl_payload(cls, imei: str, payload: bytes) -> List[AvlRecord]:
        """
        Parses AVL data payload starting at Codec ID:
          [CodecID:1][NumRecords1:1][Records...][NumRecords2:1]
        """
        if len(payload) < 4:
            raise ValueError("AVL payload too short")

        pos = 0
        codec_id, pos = cls._read_u8(payload, pos)
        if codec_id not in (CODEC_8, CODEC_8_EXT):
            raise ValueError(f"Unsupported Codec ID: 0x{codec_id:02X}")

        rec_count_1, pos = cls._read_u8(payload, pos)
        records: List[AvlRecord] = []

        id_reader = cls._read_u16 if codec_id == CODEC_8_EXT else cls._read_u8
        count_reader = cls._read_u16 if codec_id == CODEC_8_EXT else cls._read_u8

        for _ in range(rec_count_1):
            ts_ms, pos = cls._read_u64(payload, pos)
            priority, pos = cls._read_u8(payload, pos)

            lon_raw, pos = cls._read_i32(payload, pos)
            lat_raw, pos = cls._read_i32(payload, pos)
            alt_m, pos = cls._read_i16(payload, pos)
            angle_deg, pos = cls._read_u16(payload, pos)
            sats, pos = cls._read_u8(payload, pos)
            speed_kmh, pos = cls._read_u16(payload, pos)

            io_map: Dict[int, int] = {}
            _, pos = id_reader(payload, pos)
            _, pos = count_reader(payload, pos)

            n1, pos = count_reader(payload, pos)
            for _ in range(n1):
                io_id, pos = id_reader(payload, pos)
                val, pos = cls._read_u8(payload, pos)
                io_map[io_id] = val

            n2, pos = count_reader(payload, pos)
            for _ in range(n2):
                io_id, pos = id_reader(payload, pos)
                val, pos = cls._read_u16(payload, pos)
                io_map[io_id] = val

            n4, pos = count_reader(payload, pos)
            for _ in range(n4):
                io_id, pos = id_reader(payload, pos)
                val, pos = cls._read_u32(payload, pos)
                io_map[io_id] = val

            n8, pos = count_reader(payload, pos)
            for _ in range(n8):
                io_id, pos = id_reader(payload, pos)
                val, pos = cls._read_u64(payload, pos)
                io_map[io_id] = val

            if codec_id == CODEC_8_EXT:
                nx, pos = cls._read_u16(payload, pos)
                for _ in range(nx):
                    io_id, pos = cls._read_u16(payload, pos)
                    var_len, pos = cls._read_u16(payload, pos)
                    raw_var = payload[pos : pos + var_len]
                    pos += var_len
                    if 1 <= var_len <= 8:
                        io_map[io_id] = int.from_bytes(raw_var, byteorder="big", signed=False)
                    else:
                        io_map[io_id] = var_len

            records.append(AvlRecord(imei, ts_ms, priority, lon_raw / 1e7,
                                     lat_raw / 1e7, alt_m, angle_deg, sats,
                                     speed_kmh, io_map))

        rec_count_2, pos = cls._read_u8(payload, pos)
        if rec_count_1 != rec_count_2:
            raise ValueError(f"Record count mismatch: start={rec_count_1}, end={rec_count_2}")

        return records

    @classmethod
    def build_codec8_ext_frame(cls, records: List[AvlRecord]) -> bytes:
        """Construct a valid binary Codec 8 Extended TCP frame for testing/simulators."""
        body = bytearray()
        body.append(CODEC_8_EXT)
        body.append(len(records) & 0xFF)

        for r in records:
            body += struct.pack(">Q", r.timestamp_ms)
            body.append(r.priority & 0xFF)
            body += struct.pack(">iiH BH", int(round(r.lon * 1e7)),
                                int(round(r.lat * 1e7)), r.altitude_m,
                                r.angle_deg, r.satellites, r.speed_kmh)
            body += struct.pack(">HH", 0, len(r.io))
            body += struct.pack(">H", len(r.io))
            for k, v in r.io.items():
                body += struct.pack(">HH", k, v & 0xFFFF)
            body += struct.pack(">HHHH", 0, 0, 0, 0)

        body.append(len(records) & 0xFF)
        payload_bytes = bytes(body)
        crc = crc16_ibm(payload_bytes)
        return struct.pack(">II", 0, len(payload_bytes)) + payload_bytes + struct.pack(">I", crc)


@dataclass
class NodeTelemetry:
    node_id: str
    lat: float
    lon: float
    cn0_dbhz: float
    osnma_ok: bool
    osnma_pending: bool
    sas_verified: Optional[bool]


@dataclass
class SpoofBubble:
    bubble_id: str
    center_lat: float
    center_lon: float
    radius_m: float
    confirmed_nodes: List[str]
    at_risk_nodes: List[str]
    last_updated_sec: float


@dataclass
class VerificationReport:
    timestamp_sec: float
    state: str
    spoof_probability: float
    max_geom_residual_m: float
    output_lat: float
    output_lon: float
    active_bubble: Optional[SpoofBubble]
    reasons: List[str] = field(default_factory=list)


class AegisPntEngine:
    """Combines rigid-body geometry, C/N0, Galileo auth, dead reckoning, and risk bubbles."""

    def __init__(self, node_pairs: List[Tuple[str, str]],
                 fallback_distances_m: Optional[Dict[Tuple[str, str], float]] = None,
                 calibration_samples_needed: int = 5, geom_tolerance_m: float = 2.5,
                 snr_spike_db: float = 8.0, snr_drop_db: float = -8.0,
                 snr_alpha: float = 0.25, bubble_radius_m: float = 15_000.0):
        self.node_pairs = node_pairs
        self.fallback_distances_m = fallback_distances_m or {}
        self.calibration_samples_needed = calibration_samples_needed
        self.geom_tolerance_m = geom_tolerance_m
        self.snr_spike_db = snr_spike_db
        self.snr_drop_db = snr_drop_db
        self.snr_alpha = snr_alpha
        self.bubble_radius_m = bubble_radius_m

        self._cal_buffer: Dict[Tuple[str, str], List[float]] = {p: [] for p in node_pairs}
        self.calibrated_distances_m: Dict[Tuple[str, str], float] = {}
        self.is_calibrated = False
        self.ewma_cn0: Dict[str, float] = {}
        self.last_verified_pos: Optional[Tuple[float, float]] = None
        self.last_timestamp_sec: Optional[float] = None
        self.active_bubble: Optional[SpoofBubble] = None

    @staticmethod
    def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        dx = (lon1 - lon2) * LON_METERS_PER_DEG_55N
        dy = (lat1 - lat2) * LAT_METERS_PER_DEG
        return math.hypot(dx, dy)

    @staticmethod
    def dead_reckon(lat: float, lon: float, speed_mps: float,
                    heading_deg: float, dt_sec: float) -> Tuple[float, float]:
        if dt_sec <= 0.0:
            return lat, lon
        rad = math.radians(heading_deg)
        d_north = speed_mps * math.cos(rad) * dt_sec
        d_east = speed_mps * math.sin(rad) * dt_sec
        return lat + d_north / LAT_METERS_PER_DEG, lon + d_east / LON_METERS_PER_DEG_55N

    def _active_baselines(self) -> Dict[Tuple[str, str], float]:
        merged = dict(self.fallback_distances_m)
        merged.update(self.calibrated_distances_m)
        return merged

    def _maybe_calibrate(self, by_id: Dict[str, NodeTelemetry], auth_fail: bool) -> bool:
        if self.is_calibrated or auth_fail:
            return False
        for pair in self.node_pairs:
            u, v = pair
            if u in by_id and v in by_id:
                d = self.distance_m(by_id[u].lat, by_id[u].lon, by_id[v].lat, by_id[v].lon)
                self._cal_buffer[pair].append(d)
        ready = all(len(self._cal_buffer[p]) >= self.calibration_samples_needed
                    for p in self.node_pairs if p[0] in by_id and p[1] in by_id)
        if ready:
            for pair, vals in self._cal_buffer.items():
                if vals:
                    s_vals = sorted(vals)
                    self.calibrated_distances_m[pair] = s_vals[len(s_vals) // 2]
            self.is_calibrated = True
            return False
        return True

    def _check_geometry(self, by_id: Dict[str, NodeTelemetry]) -> Tuple[float, int, List[str]]:
        max_res = 0.0
        violations = 0
        notes: List[str] = []
        for pair, expected_d in self._active_baselines().items():
            u, v = pair
            if u in by_id and v in by_id:
                obs_d = self.distance_m(by_id[u].lat, by_id[u].lon, by_id[v].lat, by_id[v].lon)
                res = abs(obs_d - expected_d)
                max_res = max(max_res, res)
                if res > self.geom_tolerance_m:
                    violations += 1
                    notes.append(f"Geometry residual {u}-{v}: obs={obs_d:.2f}m vs ref={expected_d:.2f}m (err={res:.2f}m)")
        return max_res, violations, notes

    def _check_cn0(self, nodes: List[NodeTelemetry]) -> Tuple[int, int, Set[str], List[str]]:
        spikes = 0
        drops = 0
        dropped_ids: Set[str] = set()
        notes: List[str] = []
        for n in nodes:
            if n.node_id not in self.ewma_cn0:
                self.ewma_cn0[n.node_id] = n.cn0_dbhz
                continue
            prev = self.ewma_cn0[n.node_id]
            delta = n.cn0_dbhz - prev
            if delta > self.snr_spike_db:
                spikes += 1
                notes.append(f"{n.node_id}: C/N0 spike +{delta:.1f} dB-Hz")
            elif delta < self.snr_drop_db:
                drops += 1
                dropped_ids.add(n.node_id)
                notes.append(f"{n.node_id}: C/N0 drop {delta:.1f} dB-Hz")
            self.ewma_cn0[n.node_id] = self.snr_alpha * n.cn0_dbhz + (1.0 - self.snr_alpha) * prev
        return spikes, drops, dropped_ids, notes

    @staticmethod
    def _check_galileo_auth(nodes: List[NodeTelemetry]) -> Tuple[bool, bool, List[str]]:
        auth_fail = False
        auth_pending = False
        notes: List[str] = []
        for n in nodes:
            if n.sas_verified is False:
                auth_fail = True
                notes.append(f"{n.node_id}: Galileo SAS code verification failed")
            if not n.osnma_ok:
                if n.osnma_pending:
                    auth_pending = True
                    notes.append(f"{n.node_id}: OSNMA waiting for TESLA delayed key")
                else:
                    auth_fail = True
                    notes.append(f"{n.node_id}: OSNMA navigation message auth failed")
        return auth_fail, auth_pending, notes

    def _update_bubble(self, ts_sec: float, nodes: List[NodeTelemetry],
                       spoofed_ids: List[str]) -> Optional[SpoofBubble]:
        if spoofed_ids:
            ids = set(spoofed_ids)
            alert_nodes = [n for n in nodes if n.node_id in ids] or nodes
            c_lat = sum(n.lat for n in alert_nodes) / len(alert_nodes)
            c_lon = sum(n.lon for n in alert_nodes) / len(alert_nodes)
            at_risk = [n.node_id for n in nodes if n.node_id not in ids
                       and self.distance_m(c_lat, c_lon, n.lat, n.lon) <= self.bubble_radius_m]
            self.active_bubble = SpoofBubble(f"BUBBLE-{int(ts_sec)}", c_lat, c_lon,
                                             self.bubble_radius_m, spoofed_ids,
                                             at_risk, ts_sec)
            return self.active_bubble
        if self.active_bubble and (ts_sec - self.active_bubble.last_updated_sec) > 120.0:
            self.active_bubble = None
        return self.active_bubble

    def evaluate(self, timestamp_sec: float, speed_mps: float, heading_deg: float,
                 nodes: List[NodeTelemetry]) -> VerificationReport:
        by_id = {n.node_id: n for n in nodes}
        reasons: List[str] = []
        auth_fail, auth_pending, auth_notes = self._check_galileo_auth(nodes)
        calibrating_now = self._maybe_calibrate(by_id, auth_fail)
        max_res, geom_violations, geom_notes = self._check_geometry(by_id)
        spikes, drops, dropped_ids, snr_notes = self._check_cn0(nodes)

        if self.last_verified_pos is not None and self.last_timestamp_sec is not None:
            dt = max(0.0, timestamp_sec - self.last_timestamp_sec)
            dr_lat, dr_lon = self.dead_reckon(self.last_verified_pos[0],
                                               self.last_verified_pos[1], speed_mps,
                                               heading_deg, dt)
        else:
            dr_lat, dr_lon = nodes[0].lat, nodes[0].lon

        sync_spike = spikes >= max(2, (len(nodes) // 2) + 1)
        single_multipath = drops == 1 and geom_violations == 0 and not auth_fail

        prob = 0.0
        if geom_violations > 0:
            prob += min(0.65, 0.35 * geom_violations)
            reasons.extend(geom_notes)
        if auth_fail:
            prob += 0.45
            reasons.extend(auth_notes)
        if sync_spike:
            prob += 0.25
            reasons.extend(snr_notes)
        prob = min(1.0, round(prob, 3))

        if prob >= 0.40:
            self.last_timestamp_sec = timestamp_sec
            bubble = self._update_bubble(timestamp_sec, nodes, [n.node_id for n in nodes])
            return VerificationReport(timestamp_sec, "SPOOF_ALERT", prob, round(max_res, 2),
                                      dr_lat, dr_lon, bubble, reasons or ["Spoofing indicators triggered"])

        bubble = self._update_bubble(timestamp_sec, nodes, [])
        if single_multipath:
            healthy = [n for n in nodes if n.node_id not in dropped_ids]
            chosen = healthy[0] if healthy else nodes[0]
            self.last_verified_pos = (chosen.lat, chosen.lon)
            self.last_timestamp_sec = timestamp_sec
            return VerificationReport(timestamp_sec, "MULTIPATH", 0.05, round(max_res, 2),
                                      chosen.lat, chosen.lon, bubble,
                                      snr_notes or ["Single-node C/N0 drop treated as local multipath"])

        anchor = nodes[0]
        self.last_verified_pos = (anchor.lat, anchor.lon)
        self.last_timestamp_sec = timestamp_sec

        if calibrating_now:
            return VerificationReport(timestamp_sec, "CALIBRATING", 0.0, round(max_res, 2),
                                      anchor.lat, anchor.lon, bubble,
                                      ["Learning pairwise antenna baselines during verified epochs"])
        if auth_pending:
            return VerificationReport(timestamp_sec, "AUTH_PENDING", 0.10, round(max_res, 2),
                                      anchor.lat, anchor.lon, bubble, auth_notes)
        return VerificationReport(timestamp_sec, "NOMINAL", 0.0, round(max_res, 2),
                                  anchor.lat, anchor.lon, bubble,
                                  ["Rigid geometry, C/N0, and Galileo OSNMA/SAS checks passed"])


def run_demo() -> None:
    engine = AegisPntEngine(node_pairs=[("front", "rear")],
                            calibration_samples_needed=3, geom_tolerance_m=2.5,
                            bubble_radius_m=15_000.0)
    lat0, lon0 = 54.8985, 23.9036
    t_base = 1764348000.0

    print("=== Running AegisPNT Codec 8 Extended + Engine Demo ===")
    for idx in range(7):
        t_sec = t_base + idx * 5.0
        move_n = idx * 80.0 / LAT_METERS_PER_DEG
        is_spoof = idx >= 5
        f_lat = lat0 + move_n + (0.04 if is_spoof else 0.0)
        r_lat = lat0 + move_n + (0.04 if is_spoof else (15.0 / LAT_METERS_PER_DEG))
        cn0_raw = 525 if is_spoof else 395

        rec_front = AvlRecord("352093080000001", int(t_sec * 1000), 1, lon0, f_lat,
                              85, 0, 14, 58,
                              {IO_ID_NODE_ROLE: 1, IO_ID_CN0_DBHZ: cn0_raw,
                               IO_ID_OSNMA_STATE: 0 if is_spoof else 1,
                               IO_ID_SAS_STATE: 0 if is_spoof else 1})
        rec_rear = AvlRecord("352093080000002", int(t_sec * 1000), 1, lon0, r_lat,
                             85, 0, 14, 58,
                             {IO_ID_NODE_ROLE: 2, IO_ID_CN0_DBHZ: cn0_raw,
                              IO_ID_OSNMA_STATE: 0 if is_spoof else 1,
                              IO_ID_SAS_STATE: 0 if is_spoof else 1})

        wire_frame = TeltonikaCodecParser.build_codec8_ext_frame([rec_front, rec_rear])
        payload_len = struct.unpack_from(">I", wire_frame, 4)[0]
        parsed = TeltonikaCodecParser.parse_avl_payload("MULTI_NODE_GROUP",
                                                        wire_frame[8:8 + payload_len])
        nodes = [NodeTelemetry(
            "front" if p.io.get(IO_ID_NODE_ROLE) == 1 else "rear",
            p.lat, p.lon, p.io.get(IO_ID_CN0_DBHZ, 380) / 10.0,
            p.io.get(IO_ID_OSNMA_STATE, 1) == 1,
            p.io.get(IO_ID_OSNMA_STATE, 1) == 2,
            None if p.io.get(IO_ID_SAS_STATE, 255) == 255
            else p.io.get(IO_ID_SAS_STATE, 255) == 1)
            for p in parsed]

        rep = engine.evaluate(t_sec, 58.0 / 3.6, 0.0, nodes)
        bubble_info = (f"{rep.active_bubble.bubble_id} (r={rep.active_bubble.radius_m/1000:.1f}km)"
                       if rep.active_bubble else "none")
        print(f"Step {idx} | state={rep.state:12s} | p={rep.spoof_probability:.2f} | "
              f"err={rep.max_geom_residual_m:5.2f}m | bubble={bubble_info} | {rep.reasons[0]}")


async def handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter,
                       engine: AegisPntEngine) -> None:
    """Teltonika IMEI handshake, AVL packet handling, and 4-byte ACK listener."""
    peer = writer.getextrainfo("peername")
    try:
        imei_len = struct.unpack(">H", await reader.readexactly(2))[0]
        imei = (await reader.readexactly(imei_len)).decode("ascii", errors="replace")
        writer.write(b"\x01")
        await writer.drain()

        while True:
            header = await reader.read(8)
            if not header:
                break
            if len(header) < 8:
                header += await reader.readexactly(8 - len(header))
            _, data_len = struct.unpack(">II", header)
            payload = await reader.readexactly(data_len)
            recv_crc = struct.unpack(">I", await reader.readexactly(4))[0]

            if crc16_ibm(payload) != recv_crc:
                print(f"[{peer}] CRC mismatch from IMEI {imei}")
                break

            records = TeltonikaCodecParser.parse_avl_payload(imei, payload)
            writer.write(struct.pack(">I", len(records)))
            await writer.drain()

            for r in records:
                node = NodeTelemetry(
                    imei, r.lat, r.lon,
                    r.io.get(IO_ID_CN0_DBHZ, 380) / 10.0,
                    r.io.get(IO_ID_OSNMA_STATE, 1) == 1,
                    r.io.get(IO_ID_OSNMA_STATE, 1) == 2,
                    None if r.io.get(IO_ID_SAS_STATE, 255) == 255
                    else r.io.get(IO_ID_SAS_STATE, 255) == 1)
                rep = engine.evaluate(r.timestamp_ms / 1000.0,
                                      r.speed_kmh / 3.6,
                                      float(r.angle_deg), [node])
                print(f"IMEI {imei} -> {rep.state} (p={rep.spoof_probability:.2f})")
    except asyncio.IncompleteReadError:
        pass
    finally:
        writer.close()
        await writer.wait_closed()


async def serve_tcp(host: str, port: int) -> None:
    engine = AegisPntEngine(node_pairs=[])
    server = await asyncio.start_server(lambda r, w: handle_client(r, w, engine), host, port)
    print(f"Listening for Teltonika Codec 8 / 8-Extended TCP packets on {host}:{port}...")
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="AegisPNT Teltonika Codec 8/8E & Anti-Spoofing Engine")
    parser.add_argument("--demo", action="store_true", help="Run built-in simulation test harness")
    parser.add_argument("--host", default="0.0.0.0", help="TCP server bind host")
    parser.add_argument("--port", type=int, default=5027, help="TCP server port")
    args = parser.parse_args()

    if args.demo:
        run_demo()
    elif len(vars(args)) == 1:
        run_demo()
    else:
        asyncio.run(serve_tcp(args.host, args.port))
