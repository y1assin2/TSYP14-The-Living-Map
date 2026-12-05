"""
GALERIA - The Living Map
Partie 6 : ONA (Outside Network Area)

Compatible avec la nouvelle architecture trans.py / ekf.py :
    - trans.py : Umeyama aligne local (SLAM) -> ENU -> WGS84. Ne fournit
      PLUS aucune estimation d'erreur (local_to_gps() retourne juste
      {lat, lon, alt}, sans err_m).
    - ekf.py   : PositionEKF fournit l'incertitude par propagation pure de
      covariance (predict_from_local), sans jamais utiliser la sortie
      d'Umeyama comme mesure de correction (ce serait circulaire -- il n'y
      a pas de GPS independant disponible sous terre, donc pas d'update()
      possible ici, uniquement des predict()).

Role de l'ONA (inchange) :
    1. Traducteur de coordonnees (position <- trans.py, incertitude <- ekf.py)
    2. Passerelle radio UNIQUE entre l'interieur (LoRa) et l'exterieur
       (MQTT/TLS vers le poste de commandement).

Flux montant :
    LoRa -> verification (CRC16+HMAC) -> dedoublonnage -> traduction
    local -> GPS (position Umeyama + incertitude EKF) -> file persistante
    (SQLite) -> envoi MQTT/TLS (LTE, sinon satellite)

Flux descendant :
    Mission signee (MQTT) -> retransmission radio (LoRa) vers l'Executor
"""

from __future__ import annotations
import hashlib
import hmac
import json
import sqlite3
import struct
import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Optional

import numpy as np

from ekf import LocalToGpsCalibrator, AnchorPoint, PositionEKF

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
HMAC_KEY = b"replace-with-mission-key"
DB_PATH = "ona_queue.sqlite3"
MQTT_TOPIC_UP = "galeria/uplink"
MQTT_TOPIC_DOWN = "galeria/mission"


class LinkType(Enum):
    LTE = "LTE"
    SATELLITE = "SATELLITE"
    NONE = "NONE"


# ---------------------------------------------------------------------------
# Traduction locale -> GPS : position par Umeyama (trans.py), incertitude
# par EKF (ekf.py). Aucune mesure GPS independante n'existe sous terre :
# on n'appelle donc jamais update_gps_enu() ici, uniquement predict_from_local(),
# qui fait grandir l'incertitude proportionnellement a la distance parcourue
# depuis le dernier point de recalage (derniere balise/ancre connue).
# ---------------------------------------------------------------------------

def local_to_gps_with_uncertainty(calibrator: LocalToGpsCalibrator,
                                   p_local: np.ndarray,
                                   dist_since_anchor_m: float,
                                   n_steps: int = 20) -> dict:
    # 1. Position : Umeyama uniquement (trans.py), pas d'erreur ajoutee ici.
    gps = calibrator.local_to_gps(p_local)

    # 2. Incertitude : EKF, propagation pure (aucune correction GPS circulaire).
    ekf = PositionEKF(
        x0=np.zeros(3),
        P0=np.eye(3) * max(calibrator.calib_rms_m ** 2, 1e-4),
    )
    delta_local_per_step = np.asarray(p_local, dtype=float) / n_steps
    step_dist = dist_since_anchor_m / n_steps
    process_std = np.array([0.02, 0.02, 0.01]) * step_dist  # a calibrer sur le terrain

    for _ in range(n_steps):
        ekf.predict_from_local(delta_local_per_step, calibrator, process_std)

    gps["err_m"] = round(ekf.uncertainty_3d_1sigma, 2)
    return gps


# ---------------------------------------------------------------------------
# 1. Message balise/robot recu en LoRa : verification CRC16 + HMAC
#
# Contrainte radio : trame complete (payload + CRC + HMAC) <= 44 octets.
# ---------------------------------------------------------------------------

class BeaconKind(Enum):
    VICTIM = 0
    GAS = 1
    OBSTRUCTION = 2


class HalfLifeClass(Enum):
    """Vieillissement adaptatif de la confiance (section 4)."""
    FAST = 0     # ex : gaz
    MEDIUM = 1   # ex : victime
    SLOW = 2     # ex : obstruction


# H=beacon_id B=kind hhh=x,y,z(cm) B=severity B=confidence*255
# H=next_id H=dist_anchor_m B=half_life H=ttl_s I=timestamp_unix
_STRUCT_FMT = "!H B hhh B B H H B H I"


def _crc16_ccitt(data: bytes, poly: int = 0x1021, init: int = 0xFFFF) -> int:
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


@dataclass
class BeaconMessage:
    beacon_id: int
    kind: str                    # "VICTIM" | "GAS" | "OBSTRUCTION"
    local_x: float
    local_y: float
    local_z: float
    severity: int
    confidence: float            # 0.0-1.0
    next_id: int
    dist_since_anchor_m: float
    half_life: str = "MEDIUM"
    ttl_s: int = 7200
    timestamp: float = 0.0

    def to_bytes(self) -> bytes:
        return struct.pack(
            _STRUCT_FMT,
            self.beacon_id & 0xFFFF,
            BeaconKind[self.kind].value,
            int(round(self.local_x * 100)),
            int(round(self.local_y * 100)),
            int(round(self.local_z * 100)),
            self.severity & 0xFF,
            int(round(self.confidence * 255)) & 0xFF,
            self.next_id & 0xFFFF,
            min(int(round(self.dist_since_anchor_m)), 65535),
            HalfLifeClass[self.half_life].value,
            self.ttl_s & 0xFFFF,
            int(self.timestamp) & 0xFFFFFFFF,
        )


def build_wire_frame(msg: BeaconMessage) -> bytes:
    """Trame radio : payload + CRC16 + HMAC-SHA256 tronque a 8 octets."""
    payload = msg.to_bytes()
    crc = _crc16_ccitt(payload)
    frame_wo_mac = payload + struct.pack("!H", crc)
    mac = hmac.new(HMAC_KEY, frame_wo_mac, hashlib.sha256).digest()[:8]
    return frame_wo_mac + mac


def verify_and_parse_frame(frame: bytes) -> Optional[BeaconMessage]:
    if len(frame) < 8:
        return None

    mac_received = frame[-8:]
    frame_wo_mac = frame[:-8]
    mac_expected = hmac.new(HMAC_KEY, frame_wo_mac, hashlib.sha256).digest()[:8]
    if not hmac.compare_digest(mac_received, mac_expected):
        return None

    payload, crc_received = frame_wo_mac[:-2], struct.unpack("!H", frame_wo_mac[-2:])[0]
    if _crc16_ccitt(payload) != crc_received:
        return None

    (beacon_id, kind_code, x_cm, y_cm, z_cm, severity, conf_q,
     next_id, dist_m, half_life_code, ttl, ts) = struct.unpack(_STRUCT_FMT, payload)

    return BeaconMessage(
        beacon_id=beacon_id,
        kind=BeaconKind(kind_code).name,
        local_x=x_cm / 100.0,
        local_y=y_cm / 100.0,
        local_z=z_cm / 100.0,
        severity=severity,
        confidence=conf_q / 255.0,
        next_id=next_id,
        dist_since_anchor_m=float(dist_m),
        half_life=HalfLifeClass(half_life_code).name,
        ttl_s=ttl,
        timestamp=float(ts),
    )


# ---------------------------------------------------------------------------
# 2. Dedoublonnage (gossip)
# ---------------------------------------------------------------------------

class Deduplicator:
    def __init__(self, window_s: float = 300.0):
        self._seen: dict[int, float] = {}
        self._window_s = window_s
        self._lock = threading.Lock()

    def is_duplicate(self, msg: BeaconMessage) -> bool:
        with self._lock:
            now = time.time()
            self._seen = {k: v for k, v in self._seen.items() if now - v < self._window_s}
            last = self._seen.get(msg.beacon_id)
            if last is not None and abs(msg.timestamp - last) < 1.0:
                return True
            self._seen[msg.beacon_id] = msg.timestamp
            return False


# ---------------------------------------------------------------------------
# 3. File persistante SQLite
# ---------------------------------------------------------------------------

class PersistentQueue:
    def __init__(self, db_path: str = DB_PATH):
        self._conn = sqlite3.connect(db_path, check_same_thread=False)
        self._lock = threading.Lock()
        self._conn.execute("""
            CREATE TABLE IF NOT EXISTS uplink_queue (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                payload_json TEXT NOT NULL,
                created_at REAL NOT NULL,
                sent INTEGER NOT NULL DEFAULT 0
            )
        """)
        self._conn.commit()

    def push(self, payload: dict) -> None:
        with self._lock:
            self._conn.execute(
                "INSERT INTO uplink_queue (payload_json, created_at, sent) VALUES (?, ?, 0)",
                (json.dumps(payload), time.time()),
            )
            self._conn.commit()

    def pending(self, limit: int = 50) -> list[tuple[int, dict]]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT id, payload_json FROM uplink_queue WHERE sent = 0 "
                "ORDER BY id ASC LIMIT ?", (limit,)
            ).fetchall()
        return [(row_id, json.loads(pj)) for row_id, pj in rows]

    def mark_sent(self, row_id: int) -> None:
        with self._lock:
            self._conn.execute("UPDATE uplink_queue SET sent = 1 WHERE id = ?", (row_id,))
            self._conn.commit()


# ---------------------------------------------------------------------------
# 4. Liaisons montantes : LTE principal, satellite secours
# ---------------------------------------------------------------------------

class UplinkTransport:
    def lte_available(self) -> bool:
        raise NotImplementedError

    def satellite_available(self) -> bool:
        raise NotImplementedError

    def send_mqtt_tls(self, topic: str, payload: dict, via: LinkType) -> bool:
        raise NotImplementedError


class SimulatedTransport(UplinkTransport):
    def __init__(self, lte_up: bool = True, sat_up: bool = True):
        self._lte_up = lte_up
        self._sat_up = sat_up

    def lte_available(self) -> bool:
        return self._lte_up

    def satellite_available(self) -> bool:
        return self._sat_up

    def send_mqtt_tls(self, topic: str, payload: dict, via: LinkType) -> bool:
        print(f"[{via.value}] -> MQTT/TLS topic={topic} payload={payload}")
        return True


def choose_link(transport: UplinkTransport) -> LinkType:
    if transport.lte_available():
        return LinkType.LTE
    if transport.satellite_available():
        return LinkType.SATELLITE
    return LinkType.NONE


# ---------------------------------------------------------------------------
# 5. Passerelle ONA complete
# ---------------------------------------------------------------------------

class ONAGateway:
    def __init__(self, calibrator: LocalToGpsCalibrator, transport: UplinkTransport,
                 db_path: str = DB_PATH):
        self.calibrator = calibrator
        self.transport = transport
        self.dedup = Deduplicator()
        self.pqueue = PersistentQueue(db_path)
        self.audit_log: list[dict] = []

    def on_lora_frame_received(self, frame: bytes) -> None:
        msg = verify_and_parse_frame(frame)
        if msg is None:
            self._audit("REJECTED", reason="CRC/HMAC invalide")
            return

        if self.dedup.is_duplicate(msg):
            self._audit("DUPLICATE", beacon_id=msg.beacon_id)
            return

        gps = local_to_gps_with_uncertainty(
            self.calibrator,
            np.array([msg.local_x, msg.local_y, msg.local_z]),
            dist_since_anchor_m=msg.dist_since_anchor_m,
        )

        uplink_payload = {
            "beacon_id": msg.beacon_id,
            "kind": msg.kind,
            "gps": gps,
            "severity": msg.severity,
            "confidence": msg.confidence,
            "next": {"id": msg.next_id},
            "half_life": msg.half_life,
            "ttl_s": msg.ttl_s,
            "received_at": time.time(),
        }

        self.pqueue.push(uplink_payload)
        self._audit("QUEUED", beacon_id=msg.beacon_id, gps=gps)

    def flush_queue(self) -> None:
        link = choose_link(self.transport)
        if link == LinkType.NONE:
            self._audit("NO_LINK", info="LTE et satellite indisponibles, message conserve en file")
            return

        for row_id, payload in self.pqueue.pending():
            ok = self.transport.send_mqtt_tls(MQTT_TOPIC_UP, payload, via=link)
            if ok:
                self.pqueue.mark_sent(row_id)
                self._audit("SENT", via=link.value, beacon_id=payload.get("beacon_id"))

    def forward_mission_to_executor(self, mission_signed: dict, lora_send_fn) -> None:
        frame = json.dumps(mission_signed).encode()
        lora_send_fn(frame)
        self._audit("MISSION_FORWARDED", mission_id=mission_signed.get("mission_id"))

    def _audit(self, event: str, **kwargs) -> None:
        entry = {"ts": time.time(), "event": event, **kwargs}
        self.audit_log.append(entry)
        print(f"[AUDIT] {entry}")


# ---------------------------------------------------------------------------
# Exemple d'utilisation
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    anchors = [
        AnchorPoint(np.array([0.0, 0.0, 0.0]), 34.4310, 8.7840, 310.0),
        AnchorPoint(np.array([5.0, 0.0, 0.0]), 34.4310, 8.78406, 310.1),
        AnchorPoint(np.array([0.0, 5.0, 0.0]), 34.43105, 8.7840, 310.0),
        AnchorPoint(np.array([5.0, 5.0, 0.2]), 34.43105, 8.78406, 310.2),
    ]
    calib = LocalToGpsCalibrator(anchors)
    transport = SimulatedTransport(lte_up=True, sat_up=True)
    ona = ONAGateway(calib, transport)

    msg = BeaconMessage(
        beacon_id=7, kind="VICTIM",
        local_x=12.3, local_y=7.8, local_z=0.0,
        severity=15, confidence=0.92,
        next_id=8, dist_since_anchor_m=42.0,
        half_life="MEDIUM", ttl_s=7200, timestamp=time.time(),
    )
    frame = build_wire_frame(msg)
    print(f"Trame radio construite : {len(frame)} octets "
          f"({'OK' if len(frame) <= 44 else 'DEPASSEMENT'} <= 44 octets)")

    ona.on_lora_frame_received(frame)
    ona.on_lora_frame_received(frame)  # doit etre detecte comme doublon
    ona.flush_queue()