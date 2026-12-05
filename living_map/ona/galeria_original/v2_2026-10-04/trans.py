"""
GALERIA - The Living Map
Transformation du repere SLAM/local vers ENU puis WGS84.

Architecture :
    local SLAM --Umeyama--> ENU --ECEF--> WGS84

Umeyama est utilise uniquement pour ALIGNER les reperes.
L'incertitude de position n'est plus estimee par une formule artificielle
(RMS + coefficient * distance) : elle est geree par l'EKF dans ekf.py.

Dependance : numpy uniquement.
"""

from __future__ import annotations
import math
from dataclasses import dataclass
import numpy as np

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563
WGS84_E2 = WGS84_F * (2 - WGS84_F)


@dataclass
class AnchorPoint:
    """Correspondance entre une position SLAM et une mesure GPS."""
    local_xyz: np.ndarray
    lat: float
    lon: float
    alt: float = 0.0


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt: float) -> np.ndarray:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    n = WGS84_A / math.sqrt(1 - WGS84_E2 * sin_lat**2)
    return np.array([
        (n + alt) * cos_lat * cos_lon,
        (n + alt) * cos_lat * sin_lon,
        (n * (1 - WGS84_E2) + alt) * sin_lat,
    ])


def ecef_to_geodetic(ecef: np.ndarray) -> tuple[float, float, float]:
    x, y, z = np.asarray(ecef, dtype=float)
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1 - WGS84_E2))
    alt = 0.0
    for _ in range(8):
        sin_lat = math.sin(lat)
        n = WGS84_A / math.sqrt(1 - WGS84_E2 * sin_lat**2)
        alt = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1 - WGS84_E2 * n / (n + alt)))
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1 - WGS84_E2 * sin_lat**2)
    alt = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), alt


def _enu_rotation(ref_lat_deg: float, ref_lon_deg: float) -> np.ndarray:
    lat = math.radians(ref_lat_deg)
    lon = math.radians(ref_lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    return np.array([
        [-sin_lon, cos_lon, 0.0],
        [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat],
        [cos_lat * cos_lon, cos_lat * sin_lon, sin_lat],
    ])


def ecef_to_enu(ecef: np.ndarray, ref_ecef: np.ndarray,
                 ref_lat_deg: float, ref_lon_deg: float) -> np.ndarray:
    return _enu_rotation(ref_lat_deg, ref_lon_deg) @ (np.asarray(ecef) - ref_ecef)


def enu_to_ecef(enu: np.ndarray, ref_ecef: np.ndarray,
                 ref_lat_deg: float, ref_lon_deg: float) -> np.ndarray:
    R = _enu_rotation(ref_lat_deg, ref_lon_deg)
    return ref_ecef + R.T @ np.asarray(enu)


def umeyama_alignment(src: np.ndarray, dst: np.ndarray,
                       estimate_scale: bool = False) -> tuple[np.ndarray, np.ndarray, float]:
    """Estimate dst ~= s * R @ src + t using Umeyama/SVD."""
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 3 or src.shape[0] < 3:
        raise ValueError("src et dst doivent etre de forme (N,3), avec N >= 3.")

    mu_src = src.mean(axis=0)
    mu_dst = dst.mean(axis=0)
    src_c = src - mu_src
    dst_c = dst - mu_dst
    n = src.shape[0]
    cov = (dst_c.T @ src_c) / n

    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1.0
    R = U @ S @ Vt

    if estimate_scale:
        var_src = np.sum(src_c**2) / n
        if var_src <= np.finfo(float).eps:
            raise ValueError("Geometrie source degenereree : impossible d'estimer l'echelle.")
        s = float(np.trace(np.diag(D) @ S) / var_src)
    else:
        s = 1.0

    t = mu_dst - s * (R @ mu_src)
    return R, t, s


class LocalToGpsCalibrator:
    """
    Calibration local/SLAM -> ENU par Umeyama, puis conversions ENU/ECEF/WGS84.

    Important : cette classe ne fabrique plus d'estimation d'erreur avec
    RMS + derive. L'incertitude de trajectoire doit etre fournie par l'EKF.
    """

    def __init__(self, anchors: list[AnchorPoint]):
        self.recalibrate(anchors)

    def recalibrate(self, anchors: list[AnchorPoint]) -> None:
        if len(anchors) < 3:
            raise ValueError("Umeyama necessite au moins 3 points d'ancrage.")

        self.anchors = list(anchors)
        self.ref_anchor = self.anchors[0]
        self.ref_ecef = geodetic_to_ecef(
            self.ref_anchor.lat, self.ref_anchor.lon, self.ref_anchor.alt
        )

        src = np.asarray([a.local_xyz for a in self.anchors], dtype=float)
        dst_enu = np.asarray([
            ecef_to_enu(
                geodetic_to_ecef(a.lat, a.lon, a.alt),
                self.ref_ecef,
                self.ref_anchor.lat,
                self.ref_anchor.lon,
            )
            for a in self.anchors
        ])

        self.R, self.t, self.s = umeyama_alignment(src, dst_enu, estimate_scale=False)

        pred = self.s * (src @ self.R.T) + self.t
        residuals = np.linalg.norm(pred - dst_enu, axis=1)
        self.calib_rms_m = float(np.sqrt(np.mean(residuals**2)))
        self.calib_max_m = float(np.max(residuals))

    def local_to_enu(self, p_map: np.ndarray) -> np.ndarray:
        """Position locale -> position ENU."""
        p_map = np.asarray(p_map, dtype=float)
        return self.s * (self.R @ p_map) + self.t

    def local_delta_to_enu(self, delta_map: np.ndarray) -> np.ndarray:
        """Deplacement local -> deplacement ENU. La translation t disparait."""
        delta_map = np.asarray(delta_map, dtype=float)
        return self.s * (self.R @ delta_map)

    def gps_to_enu(self, lat: float, lon: float, alt: float) -> np.ndarray:
        """Mesure GPS WGS84 -> ENU du repere de reference."""
        return ecef_to_enu(
            geodetic_to_ecef(lat, lon, alt),
            self.ref_ecef,
            self.ref_anchor.lat,
            self.ref_anchor.lon,
        )

    def enu_to_gps(self, p_enu: np.ndarray) -> dict:
        """Position ENU -> WGS84. Aucun terme d'erreur artificiel n'est ajoute."""
        ecef = enu_to_ecef(
            p_enu, self.ref_ecef, self.ref_anchor.lat, self.ref_anchor.lon
        )
        lat, lon, alt = ecef_to_geodetic(ecef)
        return {"lat": round(lat, 8), "lon": round(lon, 8), "alt": round(alt, 3)}

    def local_to_gps(self, p_map: np.ndarray) -> dict:
        """Position SLAM/local -> ENU -> ECEF -> WGS84."""
        return self.enu_to_gps(self.local_to_enu(p_map))


if __name__ == "__main__":
    anchors = [
        AnchorPoint(np.array([0.0, 0.0, 0.0]), 34.4310, 8.7840, 310.0),
        AnchorPoint(np.array([5.0, 0.0, 0.0]), 34.4310, 8.78406, 310.1),
        AnchorPoint(np.array([0.0, 5.0, 0.0]), 34.43105, 8.7840, 310.0),
        AnchorPoint(np.array([5.0, 5.0, 0.2]), 34.43105, 8.78406, 310.2),
    ]

    calib = LocalToGpsCalibrator(anchors)
    p_local = np.array([12.3, 7.8, 0.0])
    p_enu = calib.local_to_enu(p_local)
    gps = calib.enu_to_gps(p_enu)

    print(f"RMS calibration Umeyama : {calib.calib_rms_m:.4f} m")
    print(f"Erreur max calibration  : {calib.calib_max_m:.4f} m")
    print(f"Position ENU             : {p_enu}")
    print(f"Position WGS84           : {gps}")
