"""
GALERIA - The Living Map
Fusion de localisation : Umeyama + odometrie/IMU + GPS + EKF.

Architecture :
    local SLAM --Umeyama--> ENU
    odometrie/IMU ----------> EKF prediction
    GPS WGS84 --ECEF/ENU----> EKF correction
    EKF ENU -----------------> ECEF -> WGS84

Le GPS de correction doit etre une mesure INDEPENDANTE de la sortie Umeyama.
Le script de test ci-dessous simule cette mesure avec un bruit GPS controle.
"""

from __future__ import annotations
import numpy as np
from trans import AnchorPoint, LocalToGpsCalibrator

np.set_printoptions(suppress=True, precision=6)


class PositionEKF:
    """EKF lineaire de position ENU : etat x=[E,N,U]."""

    def __init__(self, x0: np.ndarray, P0: np.ndarray):
        self.x = np.asarray(x0, dtype=float).copy()
        self.P = np.asarray(P0, dtype=float).copy()
        if self.x.shape != (3,) or self.P.shape != (3, 3):
            raise ValueError("x0 doit etre (3,) et P0 doit etre (3,3).")
        self.P = 0.5 * (self.P + self.P.T)

    def predict(self, delta_enu: np.ndarray, process_std_m: np.ndarray) -> None:
        """Prediction : x(k)=x(k-1)+delta_enu, F=I."""
        delta_enu = np.asarray(delta_enu, dtype=float)
        process_std_m = np.asarray(process_std_m, dtype=float)
        Q = np.diag(process_std_m**2)

        self.x = self.x + delta_enu
        self.P = self.P + Q
        self.P = 0.5 * (self.P + self.P.T)

    def predict_from_local(self, delta_local: np.ndarray,
                           calibrator: LocalToGpsCalibrator,
                           process_std_m: np.ndarray) -> None:
        """Prediction avec un deplacement exprime dans le repere SLAM/local."""
        delta_enu = calibrator.local_delta_to_enu(delta_local)
        self.predict(delta_enu, process_std_m)

    def update_gps_enu(self, z_enu: np.ndarray, R: np.ndarray) -> None:
        """Correction par une mesure GPS deja convertie en ENU."""
        z_enu = np.asarray(z_enu, dtype=float)
        R = np.asarray(R, dtype=float)
        H = np.eye(3)

        innovation = z_enu - self.x
        S = self.P + R
        K = np.linalg.solve(S, self.P).T  # equivalent stable a P @ inv(S)

        self.x = self.x + K @ innovation

        # Joseph form : meilleure stabilite numerique et covariance PSD.
        I_KH = np.eye(3) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)

    @property
    def sigma_xyz(self) -> np.ndarray:
        return np.sqrt(np.maximum(np.diag(self.P), 0.0))

    @property
    def uncertainty_3d_1sigma(self) -> float:
        return float(np.sqrt(max(np.trace(self.P), 0.0)))


def position_error(p_est: np.ndarray, p_true: np.ndarray) -> float:
    return float(np.linalg.norm(np.asarray(p_est) - np.asarray(p_true)))


def make_demo_anchors() -> list[AnchorPoint]:
    return [
        AnchorPoint(np.array([0.0, 0.0, 0.0]), 34.4310, 8.7840, 310.0),
        AnchorPoint(np.array([5.0, 0.0, 0.0]), 34.4310, 8.78406, 310.1),
        AnchorPoint(np.array([0.0, 5.0, 0.0]), 34.43105, 8.7840, 310.0),
        AnchorPoint(np.array([5.0, 5.0, 0.2]), 34.43105, 8.78406, 310.2),
    ]


if __name__ == "__main__":
    # ------------------------------------------------------------------
    # DEMO / BENCHMARK REPRODUCTIBLE
    # ------------------------------------------------------------------
    # Pour mesurer une ERREUR REELLE, il faut une ground truth independante.
    # Ici elle est creee synthetiquement, puis les 4 mesures GPS d'ancrage
    # sont volontairement bruitées. Cela permet de tester l'effet d'Umeyama
    # et de l'EKF sans circularite.
    rng = np.random.default_rng(42)

    local_anchors = np.array([
        [0.0, 0.0, 0.0],
        [5.0, 0.0, 0.0],
        [0.0, 5.0, 0.0],
        [5.0, 5.0, 0.2],
    ])

    # Transformation REELLE inconnue du robot vers ENU.
    angle = np.deg2rad(2.0)
    R_true = np.array([
        [np.cos(angle), -np.sin(angle), 0.0],
        [np.sin(angle),  np.cos(angle), 0.0],
        [0.0,            0.0,           1.0],
    ])
    t_true = np.array([0.8, -0.4, 0.15])

    true_anchor_enu = (local_anchors @ R_true.T) + t_true

    # Pour garder le meme environnement GPS que le projet, le premier
    # point est pris comme origine ENU du calibrateur. Les mesures GPS
    # d'ancrage contiennent un bruit de mesure explicite.
    ref_lat, ref_lon, ref_alt = 34.4310, 8.7840, 310.0
    from trans import geodetic_to_ecef, enu_to_ecef, ecef_to_geodetic
    ref_ecef = geodetic_to_ecef(ref_lat, ref_lon, ref_alt)
    from trans import ecef_to_enu

    anchors = []
    anchor_gps_std = 0.25
    for i, p in enumerate(true_anchor_enu):
        # Le premier point reste exactement la reference du repere ENU.
        p_noisy = p - true_anchor_enu[0]
        if i != 0:
            p_noisy = p_noisy + rng.normal(0.0, anchor_gps_std, 3)
        ecef = enu_to_ecef(p_noisy, ref_ecef, ref_lat, ref_lon)
        lat, lon, alt = ecef_to_geodetic(ecef)
        anchors.append(AnchorPoint(local_anchors[i], lat, lon, alt))

    calib = LocalToGpsCalibrator(anchors)

    # Position reelle inconnue a estimer.
    p_true_local = np.array([12.3, 7.8, 0.0])
    p_true_enu = (R_true @ p_true_local) + t_true - true_anchor_enu[0]

    # ------------------------------------------------------------------
    # 1) UMEYAMA SEUL
    # ------------------------------------------------------------------
    p_umeyama_enu = calib.local_to_enu(p_true_local)
    umeyama_error = position_error(p_umeyama_enu, p_true_enu)

    print("=== UMEYAMA SEUL ===")
    print(f"RMS ancrages          : {calib.calib_rms_m:.4f} m")
    print(f"Max ancrages          : {calib.calib_max_m:.4f} m")
    print(f"Position estimee ENU  : {p_umeyama_enu}")
    print(f"Erreur reelle         : {umeyama_error:.4f} m")
    print(f"WGS84                  : {calib.enu_to_gps(p_umeyama_enu)}")

    # ------------------------------------------------------------------
    # 2) EKF : prediction odometrie/IMU
    # ------------------------------------------------------------------
    ekf = PositionEKF(
        x0=np.zeros(3),
        P0=np.eye(3) * max(calib.calib_rms_m**2, 1e-4),
    )

    n_steps = 20
    delta_local_true = p_true_local / n_steps
    step_distance = np.linalg.norm(delta_local_true)

    # Hypothese de simulation. En production, Q doit venir de la
    # caracterisation reelle IMU/odom (variance mesuree).
    process_std = np.array([0.02, 0.02, 0.01]) * step_distance

    for _ in range(n_steps):
        measured_delta_local = delta_local_true + rng.normal(
            0.0, process_std, size=3
        )
        ekf.predict_from_local(measured_delta_local, calib, process_std)

    prediction_error = position_error(ekf.x, p_true_enu)

    print("\n=== EKF AVANT GPS ===")
    print(f"Position estimee ENU  : {ekf.x}")
    print(f"Erreur reelle         : {prediction_error:.4f} m")
    print(f"Sigma [E,N,U]         : {ekf.sigma_xyz}")
    print(f"Incertitude 3D        : {ekf.uncertainty_3d_1sigma:.4f} m")

    # ------------------------------------------------------------------
    # 3) GPS INDEPENDANT
    # ------------------------------------------------------------------
    # Le GPS de correction n'est PAS calcule par Umeyama.
    gps_std_m = 3.0
    gps_noise_enu = rng.normal(0.0, gps_std_m, size=3)
    z_gps_enu = p_true_enu + gps_noise_enu
    gps_R = np.eye(3) * gps_std_m**2

    ekf.update_gps_enu(z_gps_enu, gps_R)
    final_error = position_error(ekf.x, p_true_enu)

    print("\n=== EKF APRES GPS ===")
    print(f"GPS mesure ENU       : {z_gps_enu}")
    print(f"Position EKF ENU     : {ekf.x}")
    print(f"Erreur reelle        : {final_error:.4f} m")
    print(f"Sigma [E,N,U]        : {ekf.sigma_xyz}")
    print(f"Incertitude 3D       : {ekf.uncertainty_3d_1sigma:.4f} m")
    print(f"WGS84 EKF             : {calib.enu_to_gps(ekf.x)}")

    print("\n=== COMPARAISON ===")
    print(f"Umeyama seul         : {umeyama_error:.4f} m")
    print(f"EKF + Umeyama        : {final_error:.4f} m")
    print("NB : ce benchmark utilise une ground truth synthetique et un GPS bruite independant.")
