#!/usr/bin/env python3
"""
Why planar Umeyama + ENU/ECEF/WGS84 for the robot map -> GPS translation (technical report, section 2.7).

Monte Carlo at the Gafsa portal. The robot's 2D SLAM map is tied to the earth with GNSS anchor fixes taken at
the portal (where GNSS works); every method below estimates the map -> East-North-Up transform from the same
noisy fixes, and the horizontal error is measured at the far end of the mine panel, 47 m from the portal.

    anchors      4 GNSS fixes, 6 m apart (a square at the portal), noise 0.25 m per horizontal axis
                 (the GALERIA team's ekf.py value) and 0.5 m vertical
    compass      the same first fix + a compass heading for map +x, noise 3 deg
    error        horizontal distance between the estimated and the true position of the test point

Methods: one fix + compass; planar Umeyama (yaw + shift, the ONA's choice); 3D Umeyama (rotation in 3D, the
team's trans.py); Umeyama with scale (7-parameter Helmert); Horn's quaternion method and Gauss-Newton least
squares (both must give the same answer as Umeyama). Then the ENU -> latitude/longitude step: exact
ENU -> ECEF -> WGS84 against a flat-earth formula with a spherical radius, and the UTM grid corrections.

    python3 tests/bench_frame_alignment.py           # 2000 trials
    python3 tests/bench_frame_alignment.py 5000 3    # 5000 trials, seed 3
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from ona.geodesy import EnuFrame, planar_alignment, umeyama_alignment  # noqa: E402

LAT0, LON0, ALT0 = 34.3159, 8.4184, 250.0          # Metlaoui portal (report, section 1)
ANCHORS_MAP = np.array([[0, 0, 0], [6, 0, 0], [0, 6, 0], [6, 6, 0]], dtype=float)
FAR = np.array([40.0, 25.0, 0.0])                    # far end of the panel: 47 m from the portal
SIG_H, SIG_V, SIG_COMPASS = 0.25, 0.5, math.radians(3.0)


def rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def horn(src, dst):
    """Horn (1987): closed-form absolute orientation with unit quaternions (rigid, 3D)."""
    ms, md = src.mean(axis=0), dst.mean(axis=0)
    a, b = src - ms, dst - md
    M = a.T @ b
    Sxx, Sxy, Sxz = M[0]
    Syx, Syy, Syz = M[1]
    Szx, Szy, Szz = M[2]
    N = np.array([[Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx],
                  [Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz],
                  [Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy],
                  [Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz]])
    w, v = np.linalg.eigh(N)
    q0, qx, qy, qz = v[:, np.argmax(w)]
    R = np.array([[q0*q0 + qx*qx - qy*qy - qz*qz, 2*(qx*qy - q0*qz), 2*(qx*qz + q0*qy)],
                  [2*(qy*qx + q0*qz), q0*q0 - qx*qx + qy*qy - qz*qz, 2*(qy*qz - q0*qx)],
                  [2*(qz*qx - q0*qy), 2*(qz*qy + q0*qx), q0*q0 - qx*qx - qy*qy + qz*qz]])
    return R, md - R @ ms


def gauss_newton_planar(src, dst, iters=20):
    """Iterative least squares on (yaw, tE, tN), started at yaw = 0: returns (R, t, iterations)."""
    x = np.zeros(3)
    for k in range(1, iters + 1):
        c, s = math.cos(x[0]), math.sin(x[0])
        r, J = [], []
        for p, q in zip(src, dst):
            r += [c * p[0] - s * p[1] + x[1] - q[0], s * p[0] + c * p[1] + x[2] - q[1]]
            J += [[-s * p[0] - c * p[1], 1, 0], [c * p[0] - s * p[1], 0, 1]]
        r, J = np.array(r), np.array(J)
        dx = np.linalg.lstsq(J, -r, rcond=None)[0]
        x += dx
        if np.abs(dx).max() < 1e-12:
            break
    t = np.array([x[1], x[2], (dst[:, 2] - src[:, 2]).mean()])
    return rot_z(x[0]), t, k


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 2000
    rng = np.random.default_rng(int(sys.argv[2]) if len(sys.argv) > 2 else 1)
    names = ['one fix + compass (3 deg)', 'planar Umeyama (chosen)', '3D Umeyama (rigid)',
             'Umeyama with scale (Helmert)', 'Horn quaternion (3D rigid)', 'Gauss-Newton (planar)']
    err_h = {k: [] for k in names}
    err_v = {k: [] for k in names}
    same_horn = same_gn = 0
    gn_iters = []
    for _ in range(n):
        yaw = rng.uniform(0, 2 * math.pi)
        R0, t0 = rot_z(yaw), np.array([3.0, -2.0, 0.0])
        true_enu = ANCHORS_MAP @ R0.T + t0
        noise = np.column_stack([rng.normal(0, SIG_H, (4, 2)), rng.normal(0, SIG_V, 4)])
        meas = true_enu + noise
        truth = R0 @ FAR + t0
        est = {}
        Rc = rot_z(yaw + rng.normal(0, SIG_COMPASS))
        est[names[0]] = Rc @ FAR + (meas[0] - Rc @ ANCHORS_MAP[0])
        R, t, s = planar_alignment(ANCHORS_MAP, meas)
        est[names[1]] = s * R @ FAR + t
        R, t, s = umeyama_alignment(ANCHORS_MAP, meas)
        est[names[2]] = s * R @ FAR + t
        p3 = est[names[2]]
        R, t, s = umeyama_alignment(ANCHORS_MAP, meas, estimate_scale=True)
        est[names[3]] = s * R @ FAR + t
        R, t = horn(ANCHORS_MAP, meas)
        est[names[4]] = R @ FAR + t
        same_horn += np.linalg.norm(est[names[4]] - p3) < 1e-6
        R, t, k = gauss_newton_planar(ANCHORS_MAP, meas)
        est[names[5]] = R @ FAR + t
        gn_iters.append(k)
        same_gn += np.linalg.norm(est[names[5]][:2] - est[names[1]][:2]) < 1e-6
        for k_ in names:
            d = est[k_] - truth
            err_h[k_].append(math.hypot(d[0], d[1]))
            err_v[k_].append(abs(d[2]))
    print(f'{n} trials: 4 GNSS anchors 6 m apart (sigma {SIG_H} m horizontal, {SIG_V} m vertical), '
          f'error at {np.linalg.norm(FAR[:2]):.0f} m from the portal')
    print(f'  {"method":32s} {"horiz RMS":>9s} {"horiz 95%":>9s} {"height 95%":>10s}')
    for k_ in names:
        h, v = np.array(err_h[k_]), np.array(err_v[k_])
        print(f'  {k_:32s} {math.sqrt((h ** 2).mean()):8.2f} m {np.percentile(h, 95):8.2f} m '
              f'{np.percentile(v, 95):9.2f} m')
    print(f'  Horn = 3D Umeyama in {same_horn}/{n} trials (< 1 micrometre); Gauss-Newton = planar Umeyama in '
          f'{same_gn}/{n} trials, after {np.median(gn_iters):.0f} iterations (median)')

    # planar Umeyama: the error scales with the fix noise and with 1 / the spread of the fixes
    print('  planar Umeyama, other anchor set-ups (horizontal 95 % at 47 m):')
    for spread, sig, label in ((6.0, SIG_H, 'GNSS fixes 6 m apart (above)'), (12.0, SIG_H, 'GNSS fixes 12 m apart'),
                               (6.0, 0.02, 'surveyed marks (2 cm) 6 m apart')):
        A = ANCHORS_MAP * (spread / 6.0)
        h = []
        for _ in range(n):
            yaw = rng.uniform(0, 2 * math.pi)
            R0, t0 = rot_z(yaw), np.array([3.0, -2.0, 0.0])
            meas = A @ R0.T + t0 + np.column_stack([rng.normal(0, sig, (4, 2)), rng.normal(0, 2 * sig, 4)])
            R, t, s_ = planar_alignment(A, meas)
            d = (R @ FAR + t) - (R0 @ FAR + t0)
            h.append(math.hypot(d[0], d[1]))
        print(f'    {label:34s} {np.percentile(h, 95):.2f} m')

    # ENU -> latitude / longitude
    f = EnuFrame(LAT0, LON0, ALT0)
    R_SPH = 6371000.0
    print('ENU -> latitude/longitude at the portal')
    for d in (47.0, 1000.0):
        worst = 0.0
        for ang in np.linspace(0, 2 * math.pi, 73):
            e, nn = d * math.cos(ang), d * math.sin(ang)
            lat = LAT0 + math.degrees(nn / R_SPH)
            lon = LON0 + math.degrees(e / (R_SPH * math.cos(math.radians(LAT0))))
            back = f.to_enu(lat, lon, ALT0)
            worst = max(worst, math.hypot(back[0] - e, back[1] - nn))
        exact = max(np.linalg.norm(f.to_enu(*f.to_geodetic([d * math.cos(a), d * math.sin(a), 0.0]))[:2]
                                   - np.array([d * math.cos(a), d * math.sin(a)])) for a in np.linspace(0, 6.2, 32))
        print(f'  at {d:6.0f} m: exact ENU->ECEF->WGS84 round trip {exact * 1e6:.3f} µm; '
              f'flat-earth with a spherical radius off by {worst:.2f} m ({100 * worst / d:.2f} %)')
    # UTM zone 32N (central meridian 9 E): grid convergence and scale factor at the portal
    dl = math.radians(LON0 - 9.0)
    phi = math.radians(LAT0)
    gamma = math.degrees(math.atan(math.tan(dl) * math.sin(phi)))
    k = 0.9996 * (1 + (dl * math.cos(phi)) ** 2 / 2)
    print(f'  UTM 32N at the portal: grid convergence {gamma:.3f} deg ({abs(math.radians(gamma)) * 47:.2f} m '
          f'sideways at 47 m if forgotten), scale factor {k:.6f} ({(1 - k) * 47 * 100:.1f} cm at 47 m)')
    ok = same_horn == n and same_gn == n
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
