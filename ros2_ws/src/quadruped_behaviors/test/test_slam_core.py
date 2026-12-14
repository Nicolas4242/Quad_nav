"""Tests du SLAM dans une pièce simulée (sans ROS).

Le robot marche dans une pièce de 10 x 7 m avec une boîte et un pilier. Le LiDAR
(500 rayons, bruit 1 cm, 10 Hz), l'IMU (50 Hz, biais du gyroscope) et le GPS
(1 Hz, bruit 1 m) sont simulés ; chaque test retire ou perturbe un capteur.
"""

import math
import unittest

import numpy as np

from quadruped_behaviors.slam_core import (
    SlamConfig, SlamCore, grid_to_pgm, grid_yaml, map_image, wrap)

WALLS = [((-4, -3), (6, -3)), ((6, -3), (6, 4)), ((6, 4), (-4, 4)), ((-4, 4), (-4, -3)),
         ((1, 1), (2, 1)), ((2, 1), (2, 2)), ((2, 2), (1, 2)), ((1, 2), (1, 1)),
         ((3, -1.5), (3.3, -1.5)), ((3.3, -1.5), (3.3, -1.2)), ((3.3, -1.2), (3, -1.2)),
         ((3, -1.2), (3, -1.5))]
ANGLES = np.linspace(-math.pi, math.pi, 500, endpoint=False)
LAT0, LON0 = 50.668, 4.614           # Louvain-la-Neuve
R_EARTH = 6371000.0


def raycast(pose, walls, rng):
    x, y, th = pose
    d = np.column_stack((np.cos(ANGLES + th), np.sin(ANGLES + th)))
    a = np.array([w[0] for w in walls], float)
    b = np.array([w[1] for w in walls], float)
    e = b - a
    ap = a - np.array([x, y])
    denom = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (ap[None, :, 0] * e[None, :, 1] - ap[None, :, 1] * e[None, :, 0]) / denom
        u = (ap[None, :, 0] * d[:, None, 1] - ap[None, :, 1] * d[:, None, 0]) / denom
    ok = (np.abs(denom) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
    r = np.where(ok, t, np.inf).min(axis=1)
    r = r + rng.normal(0, 0.01, r.shape)
    r[r > 12.0] = np.inf
    return r


def true_trajectory(t, speed=0.16):
    """Arrêt 2 s, ligne droite 15 s, virage à gauche 6 s, ligne droite 8 s."""
    if t < 2.0:
        return np.array([0.0, 0.0, 0.0]), 0.0, False
    s = t - 2.0
    if s < 15.0:
        return np.array([speed * s, 0.0, 0.0]), 0.0, True
    x1 = speed * 15.0
    w = 0.25
    radius = speed / w
    if s < 21.0:
        a = w * (s - 15.0)
        return np.array([x1 + radius * math.sin(a), radius * (1 - math.cos(a)), a]), w, True
    a = w * 6.0
    x2, y2 = x1 + radius * math.sin(a), radius * (1 - math.cos(a))
    d = speed * (s - 21.0)
    return np.array([x2 + d * math.cos(a), y2 + d * math.sin(a), a]), 0.0, True


def run(duration=31.0, use_imu=True, use_lidar=True, use_gps=False, lidar_gap=None,
        person=False, gps_rotation=0.0, gps_sigma=1.0, speed=0.16, cfg=None, seed=1):
    rng = np.random.default_rng(seed)
    core = SlamCore(cfg or SlamConfig())
    core.on_command('stand')
    walking_sent = False
    bias = 0.01
    t = 0.0
    dt = 0.02
    step = 0
    while t <= duration + 1e-9:
        pose, w, walking = true_trajectory(t, speed)
        if walking and not walking_sent:
            core.on_command('start')
            walking_sent = True
        if use_imu:
            gyro = np.array([0.0, 0.0, w + bias]) + rng.normal(0, 0.003, 3)
            acc = np.array([0.0, 0.0, 9.81]) + rng.normal(0, 0.05, 3)
            core.on_imu(t, acc, gyro)
        if step % 5 == 0:
            core.tick(t)
            in_gap = lidar_gap is not None and lidar_gap[0] <= t < lidar_gap[1]
            if use_lidar and not in_gap:
                walls = list(WALLS)
                if person:  # Une personne (carré de 40 cm) traverse devant le robot.
                    px = 2.5
                    py = -2.5 + 0.5 * t
                    walls += [((px, py), (px + .4, py)), ((px + .4, py), (px + .4, py + .4)),
                              ((px + .4, py + .4), (px, py + .4)), ((px, py + .4), (px, py))]
                ranges = raycast(pose, walls, rng)
                core.on_scan(t, ranges, -math.pi, 2 * math.pi / 500, 0.05, 12.0)
        if use_gps and step % 50 == 0:
            c, s = math.cos(-gps_rotation), math.sin(-gps_rotation)
            east = c * pose[0] - s * pose[1] + 30.0 + rng.normal(0, gps_sigma)
            north = s * pose[0] + c * pose[1] - 12.0 + rng.normal(0, gps_sigma)
            lat = LAT0 + math.degrees(north / R_EARTH)
            lon = LON0 + math.degrees(east / (R_EARTH * math.cos(math.radians(LAT0))))
            core.on_gps(t, lat, lon, True)
        t += dt
        step += 1
    truth, _, _ = true_trajectory(duration, speed)
    return core, truth


def errors(core, truth):
    return float(np.hypot(*(core.pose[:2] - truth[:2]))), abs(math.degrees(wrap(core.pose[2] - truth[2])))


def wall_quality(core):
    """Part des cases occupées situées à moins de 15 cm d'un mur réel."""
    grid = core.grid
    rows, cols = np.nonzero(grid.occupied_mask())
    xy = grid.origin + (np.column_stack((cols, rows)) + 0.5) * grid.resolution
    best = np.full(len(xy), np.inf)
    for (ax, ay), (bx, by) in WALLS:
        a, b = np.array([ax, ay], float), np.array([bx, by], float)
        e = b - a
        u = np.clip(((xy - a) @ e) / (e @ e), 0, 1)
        best = np.minimum(best, np.hypot(*(xy - (a + u[:, None] * e)).T))
    return len(xy), float((best < 0.15).mean()) if len(xy) else 0.0


class SlamCoreTest(unittest.TestCase):

    def test_all_sensors_track_and_map(self):
        core, truth = run()
        err, aerr = errors(core, truth)
        cells, good = wall_quality(core)
        print(f'\n  tous capteurs : erreur {err:.3f} m, {aerr:.1f}°, {cells} cases occupées, '
              f'{good:.0%} sur un mur, trajet {len(core.path)} points')
        self.assertLess(err, 0.10)
        self.assertLess(aerr, 3.0)
        self.assertGreater(cells, 300)
        self.assertGreater(good, 0.95)
        self.assertGreater(len(core.path), 100)

    def test_without_imu(self):
        core, truth = run(use_imu=False)
        err, aerr = errors(core, truth)
        print(f'\n  sans IMU : erreur {err:.3f} m, {aerr:.1f}°')
        self.assertLess(err, 0.15)
        self.assertLess(aerr, 4.0)

    def test_wrong_walking_speed_is_corrected_by_lidar(self):
        core, truth = run(speed=0.11)  # Vitesse réelle 0,11 m/s, supposée 0,16 m/s.
        err, _ = errors(core, truth)
        print(f'\n  vitesse de marche fausse : erreur {err:.3f} m')
        self.assertLess(err, 0.10)

    def test_lidar_dropout_then_relocalisation(self):
        core, truth = run(lidar_gap=(8.0, 12.0))
        err, aerr = errors(core, truth)
        cells, good = wall_quality(core)
        print(f'\n  LiDAR coupé 4 s : erreur finale {err:.3f} m, {aerr:.1f}°, {good:.0%} sur un mur')
        self.assertLess(err, 0.15)
        self.assertGreater(good, 0.9)

    def test_lidar_dropout_with_drift_then_relocalisation(self):
        # Vitesse réelle 0,11 m/s, supposée 0,16 m/s : ~20 cm de dérive pendant la coupure.
        core, truth = run(lidar_gap=(8.0, 12.0), speed=0.11)
        err, _ = errors(core, truth)
        cells, good = wall_quality(core)
        print(f'\n  LiDAR coupé 4 s + dérive : erreur finale {err:.3f} m, {good:.0%} sur un mur')
        self.assertLess(err, 0.15)
        self.assertGreater(good, 0.9)

    def test_moving_person_does_not_drag_the_pose(self):
        core, truth = run(person=True)
        err, _ = errors(core, truth)
        print(f'\n  personne en mouvement : erreur {err:.3f} m')
        self.assertLess(err, 0.12)

    def test_gps_and_imu_without_lidar(self):
        cfg = SlamConfig(course_min_distance=2.0)
        core, truth = run(use_lidar=False, use_gps=True, gps_rotation=math.radians(40), cfg=cfg)
        err, _ = errors(core, truth)
        status = core.status(31.0)
        print(f'\n  GPS + IMU sans LiDAR : erreur {err:.2f} m, mode « {status["mode"]} », '
              f'alignement {status["gps_alignment"]}, carte {core.grid.occupied_count()} cases')
        self.assertEqual(core.grid.occupied_count(), 0)   # Pas de LiDAR : pas de carte.
        self.assertGreater(len(core.path), 50)            # Mais une trajectoire.
        self.assertLess(err, 2.5)
        self.assertFalse(status['sensors']['lidar'])

    def test_gps_alignment_with_lidar(self):
        cfg = SlamConfig(align_min_spread=3.0)
        core, truth = run(use_gps=True, gps_rotation=math.radians(40), cfg=cfg)
        err, _ = errors(core, truth)
        rot = math.degrees(core.gps.rotation) if core.gps.rotation is not None else None
        print(f'\n  LiDAR + GPS : erreur {err:.3f} m, rotation GPS→carte estimée {rot:.1f}° '
              f'(vraie 40°), méthode {core.gps.method}')
        self.assertLess(err, 0.12)   # Le GPS imprécis ne dégrade pas le recalage LiDAR.
        self.assertIsNotNone(rot)
        self.assertLess(abs(wrap(math.radians(rot - 40.0))), math.radians(10))

    def test_no_sensor_keeps_last_pose(self):
        core = SlamCore()
        core.on_command('stand')
        for i in range(20):
            core.tick(i * 0.1)
        self.assertEqual(core.status(2.0)['mode'], 'aucun capteur : position figée')
        self.assertTrue(np.allclose(core.pose, 0.0))

    def test_exports(self):
        core, _ = run(duration=8.0)
        image = map_image(core.grid, core.path, core.pose)
        pgm = grid_to_pgm(core.grid)
        h, w = core.grid.shape
        self.assertEqual(image.ndim, 3)
        self.assertGreaterEqual(max(image.shape[:2]), 400)
        self.assertTrue(pgm.startswith(f'P5\n{w} {h}\n255\n'.encode()))
        self.assertIn('origin: [', grid_yaml('carte.pgm', core.grid))
        data = core.grid.to_ros_data()
        self.assertEqual(data.dtype, np.int8)
        self.assertTrue(((data == -1) | ((data >= 0) & (data <= 100))).all())


if __name__ == '__main__':
    unittest.main()
