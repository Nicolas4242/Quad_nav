"""SLAM 2D léger : carte d'occupation et recalage de scans, aidés par l'IMU et le GPS.

Python + numpy + OpenCV, sans ROS : testable avec des données simulées
(test/test_slam_core.py). Le nœud ROS qui l'utilise est slam_mapper.py.

Principe, à chaque nouvelle mesure :
1. Prédiction de la pose (x, y, cap) depuis la mesure précédente :
   - cap : gyroscope de l'IMU (rotation autour de la verticale, biais appris à
     l'arrêt) ; sans IMU, dernière vitesse de rotation mesurée par le LiDAR ;
   - position : vitesse mesurée par le LiDAR ; vitesse nulle à l'arrêt
     (/command) ; sans LiDAR, vitesse de marche supposée, le long du cap.
2. Correction par le LiDAR : le scan est recalé sur la carte déjà construite,
   par une recherche autour de la pose prédite (« correlative scan matching »).
   Un objet qui bouge ne représente que quelques points et pèse peu.
3. Correction par le GPS : position absolue mais imprécise (environ 2 m). Son
   poids dépend de l'incertitude de la pose : négligeable quand le LiDAR
   recale bien, décisif quand le LiDAR manque.
4. Carte : chaque scan recalé met à jour une grille d'occupation (log-odds).

Chaque capteur peut manquer ; SlamCore.status() indique le mode utilisé.
"""

from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np

EARTH_RADIUS_M = 6371000.0


def wrap(angle):
    """Ramener un angle (rad) dans [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def rotate(points, theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.column_stack((c * points[:, 0] - s * points[:, 1],
                            s * points[:, 0] + c * points[:, 1]))


@dataclass
class SlamConfig:
    """Réglages ; chaque champ devient un paramètre ROS de slam_mapper."""

    # Carte
    resolution: float = 0.05             # Taille d'une case (m).
    initial_size_m: float = 20.0         # La carte s'agrandit au besoin.
    grow_margin_m: float = 5.0
    log_odds_hit: float = 0.85           # Case touchée par un rayon : plus occupée.
    log_odds_miss: float = -0.4          # Case traversée : plus libre.
    log_odds_limit: float = 5.0
    occupied_threshold: float = 0.6      # Au-delà : mur utilisé pour le recalage.
    # LiDAR (RPLidar C1) et position sur le corps
    min_range: float = 0.15
    max_range: float = 12.0
    lidar_x: float = 0.0
    lidar_y: float = 0.0
    lidar_yaw_deg: float = 0.0           # Angle du LiDAR qui pointe vers l'avant du robot (°).
    # Recalage des scans
    match_points: int = 200              # Points utilisés par recalage.
    likelihood_sigma: float = 0.10       # Tolérance autour des murs (m).
    search_xy_min: float = 0.3           # Fenêtre de recherche (m), élargie si la pose est incertaine.
    search_xy_max: float = 2.0
    search_angle_deg_imu: float = 4.0    # Fenêtre en cap, avec IMU.
    search_angle_deg_no_imu: float = 12.0
    min_match_score: float = 0.35        # Recalage refusé en dessous (0 à 1).
    min_map_cells: int = 50              # Cases occupées nécessaires avant de recaler.
    prior_weight: float = 0.05           # Préférence pour la pose prédite.
    prior_sigma_xy: float = 0.15
    max_failed_matches: int = 20         # Ensuite : la carte continue depuis la pose prédite.
    # Insertion dans la carte
    insert_min_distance: float = 0.05
    insert_min_angle_deg: float = 2.0
    insert_static_period: float = 1.0    # À l'arrêt : un scan par seconde affine la carte.
    # Mouvement
    walk_speed: float = 0.16             # Vitesse supposée en marche, sans LiDAR (m/s).
    velocity_window: float = 1.0         # Vitesse mesurée sur cette durée (s).
    # Incertitude de position (variance, m²)
    match_variance: float = 0.03 ** 2
    walking_variance_rate: float = 0.01  # m²/s ajoutés en marche sans recalage.
    standing_variance_rate: float = 1e-4
    # GPS
    gps_sigma: float = 2.5               # Écart type par défaut (m) si le message ne le donne pas.
    gps_gate_sigma: float = 3.0          # Mesure rejetée au-delà de N écarts types.
    gps_force_after: int = 5             # Rejets consécutifs avant d'accepter quand même.
    align_min_spread: float = 5.0        # Étendue de trajet pour aligner GPS et carte (m).
    align_max_pose_variance: float = 0.25
    course_min_distance: float = 3.0     # Déplacement GPS pour mesurer une direction (m).
    # Capteurs : au-delà de ces durées sans message, le capteur est déclaré absent (s).
    imu_timeout: float = 0.5
    scan_timeout: float = 1.0
    gps_timeout: float = 3.0
    # IMU
    gravity_time_constant: float = 1.0
    gyro_bias_time_constant: float = 5.0
    # Trajectoire
    path_min_distance: float = 0.02
    max_path_points: int = 20000


# ---------------------------------------------------------------------------
# Carte d'occupation
# ---------------------------------------------------------------------------
class OccupancyGrid:
    """Grille log-odds, indexée [ligne y, colonne x], qui s'agrandit au besoin."""

    def __init__(self, resolution, size_m, cfg):
        cells = int(round(size_m / resolution))
        self.cfg = cfg
        self.resolution = resolution
        self.log_odds = np.zeros((cells, cells), np.float32)
        self.observed = np.zeros((cells, cells), bool)
        self.origin = np.array([-size_m / 2.0, -size_m / 2.0])  # Coin de la case (0, 0).
        self.version = 0
        self._likelihood = None
        self._occupied_count = 0

    @property
    def shape(self):
        return self.log_odds.shape

    def cells_of(self, xy):
        c = np.floor((xy - self.origin) / self.resolution).astype(np.int64)
        return c[..., 0], c[..., 1]

    def ensure_contains(self, xy_min, xy_max):
        res = self.resolution
        h, w = self.shape
        x0, y0 = self.origin
        x1, y1 = x0 + w * res, y0 + h * res
        margin = int(math.ceil(self.cfg.grow_margin_m / res))
        left = right = bottom = top = 0
        if xy_min[0] < x0:
            left = margin + int(math.ceil((x0 - xy_min[0]) / res))
        if xy_max[0] >= x1:
            right = margin + int(math.ceil((xy_max[0] - x1) / res)) + 1
        if xy_min[1] < y0:
            bottom = margin + int(math.ceil((y0 - xy_min[1]) / res))
        if xy_max[1] >= y1:
            top = margin + int(math.ceil((xy_max[1] - y1) / res)) + 1
        if left or right or bottom or top:
            pad = ((bottom, top), (left, right))
            self.log_odds = np.pad(self.log_odds, pad)
            self.observed = np.pad(self.observed, pad)
            self.origin = self.origin - np.array([left * res, bottom * res])
            self._likelihood = None

    def insert_scan(self, sensor_xy, hits_xy):
        """Mettre à jour les cases traversées (libres) et touchées (occupées)."""
        if len(hits_xy) == 0:
            return
        cfg, res = self.cfg, self.resolution
        all_xy = np.vstack((hits_xy, sensor_xy[None, :]))
        self.ensure_contains(all_xy.min(axis=0), all_xy.max(axis=0))
        h, w = self.shape

        delta = hits_xy - sensor_xy
        dist = np.hypot(delta[:, 0], delta[:, 1])
        keep = dist > res
        delta, dist = delta[keep], dist[keep]
        free_lin = np.empty(0, np.int64)
        if len(dist):
            steps = np.arange(int(dist.max() / res) + 1) * res
            along = steps[None, :] < (dist[:, None] - res)  # S'arrêter une case avant l'impact.
            unit = delta / dist[:, None]
            fx = (sensor_xy[0] + unit[:, 0:1] * steps[None, :])[along]
            fy = (sensor_xy[1] + unit[:, 1:2] * steps[None, :])[along]
            ix, iy = self.cells_of(np.column_stack((fx, fy)))
            free_lin = np.unique(iy * w + ix)
        hx, hy = self.cells_of(hits_xy)
        hit_lin = np.unique(hy * w + hx)
        free_lin = np.setdiff1d(free_lin, hit_lin, assume_unique=True)

        flat = self.log_odds.reshape(-1)
        flat[free_lin] += cfg.log_odds_miss
        flat[hit_lin] += cfg.log_odds_hit
        np.clip(flat, -cfg.log_odds_limit, cfg.log_odds_limit, out=flat)
        seen = self.observed.reshape(-1)
        seen[free_lin] = True
        seen[hit_lin] = True
        self.version += 1
        self._likelihood = None

    def occupied_mask(self):
        return self.log_odds > self.cfg.occupied_threshold

    def occupied_count(self):
        if self._likelihood is None:
            self._occupied_count = int(self.occupied_mask().sum())
        return self._occupied_count

    def likelihood(self):
        """Champ de vraisemblance : 1 sur un mur, décroît avec la distance au mur."""
        if self._likelihood is None:
            occupied = self.occupied_mask()
            self._occupied_count = int(occupied.sum())
            if self._occupied_count == 0:
                self._likelihood = np.zeros(self.shape, np.float32)
            else:
                background = np.where(occupied, 0, 255).astype(np.uint8)
                dist = cv2.distanceTransform(background, cv2.DIST_L2, 5) * self.resolution
                sigma = self.cfg.likelihood_sigma
                self._likelihood = np.exp(-(dist * dist) / (2.0 * sigma * sigma)).astype(np.float32)
        return self._likelihood

    def to_ros_data(self):
        """Valeurs nav_msgs/OccupancyGrid : -1 inconnu, 0 libre ... 100 occupé."""
        probability = 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))
        data = np.rint(probability * 100.0).astype(np.int8)
        data[~self.observed] = -1
        return data


# ---------------------------------------------------------------------------
# Recalage de scan sur la carte
# ---------------------------------------------------------------------------
@dataclass
class MatchResult:
    pose: np.ndarray
    score: float


def _scores(likelihood, origin, res, points, xs, ys, theta):
    """Somme des vraisemblances pour chaque position (ys, xs) à un cap donné."""
    rotated = rotate(points, theta)
    ix = np.floor((xs[:, None] + rotated[None, :, 0] - origin[0]) / res).astype(np.int64)
    iy = np.floor((ys[:, None] + rotated[None, :, 1] - origin[1]) / res).astype(np.int64)
    h, w = likelihood.shape
    inside = ((iy >= 0) & (iy < h))[:, None, :] & ((ix >= 0) & (ix < w))[None, :, :]
    values = likelihood[np.clip(iy, 0, h - 1)[:, None, :], np.clip(ix, 0, w - 1)[None, :, :]]
    return (values * inside).sum(axis=2)


def match_scan(grid, points, predicted, radius, angle_window, cfg, angle_sigma):
    """Chercher la pose qui aligne le mieux les points du scan avec les murs connus."""
    likelihood = grid.likelihood()
    origin, res = grid.origin, grid.resolution
    n = len(points)
    px, py, pt = predicted

    def search(xs, ys, thetas):
        best = None
        gx, gy = np.meshgrid(xs, ys)
        position_penalty = ((gx - px) ** 2 + (gy - py) ** 2) / cfg.prior_sigma_xy ** 2
        for theta in thetas:
            mean = _scores(likelihood, origin, res, points, xs, ys, theta) / n
            penalty = position_penalty + (wrap(theta - pt) / angle_sigma) ** 2
            total = mean - 0.5 * cfg.prior_weight * penalty
            k = int(np.argmax(total))
            iy, ix = divmod(k, len(xs))
            if best is None or total[iy, ix] > best[0]:
                best = (total[iy, ix], xs[ix], ys[iy], theta, mean[iy, ix])
        return best

    step = max(res, min(0.1, radius / 6.0))
    offsets = np.arange(-radius, radius + 1e-9, step)
    coarse_angles = pt + np.arange(-angle_window, angle_window + 1e-9, math.radians(1.0))
    best = search(px + offsets, py + offsets, coarse_angles)
    fine_offsets = np.arange(-step, step + 1e-9, res / 2.0)
    fine_angles = best[3] + np.arange(-math.radians(1.0), math.radians(1.0) + 1e-9,
                                      math.radians(0.25))
    best = search(best[1] + fine_offsets, best[2] + fine_offsets, fine_angles)
    return MatchResult(np.array([best[1], best[2], wrap(best[3])]), float(best[4]))


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, cfg):
    """Points valides du scan, dans le repère du corps du robot."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    lo = max(range_min, cfg.min_range)
    hi = min(range_max, cfg.max_range) if range_max > 0 else cfg.max_range
    valid = np.isfinite(r) & (r >= lo) & (r <= hi)
    r, a = r[valid], a[valid] + math.radians(cfg.lidar_yaw_deg)
    return np.column_stack((r * np.cos(a) + cfg.lidar_x, r * np.sin(a) + cfg.lidar_y))


# ---------------------------------------------------------------------------
# IMU : rotation autour de la verticale
# ---------------------------------------------------------------------------
class ImuYawTracker:
    """Intégrer la vitesse de rotation autour de la verticale, biais retiré à l'arrêt."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.gravity = None
        self.bias = 0.0
        self.rate = 0.0
        self.last_t = None
        self._accumulated = 0.0

    def update(self, t, acc, gyro, standing):
        acc = np.asarray(acc, float)
        gyro = np.asarray(gyro, float)
        if self.gravity is None or self.last_t is None:
            self.gravity, self.last_t = acc, t
            return
        dt = t - self.last_t
        self.last_t = t
        if dt <= 0.0:
            return
        if dt > 0.5:
            self.gravity = acc
            return
        k = dt / (self.cfg.gravity_time_constant + dt)
        self.gravity = self.gravity + k * (acc - self.gravity)
        norm = float(np.linalg.norm(self.gravity))
        if norm < 1.0:
            return
        raw_rate = float(gyro @ (self.gravity / norm))
        if standing and np.linalg.norm(gyro) < 0.2:
            kb = dt / (self.cfg.gyro_bias_time_constant + dt)
            self.bias += kb * (raw_rate - self.bias)
        self.rate = raw_rate - self.bias
        self._accumulated += self.rate * dt

    def take(self):
        """Rotation accumulée depuis le dernier appel (rad)."""
        value, self._accumulated = self._accumulated, 0.0
        return value


# ---------------------------------------------------------------------------
# GPS : passage latitude/longitude -> repère de la carte
# ---------------------------------------------------------------------------
class GpsAligner:
    """Estimer la rotation et la translation entre le repère GPS (est, nord) et la carte."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.datum = None
        self.rotation = None
        self.translation = None
        self.method = ''
        self.pairs = deque(maxlen=2000)     # (xy carte, xy GPS) quand la pose est fiable
        self.course_offsets = []
        self.new_course = None              # Direction de marche GPS (rad, repère est-nord).
        self._course_start = None

    def to_local(self, lat, lon):
        """Projection locale : est, nord en mètres autour du premier point reçu."""
        if self.datum is None:
            self.datum = (lat, lon)
        lat0, lon0 = self.datum
        east = EARTH_RADIUS_M * math.radians(lon - lon0) * math.cos(math.radians(lat0))
        north = EARTH_RADIUS_M * math.radians(lat - lat0)
        return np.array([east, north])

    def to_map(self, enu):
        return rotate(enu[None, :], self.rotation)[0] + self.translation

    def observe(self, map_xy, enu, pose_variance, heading, walking):
        cfg = self.cfg
        if pose_variance <= cfg.align_max_pose_variance:
            self.pairs.append((map_xy.copy(), enu.copy()))
        # Direction de marche mesurée par le GPS, comparée au cap du robot.
        if walking:
            if self._course_start is None:
                self._course_start = (enu.copy(), [heading])
            else:
                start, headings = self._course_start
                headings.append(heading)
                move = enu - start
                if np.hypot(*move) >= cfg.course_min_distance:
                    course = math.atan2(move[1], move[0])
                    mean_heading = math.atan2(np.mean(np.sin(headings)), np.mean(np.cos(headings)))
                    self.course_offsets.append(wrap(mean_heading - course))
                    self.new_course = course
                    self._course_start = (enu.copy(), [heading])
        else:
            self._course_start = None
        self._estimate(map_xy, enu)

    def _estimate(self, map_xy, enu):
        cfg = self.cfg
        if len(self.pairs) >= 5:
            m = np.array([p[0] for p in self.pairs])
            g = np.array([p[1] for p in self.pairs])
            spread = np.ptp(g, axis=0).max()
            if spread >= cfg.align_min_spread:
                # Meilleure rotation + translation entre les deux nuages (sans échelle).
                mc, gc = m.mean(axis=0), g.mean(axis=0)
                cov = (g - gc).T @ (m - mc)
                angle = math.atan2(cov[0, 1] - cov[1, 0], cov[0, 0] + cov[1, 1])
                self.rotation = angle
                self.translation = mc - rotate(gc[None, :], angle)[0]
                self.method = 'trajectoire'
                return
        if self.course_offsets and self.method != 'trajectoire':
            offsets = np.array(self.course_offsets)
            angle = math.atan2(np.sin(offsets).mean(), np.cos(offsets).mean())
            if self.rotation is None or self.method == 'direction':
                first = self.rotation is None
                self.rotation = angle
                if first or self.translation is None:
                    self.translation = map_xy - rotate(enu[None, :], angle)[0]
                self.method = 'direction'


# ---------------------------------------------------------------------------
# SLAM
# ---------------------------------------------------------------------------
class SlamCore:
    """Combiner IMU, LiDAR et GPS ; chacun peut manquer à tout moment."""

    def __init__(self, cfg=None):
        self.cfg = cfg or SlamConfig()
        cfg = self.cfg
        self.grid = OccupancyGrid(cfg.resolution, cfg.initial_size_m, cfg)
        self.pose = np.zeros(3)                 # x, y (m), cap (rad) dans la carte.
        self.variance = 0.0                     # Incertitude de position (m²).
        self.velocity = np.zeros(2)
        self.yaw_rate = 0.0
        self.walking = None                     # None : aucune commande reçue.
        self.imu = ImuYawTracker(cfg)
        self.gps = GpsAligner(cfg)
        self.last_imu_t = -math.inf
        self.last_scan_t = -math.inf
        self.last_gps_t = -math.inf
        self._last_t = None
        self._match_history = deque()
        self._failed_matches = 0
        self._gps_rejects = 0
        self._last_insert = None
        self.last_match_score = None
        self.last_match_ok = False
        self.path = []                          # (t, x, y, cap)
        self.counters = dict(scans=0, matched=0, rejected=0, inserted=0,
                             gps=0, gps_used=0, gps_rejected=0)

    # ----- état des capteurs -----
    def imu_ok(self, t):
        return t - self.last_imu_t <= self.cfg.imu_timeout

    def lidar_ok(self, t):
        return t - self.last_scan_t <= self.cfg.scan_timeout

    def gps_ok(self, t):
        return t - self.last_gps_t <= self.cfg.gps_timeout

    def status(self, t):
        sensors = {'imu': self.imu_ok(t), 'lidar': self.lidar_ok(t), 'gps': self.gps_ok(t)}
        if sensors['lidar'] and self.last_match_ok:
            mode = 'carte : recalage LiDAR'
        elif sensors['lidar']:
            mode = 'carte : LiDAR présent, recalage impossible'
        elif sensors['gps']:
            mode = 'sans LiDAR : GPS + estimation'
        elif sensors['imu']:
            mode = 'sans LiDAR ni GPS : estimation seule (dérive)'
        else:
            mode = 'aucun capteur : position figée'
        return dict(sensors=sensors, mode=mode, sigma_m=math.sqrt(self.variance),
                    match_score=self.last_match_score,
                    gps_alignment=self.gps.method or 'non alignée', **self.counters)

    # ----- entrées -----
    def on_command(self, command):
        command = command.strip().lower()
        if command == 'start':
            self.walking = True
        elif command in ('stand', 'stop', 'quit'):
            self.walking = False

    def on_imu(self, t, acc, gyro):
        self.last_imu_t = t
        self.imu.update(t, acc, gyro, standing=self.walking is not True)

    def tick(self, t):
        """Faire avancer l'estimation sans nouvelle mesure (appel régulier)."""
        self._predict(t)
        self._record(t)

    def on_scan(self, t, ranges, angle_min, angle_increment, range_min, range_max):
        cfg = self.cfg
        self._predict(t)
        self.last_scan_t = t
        self.counters['scans'] += 1
        points = scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, cfg)
        if len(points) < 10:
            self.last_match_ok = False
            return False

        mapped = self.grid.occupied_count() >= cfg.min_map_cells
        matched = False
        if mapped:
            radius = float(np.clip(3.0 * math.sqrt(self.variance), cfg.search_xy_min, cfg.search_xy_max))
            window = math.radians(cfg.search_angle_deg_imu if self.imu_ok(t) else cfg.search_angle_deg_no_imu)
            sample = points[np.linspace(0, len(points) - 1, min(len(points), cfg.match_points)).astype(int)]
            result = match_scan(self.grid, sample, self.pose.copy(), radius, window, cfg,
                                angle_sigma=max(window, math.radians(1.0)))
            self.last_match_score = result.score
            if result.score >= cfg.min_match_score:
                matched = True
                self.pose = result.pose
                self.variance = cfg.match_variance
                self._failed_matches = 0
                self._update_velocity(t)
                self.counters['matched'] += 1
            else:
                self._failed_matches += 1
                self.counters['rejected'] += 1
        self.last_match_ok = matched

        # Carte : seulement depuis une pose fiable, sauf au démarrage ou après de
        # longs échecs (zone nouvelle) où la pose prédite est le meilleur choix.
        lost_too_long = self._failed_matches >= cfg.max_failed_matches
        if (matched or not mapped or lost_too_long) and self._should_insert(t):
            world = rotate(points, self.pose[2]) + self.pose[:2]
            sensor = self.pose[:2] + rotate(np.array([[cfg.lidar_x, cfg.lidar_y]]), self.pose[2])[0]
            self.grid.insert_scan(sensor, world)
            self._last_insert = (t, self.pose.copy())
            self.counters['inserted'] += 1
            if lost_too_long:
                self._failed_matches = 0
        self._record(t)
        return matched

    def on_gps(self, t, lat, lon, fix_ok=True, sigma=None):
        cfg = self.cfg
        if not fix_ok or not (math.isfinite(lat) and math.isfinite(lon)):
            return False
        self._predict(t)
        self.last_gps_t = t
        self.counters['gps'] += 1
        enu = self.gps.to_local(lat, lon)
        walking = self.walking is True
        self.gps.observe(self.pose[:2], enu, self.variance, self.pose[2], walking)

        # Sans LiDAR ni IMU, le cap vient de la direction de marche mesurée par le GPS.
        course, self.gps.new_course = self.gps.new_course, None
        if (course is not None and walking and not self.imu_ok(t) and not self.lidar_ok(t)
                and self.gps.rotation is not None):
            self.pose[2] = wrap(course + self.gps.rotation)
        used = False
        if self.gps.rotation is not None:
            measured = self.gps.to_map(enu)
            r = (sigma if sigma and sigma > 0 else cfg.gps_sigma) ** 2
            s = self.variance + r
            innovation = measured - self.pose[:2]
            if np.hypot(*innovation) <= cfg.gps_gate_sigma * math.sqrt(s) or \
                    self._gps_rejects + 1 >= cfg.gps_force_after:
                gain = self.variance / s
                self.pose[:2] += gain * innovation
                self.variance *= (1.0 - gain)
                self._gps_rejects = 0
                self.counters['gps_used'] += 1
                used = True
            else:
                self._gps_rejects += 1
                self.counters['gps_rejected'] += 1
        self._record(t)
        return used

    # ----- interne -----
    def _predict(self, t):
        cfg = self.cfg
        if self._last_t is None:
            self._last_t = t
            return
        dt = t - self._last_t
        if dt <= 0.0:
            return
        self._last_t = t
        if self.imu_ok(t):
            dtheta = self.imu.take()
        else:
            self.imu.take()
            dtheta = self.yaw_rate * dt if self.lidar_ok(t) else 0.0
        theta = wrap(self.pose[2] + dtheta)
        if self.walking is False:
            velocity = np.zeros(2)
        elif self.lidar_ok(t) and self._match_history:
            velocity = self.velocity
        elif self.walking:
            velocity = cfg.walk_speed * np.array([math.cos(theta), math.sin(theta)])
        else:
            velocity = np.zeros(2)
        self.pose[:2] += velocity * dt
        self.pose[2] = theta
        rate = cfg.walking_variance_rate if self.walking is not False else cfg.standing_variance_rate
        self.variance += rate * dt

    def _update_velocity(self, t):
        history = self._match_history
        history.append((t, self.pose.copy()))
        while history and t - history[0][0] > self.cfg.velocity_window:
            history.popleft()
        if len(history) >= 2:
            t0, p0 = history[0]
            span = t - t0
            if span > 0.2:
                self.velocity = (self.pose[:2] - p0[:2]) / span
                self.yaw_rate = wrap(self.pose[2] - p0[2]) / span

    def _should_insert(self, t):
        cfg = self.cfg
        if self._last_insert is None:
            return True
        t0, p0 = self._last_insert
        moved = np.hypot(*(self.pose[:2] - p0[:2])) >= cfg.insert_min_distance
        turned = abs(wrap(self.pose[2] - p0[2])) >= math.radians(cfg.insert_min_angle_deg)
        return moved or turned or (t - t0) >= cfg.insert_static_period

    def _record(self, t):
        x, y, theta = self.pose
        if self.path:
            _, px, py, pt = self.path[-1]
            if math.hypot(x - px, y - py) < self.cfg.path_min_distance and \
                    abs(wrap(theta - pt)) < math.radians(5.0):
                return
        self.path.append((t, float(x), float(y), float(theta)))
        if len(self.path) > self.cfg.max_path_points:
            del self.path[: len(self.path) - self.cfg.max_path_points]


# ---------------------------------------------------------------------------
# Enregistrement et affichage
# ---------------------------------------------------------------------------
def map_image(grid, path, pose, min_size=400):
    """Image BGR : carte (gris inconnu, blanc libre, noir occupé) + trajectoire.

    Rouge : trajectoire ; vert : départ ; bleu : robot et son cap. Le haut de
    l'image correspond aux y croissants. L'image est recadrée sur la zone vue.
    """
    data = grid.to_ros_data()
    pixels = np.full(data.shape, 205, np.uint8)
    pixels[(data >= 0) & (data <= 25)] = 254
    pixels[data >= 65] = 0
    rows, cols = np.nonzero(grid.observed)
    xy_points = [p[1:3] for p in path] + [tuple(pose[:2])]
    pr = [(grid.cells_of(np.array(p))) for p in xy_points]
    all_cols = list(cols) + [int(c[0]) for c in pr]
    all_rows = list(rows) + [int(c[1]) for c in pr]
    margin = int(1.0 / grid.resolution)
    h, w = data.shape
    c0, c1 = max(min(all_cols) - margin, 0), min(max(all_cols) + margin, w - 1)
    r0, r1 = max(min(all_rows) - margin, 0), min(max(all_rows) + margin, h - 1)
    crop = pixels[r0:r1 + 1, c0:c1 + 1]
    scale = max(1, int(math.ceil(min_size / max(crop.shape))))
    image = cv2.cvtColor(np.flipud(crop), cv2.COLOR_GRAY2BGR)
    image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    height = image.shape[0]

    def to_px(cell):
        return (int((cell[0] - c0 + 0.5) * scale), int(height - (cell[1] - r0 + 0.5) * scale))

    if len(pr) > 1:
        track = np.array([to_px(c) for c in pr[:-1]], np.int32)
        if len(track) > 1:
            cv2.polylines(image, [track], False, (0, 0, 255), max(1, scale // 2), cv2.LINE_AA)
        cv2.circle(image, tuple(track[0]), 3 + scale, (0, 170, 0), -1)
    robot = to_px(pr[-1])
    tip = (int(robot[0] + 12 * math.cos(pose[2])), int(robot[1] - 12 * math.sin(pose[2])))
    cv2.circle(image, robot, 3 + scale, (255, 0, 0), -1)
    cv2.arrowedLine(image, robot, tip, (255, 0, 0), 2, tipLength=0.4)
    bar = int(round(1.0 / grid.resolution * scale))  # 1 m
    cv2.line(image, (10, height - 12), (10 + bar, height - 12), (0, 0, 0), 2)
    cv2.putText(image, '1 m', (12 + bar, height - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    return image


def grid_to_pgm(grid, occupied=65, free=25):
    """Carte au format PGM de nav2 map_saver (noir occupé, blanc libre, gris inconnu)."""
    data = grid.to_ros_data()
    pixels = np.full(data.shape, 205, np.uint8)
    pixels[(data >= 0) & (data <= free)] = 254
    pixels[data >= occupied] = 0
    h, w = pixels.shape
    return f'P5\n{w} {h}\n255\n'.encode('ascii') + np.flipud(pixels).tobytes()


def grid_yaml(image_name, grid):
    return (f'image: {image_name}\nmode: trinary\nresolution: {grid.resolution}\n'
            f'origin: [{grid.origin[0]}, {grid.origin[1]}, 0.0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
