"""Détecter chute, choc, déviation et blocage à partir des mesures IMU.

Ce module n'utilise pas ROS : la logique se teste sur n'importe quel ordinateur
avec des mesures simulées (voir test/test_imu_logic.py).

Unités, comme sur /imu/data publié par serial_bridge : accélérations en m/s²
gravité incluse, vitesses angulaires en rad/s. Au repos, l'accéléromètre
mesure environ +9.81 m/s² sur l'axe tourné vers le haut.
"""

from collections import deque
from dataclasses import dataclass
import math

_AXES = {'x': 0, 'y': 1, 'z': 2}


def axis_vector(name):
    """Convertir '+z', '-x' ou 'y' en vecteur unitaire."""
    text = name.strip().lower()
    sign = -1.0 if text.startswith('-') else 1.0
    letter = text.lstrip('+-')
    if letter not in _AXES:
        raise ValueError(f'Axe inconnu : {name!r} (attendu x, y, z, -x, ...).')
    vector = [0.0, 0.0, 0.0]
    vector[_AXES[letter]] = sign
    return tuple(vector)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a):
    return math.sqrt(_dot(a, a))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


@dataclass
class ImuThresholds:
    """Réglages de la détection ; chaque champ devient un paramètre ROS."""

    # Montage de l'IMU : axe tourné vers le haut et axe vers l'avant du robot.
    up_axis: str = '+z'
    forward_axis: str = '+x'
    # Constante de temps du filtre qui extrait la gravité (s).
    gravity_time_constant: float = 0.5
    # Chute : inclinaison > fall_tilt_deg pendant fall_duration (s).
    fall_tilt_deg: float = 60.0
    fall_duration: float = 0.5
    # Relevé : inclinaison < recover_tilt_deg pendant recover_duration (s).
    recover_tilt_deg: float = 30.0
    recover_duration: float = 1.0
    # Choc : accélération hors gravité > impact_threshold (m/s²).
    impact_threshold: float = 20.0
    impact_cooldown: float = 1.0
    # Ignorer la composante verticale : les pattes frappent le sol à chaque pas.
    impact_ignore_vertical: bool = True
    # Déviation : rotation cumulée autour de la verticale pendant la marche (°).
    drift_threshold_deg: float = 15.0
    # Estimation du biais du gyroscope quand le robot est immobile (s).
    gyro_bias_time_constant: float = 5.0
    # Blocage : RMS de l'accélération avant < seuil (m/s²) sur stuck_window (s),
    # vérifié seulement après stuck_grace (s) de marche.
    stuck_rms_threshold: float = 0.3
    stuck_window: float = 3.0
    stuck_grace: float = 2.0
    max_gap_s: float = 0.5
    still_gyro_rad_s: float = 0.2
    min_gravity: float = 1.0
    drift_reset_ratio: float = 0.5
    stuck_min_coverage: float = 0.8
    stuck_reset_ratio: float = 2.0


@dataclass
class ImuEvent:
    """Événement détecté : FALL, RECOVERED, IMPACT, DRIFT_LEFT, DRIFT_RIGHT, STUCK."""

    kind: str
    detail: str = ''

    def to_text(self):
        return f'{self.kind},{self.detail}' if self.detail else self.kind


class ImuEventDetector:
    """Traiter les mesures une à une et signaler les nouveaux événements."""

    def __init__(self, thresholds=None):
        self.cfg = thresholds or ImuThresholds()
        self._up = axis_vector(self.cfg.up_axis)
        self._forward = axis_vector(self.cfg.forward_axis)
        if abs(_dot(self._up, self._forward)) > 0.5:
            raise ValueError('up_axis et forward_axis doivent être deux axes différents.')
        self._left = _cross(self._up, self._forward)
        self.walking = False
        self.fallen = False
        self.gravity = None
        self.tilt_deg = 0.0
        self.gyro_bias = 0.0
        self.heading_deg = 0.0
        self._last_t = None
        self._tilt_since = None
        self._recover_since = None
        self._last_impact_t = -math.inf
        self._drift_side = 0
        self._walk_start_t = None
        self._forward_window = deque()
        self._stuck_reported = False

    def set_walking(self, walking):
        """Indiquer si la dernière commande fait marcher le robot."""
        walking = bool(walking)
        if walking and not self.walking:
            # Nouvelle marche : cap et fenêtre de blocage repartent de zéro.
            self.heading_deg = 0.0
            self._drift_side = 0
            self._forward_window.clear()
            self._stuck_reported = False
            self._walk_start_t = None
        self.walking = walking

    def update(self, t, acc, gyro):
        """Traiter une mesure (temps en s) ; renvoyer les nouveaux événements."""
        cfg = self.cfg
        acc = tuple(float(v) for v in acc)
        gyro = tuple(float(v) for v in gyro)
        if self._last_t is None:
            self._last_t = t
            self.gravity = acc
            return []
        dt = t - self._last_t
        self._last_t = t
        if dt <= 0.0:
            return []
        if dt > self.cfg.max_gap_s:
            self.gravity = acc
            self._forward_window.clear()
            return []

        # Gravité = moyenne lente de l'accélération ; le reste est le mouvement.
        k = dt / (cfg.gravity_time_constant + dt)
        self.gravity = tuple(g + k * (a - g) for g, a in zip(self.gravity, acc))
        g_norm = _norm(self.gravity)
        if g_norm < cfg.min_gravity:
            return []  # Chute libre ou mesures nulles : verticale inconnue.
        g_unit = tuple(g / g_norm for g in self.gravity)
        cos_tilt = max(-1.0, min(1.0, _dot(g_unit, self._up)))
        self.tilt_deg = math.degrees(math.acos(cos_tilt))

        events = self._check_fall(t)
        linear = tuple(a - g for a, g in zip(acc, self.gravity))
        events += self._check_impact(t, linear)

        # Rotation autour de la verticale réelle (positif = vers la gauche).
        yaw_rate = _dot(gyro, g_unit)
        if not self.walking:
            if _norm(gyro) < cfg.still_gyro_rad_s:
                kb = dt / (cfg.gyro_bias_time_constant + dt)
                self.gyro_bias += kb * (yaw_rate - self.gyro_bias)
        elif not self.fallen:
            if self._walk_start_t is None:
                self._walk_start_t = t
            self.heading_deg += math.degrees((yaw_rate - self.gyro_bias) * dt)
            events += self._check_drift()
            events += self._check_stuck(t, _dot(linear, self._forward))
        return events

    def _check_fall(self, t):
        cfg = self.cfg
        if not self.fallen:
            if self.tilt_deg > cfg.fall_tilt_deg:
                if self._tilt_since is None:
                    self._tilt_since = t
                if t - self._tilt_since >= cfg.fall_duration:
                    self.fallen = True
                    self._recover_since = None
                    return [ImuEvent('FALL', f'inclinaison={self.tilt_deg:.0f}deg')]
            else:
                self._tilt_since = None
        else:
            if self.tilt_deg < cfg.recover_tilt_deg:
                if self._recover_since is None:
                    self._recover_since = t
                if t - self._recover_since >= cfg.recover_duration:
                    self.fallen = False
                    self._tilt_since = None
                    return [ImuEvent('RECOVERED', f'inclinaison={self.tilt_deg:.0f}deg')]
            else:
                self._recover_since = None
        return []

    def _check_impact(self, t, linear):
        cfg = self.cfg
        if cfg.impact_ignore_vertical:
            vertical = _dot(linear, self._up)
            linear = tuple(c - vertical * u for c, u in zip(linear, self._up))
        magnitude = _norm(linear)
        if magnitude < cfg.impact_threshold or t - self._last_impact_t < cfg.impact_cooldown:
            return []
        self._last_impact_t = t
        return [ImuEvent('IMPACT', f'acc={magnitude:.1f}m/s2,poussee={self._direction(linear)}')]

    def _direction(self, vector):
        """Direction dominante dans laquelle le corps a été poussé."""
        components = {
            'avant': _dot(vector, self._forward),
            'gauche': _dot(vector, self._left),
            'haut': _dot(vector, self._up),
        }
        opposite = {'avant': 'arriere', 'gauche': 'droite', 'haut': 'bas'}
        name, value = max(components.items(), key=lambda item: abs(item[1]))
        return name if value >= 0.0 else opposite[name]

    def _check_drift(self):
        threshold = self.cfg.drift_threshold_deg
        if abs(self.heading_deg) < threshold * self.cfg.drift_reset_ratio:
            self._drift_side = 0  # Revenu près du cap initial : nouvelle alerte possible.
            return []
        side = 0
        if self.heading_deg >= threshold:
            side = 1
        elif self.heading_deg <= -threshold:
            side = -1
        if side == 0 or side == self._drift_side:
            return []
        self._drift_side = side
        kind = 'DRIFT_LEFT' if side > 0 else 'DRIFT_RIGHT'
        return [ImuEvent(kind, f'cap={self.heading_deg:+.1f}deg')]

    def _check_stuck(self, t, forward_acc):
        cfg = self.cfg
        window = self._forward_window
        window.append((t, forward_acc))
        while window and window[0][0] < t - cfg.stuck_window:
            window.popleft()
        if t - self._walk_start_t < cfg.stuck_grace + cfg.stuck_window:
            return []
        if window[-1][0] - window[0][0] < cfg.stuck_min_coverage * cfg.stuck_window:
            return []  # Fenêtre incomplète (mesures manquantes).
        rms = math.sqrt(sum(a * a for _, a in window) / len(window))
        if rms < cfg.stuck_rms_threshold and not self._stuck_reported:
            self._stuck_reported = True
            return [ImuEvent('STUCK', f'rms_acc_avant={rms:.2f}m/s2')]
        if rms >= cfg.stuck_reset_ratio * cfg.stuck_rms_threshold:
            self._stuck_reported = False  # Le robot avance de nouveau.
        return []
