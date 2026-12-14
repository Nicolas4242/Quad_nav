"""Trouver l'obstacle le plus proche dans un relevé LiDAR, sans dépendance à ROS."""

import math


def wrap_angle(angle):
    """Ramener un angle (rad) dans [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def closest_in_sector(ranges, angle_min, angle_increment, range_min, range_max,
                      forward_angle, half_width, min_valid_range):
    """Renvoyer (distance, angle) du point valide le plus proche du secteur, ou None.

    Le secteur est centré sur forward_angle, de demi-largeur half_width (rad).
    Les points non finis, hors de la plage du capteur ou plus proches que
    min_valid_range (le robot lui-même) sont ignorés.
    """
    lower = max(range_min, min_valid_range)
    best = None
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or distance < lower or distance > range_max:
            continue
        angle = angle_min + index * angle_increment
        if abs(wrap_angle(angle - forward_angle)) > half_width:
            continue
        if best is None or distance < best[0]:
            best = (distance, angle)
    return best


class ObstacleGuard:
    """Décider l'arrêt après plusieurs relevés consécutifs trop proches."""

    def __init__(self, stop_distance, consecutive_scans=2):
        self.stop_distance = stop_distance
        self.consecutive_scans = max(1, int(consecutive_scans))
        self._count = 0

    def reset(self):
        """Ne pas cumuler les obstacles de deux secteurs différents."""
        self._count = 0

    def update(self, distance, walking):
        """Renvoyer True s'il faut envoyer 'stand' maintenant."""
        if distance is not None and distance < self.stop_distance:
            self._count += 1
        else:
            self._count = 0
        if walking and self._count >= self.consecutive_scans:
            self._count = 0
            return True
        return False
