"""Logique de la télécommande, sans ROS ni accès au terminal."""

LEVELS = 7
FORWARD = tuple(f'f{i}' for i in range(1, LEVELS + 1))
REVERSE = tuple(f'r{i}' for i in range(1, LEVELS + 1))
REMOTE = FORWARD + REVERSE


class Steps:
    def __init__(self, repeat_gap_s, idle_s, limit=LEVELS):
        self.limit = limit
        self.repeat_gap_s = repeat_gap_s
        self.idle_s = idle_s
        self.level = 0
        self.last_key = 0
        self.last_seen = -float('inf')
        self.last_action = self.last_seen

    def halt(self, now):
        self.level = 0
        self.last_action = now
        return 'stand'

    def press(self, delta, now):
        repeated = delta == self.last_key and now - self.last_seen < self.repeat_gap_s
        self.last_seen, self.last_key = now, delta
        # Ignore la répétition du terminal, notamment au passage par zéro.
        if repeated or (not self.level and now - self.last_action < self.repeat_gap_s):
            return None
        self.last_action = now
        level = max(-self.limit, min(self.limit, self.level + delta))
        if level == self.level:
            return None
        self.level = level
        if not level:
            return 'stand'
        return (FORWARD if level > 0 else REVERSE)[abs(level) - 1]

    def expired(self, now):
        return self.level != 0 and now - self.last_action >= self.idle_s
