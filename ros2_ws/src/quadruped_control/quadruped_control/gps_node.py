"""Publier la position du module GNSS DFRobot DFR1103 sur le topic fix (NavSatFix).

Le fichier contient deux parties :
1. la lecture du module par I2C, sans ROS (classe Dfr1103) ;
2. le nœud ROS qui interroge le module et publie sensor_msgs/NavSatFix (GpsNode).

Le module ne transmet pas de trames NMEA en continu : son microcontrôleur range
les dernières valeurs dans des registres que l'on lit à la demande. La carte des
registres et leur format proviennent de la bibliothèque officielle DFRobot
(https://github.com/DFRobot/DFRobot_GNSSAndRTC, licence MIT, version 1.0.0).

Différences volontaires avec la bibliothèque officielle :
- chaque lecture I2C est vérifiée ; un échec lève Dfr1103Error au lieu de
  renvoyer silencieusement des zéros (position 0°, 0° prise pour une vraie
  position) ;
- les coordonnées hors limites (latitude > 90°, longitude > 180°) sont rejetées ;
- la latitude et la longitude sont signées selon N/S/E/W (convention ROS) ;
- la vitesse est convertie de nœuds en m/s ;
- aucune modification de la configuration globale des journaux Python.

Le nœud interroge le module à intervalle fixe (1 Hz par défaut). Sans position
valide, il publie quand même un message avec le statut NO_FIX et des coordonnées
NaN. En cas d'erreur I2C, rien n'est publié et la connexion est retentée au cycle
suivant.
"""

from dataclasses import dataclass
from datetime import datetime, timezone
import math
import sys
import time
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

# ======================================================================
# 1. Lecture du module DFR1103 par I2C (sans ROS)
# ======================================================================

DEFAULT_I2C_ADDRESS = 0x66

# Registres du module (bibliothèque DFRobot, src/L76K).
REG_YEAR_H = 0
REG_HOUR = 4
REG_LAT_1 = 7
REG_LON_1 = 13
REG_USE_STAR = 19
REG_ALT_H = 20
REG_SOG_H = 23
REG_COG_H = 26
REG_GNSS_MODE = 34
REG_SLEEP_MODE = 35

ENABLE_POWER = 0

# Combinaisons de constellations acceptées par le module (masque de bits).
GNSS_GPS = 1
GNSS_BEIDOU = 2
GNSS_GLONASS = 4
GNSS_ALL = GNSS_GPS | GNSS_BEIDOU | GNSS_GLONASS

# Pauses reprises de la bibliothèque officielle : 50 ms après chaque écriture,
# puis 50 ms supplémentaires après les commandes d'alimentation et de mode.
WRITE_DELAY_S = 0.05
COMMAND_DELAY_S = 0.05

KNOT_TO_MPS = 1852.0 / 3600.0

LATITUDE_HEMISPHERES = {'N': 1.0, 'S': -1.0}
LONGITUDE_HEMISPHERES = {'E': 1.0, 'W': -1.0}
LATITUDE_LIMIT_DEG = 90.0
LONGITUDE_LIMIT_DEG = 180.0

# Les décimales des minutes sont codées sur 5 chiffres (0 à 99 999).
MINUTES_FRACTION_MAX = 99999


class Dfr1103Error(Exception):
    """Échec de communication avec le module ou réponse inexploitable."""


@dataclass
class GnssReading:
    """Une lecture complète du module, déjà convertie en unités SI."""

    has_fix: bool
    satellites: int
    latitude_deg: Optional[float]
    longitude_deg: Optional[float]
    altitude_m: float
    speed_mps: float
    course_deg: Optional[float]
    utc: Optional[datetime]


def decode_coordinate(raw, hemispheres, limit_deg):
    """Convertir 6 octets (DD, MM, MMMMM sur 3 octets, lettre) en degrés signés.

    Le module donne des degrés et des minutes : valeur = DD + (MM.MMMMM) / 60.
    Renvoie None si la lettre d'hémisphère n'est pas valide (cas du module
    sans position) ou si la valeur est impossible.
    """
    fraction = (raw[2] << 16) | (raw[3] << 8) | raw[4]
    sign = hemispheres.get(chr(raw[5]))
    if sign is None or raw[1] >= 60 or fraction > MINUTES_FRACTION_MAX:
        return None
    value = raw[0] + (raw[1] + fraction / 100000.0) / 60.0
    if value > limit_deg:
        return None
    return sign * value


def decode_unsigned(raw):
    """Convertir 3 octets (partie entière sur 15 bits, centièmes), sans signe.

    Même calcul que la bibliothèque officielle : le bit 7 est ignoré.
    Utilisé pour la vitesse et le cap, qui ne sont jamais négatifs.
    """
    return ((raw[0] & 0x7F) << 8 | raw[1]) + raw[2] / 100.0


def decode_signed(raw):
    """Comme decode_unsigned, avec le bit 7 interprété comme un signe.

    Hypothèse pour l'altitude : la bibliothèque teste ce bit mais calcule la
    même valeur dans les deux cas. À confirmer sur le module.
    """
    value = decode_unsigned(raw)
    return -value if raw[0] & 0x80 else value


def decode_utc(date_raw, time_raw):
    """Construire la date UTC ; None si le module n'a pas encore l'heure."""
    try:
        return datetime(
            (date_raw[0] << 8) | date_raw[1], date_raw[2], date_raw[3],
            time_raw[0], time_raw[1], time_raw[2], tzinfo=timezone.utc)
    except ValueError:
        return None


def validate_gnss_mode(gnss_mode):
    """Vérifier une combinaison de constellations (1 à 7)."""
    # bool est un sous-type de int en Python : True serait pris pour 1 (GPS seul).
    if (isinstance(gnss_mode, bool) or not isinstance(gnss_mode, int)
            or not 1 <= gnss_mode <= GNSS_ALL):
        raise ValueError(f'gnss_mode doit être un entier entre 1 et {GNSS_ALL}')


class Dfr1103:
    """Accès au module par I2C. `bus` offre l'interface de smbus.SMBus."""

    def __init__(self, bus, address=DEFAULT_I2C_ADDRESS, sleep=time.sleep):
        self._bus = bus
        self._address = address
        self._sleep = sleep

    def probe(self):
        """Vérifier qu'un périphérique répond à l'adresse configurée."""
        try:
            self._bus.read_byte(self._address)
        except OSError as error:
            raise Dfr1103Error(
                f'aucune réponse à l\'adresse I2C 0x{self._address:02X}: {error}'
            ) from error

    def start(self, gnss_mode=GNSS_ALL):
        """Vérifier la présence, alimenter la puce GNSS et choisir les constellations."""
        validate_gnss_mode(gnss_mode)
        self.probe()
        self._command(REG_SLEEP_MODE, ENABLE_POWER)
        self._command(REG_GNSS_MODE, gnss_mode)

    def read_gnss_mode(self):
        """Lire les constellations configurées (masque GNSS_*)."""
        return self._read(REG_GNSS_MODE, 1)[0]

    def read(self):
        """Lire toutes les grandeurs utiles ; lève Dfr1103Error en cas d'échec.

        Les registres sont lus un par un : une lecture peut chevaucher une mise
        à jour du module (limite connue, à examiner sur le matériel).
        """
        date_raw = self._read(REG_YEAR_H, 4)
        time_raw = self._read(REG_HOUR, 3)
        latitude = decode_coordinate(
            self._read(REG_LAT_1, 6), LATITUDE_HEMISPHERES, LATITUDE_LIMIT_DEG)
        longitude = decode_coordinate(
            self._read(REG_LON_1, 6), LONGITUDE_HEMISPHERES, LONGITUDE_LIMIT_DEG)
        satellites = self._read(REG_USE_STAR, 1)[0]
        altitude = decode_signed(self._read(REG_ALT_H, 3))
        speed_knots = decode_unsigned(self._read(REG_SOG_H, 3))
        course = decode_unsigned(self._read(REG_COG_H, 3))

        # Les registres lus ne donnent pas d'indicateur de qualité du fix : la
        # position est jugée valide si des satellites sont utilisés et si les
        # deux coordonnées sont lisibles et dans leurs limites.
        has_fix = satellites > 0 and latitude is not None and longitude is not None
        return GnssReading(
            has_fix=has_fix,
            satellites=satellites,
            latitude_deg=latitude if has_fix else None,
            longitude_deg=longitude if has_fix else None,
            altitude_m=altitude,
            speed_mps=speed_knots * KNOT_TO_MPS,
            course_deg=course if course < 360.0 else None,
            utc=decode_utc(date_raw, time_raw),
        )

    def _read(self, register, size):
        """Lire `size` registres consécutifs, octet par octet comme la bibliothèque."""
        try:
            return [
                self._bus.read_byte_data(self._address, register + offset) & 0xFF
                for offset in range(size)
            ]
        except OSError as error:
            raise Dfr1103Error(
                f'lecture I2C du registre {register} impossible: {error}') from error

    def _command(self, register, value):
        """Écrire une commande d'un octet puis attendre comme la bibliothèque (100 ms)."""
        self._write(register, [value])
        self._sleep(COMMAND_DELAY_S)

    def _write(self, register, values):
        try:
            self._bus.write_i2c_block_data(self._address, register, list(values))
        except OSError as error:
            raise Dfr1103Error(
                f'écriture I2C du registre {register} impossible: {error}') from error
        self._sleep(WRITE_DELAY_S)


# ======================================================================
# 2. Nœud ROS
# ======================================================================

# Valeurs fixées par la définition des messages sensor_msgs/NavSatStatus et NavSatFix.
STATUS_NO_FIX = -1
STATUS_FIX = 0
# `service` doit indiquer les constellations réellement utilisées. Les registres
# lus ne le disent pas (seule la configuration demandée est connue) : 0 = inconnu.
SERVICE_UNKNOWN = 0
COVARIANCE_TYPE_UNKNOWN = 0

# Délai minimal entre deux avertissements identiques dans le journal.
WARN_PERIOD_S = 10.0

# Fréquences d'interrogation acceptées. Le module se met à jour environ une fois
# par seconde ; ces bornes écartent aussi les périodes que le timer ROS ne peut
# pas représenter (trop courtes ou trop longues).
MIN_RATE_HZ = 0.01
MAX_RATE_HZ = 50.0
DEFAULT_RATE_HZ = 1.0


def fill_navsatfix(msg, reading, stamp, frame_id):
    """Remplir un message NavSatFix à partir d'une lecture du module."""
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.status.service = SERVICE_UNKNOWN
    if reading.has_fix:
        msg.status.status = STATUS_FIX
        msg.latitude = reading.latitude_deg
        msg.longitude = reading.longitude_deg
    else:
        msg.status.status = STATUS_NO_FIX
        msg.latitude = math.nan
        msg.longitude = math.nan
    # ROS attend une hauteur au-dessus de l'ellipsoïde WGS 84. Le module donne
    # probablement une altitude au-dessus du niveau de la mer (non documenté) :
    # l'altitude est donc déclarée indisponible (NaN), comme le permet le message.
    msg.altitude = math.nan
    # Les registres lus ne donnent ni HDOP ni précision : covariance inconnue.
    msg.position_covariance = [0.0] * 9
    msg.position_covariance_type = COVARIANCE_TYPE_UNKNOWN
    return msg


def open_i2c_bus(bus_number):
    """Ouvrir le bus I2C du Raspberry Pi (import tardif pour les tests sur PC)."""
    import smbus
    return smbus.SMBus(bus_number)


class GpsNode(Node):
    """Interroger le DFR1103 et publier sensor_msgs/NavSatFix."""

    def __init__(self, bus_factory=open_i2c_bus):
        super().__init__('gps_node')
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', DEFAULT_I2C_ADDRESS)
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('publish_rate_hz', DEFAULT_RATE_HZ)
        self.declare_parameter('gnss_mode', GNSS_ALL)

        self._bus_number = self.get_parameter('i2c_bus').value
        self._address = self.get_parameter('i2c_address').value
        self._frame_id = self.get_parameter('frame_id').value
        self._gnss_mode = self.get_parameter('gnss_mode').value
        try:
            validate_gnss_mode(self._gnss_mode)
        except ValueError as error:
            # Erreur de configuration permanente : signalée avant toute lecture.
            self.get_logger().error(f'Paramètre invalide : {error}')
            raise

        rate = float(self.get_parameter('publish_rate_hz').value)
        # La comparaison est fausse pour NaN, donc NaN est aussi rejeté.
        if not MIN_RATE_HZ <= rate <= MAX_RATE_HZ:
            self.get_logger().warning(
                f'publish_rate_hz={rate} hors de [{MIN_RATE_HZ}, {MAX_RATE_HZ}] Hz, '
                f'utilisation de {DEFAULT_RATE_HZ} Hz')
            rate = DEFAULT_RATE_HZ

        self._bus_factory = bus_factory
        self._bus = None
        self._reader = None
        self._had_fix = None

        self.publisher = self.create_publisher(NavSatFix, 'fix', 10)
        self.timer = self.create_timer(1.0 / rate, self.poll)
        self.get_logger().info(
            f'GPS DFR1103 : bus I2C {self._bus_number}, adresse 0x{self._address:02X}, '
            f'{rate:g} Hz, publication sur fix.')

    def poll(self):
        """Lire le module une fois et publier le résultat."""
        if self._reader is None and not self._connect():
            return
        try:
            reading = self._reader.read()
        except Dfr1103Error as error:
            self.get_logger().warning(
                f'Lecture GPS impossible, nouvelle tentative : {error}',
                throttle_duration_sec=WARN_PERIOD_S)
            self._disconnect()
            return

        self._log_fix_change(reading)
        msg = fill_navsatfix(
            NavSatFix(), reading, self.get_clock().now().to_msg(), self._frame_id)
        self.publisher.publish(msg)

    def close(self):
        """Libérer le bus I2C."""
        self._disconnect()

    def _connect(self):
        try:
            self._bus = self._bus_factory(self._bus_number)
            reader = Dfr1103(self._bus, self._address)
            reader.start(self._gnss_mode)
        except (OSError, Dfr1103Error) as error:
            self.get_logger().warning(
                f'Module GPS non disponible : {error}',
                throttle_duration_sec=WARN_PERIOD_S)
            self._disconnect()
            return False
        self._reader = reader
        self.get_logger().info('Module GPS détecté ; attente du fix (dehors, ~30 s à froid).')
        return True

    def _disconnect(self):
        self._reader = None
        # Après reconnexion, le premier fix sera de nouveau signalé.
        self._had_fix = None
        if self._bus is not None:
            try:
                self._bus.close()
            except OSError:
                pass
            self._bus = None

    def _log_fix_change(self, reading):
        if reading.has_fix == self._had_fix:
            return
        if reading.has_fix:
            self.get_logger().info(
                f'Fix GPS obtenu ({reading.satellites} satellites).')
        elif self._had_fix:
            self.get_logger().warning('Fix GPS perdu.')
        self._had_fix = reading.has_fix


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        try:
            node = GpsNode()
        except ValueError:
            # Paramètre invalide, déjà signalé dans le journal par le nœud.
            return 1
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
