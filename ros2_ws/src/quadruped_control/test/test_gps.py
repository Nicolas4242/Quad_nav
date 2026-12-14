"""Vérifier gps_node (lecture du DFR1103 et nœud ROS) sans matériel ni ROS installé."""

import importlib
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))


# ------------------------------------------------------- faux ROS (chargement)

PARAMETER_OVERRIDES = {}


class FakeNode:
    """Fournir uniquement l'API ROS nécessaire aux tests de logique."""

    def __init__(self, name):
        self.name = name
        self.parameters = {}
        self.logger = Mock()
        self.timer_period = None
        self.timer_callback = None

    def declare_parameter(self, name, value):
        self.parameters[name] = PARAMETER_OVERRIDES.get(name, value)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def create_publisher(self, message_type, topic, depth):
        return Mock(topic=topic)

    def create_timer(self, period, callback):
        self.timer_period = period
        self.timer_callback = callback
        return Mock()

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 'stamp'))

    def destroy_node(self):
        pass


class FakeNavSatFix:
    """Message dont seuls les champs de NavSatFix peuvent être modifiés."""

    __slots__ = ('header', 'status', 'latitude', 'longitude', 'altitude',
                 'position_covariance', 'position_covariance_type')

    def __init__(self):
        self.header = SimpleNamespace(stamp=None, frame_id='')
        self.status = SimpleNamespace(status=None, service=None)
        self.latitude = None
        self.longitude = None
        self.altitude = None
        self.position_covariance = None
        self.position_covariance_type = None


def load_gps_node():
    """Importer le nœud avec un faux ROS, sans le laisser dans sys.modules."""
    modules = {
        'rclpy': SimpleNamespace(ok=Mock(return_value=True)),
        'rclpy.node': SimpleNamespace(Node=FakeNode),
        'rclpy.executors': SimpleNamespace(ExternalShutdownException=RuntimeError),
        'sensor_msgs': SimpleNamespace(),
        'sensor_msgs.msg': SimpleNamespace(NavSatFix=FakeNavSatFix),
    }
    with patch.dict(sys.modules, modules):
        sys.modules.pop('quadruped_control.gps_node', None)
        return importlib.import_module('quadruped_control.gps_node')


gps_node = load_gps_node()
# Le lecteur I2C et le nœud sont dans le même fichier gps_node.py.
dfr1103 = gps_node
Dfr1103 = gps_node.Dfr1103
Dfr1103Error = gps_node.Dfr1103Error

ADDRESS = 0x66


# ---------------------------------------------------------------- faux matériel

class FakeBus:
    """Simuler le bus I2C et les registres du module."""

    def __init__(self):
        self.registers = {}
        self.writes = []
        self.reads = []
        self.present = True
        self.fail_on_register = None
        self.fail_on_write_register = None
        self.closed = False

    def read_byte(self, address):
        if not self.present or address != ADDRESS:
            raise OSError(121, 'Remote I/O error')
        return 0

    def read_byte_data(self, address, register):
        if not self.present or address != ADDRESS or register == self.fail_on_register:
            raise OSError(121, 'Remote I/O error')
        self.reads.append(register)
        return self.registers.get(register, 0)

    def write_i2c_block_data(self, address, register, values):
        if (not self.present or address != ADDRESS
                or register == self.fail_on_write_register):
            raise OSError(121, 'Remote I/O error')
        self.writes.append((register, list(values)))

    def close(self):
        self.closed = True

    def set_bytes(self, register, values):
        for offset, value in enumerate(values):
            self.registers[register + offset] = value


def encode_coordinate(degrees, letter):
    """Coder une coordonnée positive comme le module : DD, MM, MMMMM, lettre.

    On arrondit d'abord le total en cent-millièmes de minute, puis on découpe avec
    retenue : un découpage en flottants peut produire MM=2 et MMMMM=100000 pour
    48,05° (soit 48°03') à cause des arrondis.
    """
    total = round(degrees * 60.0 * 100000)
    whole, remainder = divmod(total, 60 * 100000)
    minutes_whole, fraction = divmod(remainder, 100000)
    return [whole, minutes_whole,
            (fraction >> 16) & 0xFF, (fraction >> 8) & 0xFF, fraction & 0xFF,
            ord(letter)]


def encode_fixed_point(value):
    """Coder une valeur avec deux décimales et le bit de signe."""
    sign = 0x80 if value < 0 else 0
    value = abs(value)
    whole = int(value)
    hundredths = round((value - whole) * 100)
    return [sign | (whole >> 8) & 0x7F, whole & 0xFF, hundredths]


def fill_fix(bus, lat=48.7107, lat_letter='N', lon=2.1717, lon_letter='E',
             satellites=8, altitude=160.25, speed_knots=1.0, course=90.5):
    """Placer dans les registres une position valide (plateau de Saclay)."""
    bus.set_bytes(dfr1103.REG_YEAR_H, [0x07, 0xEA, 12, 7])   # 2026-12-07
    bus.set_bytes(dfr1103.REG_HOUR, [13, 5, 9])
    bus.set_bytes(dfr1103.REG_LAT_1, encode_coordinate(lat, lat_letter))
    bus.set_bytes(dfr1103.REG_LON_1, encode_coordinate(lon, lon_letter))
    bus.set_bytes(dfr1103.REG_USE_STAR, [satellites])
    bus.set_bytes(dfr1103.REG_ALT_H, encode_fixed_point(altitude))
    bus.set_bytes(dfr1103.REG_SOG_H, encode_fixed_point(speed_knots))
    bus.set_bytes(dfr1103.REG_COG_H, encode_fixed_point(course))


def coordinate(raw, kind='lat'):
    if kind == 'lat':
        return dfr1103.decode_coordinate(
            raw, dfr1103.LATITUDE_HEMISPHERES, dfr1103.LATITUDE_LIMIT_DEG)
    return dfr1103.decode_coordinate(
        raw, dfr1103.LONGITUDE_HEMISPHERES, dfr1103.LONGITUDE_LIMIT_DEG)


# ------------------------------------------------------------------ décodage

class DecodingTest(unittest.TestCase):

    def test_latitude_north_is_positive(self):
        raw = [48, 42, 0x00, 0xC3, 0x50, ord('N')]   # 48° 42,50000'
        self.assertAlmostEqual(coordinate(raw), 48.0 + 42.5 / 60.0)

    def test_south_and_west_are_negative(self):
        self.assertAlmostEqual(coordinate(encode_coordinate(33.8688, 'S')), -33.8688, 6)
        self.assertAlmostEqual(
            coordinate(encode_coordinate(70.6693, 'W'), 'lon'), -70.6693, 6)

    def test_test_encoder_round_trips(self):
        """Vérifier l'outil de test lui-même, notamment sur des minutes exactes."""
        self.assertEqual(encode_coordinate(48.05, 'N')[:5], [48, 3, 0, 0, 0])
        for value in (0.0, 0.5, 2.1717, 33.8688, 48.05, 48.7107, 89.99999, 90.0):
            raw = encode_coordinate(value, 'N')
            self.assertLessEqual((raw[2] << 16) | (raw[3] << 8) | raw[4], 99999)
            self.assertLess(raw[1], 60)
            self.assertAlmostEqual(coordinate(raw), value, 6)
        for value in (0.25, 120.5, 179.99999, 180.0):
            self.assertAlmostEqual(
                coordinate(encode_coordinate(value, 'E'), 'lon'), value, 6)

    def test_invalid_hemisphere_gives_none(self):
        for letter in (0, ord('E'), ord('?')):
            self.assertIsNone(coordinate([48, 42, 0, 0, 0, letter]))

    def test_minutes_out_of_range_gives_none(self):
        self.assertIsNone(coordinate([48, 60, 0, 0, 0, ord('N')]))

    def test_minutes_fraction_out_of_range_gives_none(self):
        fraction = 100000
        raw = [48, 42, fraction >> 16, (fraction >> 8) & 0xFF, fraction & 0xFF, ord('N')]
        self.assertIsNone(coordinate(raw))

    def test_latitude_limits(self):
        self.assertAlmostEqual(coordinate([90, 0, 0, 0, 0, ord('N')]), 90.0)
        self.assertAlmostEqual(coordinate([90, 0, 0, 0, 0, ord('S')]), -90.0)
        self.assertIsNone(coordinate([91, 0, 0, 0, 0, ord('N')]))
        self.assertIsNone(coordinate([90, 30, 0, 0, 0, ord('N')]))
        self.assertIsNone(coordinate([90, 0, 0, 0, 1, ord('N')]))

    def test_longitude_limits(self):
        self.assertAlmostEqual(coordinate([180, 0, 0, 0, 0, ord('W')], 'lon'), -180.0)
        self.assertIsNone(coordinate([180, 0, 0, 0, 1, ord('E')], 'lon'))
        self.assertIsNone(coordinate([200, 0, 0, 0, 0, ord('E')], 'lon'))

    def test_signed_and_unsigned_fixed_point(self):
        self.assertAlmostEqual(dfr1103.decode_signed([0, 160, 25]), 160.25)
        self.assertAlmostEqual(dfr1103.decode_signed([0x80, 5, 50]), -5.5)
        self.assertAlmostEqual(dfr1103.decode_signed([0x01, 0x2C, 0]), 300.0)
        # Comme la bibliothèque officielle : le bit 7 est ignoré pour vitesse et cap.
        self.assertAlmostEqual(dfr1103.decode_unsigned([0x80, 5, 50]), 5.5)

    def test_utc_valid_and_missing(self):
        utc = dfr1103.decode_utc([0x07, 0xEA, 12, 7], [13, 5, 9])
        self.assertEqual(utc.isoformat(), '2026-12-07T13:05:09+00:00')
        self.assertIsNone(dfr1103.decode_utc([0, 0, 0, 0], [0, 0, 0]))
        self.assertIsNone(dfr1103.decode_utc([0x07, 0xEA, 13, 1], [0, 0, 0]))


# ------------------------------------------------------------------- lecteur

class ReaderTest(unittest.TestCase):

    def setUp(self):
        self.bus = FakeBus()
        self.sleep = Mock()
        self.reader = Dfr1103(self.bus, sleep=self.sleep)

    def test_register_map_with_literal_addresses(self):
        """Fixer la carte des registres indépendamment des constantes du code."""
        literal = {
            0x00: 0x07, 0x01: 0xEA, 0x02: 12, 0x03: 7,          # date
            0x04: 13, 0x05: 5, 0x06: 9,                          # heure UTC
            0x07: 48, 0x08: 42, 0x09: 0x00, 0x0A: 0xC3, 0x0B: 0x50, 0x0C: ord('N'),
            0x0D: 2, 0x0E: 10, 0x0F: 0x00, 0x10: 0x00, 0x11: 0x00, 0x12: ord('W'),
            0x13: 6,                                             # satellites
            0x14: 0, 0x15: 160, 0x16: 25,                        # altitude
            0x17: 0, 0x18: 2, 0x19: 0,                           # vitesse (nœuds)
            0x1A: 0x01, 0x1B: 0x0E, 0x1C: 50,                    # cap 270,5°
        }
        self.bus.registers = literal
        reading = self.reader.read()
        self.assertTrue(reading.has_fix)
        self.assertEqual(reading.satellites, 6)
        self.assertAlmostEqual(reading.latitude_deg, 48.0 + 42.5 / 60.0)
        self.assertAlmostEqual(reading.longitude_deg, -(2.0 + 10.0 / 60.0))
        self.assertAlmostEqual(reading.altitude_m, 160.25)
        self.assertAlmostEqual(reading.speed_mps, 2 * 1852.0 / 3600.0)
        self.assertAlmostEqual(reading.course_deg, 270.5)
        self.assertEqual(reading.utc.isoformat(), '2026-12-07T13:05:09+00:00')
        self.assertEqual(set(self.bus.reads), set(range(0x00, 0x1D)))

        self.reader.start()
        self.assertEqual(self.bus.writes, [(0x23, [0]), (0x22, [7])])

    def test_start_powers_gnss_then_selects_constellations(self):
        self.reader.start()
        self.assertEqual(self.bus.writes, [
            (dfr1103.REG_SLEEP_MODE, [dfr1103.ENABLE_POWER]),
            (dfr1103.REG_GNSS_MODE, [dfr1103.GNSS_ALL]),
        ])
        # 50 ms après l'écriture + 50 ms après la commande, comme la bibliothèque.
        self.assertEqual(self.sleep.call_count, 4)
        self.assertAlmostEqual(sum(c.args[0] for c in self.sleep.call_args_list), 0.2)

    def test_start_rejects_invalid_mode_without_writing(self):
        for mode in (0, 8, -1, 2.5, '7', True, False, None):
            with self.assertRaises(ValueError):
                self.reader.start(mode)
        self.assertEqual(self.bus.writes, [])

    def test_start_without_module_raises(self):
        self.bus.present = False
        with self.assertRaises(Dfr1103Error):
            self.reader.start()
        self.assertEqual(self.bus.writes, [])

    def test_start_write_failure_raises(self):
        self.bus.fail_on_write_register = dfr1103.REG_GNSS_MODE
        with self.assertRaises(Dfr1103Error):
            self.reader.start()

    def test_read_valid_fix(self):
        fill_fix(self.bus)
        reading = self.reader.read()
        self.assertTrue(reading.has_fix)
        self.assertEqual(reading.satellites, 8)
        self.assertAlmostEqual(reading.latitude_deg, 48.7107, 5)
        self.assertAlmostEqual(reading.longitude_deg, 2.1717, 5)
        self.assertAlmostEqual(reading.altitude_m, 160.25)
        self.assertAlmostEqual(reading.speed_mps, 0.514444, 5)
        self.assertAlmostEqual(reading.course_deg, 90.5)
        self.assertEqual(reading.utc.isoformat(), '2026-12-07T13:05:09+00:00')

    def test_course_and_speed_ignore_sign_bit(self):
        fill_fix(self.bus)
        self.bus.set_bytes(dfr1103.REG_COG_H, [0x80, 5, 50])
        self.bus.set_bytes(dfr1103.REG_SOG_H, [0x80, 1, 0])
        reading = self.reader.read()
        self.assertAlmostEqual(reading.course_deg, 5.5)
        self.assertAlmostEqual(reading.speed_mps, 1852.0 / 3600.0)

    def test_course_out_of_range_is_dropped(self):
        fill_fix(self.bus, course=360.0)
        self.assertIsNone(self.reader.read().course_deg)

    def test_read_west_longitude_is_negative(self):
        fill_fix(self.bus, lon=1.5, lon_letter='W')
        self.assertAlmostEqual(self.reader.read().longitude_deg, -1.5, 5)

    def test_no_satellites_means_no_fix(self):
        fill_fix(self.bus, satellites=0)
        reading = self.reader.read()
        self.assertFalse(reading.has_fix)
        self.assertIsNone(reading.latitude_deg)
        self.assertIsNone(reading.longitude_deg)

    def test_empty_registers_mean_no_fix(self):
        reading = self.reader.read()
        self.assertFalse(reading.has_fix)
        self.assertIsNone(reading.latitude_deg)
        self.assertIsNone(reading.utc)

    def test_impossible_latitude_is_not_a_fix(self):
        fill_fix(self.bus)
        self.bus.set_bytes(dfr1103.REG_LAT_1, [91, 0, 0, 0, 0, ord('N')])
        self.assertFalse(self.reader.read().has_fix)

    def test_encoded_origin_with_satellites_is_a_fix(self):
        fill_fix(self.bus, lat=0.0, lon=0.0)
        reading = self.reader.read()
        self.assertTrue(reading.has_fix)
        self.assertEqual(reading.latitude_deg, 0.0)
        self.assertEqual(reading.longitude_deg, 0.0)

    def test_i2c_error_raises_instead_of_returning_zero(self):
        fill_fix(self.bus)
        self.bus.fail_on_register = dfr1103.REG_LON_1 + 2
        with self.assertRaises(Dfr1103Error):
            self.reader.read()

    def test_read_touches_only_gnss_data_registers(self):
        fill_fix(self.bus)
        self.reader.read()
        self.assertTrue(self.bus.reads)
        self.assertTrue(all(0x00 <= register <= 0x1C for register in self.bus.reads))
        self.assertEqual(self.bus.writes, [])


# ------------------------------------------------------------------ nœud ROS



class GpsNodeTest(unittest.TestCase):

    def setUp(self):
        PARAMETER_OVERRIDES.clear()
        self.bus = FakeBus()
        self.factory = Mock(return_value=self.bus)

    def make_node(self):
        # Les écritures de démarrage gardent leurs pauses réelles (200 ms au total).
        return gps_node.GpsNode(bus_factory=self.factory)

    def published(self, node):
        return [call.args[0] for call in node.publisher.publish.call_args_list]

    def test_defaults(self):
        node = self.make_node()
        self.assertEqual(node.publisher.topic, 'fix')
        self.assertEqual(node.timer_period, 1.0)
        self.assertEqual(node.timer_callback, node.poll)
        self.factory.assert_not_called()   # aucune ouverture du bus avant le premier cycle

    def test_fix_is_published(self):
        fill_fix(self.bus)
        node = self.make_node()
        node.poll()
        self.factory.assert_called_once_with(1)
        (msg,) = self.published(node)
        self.assertEqual(msg.status.status, gps_node.STATUS_FIX)
        self.assertEqual(msg.status.service, gps_node.SERVICE_UNKNOWN)
        self.assertEqual(msg.header.frame_id, 'gps_link')
        self.assertEqual(msg.header.stamp, 'stamp')
        self.assertAlmostEqual(msg.latitude, 48.7107, 5)
        self.assertAlmostEqual(msg.longitude, 2.1717, 5)
        self.assertTrue(math.isnan(msg.altitude))   # référence verticale inconnue
        self.assertEqual(msg.position_covariance_type, gps_node.COVARIANCE_TYPE_UNKNOWN)
        self.assertEqual(msg.position_covariance, [0.0] * 9)

    def test_no_fix_publishes_status_without_position(self):
        fill_fix(self.bus, satellites=0)
        node = self.make_node()
        node.poll()
        (msg,) = self.published(node)
        self.assertEqual(msg.status.status, gps_node.STATUS_NO_FIX)
        self.assertEqual(msg.status.service, gps_node.SERVICE_UNKNOWN)
        self.assertTrue(math.isnan(msg.latitude))
        self.assertTrue(math.isnan(msg.longitude))
        self.assertTrue(math.isnan(msg.altitude))

    def test_missing_module_publishes_nothing_and_retries(self):
        self.bus.present = False
        node = self.make_node()
        node.poll()
        self.assertEqual(self.published(node), [])
        node.logger.warning.assert_called()
        self.assertTrue(self.bus.closed)

        fresh_bus = FakeBus()
        fill_fix(fresh_bus)
        self.factory.return_value = fresh_bus
        node.poll()
        self.assertEqual(self.factory.call_count, 2)
        self.assertEqual(len(self.published(node)), 1)

    def test_bus_open_failure_is_handled(self):
        self.factory.side_effect = FileNotFoundError(2, 'No such file: /dev/i2c-1')
        node = self.make_node()
        node.poll()
        self.assertEqual(self.published(node), [])
        node.logger.warning.assert_called()

    def test_startup_write_failure_then_recovery_on_new_handle(self):
        self.bus.fail_on_write_register = dfr1103.REG_GNSS_MODE
        node = self.make_node()
        node.poll()
        self.assertEqual(self.published(node), [])
        self.assertTrue(self.bus.closed)

        fresh_bus = FakeBus()
        fill_fix(fresh_bus)
        self.factory.return_value = fresh_bus
        node.poll()
        self.assertEqual(len(self.published(node)), 1)
        self.assertFalse(fresh_bus.closed)

    def test_read_error_publishes_nothing_and_reconnects_on_new_handle(self):
        fill_fix(self.bus)
        node = self.make_node()
        node.poll()
        self.bus.fail_on_register = dfr1103.REG_USE_STAR
        node.poll()
        self.assertEqual(len(self.published(node)), 1)
        self.assertTrue(self.bus.closed)

        fresh_bus = FakeBus()
        fill_fix(fresh_bus)
        self.factory.return_value = fresh_bus
        node.poll()
        self.assertEqual(self.factory.call_count, 2)
        self.assertEqual(len(self.published(node)), 2)

    def test_fix_lost_is_logged(self):
        fill_fix(self.bus)
        node = self.make_node()
        node.poll()
        self.bus.set_bytes(dfr1103.REG_USE_STAR, [0])
        node.poll()
        node.logger.warning.assert_called_once_with('Fix GPS perdu.')

    def test_first_fix_is_reported_again_after_reconnection(self):
        fill_fix(self.bus)
        node = self.make_node()
        node.poll()
        self.bus.fail_on_register = dfr1103.REG_USE_STAR
        node.poll()
        fresh_bus = FakeBus()
        fill_fix(fresh_bus)
        self.factory.return_value = fresh_bus
        node.poll()
        fix_messages = [c for c in node.logger.info.call_args_list
                        if c.args[0].startswith('Fix GPS obtenu')]
        self.assertEqual(len(fix_messages), 2)

    def test_parameters_are_used(self):
        PARAMETER_OVERRIDES.update({
            'i2c_bus': 3, 'frame_id': 'antenne_gps', 'publish_rate_hz': 5.0,
            'gnss_mode': dfr1103.GNSS_GPS})
        fill_fix(self.bus)
        node = self.make_node()
        self.assertAlmostEqual(node.timer_period, 0.2)
        node.poll()
        self.factory.assert_called_once_with(3)
        self.assertIn((dfr1103.REG_GNSS_MODE, [dfr1103.GNSS_GPS]), self.bus.writes)
        (msg,) = self.published(node)
        self.assertEqual(msg.header.frame_id, 'antenne_gps')

    def test_invalid_gnss_mode_is_rejected_before_polling(self):
        PARAMETER_OVERRIDES['gnss_mode'] = 8
        with self.assertRaises(ValueError):
            self.make_node()
        self.factory.assert_not_called()

    def test_invalid_rate_falls_back_to_one_hz(self):
        for rate in (0.0, -2.0, math.inf, math.nan, 2e9, 1e-310, 0.001, 100.0):
            PARAMETER_OVERRIDES['publish_rate_hz'] = rate
            node = self.make_node()
            self.assertEqual(node.timer_period, 1.0, rate)
            node.logger.warning.assert_called_once()

    def test_rate_bounds_are_accepted(self):
        for rate, period in ((0.01, 100.0), (50.0, 0.02)):
            PARAMETER_OVERRIDES['publish_rate_hz'] = rate
            node = self.make_node()
            self.assertAlmostEqual(node.timer_period, period)
            node.logger.warning.assert_not_called()

    def test_main_returns_error_status_for_invalid_mode(self):
        PARAMETER_OVERRIDES['gnss_mode'] = 8
        fake_rclpy = Mock()
        fake_rclpy.ok.return_value = True
        with patch.object(gps_node, 'rclpy', fake_rclpy):
            self.assertEqual(gps_node.main(), 1)
        fake_rclpy.spin.assert_not_called()
        fake_rclpy.shutdown.assert_called_once()

    def test_close_releases_bus(self):
        fill_fix(self.bus)
        node = self.make_node()
        node.poll()
        node.close()
        self.assertTrue(self.bus.closed)


if __name__ == '__main__':
    unittest.main()
