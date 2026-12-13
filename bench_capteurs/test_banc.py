import json
import unittest
from pathlib import Path
from bilan import metrics, summary, verdict
from unittest.mock import patch
from balayage import sweep
from mesure import write_csv, ALL


class TestBanc(unittest.TestCase):
    def test_scenarios(self):
        from mesure import scenario

        single = scenario("camera")
        self.assertTrue(single["use_camera"])
        self.assertFalse(single["use_serial"])
        self.assertFalse(single["use_lidar"])
        self.assertEqual(scenario("clients"), scenario("temoin"))
        self.assertEqual(scenario("clients"), scenario("sans_image"))
        self.assertTrue(scenario("detection")["use_behaviors"])

    def test_configurable_gap(self):
        t = [0, 10000000, 20000000, 40000000]
        self.assertEqual(metrics(t, t, 1, gap_factor=1.5)["trous_internes"], 1)
        self.assertEqual(metrics(t, t, 1, gap_factor=2.5)["trous_internes"], 0)

    def test_silence(self):
        r = metrics([], [], 10)
        self.assertEqual(r["silence_max_ms"], 10000)
        self.assertIsNone(r["p99_ms"])
        self.assertIsNone(r["deficit_pct"])

    def test_interruption(self):
        t = list(range(0, 500000000, 20000000))
        r = metrics(t, t, 1, 50, 45)
        self.assertEqual(r["hz"], 25)
        self.assertEqual(r["deficit_pct"], 50)
        self.assertEqual(r["silence_max_ms"], 520)
        self.assertEqual(r["silences_hors_limite"], 1)
        self.assertEqual(r["deux_periodes_max_ms"], 40)

    def test_rafale(self):
        r = metrics([0, 20000000, 40000000, 99000000, 100000000], [1, 2, 2, 4, 3], 1)
        self.assertEqual(r["stamp_repete"], 1)
        self.assertEqual(r["stamp_recule"], 1)
        self.assertEqual(r["trous_internes"], 1)

    def test_regulier(self):
        t = list(range(0, 2000000000, 20000000))
        r = metrics(t, t, 2, 50, 21)
        self.assertEqual(
            (r["cv_pct"], r["gigue_p95_ms"], r["pire_seconde_hz"]), (0, 0, 50)
        )
        self.assertEqual(verdict("mesuré", r), "tenu")

    def test_rattrapage(self):
        t = [0, 100000000, 200000000, 300000000]
        r = metrics(t, t, 2, 2, 600)
        self.assertEqual(r["secondes_vides"], 1)
        self.assertEqual(verdict("mesuré", r), "dépassé")

    def test_solo(self):
        base = dict(
            profil="p",
            capteur="imu",
            scenario="imu",
            duree_s=1,
            etat="mesuré",
            verdict="sans objectif",
            demande_hz=None,
            **metrics([1, 2, 3], [1, 2, 3], 1)
        )
        rows = summary(
            [
                base,
                dict(base, scenario="ensemble", hz=2.4),
                dict(base, scenario="ensemble", profil="autre"),
            ]
        )
        self.assertAlmostEqual(rows[1]["ecart_solo_pct"], -20)
        self.assertIsNone(rows[2]["ecart_solo_pct"])
        self.assertEqual(
            summary([base, dict(base, etat="absent")])[0]["bilan"], "à vérifier"
        )

    def test_restauration(self):
        with patch("balayage.limits", return_value=[1, 2]), patch(
            "balayage.apply"
        ) as apply:
            with self.assertRaises(ZeroDivisionError):
                sweep("/camera", [20], lambda f: 1 / 0)
            self.assertEqual(apply.call_args_list[0].args[1], [50000, 50000])
            self.assertEqual(apply.call_args.args[1], [1, 2])


def demo(root):
    for case in ["ensemble", "clients"]:
        path = Path(root) / ("SIMULATION_" + case)
        path.mkdir(parents=True, exist_ok=False)
        (path / "config.json").write_text(
            json.dumps(dict(case=case, seconds=10, topics=ALL, note="Données fictives"))
        )
        for key, rate in zip(ALL, [50, 10, 25]):
            t = [round((i + 0.5) * 1e9 / rate) for i in range(10 * rate)]
            rows = []
            for v in t:
                if case == "clients" and key == "camera" and 4e9 < v < 4.4e9:
                    continue
                arrival = (
                    max(v, 6.12e9 + int((v - 6e9) * 0.01))
                    if case == "clients" and key == "imu" and 6e9 < v < 6.12e9
                    else v
                )
                rows.append((int(arrival), v + 10**12))
            write_csv(path / (key + ".csv"), ["arrival_ns", "stamp_ns"], rows)
            (path / (key + ".json")).write_text(
                json.dumps(dict(publishers=[1, 1], cpu_s=0.05))
            )
        write_csv(
            path / "systeme.csv",
            ["s", "cpu_pct", "temp_C"],
            [(i, 25 + i, 45 + i) for i in range(1, 11)],
        )
        write_csv(
            path / "reseau.csv",
            ["s", "interface", "rx_Mbps", "tx_Mbps"],
            [(i, "wlan0", 0.1, 3) for i in range(1, 11)],
        )
        (path / "complete").touch()


if __name__ == "__main__":
    unittest.main()
