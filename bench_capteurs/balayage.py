"""Changer la cadence caméra, mesurer, puis rétablir les limites précédentes."""
import argparse
import ast
import subprocess
from pathlib import Path
import sys
from mesure import PLAN, configuration

CONTROL = "FrameDurationLimits"


def limits(node):
    # La CLI ROS retourne un tableau de deux entiers en microsecondes.
    text = subprocess.check_output(
        ["ros2", "param", "get", node, CONTROL], text=True, timeout=12
    )
    values = ast.literal_eval(text[text.index("[") : text.rindex("]") + 1])
    if (
        not isinstance(values, list)
        or len(values) != 2
        or not all(type(v) == int for v in values)
    ):
        raise ValueError(text)
    return values


def apply(node, values):
    subprocess.run(
        ["ros2", "param", "set", node, CONTROL, str(values)], check=True, timeout=12
    )
    if limits(node) != values:
        raise RuntimeError(f"Lecture différente de la demande {values}")


def sweep(node, frequencies, measure):
    initial = limits(node)
    print("Limites initiales (µs)", initial, flush=True)
    try:
        for hz in frequencies:
            apply(node, [round(1e6 / hz)] * 2)
            measure(hz)
    finally:
        print("Restauration", initial, flush=True)
        apply(node, initial)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("case", choices=[k for k, v in PLAN.items() if "camera" in v])
    p.add_argument("--hz", nargs="+", type=float)
    p.add_argument("--config", type=Path)
    p.add_argument("--node", default="/camera")
    a, extra = p.parse_known_args()
    path, data = configuration(a.config)
    if a.hz is None:
        a.hz = data["bench"]["camera_hz"]
    if "--plan" in extra:
        p.error("Utiliser mesure.py --plan sans modifier la caméra")
    if any(not 0 < f <= 1e6 for f in a.hz) or any(
        t.startswith("--camera-hz") for t in extra
    ):
        p.error("Utiliser --hz avec des fréquences positives en Hz")

    def measure(hz):
        subprocess.run(
            [
                sys.executable,
                str(Path(__file__).with_name("mesure.py")),
                a.case,
                "--config",
                str(path),
                "--camera-hz",
                str(hz),
                *extra,
            ],
            check=True,
        )

    sweep(a.node, a.hz, measure)
