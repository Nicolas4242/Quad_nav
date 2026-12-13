"""Observateur passif de Quad_nav. Sur le Pi avec ROS 2 chargé."""
import argparse
import csv
import hashlib
import shlex
import json
import multiprocessing as mp
import os
import platform
import subprocess
import time
import select
import sys
from datetime import datetime
from pathlib import Path

ALL = ["imu", "lidar", "camera"]
PLAN = {k: [k] for k in ALL}
PLAN.update(
    imu_lidar=["imu", "lidar"],
    imu_camera=["imu", "camera"],
    lidar_camera=["lidar", "camera"],
    ensemble=ALL,
    serveurs=ALL,
    clients=ALL,
    temoin=[],
    sans_image=["imu", "lidar"],
    video=ALL,
    charge=ALL,
    imu_web=ALL,
    lidar_web=ALL,
    detection=ALL,
)


def configuration(path=None):
    """Même résolution que le lanceur. Aucun import ROS pour l’analyse hors ligne."""
    try:
        from quadruped_control.robot_config import default_file, read_config
    except ImportError as exc:
        raise SystemExit(
            "Charger le workspace Quad_nav mis à jour ou son PYTHONPATH."
        ) from exc
    selected = Path(path or default_file()).expanduser().resolve()
    return selected, read_config(selected)


def scenario(case):
    sensors = ALL if case in ("temoin", "sans_image") else PLAN[case]
    web = case in (
        "serveurs",
        "imu_web",
        "lidar_web",
        "video",
        "clients",
        "temoin",
        "sans_image",
        "charge",
        "detection",
    )
    return dict(
        use_serial="imu" in sensors,
        use_camera="camera" in sensors,
        use_lidar="lidar" in sensors,
        use_web_video=web,
        use_imu_web=web,
        use_lidar_web=web,
        use_behaviors=case in ("charge", "detection"),
    )


def instructions(case, path, data, pages_only=False):
    flags = scenario(case)
    options = " ".join(f"{key}:={str(v).lower()}" for key, v in flags.items())
    if not pages_only:
        print(case, "· lancement séparé dans un terminal du Pi, anciens pilotes arrêtés")
        print(
            "ros2 launch quadruped_control robot.launch.py params_file:="
            + shlex.quote(str(path)),
            options,
        )
    pages = {"imu_web": ["imu"], "lidar_web": ["lidar"], "video": ["camera"]}
    urls = dict(
        imu=str(data["imu_subscriber"]["port"]),
        lidar=str(data["lidar_subscriber"]["port"]),
        camera=str(data["web_video_server"]["port"])
        + "/stream_viewer?topic=/"
        + data["interfaces"]["image"],
    )
    names = pages.get(
        case, ALL if flags["use_web_video"] and case != "serveurs" else []
    )
    print("Pages :", " ".join("http://IP_DU_PI:" + urls[k] for k in names) or "aucune")
    if case == "detection":
        if not data["startup"]["use_detection"]:
            print(
                "Détection désactivée dans startup. Activer use_detection pour cet essai."
            )
        print("Service manuel : /" + data["interfaces"]["detect_service"])


def write_csv(path, header, rows):
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def observe(key, folder, ready, start, duration, trace, events, names):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan, Image

    rclpy.init()
    node = rclpy.create_node("bench_" + key)
    rows = []
    topics = dict(imu=names["imu"], lidar=names["scan"], camera=names["image"])
    topic = topics[key]
    kind = dict(imu=Imu, lidar=LaserScan, camera=Image)[key]

    signals = []
    markers = []
    distance = []
    if events:
        from std_msgs.msg import String, Float32

        def log(source):
            def callback(msg):
                now = time.monotonic_ns()
                if begin <= now < end:
                    t = (now - begin) / 1e9
                    if source == names["distance"]:
                        distance.append((t, msg.data))
                    else:
                        markers.append((t, source, msg.data))

            return callback

        for source in [names[k] for k in ("command", "events", "detections")]:
            node.create_subscription(String, source, log(source), 10)
        node.create_subscription(Float32, names["distance"], log(names["distance"]), 10)

    def receive(msg):
        now = time.monotonic_ns()
        if begin <= now < end:
            stamp = msg.header.stamp
            rows.append((now - begin, stamp.sec * 10**9 + stamp.nanosec))

            if trace and key == "imu":
                a, g = msg.linear_acceleration, msg.angular_velocity
                signals.append(((now - begin) / 1e9, a.x, a.y, a.z, g.x, g.y, g.z))

    node.create_subscription(kind, topic, receive, qos_profile_sensor_data)
    ready.put(key)
    begin = end = 0
    while not start.value:
        rclpy.spin_once(node, timeout_sec=0.05)
    begin = start.value
    end = begin + duration
    while time.monotonic_ns() < begin:
        rclpy.spin_once(node, timeout_sec=0.02)
    sources = {k: node.count_publishers(t) for k, t in topics.items()}
    before = sources[key]
    cpu = time.process_time()
    while rclpy.ok() and time.monotonic_ns() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    info = dict(
        cpu_s=time.process_time() - cpu,
        sources=sources,
        publishers=[before, node.count_publishers(topic)],
    )
    node.destroy_node()
    rclpy.shutdown()
    if trace and key == "imu":
        write_csv(
            folder / "mouvement.csv", ["s", "ax", "ay", "az", "gx", "gy", "gz"], signals
        )
    if events:
        write_csv(folder / "evenements.csv", ["s", "source", "texte"], markers)
        write_csv(folder / "distance.csv", ["s", "metres"], distance)
    write_csv(folder / (key + ".csv"), ["arrival_ns", "stamp_ns"], rows)
    (folder / (key + ".json")).write_text(json.dumps(info))


def system():
    fields = list(map(int, Path("/proc/stat").read_text().splitlines()[0].split()[1:9]))
    net = {}
    for line in Path("/proc/net/dev").read_text().splitlines()[2:]:
        name, values = line.split(":")
        parts = values.split()
        net[name.strip()] = (int(parts[0]), int(parts[8]))
    try:
        temp = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except (OSError, ValueError):
        temp = None
    return time.monotonic_ns(), sum(fields), sum(fields[3:5]), temp, net


def monitor(begin, duration, folder, trace):
    time.sleep(max(0, (begin - time.monotonic_ns()) / 1e9))
    manual = trace and sys.stdin.isatty()
    notes = []
    if trace:
        print(
            "Mesure active. Saisir une note puis Entrée pour marquer un événement local.",
            flush=True,
        )
    prev = system()
    stats, traffic = [], []
    for i in range(1, duration + 1):
        deadline = begin + i * 10**9
        while manual and time.monotonic_ns() < deadline:
            if not select.select(
                [sys.stdin], [], [], max(0, (deadline - time.monotonic_ns()) / 1e9)
            )[0]:
                break
            message = sys.stdin.readline()
            manual = bool(message)
            t = (time.monotonic_ns() - begin) / 1e9
            if manual and t < duration:
                notes.append((t, "opérateur", message.strip() or "repère"))
        time.sleep(max(0, (deadline - time.monotonic_ns()) / 1e9))
        cur = system()
        t = (cur[0] - begin) / 1e9
        dt = (cur[0] - prev[0]) / 1e9
        total = cur[1] - prev[1]
        if total > 0:
            stats.append((t, 100 * (1 - (cur[2] - prev[2]) / total), cur[3]))
            for name in cur[4].keys() & prev[4].keys():
                rates = [
                    (a - b) * 8 / dt / 1e6 for a, b in zip(cur[4][name], prev[4][name])
                ]
                if min(rates) >= 0:
                    traffic.append((t, name, *rates))
        prev = cur
    if trace:
        write_csv(folder / "notes.csv", ["s", "source", "texte"], notes)
    write_csv(folder / "systeme.csv", ["s", "cpu_pct", "temp_C"], stats)
    write_csv(folder / "reseau.csv", ["s", "interface", "rx_Mbps", "tx_Mbps"], traffic)


def run(args, case):
    folder = args.out / (datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + case)
    folder.mkdir(parents=True)
    names = {k: "/" + v for k, v in args.data["interfaces"].items()}
    digest = hashlib.sha256(json.dumps(args.data, sort_keys=True).encode()).hexdigest()
    meta = dict(
        yaml_path=str(args.config),
        yaml_hash=digest,
        interfaces=names,
        bench=args.data["bench"],
        requested_startup={**args.data["startup"], **scenario(case)},
        case=case,
        profil=args.profil + " " + digest[:8] + (" +trace" if args.trace else ""),
        trace=args.trace,
        demande=dict(imu=args.imu_hz, camera=args.camera_hz, lidar=args.lidar_hz),
        seconds=args.seconds,
        warmup=args.warmup,
        topics=PLAN[case],
        host=platform.node(),
        note=args.note,
        domain=os.getenv("ROS_DOMAIN_ID", "0"),
        ros=os.getenv("ROS_DISTRO"),
        date=datetime.now().astimezone().isoformat(),
    )
    repo = Path.home() / "Quad_nav"
    if (repo / ".git").exists():
        meta["commit"] = subprocess.getoutput("git -C ~/Quad_nav rev-parse HEAD")
    (folder / "config.json").write_text(json.dumps(meta, indent=2))
    (folder / "robot.yaml").write_bytes(args.snapshot)
    ctx = mp.get_context("spawn")
    ready, start = ctx.Queue(), ctx.Value("q", 0)
    workers = [
        ctx.Process(
            target=observe,
            args=(
                key,
                folder,
                ready,
                start,
                args.seconds * 10**9,
                args.trace,
                args.trace and key == PLAN[case][0],
                names,
            ),
        )
        for key in PLAN[case]
    ]
    try:
        for p in workers:
            p.start()
        for p in workers:
            ready.get(timeout=30)
        print(
            case,
            "· stabilisation",
            args.warmup,
            "s puis mesure",
            args.seconds,
            "s",
            flush=True,
        )
        start.value = time.monotonic_ns() + args.warmup * 10**9
        monitor(start.value, args.seconds, folder, args.trace)
        for p in workers:
            p.join(15)
            if p.exitcode != 0:
                raise RuntimeError("Observateur interrompu ou bloqué")
        for key in PLAN[case]:
            info = json.loads((folder / (key + ".json")).read_text())
            with (folder / (key + ".csv")).open() as f:
                n = sum(1 for _ in f) - 1
            if case not in ("sans_image", "temoin"):
                extra = [
                    k
                    for k, n_pub in info["sources"].items()
                    if n_pub and k not in PLAN[case]
                ]
                if extra:
                    print("Autres producteurs détectés", extra)
            flag = " À VÉRIFIER" if n < 2 or info["publishers"] != [1, 1] else ""
            print(
                key,
                n,
                "messages,",
                round(n / args.seconds, 2),
                "Hz, producteurs début/fin",
                info["publishers"],
                flag,
            )
        (folder / "complete").touch()
        print(folder)
    finally:
        for p in workers:
            if p.is_alive():
                p.terminate()
                p.join()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="+", choices=PLAN)
    parser.add_argument("--config", type=Path)
    parser.add_argument(
        "--plan",
        action="store_true",
        help="Afficher les commandes et les pages sans démarrer le robot",
    )
    parser.add_argument("--seconds", type=int)
    parser.add_argument("--warmup", type=int)
    parser.add_argument("--out", type=Path, default=Path("mesures"))
    parser.add_argument(
        "--trace",
        action=argparse.BooleanOptionalAction,
        help="Signaux IMU, distance applicative, événements et notes locales",
    )
    parser.add_argument("--note", default="")
    parser.add_argument(
        "--profil", default="standard", help="Configuration comparable entre scénarios"
    )
    parser.add_argument("--repeat", type=int)
    for key in ALL:
        parser.add_argument(
            "--" + key + "-hz",
            type=float,
            help="Consigne déclarée pour le rapport uniquement",
        )
    a = parser.parse_args()
    a.config, a.data = configuration(a.config)
    a.snapshot = a.config.read_bytes()
    for key in ["seconds", "warmup", "repeat", "trace"]:
        if getattr(a, key) is None:
            setattr(a, key, a.data["bench"][key])
    if a.plan:
        for case in a.cases:
            instructions(case, a.config, a.data)
        sys.exit(0)
    if min(a.seconds, a.warmup, a.repeat) < 1 or any(
        v is not None and not 0 < v < float("inf")
        for v in (a.imu_hz, a.camera_hz, a.lidar_hz)
    ):
        parser.error("Durées, répétitions et consignes strictement positives")
    for index, case in enumerate(a.cases):
        if len(a.cases) > 1:
            print(f"Étape {index + 1}/{len(a.cases)} · {case}")
            if index and scenario(case) == scenario(a.cases[index - 1]):
                print("Conserver les nœuds du terminal B. Adapter les pages et les actions.")
                instructions(case, a.config, a.data, pages_only=True)
            else:
                print("Terminal B · arrêter le lancement précédent puis lancer la commande suivante.")
                instructions(case, a.config, a.data)
            input("Terminal A · Entrée quand tout est prêt, Ctrl+C pour quitter. ")
        for _ in range(a.repeat):
            if a.config.read_bytes() != a.snapshot:
                parser.error(
                    "Le YAML a changé, vérifier les nœuds puis relancer la campagne."
                )
            run(a, case)
