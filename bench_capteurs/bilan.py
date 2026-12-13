"""Analyse hors ligne. Les objectifs sont facultatifs."""
import argparse
import csv
import json
import math
import statistics as st
from pathlib import Path


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def gaps(values, step=1):
    return [(b - a) / 1e6 for a, b in zip(values, values[step:])]


def pct(values, p):
    return sorted(values)[math.ceil(len(values) * p / 100) - 1] if values else None


def metrics(times, stamps, seconds, hz=None, limit=None, gap_factor=1.5):
    dt = gaps(times)
    ds = gaps(stamps)
    window = [0, *times, seconds * 10**9]
    silence = gaps(window)
    threshold = gap_factor * st.median(dt) if dt else None
    rate = len(times) / seconds
    counts = [0] * seconds
    for t in times:
        counts[t // 10**9] += 1
    med = st.median(dt) if dt else None
    return dict(
        n=len(times),
        hz=rate,
        cible_hz=hz,
        deficit_pct=100 * max(0, 1 - rate / hz) if hz else None,
        pire_seconde_hz=min(counts),
        pic_1s_hz=max(counts),
        secondes_vides=counts.count(0),
        mediane_ms=med,
        gigue_p95_ms=pct([abs(d - med) for d in dt], 95),
        cv_pct=100 * st.pstdev(dt) / st.mean(dt)
        if len(dt) > 1 and sum(dt) > 0
        else None,
        stamp_hz=(len(ds) * 1000 / sum(ds))
        if ds and min(ds) > 0 and stamps[0] > 0
        else None,
        p95_ms=pct(dt, 95),
        p99_ms=pct(dt, 99),
        max_ms=max(dt, default=None),
        silence_max_ms=max(silence),
        deux_periodes_max_ms=max(gaps(times, 2), default=None),
        limite_ms=limit,
        silences_hors_limite=sum(d > limit for d in silence) if limit else None,
        seuil_exploration_ms=threshold,
        trous_internes=sum(d > threshold for d in dt) if dt else None,
        stamp_nul=stamps.count(0),
        stamp_repete=sum(d == 0 for d in ds),
        stamp_recule=sum(d < 0 for d in ds),
        stamp_p99_ms=pct(ds, 99),
        stamp_max_ms=max(ds, default=None),
    )


def profile(meta):
    rates = meta.get("demande", {})
    return " ".join(
        [meta.get("profil", "standard")]
        + [
            f"{k[0].upper()}{rates[k]:g}"
            for k in ("imu", "lidar", "camera")
            if rates.get(k)
        ]
    )


def verdict(status, r):
    if status != "mesuré":
        return "à vérifier"
    if not r["cible_hz"]:
        return "sans objectif"
    return (
        "tenu" if r["deficit_pct"] == 0 and not r["silences_hors_limite"] else "dépassé"
    )


def summary(rows):
    groups = {}
    for r in rows:
        key = (r["profil"], r["capteur"], r["scenario"], r["duree_s"])
        groups.setdefault(key, []).append(r)
    result = []
    for (profile_name, key, case, duration), group in groups.items():
        valid = [r for r in group if r["etat"] == "mesuré"]
        base = groups.get((profile_name, key, key, duration), [])
        reference = (
            st.median(r["hz"] for r in base)
            if base and all(r["etat"] == "mesuré" for r in base)
            else None
        )
        rate = st.median(r["hz"] for r in valid) if valid else None
        states = {r["verdict"] for r in group}
        state = (
            "à vérifier"
            if len(valid) != len(group)
            else "hors objectif"
            if "dépassé" in states
            else group[0]["verdict"]
        )
        result.append(
            dict(
                profil=profile_name,
                capteur=key,
                scenario=case,
                duree_s=duration,
                essais=len(group),
                valides=len(valid),
                bilan=state,
                demande_hz=group[0]["demande_hz"],
                mediane_hz=rate,
                minimum_hz=min((r["hz"] for r in valid), default=None),
                maximum_hz=max((r["hz"] for r in valid), default=None),
                ecart_solo_pct=100 * (rate / reference - 1)
                if reference and rate and len(group) == len(valid)
                else None,
                pire_seconde_hz=min(r["pire_seconde_hz"] for r in group),
                pire_p99_ms=max((r["p99_ms"] for r in valid), default=None),
                pire_silence_ms=max(r["silence_max_ms"] for r in group),
                pire_gigue_p95_ms=max((r["gigue_p95_ms"] for r in valid), default=None),
            )
        )
    return result


def curve(plt, rows, out):
    """Effet du réglage caméra sur les trois flux, y compris les pires intervalles."""
    groups = {}
    for r in rows:
        if r["camera_reglage_hz"] and r["etat"] == "mesuré":
            key = (r["scenario"], r["serie"], r["duree_s"], r["capteur"])
            groups.setdefault(key, {}).setdefault(r["camera_reglage_hz"], []).append(r)
    if not groups:
        return
    fig, axes = plt.subplots(2, 3, figsize=(14, 7), layout="constrained", squeeze=False)
    for (case, serie, duration, key), points in groups.items():
        col = ["imu", "lidar", "camera"].index(key)
        x = sorted(points)
        for row, field in enumerate(["hz", "silence_max_ms"]):
            ax = axes[row, col]
            y = [[r[field] for r in points[v]] for v in x]
            (line,) = ax.plot(
                x,
                [st.median(z) for z in y],
                "o-",
                label=f"{case} · {serie} · {duration} s",
            )
            ax.vlines(
                x,
                [min(z) for z in y],
                [max(z) for z in y],
                color=line.get_color(),
                lw=3,
            )
    for col, key in enumerate(["IMU", "LiDAR", "Caméra"]):
        axes[0, col].set_title(key)
        axes[1, col].set_xlabel("Consigne caméra (Hz)")
        for i, unit in enumerate(["Débit reçu (Hz)", "Silence maximal (ms)"]):
            ax = axes[i, col]
            ax.set_ylabel(unit)
            ax.grid(alpha=0.2)
            ax.set_ylim(bottom=0)
            if ax.lines:
                ax.legend(fontsize=7)
    fig.suptitle("Charge caméra · médiane et étendue des essais exploitables")
    fig.savefig(out / "balayage.png", dpi=140)
    plt.close(fig)


def annotations(folder, axes, meta):
    events = []
    for name in ["evenements", "notes"]:
        if (folder / (name + ".csv")).exists():
            events.extend(read(folder / (name + ".csv")))
    last = -1
    for event in sorted(events, key=lambda e: float(e["s"])):
        t = float(event["s"])
        if t - last < axes[0].get_xlim()[1] * 0.09:
            continue
        last = t
        label = (
            "résultat vision"
            if event["source"]
            == meta.get("interfaces", {}).get("detections", "/camera/detections")
            else event["texte"][:16]
        )
        for ax in axes:
            ax.axvline(t, ls="--", lw=1, color="#a62e60")
        axes[0].text(
            t,
            0.05,
            label,
            rotation=90,
            va="bottom",
            fontsize=8,
            color="#902051",
            transform=axes[0].get_xaxis_transform(),
        )


def plot_run(plt, folder, meta, out, args):
    panels = []
    if meta.get("trace"):
        if (folder / "mouvement.csv").exists():
            panels.extend(
                [
                    ("mouvement", ["ax", "ay", "az"], "Accélération (m/s²)"),
                    ("mouvement", ["gx", "gy", "gz"], "Rotation (rad/s)"),
                ]
            )
        if (folder / "distance.csv").exists() and read(folder / "distance.csv"):
            panels.append(("distance", ["metres"], "Obstacle (m)"))
    count = len(meta["topics"]) + len(panels)
    fig, axes = plt.subplots(
        count + 1,
        1,
        figsize=(12, 3 + 2.6 * count),
        sharex=True,
        layout="constrained",
        squeeze=False,
    )
    axes = axes[:, 0]
    fig.suptitle(folder.name + "   ·   " + meta["note"][:65])
    sys = read(folder / "systeme.csv")
    bench = meta.get("bench", {})
    interface = args.interface or bench.get("network_interface", "wlan0")
    net = [r for r in read(folder / "reseau.csv") if r["interface"] == interface]
    ax = axes[-1]
    for field, label, color in [
        ("cpu_pct", "CPU (%)", "#106477"),
        ("temp_C", "Température (°C)", "#b44424"),
    ]:
        ax.plot(
            [float(r["s"]) for r in sys],
            [float(r[field] or "nan") for r in sys],
            label=label,
            color=color,
        )
    ax.legend(loc="upper left", ncol=2)
    ax.set_xlabel("Temps écoulé (s)")
    ax.set_xlim(0, meta["seconds"])
    ax.set_ylim(0, 110)
    if net:
        right = ax.twinx()
        right.plot(
            [float(r["s"]) for r in net],
            [float(r["tx_Mbps"]) for r in net],
            color="#684492",
        )
        right.set_ylabel(interface + " · émission (Mbit/s)", color="#684492")
        right.set_ylim(bottom=0)
    common = dict(
        essai=folder.name,
        scenario=meta["case"],
        profil=profile(meta),
        serie=profile(
            dict(
                meta,
                demande={
                    k: v for k, v in meta.get("demande", {}).items() if k != "camera"
                },
            )
        ),
        camera_reglage_hz=meta.get("demande", {}).get("camera"),
        duree_s=meta["seconds"],
        cpu_pct=st.mean(float(r["cpu_pct"]) for r in sys) if sys else None,
        temp_max_C=max((float(r["temp_C"]) for r in sys if r["temp_C"]), default=None),
        interface=interface,
        tx_Mbps=st.mean(float(r["tx_Mbps"]) for r in net) if net else None,
    )
    systems = common.copy()
    rows = []
    for ax, key in zip(axes, meta["topics"]):
        data = read(folder / (key + ".csv"))
        info = json.loads((folder / (key + ".json")).read_text())
        times = [int(r["arrival_ns"]) for r in data]
        stamps = [int(r["stamp_ns"]) for r in data]
        hz, limit = getattr(args, key)
        result = metrics(
            times, stamps, meta["seconds"], hz, limit, bench.get("gap_factor", 1.5)
        )
        status = "absent" if not times else "unique" if len(times) == 1 else "mesuré"
        if info["publishers"] != [1, 1]:
            status += " · vérifier producteurs"
        if meta["case"] != "sans_image" and any(
            n and k not in meta["topics"] for k, n in info.get("sources", {}).items()
        ):
            status += " · autres producteurs"
        request = meta.get("demande", {}).get(key)
        rows.append(
            dict(
                **common,
                capteur=key,
                etat=status,
                demande_hz=request,
                atteint_pct=100 * result["hz"] / request if request else None,
                verdict=verdict(status, result),
                sonde_pct_un_coeur=100 * info["cpu_s"] / meta["seconds"],
                **result,
            )
        )
        x = [v / 1e9 for v in times[1:]]
        ax.plot(
            x,
            gaps(times),
            ".-",
            ms=2,
            lw=0.6,
            color="#106477",
            label="Arrivée sur le Pi",
        )
        ax.plot(x, gaps(stamps), ".", ms=2, color="#ea8834", label="Horodatage ROS")
        if limit:
            ax.axhline(limit, ls="--", color="crimson", label="Limite proposée")
        ax.set_title(
            f"{key}   ·   {result['hz']:.2f} Hz   ·   silence max {result['silence_max_ms']:.1f} ms   ·   {status}",
            loc="left",
        )
        ax.set_ylabel("Intervalle (ms)")
        ax.legend(loc="upper right", ncol=3, fontsize=8)
        ax.grid(alpha=0.15)
        if times:
            for a, b in [(0, times[0]), (times[-1], meta["seconds"] * 10**9)]:
                ax.axvspan(a / 1e9, b / 1e9, color="#e8a27a", alpha=0.25)
    for ax, (name, fields, label) in zip(axes[len(meta["topics"]) :], panels):
        values = read(folder / (name + ".csv"))
        for field in fields:
            ax.plot(
                [float(r["s"]) for r in values],
                [float(r[field]) for r in values],
                ".",
                ms=2,
                label=field,
            )
        ax.set_ylabel(label)
        ax.legend(loc="upper right", ncol=3, markerscale=3)
        ax.grid(alpha=0.15)
    annotations(folder, axes, meta)
    fig.savefig(out / (folder.name + ".png"), dpi=135)
    plt.close(fig)
    return systems, rows


def save(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, nargs="?", default=Path("mesures"))
    parser.add_argument("--interface")
    parser.add_argument("--out", type=Path, default=Path("rapport"))
    for key in ["imu", "lidar", "camera"]:
        parser.add_argument(
            "--" + key,
            nargs=2,
            type=float,
            metavar=("HZ", "SILENCE_MS"),
            default=(None, None),
        )
    args = parser.parse_args()
    for key in ["imu", "lidar", "camera"]:
        if any(
            v is not None and (not math.isfinite(v) or v <= 0)
            for v in getattr(args, key)
        ):
            parser.error("Objectifs strictement positifs")
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    args.out.mkdir(exist_ok=True, parents=True)
    systems, rows = [], []
    for config in sorted(args.root.glob("*/config.json")):
        folder = config.parent
        if not (folder / "complete").exists():
            print("Essai incomplet ignoré", folder)
            continue
        system, results = plot_run(
            plt, folder, json.loads(config.read_text()), args.out, args
        )
        systems.append(system)
        rows.extend(results)
    if not systems:
        parser.error("Aucun essai complet")
    save(args.out / "systeme.csv", systems)
    if not rows:
        return
    save(args.out / "capteurs.csv", rows)
    save(args.out / "synthese.csv", summary(rows))
    curve(plt, rows, args.out)
    for r in rows:
        r["label"] = r["scenario"] + " · " + r["profil"]
    fig, axes = plt.subplots(
        1,
        3,
        figsize=(max(14, min(36, len(summary(rows)) * 0.55)), 6),
        layout="constrained",
    )
    for ax, key in zip(axes, ["imu", "lidar", "camera"]):
        selected = [r for r in rows if r["capteur"] == key]
        labels = list(dict.fromkeys(r["label"] for r in selected))
        for i, label in enumerate(labels):
            group = [r for r in selected if r["label"] == label]
            ax.scatter(
                [i] * len(group), [r["hz"] for r in group], color="#106477", s=42
            )
        if getattr(args, key)[0]:
            ax.axhline(getattr(args, key)[0], color="crimson", ls="--")
        ax.set_xticks(range(len(labels)), labels, rotation=70, ha="right", fontsize=8)
        ax.set_title(key)
        ax.set_ylabel("Messages reçus par seconde")
        ax.set_ylim(bottom=0)
        ax.grid(axis="y", alpha=0.2)
    fig.suptitle("Cadence ROS par scénario   ·   un point par essai")
    fig.savefig(args.out / "comparaison.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
