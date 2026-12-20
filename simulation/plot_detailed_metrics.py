#!/usr/bin/env python3
"""
plot_detailed_metrics.py
------------------------
İP-5 (Elif Özdemir) — Ayrıntılı metrik grafikleri.

Ne yapar?
  1) results/experiment_summary_stats.csv dosyasını okur
     (her senaryo x yöntem için Ortalama ± Standart Sapma).
  2) Görev süresi, minimum insan mesafesi, mahrem/kişisel alan ihlali,
     grup ihlali ve (varsa) RMS Jerk için hata çubuklu (± std) grafikler çizer.
  3) results/experiment_summary.csv içinde her senaryo-yöntem için birden fazla
     koşum (tekrar) varsa, d_min ve RMS Jerk için kutu grafiği (boxplot) de çizer.
     (3B Gazebo deneyleri 5-10 tekrarla koşturulunca bu kısım otomatik çalışır.)

Kullanım (repo ana klasöründen):
  python simulation/plot_detailed_metrics.py
  python simulation/plot_detailed_metrics.py --stats results/gazebo_stats.csv --out results/plots

Çıktılar (results/plots/ altına):
  detailed_metrics_mean_std.png / .svg
  detailed_boxplots.png / .svg   (yalnızca çok tekrarlı ham veri varsa)
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # ekran olmadan da çalışsın
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Yöntemlerin raporda kullanılan adları ve sabit renkleri
MODE_LABELS = {
    "geometric_baseline": "M1 Geometrik DWA",
    "rvo_orca": "M2 RVO/ORCA",
    "isotropic_proxemics": "M3 İzotropik Proxemics",
    "social": "M4 Sosyal Nav + BT",
}
MODE_ORDER = list(MODE_LABELS.keys())
MODE_COLORS = {
    "geometric_baseline": "#9e9e9e",
    "rvo_orca": "#5b8def",
    "isotropic_proxemics": "#f2a93b",
    "social": "#2e9e6a",
}

# Her metrik için sütun adında aranacak anahtar kelimeler.
# Sütun adları biraz farklı olsa bile doğru sütunu bulmak için.
METRICS = [
    # (kısa ad, grafik başlığı, birim, adda geçebilecekler (biri yeter), adda geçmemesi gerekenler)
    ("time", "Görev tamamlama süresi $T_{goal}$", "s", ["time", "goal", "duration"], ["intimate", "personal", "zone"]),
    ("dmin", "Minimum insan mesafesi $d_{min}$", "m", ["min_d", "dmin", "d_min", "min_dist", "min_human", "minimum"], []),
    ("intimate", "Mahrem alan ihlali (<0.45 m)", "s", ["intimate"], []),
    ("personal", "Kişisel alan ihlali (<1.20 m)", "s", ["personal"], []),
    ("group", "Grup (F-formation) ihlali", "adet", ["group"], []),
    ("jerk", "RMS Jerk (sarsıntı)", "m/s³", ["jerk"], []),
]


def find_col(columns, must, must_not, kind):
    """kind: 'mean' veya 'std'. Uygun sütunu bulur, yoksa None döner."""
    for c in columns:
        lc = c.lower()
        if not any(m in lc for m in must):
            continue
        if any(m in lc for m in must_not):
            continue
        is_std = "std" in lc or "sd" == lc.split("_")[-1]
        if kind == "std" and is_std:
            return c
        if kind == "mean" and not is_std:
            return c
    return None


def mode_key(raw):
    raw = str(raw).strip().lower()
    for k in MODE_ORDER:
        if k in raw:
            return k
    return raw


def scenario_short(raw):
    # "S1_corridor_crowd" -> "S1"
    return str(raw).split("_")[0]


def plot_mean_std(stats, out_dir):
    cols = list(stats.columns)
    found = []
    for key, title, unit, must, must_not in METRICS:
        mean_c = find_col(cols, must, must_not, "mean")
        std_c = find_col(cols, must, must_not, "std")
        if mean_c is not None:
            found.append((key, title, unit, mean_c, std_c))

    if not found:
        sys.exit(f"Hiç metrik sütunu bulunamadı. Sütunlar: {cols}")

    print("Bulunan metrikler:")
    for key, _, _, m, s in found:
        print(f"  {key:9s} ortalama='{m}'  std='{s or '-'}'")

    scenarios = sorted(stats["scenario_s"].unique())
    modes = [m for m in MODE_ORDER if m in set(stats["mode_k"])]
    n = len(found)
    ncols = 2 if n > 1 else 1
    nrows = int(np.ceil(n / ncols))
    fig, axes = plt.subplots(nrows, ncols, figsize=(6.2 * ncols, 3.6 * nrows), squeeze=False)

    x = np.arange(len(scenarios))
    width = 0.8 / max(len(modes), 1)

    for i, (key, title, unit, mean_c, std_c) in enumerate(found):
        ax = axes[i // ncols][i % ncols]
        for j, m in enumerate(modes):
            sub = stats[stats["mode_k"] == m].set_index("scenario_s").reindex(scenarios)
            means = sub[mean_c].astype(float).values
            stds = sub[std_c].astype(float).fillna(0).values if std_c else None
            ax.bar(
                x + (j - (len(modes) - 1) / 2) * width,
                means,
                width,
                yerr=stds,
                capsize=3,
                color=MODE_COLORS.get(m, None),
                label=MODE_LABELS.get(m, m),
                edgecolor="white",
                linewidth=0.5,
            )
        ax.set_title(title, fontsize=11)
        ax.set_ylabel(unit)
        ax.set_xticks(x)
        ax.set_xticklabels(scenarios)
        ax.grid(axis="y", alpha=0.3)
        for side in ("top", "right"):  # eski matplotlib (3.1) uyumlu
            ax.spines[side].set_visible(False)
        if key == "dmin":
            # Hall proxemics sınırlarını referans çizgisi olarak göster
            ax.axhline(0.45, color="#d9534f", ls="--", lw=1)
            ax.axhline(1.20, color="#f0ad4e", ls=":", lw=1)
            ax.text(x[0] - 0.45, 0.46, "mahrem 0.45 m", color="#d9534f", fontsize=8, va="bottom", ha="left")
            ax.text(x[0] - 0.45, 1.21, "kişisel 1.20 m", color="#f0ad4e", fontsize=8, va="bottom", ha="left")

    # Boş kalan alt grafikleri gizle
    for k in range(n, nrows * ncols):
        axes[k // ncols][k % ncols].axis("off")

    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=len(modes), frameon=False, fontsize=9)
    trials = ""
    if "trials" in stats.columns:
        trials = f" (her hücre {int(stats['trials'].max())} tekrar, Ortalama ± Std)"
    fig.suptitle("Senaryo × Yöntem metrik karşılaştırması" + trials, fontsize=12)
    fig.tight_layout(rect=(0, 0.05, 1, 0.96))

    for ext in ("png", "svg"):
        p = out_dir / f"detailed_metrics_mean_std.{ext}"
        fig.savefig(p, dpi=160)
        print(f"Kaydedildi: {p}")
    plt.close(fig)


def plot_boxplots(raw, out_dir):
    """Ham koşum verisinde tekrar varsa d_min ve jerk için kutu grafiği."""
    if "goal_reached" in raw.columns:
        # Hedefe ulaşamayan (zaman aşımı) koşumlar dağılıma katılmaz.
        raw = raw[raw["goal_reached"].astype(str).str.lower() == "true"]
    counts = raw.groupby(["scenario_s", "mode_k"]).size()
    if counts.max() < 2:
        print("Ham tabloda her senaryo-yöntem için tek koşum var; kutu grafiği atlandı.")
        print("  (3B Gazebo deneylerini 5-10 tekrarla koşturunca tekrar çalıştır.)")
        return

    cols = list(raw.columns)
    targets = []
    for key, title, unit, must, must_not in METRICS:
        if key not in ("dmin", "jerk"):
            continue
        c = find_col(cols, must, must_not, "mean")
        if c is not None:
            targets.append((key, title, unit, c))
    if not targets:
        print(f"Ham tabloda d_min / jerk sütunu bulunamadı. Sütunlar: {cols}")
        return

    scenarios = sorted(raw["scenario_s"].unique())
    modes = [m for m in MODE_ORDER if m in set(raw["mode_k"])]
    fig, axes = plt.subplots(len(targets), 1, figsize=(10, 3.8 * len(targets)), squeeze=False)

    for i, (key, title, unit, c) in enumerate(targets):
        ax = axes[i][0]
        data, pos, colors = [], [], []
        for si, s in enumerate(scenarios):
            for j, m in enumerate(modes):
                vals = raw[(raw["scenario_s"] == s) & (raw["mode_k"] == m)][c].astype(float).dropna()
                data.append(vals.values)
                pos.append(si * (len(modes) + 1) + j)
                colors.append(MODE_COLORS.get(m, "#888"))
        bp = ax.boxplot(data, positions=pos, widths=0.7, patch_artist=True, showfliers=True,
                        medianprops={"color": "black"})
        for patch, col in zip(bp["boxes"], colors):
            patch.set_facecolor(col)
            patch.set_alpha(0.85)
        centers = [si * (len(modes) + 1) + (len(modes) - 1) / 2 for si in range(len(scenarios))]
        ax.set_xticks(centers)
        ax.set_xticklabels(scenarios)
        ax.set_title(title + " — koşum dağılımı", fontsize=11)
        ax.set_ylabel(unit)
        ax.grid(axis="y", alpha=0.3)
        for side in ("top", "right"):  # eski matplotlib (3.1) uyumlu
            ax.spines[side].set_visible(False)
        if key == "dmin":
            ax.axhline(0.45, color="#d9534f", ls="--", lw=1)

    from matplotlib.patches import Patch

    fig.legend(
        [Patch(color=MODE_COLORS[m]) for m in modes],
        [MODE_LABELS[m] for m in modes],
        loc="lower center",
        ncol=len(modes),
        frameon=False,
        fontsize=9,
    )
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    for ext in ("png", "svg"):
        p = out_dir / f"detailed_boxplots.{ext}"
        fig.savefig(p, dpi=160)
        print(f"Kaydedildi: {p}")
    plt.close(fig)


def load(path):
    df = pd.read_csv(path)
    df.columns = [c.strip() for c in df.columns]
    scen_col = next((c for c in df.columns if "scenario" in c.lower()), df.columns[0])
    mode_col = next(
        (c for c in df.columns if c.lower() in ("mode", "method", "planner", "strategy")),
        df.columns[1],
    )
    df["scenario_s"] = df[scen_col].map(scenario_short)
    df["mode_k"] = df[mode_col].map(mode_key)
    return df


def main():
    root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description="İP-5 ayrıntılı metrik grafikleri")
    ap.add_argument("--stats", default=root / "results" / "experiment_summary_stats.csv")
    ap.add_argument("--raw", default=root / "results" / "experiment_summary.csv")
    ap.add_argument("--out", default=root / "results" / "plots")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    stats_path = Path(args.stats)
    if not stats_path.exists():
        sys.exit(f"Bulunamadı: {stats_path}\nÖnce: python simulation/run_standalone_sim.py --seeds 5")
    plot_mean_std(load(stats_path), out_dir)

    raw_path = Path(args.raw)
    if raw_path.exists():
        plot_boxplots(load(raw_path), out_dir)


if __name__ == "__main__":
    main()
