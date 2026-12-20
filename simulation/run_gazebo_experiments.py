#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
run_gazebo_experiments.py
-------------------------
İP-5 (Elif Özdemir) — 3B Gazebo deneylerini otomatik ve tekrarlı koşturur.

Ne yapar?
  Her senaryo x yöntem x tekrar için:
    1) roslaunch ile tam yığını başlatır (Gazebo + move_base + düğümler),
    2) Behavior Tree'yi senaryonun hedef göreviyle başlatır
       (S4'te belirli bir süre sonra acil görev komutu da gönderir),
    3) robot hedefe ulaşınca (ya da zaman aşımında) her şeyi kapatır,
    4) metrics_evaluator_node her koşum için results/gazebo_runs.csv'ye bir satır yazar.
  Tüm koşumlar bitince:
    5) results/gazebo_summary_stats.csv dosyasını (Ortalama ± Std) üretir,
    6) simulation/plot_detailed_metrics.py ile çubuk + kutu grafiklerini çizer.

Kullanım (Ubuntu 20.04 + ROS Noetic, catkin çalışma alanı source edilmiş olmalı):
  python3 simulation/run_gazebo_experiments.py                  # 4 senaryo x 3 yöntem x 5 tekrar
  python3 simulation/run_gazebo_experiments.py --reps 10
  python3 simulation/run_gazebo_experiments.py --scenarios S3_narrow_doorway --modes social --reps 1 --gui
  python3 simulation/run_gazebo_experiments.py --dry-run         # sadece planı yazdırır
  python3 simulation/run_gazebo_experiments.py --summarize-only  # sadece istatistik + grafik

Notlar:
  * Yarıda kesilirse aynı komutu tekrar çalıştırın: tamamlanmış koşumlar atlanır.
  * --gui ile Gazebo ve RViz pencereleri açılır (demo videosu için). Varsayılan: başsız (hızlı).
  * Launch dosyası şu an 3 yöntemi destekliyor: geometric_baseline (M1),
    isotropic_proxemics (M3), social (M4). rvo_orca (M2) 3B yığında henüz yok.
"""

import argparse
import csv
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"

SCENARIOS = ["S1_corridor_crowd", "S2_student_groups", "S3_narrow_doorway", "S4_dynamic_replan"]
MODES_3D = ["geometric_baseline", "isotropic_proxemics", "social"]

# Senaryo başına bölüm hedefi (Behavior Tree konum adları, behavior_tree.CAMPUS_LOCATIONS).
#   goal  : BT'nin başlangıç görevi (/experiment/initial_tasks); bölüm bu teslimat tamamlanınca biter.
#   urgent: (S4) koşum sırasında gönderilen acil görev ve gönderilme gecikmesi (s).
SCENARIO_PLAN = {
    "S1_corridor_crowd": {"goal": "east_hall"},
    "S2_student_groups": {"goal": "east_hall"},
    "S3_narrow_doorway": {"goal": "dean_office"},
    "S4_dynamic_replan": {"goal": "east_hall", "urgent": ("robotics_lab", 8.0)},
}

RAW_CSV = "gazebo_runs.csv"
STATS_CSV = "gazebo_summary_stats.csv"


# --------------------------------------------------------------------------- yardımcılar
def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def master_running():
    return subprocess.run(["rosnode", "list"], stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode == 0


def ensure_roscore():
    if master_running():
        return None
    log("roscore başlatılıyor...")
    proc = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            preexec_fn=os.setsid)
    for _ in range(40):
        time.sleep(0.5)
        if master_running():
            return proc
    sys.exit("roscore başlatılamadı. ROS ortamı source edildi mi? (source devel/setup.bash)")


def kill_group(proc, timeout=20.0):
    """roslaunch süreç grubunu önce Ctrl+C ile, gerekirse zorla kapatır."""
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=timeout)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass


def cleanup_gazebo():
    for name in ("gzserver", "gzclient"):
        subprocess.run(["pkill", "-f", name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)


def read_rows(path):
    if not path.exists():
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def done_runs(path):
    return {(r["scenario"], r["mode"], str(r.get("run_id"))) for r in read_rows(path)}


# --------------------------------------------------------------------------- tek koşum
class RosIO:
    """Koşturucunun ROS bağlantısı: HRI durumunu dinler, görev komutu gönderir."""

    def __init__(self):
        import rospy
        from std_msgs.msg import String
        self.rospy, self.String = rospy, String
        rospy.init_node("ip5_experiment_runner", anonymous=True, disable_signals=True)
        self.last_hri = ""
        self.hri_seen = False
        rospy.Subscriber("/campus_robot/hri_state", String, self._hri_cb, queue_size=20)
        self.task_pub = rospy.Publisher("/campus_robot/new_task", String, queue_size=5)

    def _hri_cb(self, msg):
        self.last_hri = msg.data
        self.hri_seen = True

    def reset(self):
        self.last_hri, self.hri_seen = "", False

    def send_task(self, task, urgent=True):
        prio = "urgent_delivery" if urgent else "normal_delivery"
        t0 = time.time()
        while self.task_pub.get_num_connections() == 0 and time.time() - t0 < 10.0:
            time.sleep(0.2)
        self.task_pub.publish(self.String(data=f"{prio}:{task}"))
        log(f"   görev gönderildi -> {prio}:{task}")


def run_once(io, scenario, mode, run_id, seed, args, raw_path):
    import rospy
    plan = SCENARIO_PLAN[scenario]
    rospy.set_param("/experiment/goal_task", plan["goal"])
    rospy.set_param("/experiment/initial_tasks", [plan["goal"]])  # BT görev kuyruğu (İP-4)
    rospy.set_param("/experiment/run_id", run_id)
    rospy.set_param("/experiment/seed", seed)
    rospy.set_param("/experiment/output_file", RAW_CSV)
    # Kalabalık düğümü (İP-1) bu tohum ve oranla yaya hız/konumlarını değiştirir:
    rospy.set_param("/experiment/speed_jitter", args.jitter)

    rows_before = len(read_rows(raw_path))
    cmd = ["roslaunch", "campus_social_nav", "campus_social_navigation.launch",
           f"scenario:={scenario}", f"mode:={mode}",
           f"gui:={'true' if args.gui else 'false'}",
           f"launch_rviz:={'true' if args.gui else 'false'}"]
    if not args.original_world:
        # Robotun tepki verdiği insanlar Gazebo'da da aynı yerde görünsün
        cmd += ["world_file:=campus_corridor_synced.world", "sync_gazebo:=true"]
    log_file = open(RESULTS / "gazebo_logs" / f"{scenario}_{mode}_r{run_id}.log", "w")
    io.reset()
    proc = subprocess.Popen(cmd, stdout=log_file, stderr=subprocess.STDOUT, preexec_fn=os.setsid)

    status = "timeout"
    try:
        # 1) Behavior Tree ayağa kalkana kadar bekle
        t0 = time.time()
        while not io.hri_seen:
            if proc.poll() is not None:
                status = "launch_failed"
                return status
            if time.time() - t0 > args.startup_timeout:
                status = "startup_timeout"
                return status
            time.sleep(0.5)
        time.sleep(args.settle)

        # 2) BT, /experiment/initial_tasks ile senaryonun hedefiyle başladı; süre sayımı başlar
        t_start = time.time()
        urgent_sent = "urgent" not in plan

        # 3) Bölüm bitene kadar izle
        while time.time() - t_start < args.timeout:
            if proc.poll() is not None:
                status = "crashed"
                break
            if not urgent_sent and time.time() - t_start >= plan["urgent"][1]:
                io.send_task(plan["urgent"][0], urgent=True)
                urgent_sent = True
            if len(read_rows(raw_path)) > rows_before:
                status = "ok"
                break
            time.sleep(0.5)
    finally:
        kill_group(proc)
        log_file.close()
        cleanup_gazebo()
    if status == "timeout":
        # Robot hareket ettiyse metrik düğümü kapanırken goal_reached=False satırı yazar.
        status = "timeout_recorded" if len(read_rows(raw_path)) > rows_before else "no_motion"
    return status


# --------------------------------------------------------------------------- özet + grafik
def summarize(raw_path, stats_path):
    import pandas as pd
    df = pd.read_csv(raw_path)
    if df.empty:
        log("Özetlenecek koşum yok.")
        return False
    df["goal_reached"] = df["goal_reached"].astype(str).str.lower().eq("true").astype(float)
    ok = df[df["goal_reached"] > 0.5]
    g_all = df.groupby(["scenario", "mode"])
    g = ok.groupby(["scenario", "mode"])
    stats = pd.DataFrame({
        "trials": g_all.size(),
        "success_rate": g_all["goal_reached"].mean().round(2),
        "time_mean_s": g["time_to_goal_s"].mean().round(2),
        "time_std_s": g["time_to_goal_s"].std(ddof=1).round(2),
        "dmin_mean_m": g["min_human_dist_m"].mean().round(3),
        "dmin_std_m": g["min_human_dist_m"].std(ddof=1).round(3),
        "intimate_mean_s": g["intimate_violation_s"].mean().round(2),
        "intimate_std_s": g["intimate_violation_s"].std(ddof=1).round(2),
        "personal_mean_s": g["personal_violation_s"].mean().round(2),
        "personal_std_s": g["personal_violation_s"].std(ddof=1).round(2),
        "group_intrusions_mean": g["group_intrusions"].mean().round(2),
        "collisions_mean": g["collisions"].mean().round(2),
        "rms_jerk_mean": g["rms_jerk"].mean().round(3),
        "rms_jerk_std": g["rms_jerk"].std(ddof=1).round(3),
        "path_efficiency_mean": g["path_efficiency"].mean().round(3),
    }).reset_index()
    stats.to_csv(stats_path, index=False)
    log(f"İstatistik kaydedildi: {stats_path}")
    print(stats.to_string(index=False))
    failed = df[df["goal_reached"] < 0.5]
    if not failed.empty:
        log(f"UYARI: {len(failed)} koşum hedefe ulaşmadı; ortalamalara katılmadı "
            f"(success_rate sütununa bakın).")
    return True


def plot(stats_path, raw_path):
    script = ROOT / "simulation" / "plot_detailed_metrics.py"
    if not script.exists():
        log("plot_detailed_metrics.py bulunamadı, grafik atlandı.")
        return
    subprocess.run([sys.executable, str(script), "--stats", str(stats_path),
                    "--raw", str(raw_path), "--out", str(RESULTS / "plots" / "gazebo")])


# --------------------------------------------------------------------------- ana akış
def main():
    ap = argparse.ArgumentParser(description="İP-5: Tekrarlı 3B Gazebo deneyleri")
    ap.add_argument("--scenarios", nargs="+", default=SCENARIOS, choices=SCENARIOS)
    ap.add_argument("--modes", nargs="+", default=MODES_3D)
    ap.add_argument("--reps", type=int, default=5, help="her hücre için tekrar sayısı (5-10)")
    ap.add_argument("--seed0", type=int, default=42, help="ilk rastgele tohum")
    ap.add_argument("--jitter", type=float, default=0.08, help="yaya hız/konum değişimi (±oran)")
    ap.add_argument("--timeout", type=float, default=150.0, help="koşum başına süre sınırı (s)")
    ap.add_argument("--startup-timeout", type=float, default=90.0)
    ap.add_argument("--settle", type=float, default=3.0, help="hedef göndermeden önce bekleme (s)")
    ap.add_argument("--gui", action="store_true", help="Gazebo + RViz pencerelerini aç")
    ap.add_argument("--original-world", action="store_true",
                    help="senkron dünya yerine Evin'in orijinal dünyasını (actor'lerle) kullan")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--summarize-only", action="store_true")
    ap.add_argument("--fresh", action="store_true", help="eski gazebo_runs.csv'yi yedekleyip sıfırdan başla")
    args = ap.parse_args()

    RESULTS.mkdir(exist_ok=True)
    (RESULTS / "gazebo_logs").mkdir(exist_ok=True)
    raw_path, stats_path = RESULTS / RAW_CSV, RESULTS / STATS_CSV

    if args.summarize_only:
        if summarize(raw_path, stats_path):
            plot(stats_path, raw_path)
        return

    if args.fresh and raw_path.exists():
        backup = raw_path.with_name(f"gazebo_runs_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        raw_path.rename(backup)
        log(f"Eski sonuçlar yedeklendi: {backup.name}")

    unknown = [m for m in args.modes if m not in MODES_3D]
    if unknown:
        log(f"UYARI: launch dosyası şu yöntemleri tanımıyor olabilir: {unknown}")

    plan = [(s, m, r) for s in args.scenarios for m in args.modes for r in range(args.reps)]
    finished = done_runs(raw_path)
    todo = [p for p in plan if (p[0], p[1], str(p[2])) not in finished]
    log(f"Toplam {len(plan)} koşum, {len(plan) - len(todo)} tanesi zaten tamam, {len(todo)} kaldı.")
    if args.dry_run:
        for s, m, r in todo:
            print(f"  {s:20s} {m:20s} tekrar={r}  tohum={args.seed0 + r}")
        return

    core = ensure_roscore()
    io = RosIO()
    failures = []
    try:
        for i, (s, m, r) in enumerate(todo, 1):
            log(f"({i}/{len(todo)}) {s} | {m} | tekrar {r}")
            t0 = time.time()
            status = run_once(io, s, m, r, args.seed0 + r, args, raw_path)
            log(f"   -> {status} ({time.time() - t0:.0f} s)")
            if status not in ("ok", "timeout_recorded"):
                failures.append((s, m, r, status))
    except KeyboardInterrupt:
        log("Durduruldu. Aynı komutla kaldığınız yerden devam edebilirsiniz.")
    finally:
        cleanup_gazebo()
        try:  # elle başlatılan sonraki koşumları etkilemesin
            import rospy
            rospy.delete_param("/experiment")
        except Exception:
            pass
        if core is not None:
            kill_group(core)

    if failures:
        log("Başlatılamayan / çöken koşumlar (logları results/gazebo_logs/ altında):")
        for f in failures:
            print("   ", *f)
    if raw_path.exists() and summarize(raw_path, stats_path):
        plot(stats_path, raw_path)


if __name__ == "__main__":
    main()
