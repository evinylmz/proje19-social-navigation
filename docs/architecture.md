# Sistem Mimarisi ve Behavior Tree Akışı

## 1. Behavior Tree (Görev ve Sosyal Etkileşim Ağacı)

Kampüs teslimat robotunun karar katmanı `py_trees` üzerinde aşağıdaki öncelik sırasıyla (*Selector / Fallback*) çalışır:

```mermaid
flowchart TD
    ROOT["Root: Parallel / Reactive Selector"]
    URG["Sequence: Acil Komut Kontrolü"]
    URG_C["Condition: Yeni Acil Görev Var mı?"]
    URG_A["Action: Kuyruğu Güncelle & HRI Bildir"]

    YIELD["Sequence: Dar Kapı Geçiş Önceliği"]
    YIELD_C["Condition: Dar Kapıda Karşıdan Gelen İnsan Var mı?"]
    YIELD_A["Action: Kenarda Bekle (Yield) & 'Lütfen Geçin' Sinyali"]

    DELIV["Sequence: Aktif Teslimat Yürütme"]
    DELIV_C["Condition: Kuyrukta Görev Var mı?"]
    DELIV_A["Action: Sosyal Navigasyon ile Hedefe Git (move_base)"]

    IDLE["Action: Evrak Odasında Bekle (Idle)"]

    ROOT --> URG
    ROOT --> YIELD
    ROOT --> DELIV
    ROOT --> IDLE

    URG --> URG_C
    URG --> URG_A
    YIELD --> YIELD_C
    YIELD --> YIELD_A
    DELIV --> DELIV_C
    DELIV --> DELIV_A
```

## 2. ROS Noetic Düğüm ve Topic Özeti

| ROS Düğümü | Girdi Topic'leri | Çıktı Topic'leri | Frekans |
| :--- | :--- | :--- | :---: |
| `human_tracker_node` | `/scan`, `/pedsim_simulator/simulated_agents` | `/campus_robot/tracked_humans`, `/campus_robot/group_formations` | $10\text{ Hz}$ |
| `intent_predictor_node` | `/campus_robot/tracked_humans`, `/odom` | `/campus_robot/predicted_trajectories` | $10\text{ Hz}$ |
| `bt_task_manager` | `/campus_robot/new_task`, `/campus_robot/predicted_trajectories` | `/move_base/goal`, `/campus_robot/hri_state` | $2\text{ Hz}$ |
| `social_velocity_regulator` | `/move_base/cmd_vel`, `/campus_robot/tracked_humans` | `/cmd_vel` | $20\text{ Hz}$ |
| `metrics_evaluator_node` | `/odom`, `/campus_robot/tracked_humans`, `/campus_robot/group_formations` | `results/experiment_summary.csv` | $10\text{ Hz}$ |

