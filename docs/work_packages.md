# 5 Kişilik Ekip İçin İş Paketleri ve ROS Arayüz Sözleşmesi

Ekip üyelerinin birbirini beklemeden paralel geliştirme yapabilmesi için her iş paketinin yayınladığı (*publish*) ve dinlediği (*subscribe*) ROS Noetic topic'leri aşağıda sabitlenmiştir.

---

## İP-1: Kampüs Simülasyon Ortamı ve Kalabalık Senaryoları
* **Sorumlu:** Evin YILMAZ (`032490093`)
* **Görevler:**
  1. Kampüs koridoru Gazebo `.world` dosyasının ve 2B `gmapping`/`map_server` statik haritasının (`.pgm` + `.yaml`) çıkarılması.
  2. `simulation/scenarios/` altında 4 test senaryosunun (`corridor_crowd`, `student_groups`, `narrow_doorway`, `dynamic_replan`) `pedsim_ros` üzerinde çalıştırılması.
* **Çıktı Topic'leri:** `/odom`, `/scan`, `/tf`, `/pedsim_simulator/simulated_agents`

---

## İP-2: İnsan Algılama, Takip ve Niyet/Hareket Tahmini
* **Sorumlu:** Rojin TOPUZ (`032390078`)
* **Ana Dosyalar:** `human_tracker_node.py`, `intent_predictor_node.py`
* **Görevler:**
  1. İnsan konum/hız durum vektörünün Kalman Filtresi ile düzgünleştirilmesi ve birbirine dönük duran $2+$ kişinin *F-formation* grubu olarak etiketlenmesi.
  2. Sosyal Kuvvet Modeli (SFM) ile $3\text{ s}$ ufuklu yörünge tahmini ve Bayesyen niyet çıkarımı (`WALKING`, `STOPPED_GROUP`, `DOORWAY_CROSSING`, `YIELDING_TO_ROBOT`).
* **Çıktı Topic'leri:** `/campus_robot/tracked_humans`, `/campus_robot/group_formations`, `/campus_robot/predicted_trajectories`

---

## İP-3: Proxemics, Sosyal Maliyet Haritası ve Sosyal Navigasyon
* **Sorumlu:** Meltem CAN (`032490033`)
* **Ana Dosyalar:** `social_velocity_regulator.py`, `simulation/config/social_costmap_params.yaml`
* **Görevler:**
  1. Hall'un Proxemics bölgelerine ve insan hızına göre uzayan Asimetrik Gaussian kişisel alan maliyetinin `move_base` lokal/global maliyet haritasına aktarılması.
  2. Grup merkezlerinin (*o-space*) yüksek maliyetle kapatılarak robotun grubun etrafından dolaşmasının sağlanması.
  3. `TEB Local Planner` parametre optimizasyonu ve insan yakınında kademeli hız düşürme.
* **Çıktı Topic'leri:** `/cmd_vel`, `/move_base/local_costmap/costmap`

---

## İP-4: Görev Planlama (Behavior Tree) ve İnsan-Robot Etkileşimi (HRI)
* **Sorumlu:** Enes ALTUNBAŞ (`032490096`)
* **Ana Dosyalar:** `bt_task_manager.py`
* **Görevler:**
  1. `py_trees` kullanarak çok duraklı kampüs teslimat ağacının (Öğrenci İşleri, Robotik Lab, Dekanlık, Evrak Odası) kurulması.
  2. `/campus_robot/new_task` üzerinden gelen acil komutlarla aktif hedefin kesintisiz güncellenmesi.
  3. Dar kapılarda karşıdan gelen öğrenci varsa kapı girişinde bekleyip yol verme (*Yielding*) ve RViz metin/renk işaretçisiyle HRI niyet bildirimi (`/campus_robot/hri_state`).
* **Çıktı Topic'leri:** `/move_base_simple/goal` (veya `MoveBaseAction`), `/campus_robot/hri_state`

---

## İP-5: Sistem Entegrasyonu, Konfor-Verimlilik Metrikleri ve Analiz
* **Sorumlu:** Elif ÖZDEMİR (`032390100`)
* **Ana Dosyalar:** `metrics_evaluator_node.py`
* **Görevler:**
  1. M1 (Geometrik DWA Baseline), M2 (RVO / ORCA), M3 (İzotropik Proxemics) ve M4 (Önerilen Sosyal Nav + BT) modlarının S1–S4 senaryolarında otomatik test edilmesi.
  2. Görev süresi, yol verimliliği, $d_{\min}$, mahrem/kişisel alan ihlal süreleri, grup ihlali ve sarsıntı (*jerk*) grafiklerinin `results/` altına üretilmesi.
  3. README İlerleme Günlüğü ve final karşılaştırma tablolarının güncellenmesi.

