# Kampüs Simülasyon Ortamı (`simulation/`)

Bu klasör Gazebo 11 dünyalarını, `pedsim_ros` yaya kalabalığı senaryolarını ve sosyal navigasyon YAML parametrelerini içerir.

## Alt Klasörler
* `config/` — Proxemics (Asimetrik Gaussian + F-formation) maliyet haritası ve `TEB` / `DWA` lokal planlayıcı parametreleri (`social_costmap_params.yaml`).
* `scenarios/` — Kampüs koridoru kalabalık senaryoları (`campus_corridor_crowd.xml`):
  * **S1:** Ders çıkışı çift yönlü öğrenci akışı.
  * **S2:** Duyuru panosu önünde sohbet eden öğrenci grubu (*F-formation*).
  * **S3:** $1.1\text{ m}$ genişliğinde dar sınıf/ofis kapısından çıkan öğrenciyle geçiş önceliği (*right-of-way*) karşılaşması.
  * **S4:** Görev esnasında yeni acil teslimat komutu ile yeniden rota planlama.
* `worlds/campus_corridor.world` — 3B kampüs koridoru, dar kapılı Dekanlık ofisi, Robotik Lab, duyuru panosu, *F-formation* sohbet grubu ve yürüyen Gazebo `<actor>` öğrencileri.
* `models/campus_service_robot.urdf` — 360° LiDAR, üst direk RGB-D kamera ve HRI LED halkasına sahip özgün diferansiyel sürüşlü teslimat robotu modeli.
* `interactive_sim_viewer.html` & `run_standalone_sim.py` — Canlı HTML5 etkileşimli simülatör ve 80 koşumluk otomatik deney betiği.

