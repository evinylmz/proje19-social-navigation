# Kampüs Simülasyon Ortamı (`simulation/`)

Bu klasör Gazebo 11 dünyalarını, `pedsim_ros` yaya kalabalığı senaryolarını ve sosyal navigasyon YAML parametrelerini içerir.

## Alt Klasörler
* `config/` — Proxemics (Asimetrik Gaussian + F-formation) maliyet haritası ve `TEB` / `DWA` lokal planlayıcı parametreleri (`social_costmap_params.yaml`).
* `scenarios/` — Kampüs koridoru kalabalık senaryoları (`campus_corridor_crowd.xml`):
  * **S1:** Ders çıkışı çift yönlü öğrenci akışı.
  * **S2:** Duyuru panosu önünde sohbet eden öğrenci grubu (*F-formation*).
  * **S3:** $1.1\text{ m}$ genişliğinde dar sınıf/ofis kapısından çıkan öğrenciyle geçiş önceliği (*right-of-way*) karşılaşması.
  * **S4:** Görev esnasında yeni acil teslimat komutu ile yeniden rota planlama.
* `worlds/` — Gazebo `.world` dosyaları (İP-1 kapsamında kampüs kat planı buraya eklenecektir).

