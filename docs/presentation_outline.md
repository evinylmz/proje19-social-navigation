# 5 Kişilik Ekip İçin Jüri Sunum ve Canlı Demo Planı (`docs/presentation_outline.md`)

Sunum süresini (ör. 12–15 dakika) 5 ekip üyesine dengeli dağıtmak ve jürinin aradığı tüm değerlendirme kriterlerini doğrudan göstermek için önerilen akış aşağıdadır:

---

## Bölüm 1 — Problem Tanımı ve Robot Tasarımı (Evin YILMAZ · ~2.5 dk)
* **Vurgu:** Neden kampüs koridorunda "çarpışmasızlık" sosyal kabul edilebilirlik için yeterli değildir?
* **Gösterilecek Materyal:**
  * [`simulation/models/campus_service_robot.urdf`](../simulation/models/campus_service_robot.urdf) & [`docs/robot_design_specs.md`](robot_design_specs.md)
  * $0.44\text{ m}$ dairesel şasi çapı ($1.10\text{ m}$ dar kapı uyumu), kütle merkezi ve acil frenlemede devrilme güvenlik katsayısı ($\text{SF}_{\text{tip}} = 5.34$), LiDAR + üst direk RGB-D + 360° HRI LED halkası yerleşimi.
  * [`simulation/worlds/campus_corridor.world`](../simulation/worlds/campus_corridor.world) kampüs kat planı.

---

## Bölüm 2 — İnsan Algılama, Niyet Çıkarımı ve SFM Hareket Tahmini (Rojin TOPUZ · ~2.5 dk)
* **Vurgu:** Deterministik sabit hız (*Constant Velocity*) modelinin koridor kesişimleri ve dar kapılardaki sınırları.
* **Gösterilecek Materyal:**
  * Kalman Filtresi ile çoklu insan takibi ve Kendon *F-formation* grup (*o-space*) tespiti.
  * Sosyal Kuvvet Modeli (SFM) ile $3\text{ s}$ ufuklu yörünge tahmini ve 4 durumlu Bayesyen Niyet Çıkarımı (`WALKING`, `STOPPED_GROUP`, `DOORWAY_CROSSING`, `YIELDING_TO_ROBOT`).

---

## Bölüm 3 — Proxemics, Sosyal Maliyet Haritası ve Alternatif Stratejiler (Meltem CAN · ~2.5 dk)
* **Vurgu:** Hall'un kişisel alan bölgeleri, İzotropik vs. Hıza Duyarlı Asimetrik Gaussian farkı ve `DWA` vs `RVO/ORCA` vs `Sosyal Maliyet` karşılaştırması.
* **Gösterilecek Materyal:**
  * Neden `RVO/ORCA` yürüyen insanlarda iyi çalışsa da duran sohbet gruplarının (*F-formation*) ortasından geçer ve dar kapıda %50 karşılıklılık varsayımı yüzünden sıkışır?
  * İnsan yakınında ve arkadan yaklaşmada hız regülasyonu.

---

## Bölüm 4 — Behavior Tree Görev Planlama ve HRI Canlı Demosu (Enes ALTUNBAŞ · ~3.0 dk)
* **Vurgu:** Sadece engelden kaçma değil; gerçek teslimat görevini insanlarla uyumlu yürütme.
* **Canlı Gösterim (`simulation/interactive_sim_viewer.html` veya Gazebo/RViz):**
  1. `S3: Dar Kapı` senaryosunu açın: `M1 (Geometrik)` modunda robotun öğrenciye $1\text{ cm}$ sürtünerek kapıya daldığını, `M4 (Sosyal + BT)` modunda ise kapı dışında bekleyip *"Lütfen geçiniz"* HRI mesajı vererek $1.19\text{ m}$ güvenli mesafeyle geçtiğini canlı izletin.
  2. Robot giderken **"Acil Evrak: Robotik Lab"** butonuna basın ve koridora fareyle tıklayarak yeni bir sohbet grubu ekleyin; Behavior Tree'nin anlık uyumunu gösterin.

---

## Bölüm 5 — Deneysel Sonuçlar ve Konfor–Verimlilik Trade-Off Tartışması (Elif ÖZDEMİR · ~2.5 dk)
* **Vurgu:** Sayısal kanıtlarla konfor, hedefe ulaşma ve verimlilik dengesi.
* **Gösterilecek Materyal:**
  * [`results/plots/scenario_trajectories.svg`](../results/plots/scenario_trajectories.svg) ve [`results/plots/tradeoff_comparison.svg`](../results/plots/tradeoff_comparison.svg)
  * `M1 (DWA)`, `M2 (RVO/ORCA)`, `M3 (İzotropik)` ve `M4 (Önerilen Sosyal Nav + BT)` tablosu: Önerilen mimarinin tüm mahrem alan ve grup ihlallerini **sıfırlarken** görev süresini kabul edilebilir bir bantta tuttuğunun özeti.

