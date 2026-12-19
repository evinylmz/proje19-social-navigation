# Kampüs Binası Sosyal Farkındalıklı Teslimat Robotu
**(Human-Aware Service Robotics with Social Navigation)**

> **Ders:** Robot Tasarımı  
> **Proje Alanı:** Human-Robot Interaction & Social Navigation  
> **Konu Numarası:** `19`  
> **Grup ID:** `G03`  
> **Geliştirme Ortamı:** ROS Noetic · Gazebo 11 · Python 3.8 / C++ · Ubuntu 20.04

![Sosyal Navigasyon vs Geometrik Baseline Animasyonlu Özet](assets/social_vs_baseline_demo.svg)

---

## İçindekiler
1. [Proje Adı, Konu Numarası ve Grup Üyeleri](#01-proje-adı-konu-numarası-ve-grup-üyeleri)
2. [Amaç, Problem Tanımı ve Proje Kapsamı](#02-amaç-problem-tanımı-ve-proje-kapsamı)
3. [Kullanılacak Yöntemler ve Algoritmalar](#03-kullanılacak-yöntemler-ve-algoritmalar)
4. [Yöntem Seçim Gerekçeleri ve Alternatifler](#04-yöntem-seçim-gerekçeleri-ve-alternatifler)
5. [Sistem Mimarisi ve Temel Çalışma Akışı](#05-sistem-mimarisi-ve-temel-çalışma-akışı)
6. [Geliştirme Araçları ve Simülasyon Ortamı](#06-geliştirme-araçları-ve-simülasyon-ortamı)
7. [Kurulum ve Projeyi Çalıştırma Adımları](#07-kurulum-ve-projeyi-çalıştırma-adımları)
8. [Test, Deney, Metrik ve Örnek Çıktılar](#08-test-deney-metrik-ve-örnek-çıktılar)
9. [Yol Haritası ve Düzenli İlerleme Günlüğü](#09-yol-haritası-ve-düzenli-ilerleme-günlüğü)
10. [Araştırma Kaynakları ve Referanslar](#10-araştırma-kaynakları-ve-referanslar)

---

## 01. Proje Adı, Konu Numarası ve Grup Üyeleri

* **Proje Başlığı:** Human-Aware Service Robotics with Social Navigation *(Kampüs Binası Evrak/Kargo Hizmet Robotu)*
* **Proje Alanı:** Human-Robot Interaction & Social Navigation
* **Konu No:** `19`
* **Grup ID:** `G03`

### Grup Üyeleri ve Görev Dağılımı

| # | Ad Soyad | Öğrenci No | E-Posta | Sorumlu Olduğu İş Paketi (Modül) | CV Dosyası |
| :-: | :--- | :---: | :--- | :--- | :---: |
| 1 | **Evin YILMAZ** | `032490093` | 032490093@ogr.uludag.edu.tr | **İP-1:** Kampüs Simülasyon Ortamı ve Kalabalık Senaryoları | [CV (PDF)](cv/Evin_Yilmaz_CV.pdf) |
| 2 | **Rojin TOPUZ** | `032390078` | 032390078@ogr.uludag.edu.tr | **İP-2:** İnsan Algılama, Takip ve Niyet/Hareket Tahmini | [CV (PDF)](cv/Rojin_Topuz_CV.pdf) |
| 3 | **Meltem CAN** | `032490033` | 032490033@ogr.uludag.edu.tr | **İP-3:** Proxemics, Sosyal Maliyet Haritası ve Sosyal Navigasyon | [CV (PDF)](cv/Meltem_Can_CV.pdf) |
| 4 | **Enes ALTUNBAŞ** | `032490096` | 032490096@ogr.uludag.edu.tr | **İP-4:** Görev Planlama (Behavior Tree) ve İnsan-Robot Etkileşimi (HRI) | [CV (PDF)](cv/Enes_Altunbas_CV.pdf) |
| 5 | **Elif ÖZDEMİR** | `032390100` | 032390100@ogr.uludag.edu.tr | **İP-5:** Sistem Entegrasyonu, Konfor-Verimlilik Metrikleri ve Analiz | [CV (PDF)](cv/Elif_Ozdemir_CV.pdf) |

---

## 02. Amaç, Problem Tanımı ve Proje Kapsamı

### Proje Amacı
Bu projenin amacı, ders giriş-çıkış saatlerinde koridorları kalabalıklaşan bir **üniversite kampüs binasında** ofisler, laboratuvarlar ve öğrenci işleri arasında evrak/kargo teslimatı yapan otonom bir hizmet robotunun; **insan algılama, niyet tahmini, sosyal farkındalıklı navigasyon, görev planlama ve insan-robot etkileşimi (HRI)** bileşenlerini bütünleşik şekilde kullanarak görevlerini hem **verimli** hem de **sosyal normlara uygun** biçimde yerine getirmesini sağlamaktır.

### Problem Tanımı
Klasik mobil robot navigasyonu, çevredeki insanları geometrik olarak kaçınılması gereken dinamik engeller olarak modeller. Oysa kampüs koridorları gibi ortak yaşam alanlarında **geometrik olarak çarpışmasız olan her yörünge sosyal açıdan kabul edilebilir değildir:**
* Koridorda sohbet eden iki veya üç öğrencinin (*F-formation*) tam ortasından geçmek geometrik olarak en kısa yol olsa da sosyal bir ihlaldir.
* Yürüyen bir kişinin hemen arkasından yüksek hızla yaklaşmak veya kişisel alanına ($< 1.2\text{ m}$) ani manevrayla girmek konfor ve güven hissini zedeler.
* Dar sınıf/ofis kapılarında veya kör koridor kesişimlerinde geçiş önceliğinin (*right-of-way*) gözetilmemesi kilitlenmelere (*deadlock* / *freezing robot problem*) yol açar.
* İnsanlar sabit hızla hareket eden deterministik engeller değildir; aniden yön değiştirebilir, duyuru panosu önünde durabilir veya robota yol vermek üzere bekleyebilirler.

Bu çalışma, **sosyal açıdan kabul edilebilir ve konforlu hareket** ile **zamanında görev tamamlama verimliliği** arasındaki dengeyi (*trade-off*) nicel metriklerle incelemektedir.

### Proje Kapsamı ve İş Paketleri
1. **İP-1 (Simülasyon ve Senaryo Tasarımı):** Gazebo 11 üzerinde koridor kesişimleri, dar kapılar ve dinlenme alanları içeren kampüs kat planının modellenmesi; `pedsim_ros` ile grup hareketi, ani duruş ve yol verme davranışlarına sahip sanal insanların oluşturulması.
2. **İP-2 (İnsan Algılama ve Niyet Tahmini):** İnsan konum ve hızlarının Kalman Filtresi ile izlenmesi; Sosyal Kuvvet Modeli (*Social Force Model*) ve Bayesyen niyet çıkarımı ile kısa ufuklu yörünge/niyet tahmini yapılması.
3. **İP-3 (Sosyal Navigasyon ve Proxemics):** Hareket yönüne duyarlı Asimetrik Gaussian kişisel alan ve grup etkileşim alanlarının `costmap_2d` katmanı olarak modellenmesi; insan yakınında hız regülasyonu uygulanması.
4. **İP-4 (Behavior Tree ile Görev Planlama ve HRI):** Çok duraklı teslimat görevlerinin önceliklendirilmesi, çalışma anında gelen yeni kullanıcı komutlarıyla rotanın/görevin yeniden planlanması, dar geçitlerde yol verme (*yielding*) ve robot niyetinin görsel/metinsel HRI sinyalleriyle paylaşılması.
5. **İP-5 (Deneysel Değerlendirme):** Klasik geometrik navigasyon ile önerilen sosyal navigasyon mimarisinin farklı kalabalık yoğunluklarında konfor, güvenlik ve verimlilik metrikleriyle karşılaştırılması.

### Klasör Düzeni
```text
├── README.md          # Proje kimliği, mimari, kurulum ve ilerleme günlüğü
├── src/               # ROS Noetic kaynak paketleri (algılama, tahmin, sosyal nav, BT, HRI)
├── simulation/        # Gazebo dünyaları, PedSim kalabalık senaryoları, launch ve YAML ayarları
├── docs/              # Sistem mimarisi detayları, iş paketleri ve rapor dokümanları
├── results/           # Simülasyon logları, metrik CSV çıktıları ve karşılaştırma grafikleri
├── cv/                # Grup üyelerinin özgeçmiş (CV) dosyaları
├── requirements.txt   # Python yazılım bağımlılıkları
├── assets/            # Haritalar, görseller, RViz/Gazebo ekran görüntüleri ve GIF'ler
└── references/        # Akademik kaynakça (.bib) ve literatür inceleme notları
```

---

## 03. Kullanılacak Yöntemler ve Algoritmalar

| Bileşen | Kullanılan Yöntem / Algoritma | Rolü ve Çıktısı |
| :--- | :--- | :--- |
| **Human Detection & Tracking** | **YOLOv8 / OpenCV RGB-D** + 2D LiDAR Füzyonu & **Kalman Filtresi (KF)** | Klasik `leg_detector`'ın dar/kalabalık koridorlardaki hata payını aşmak için görsel-derinlik tespiti ve Kalman Filtresi ile insan konum $(x, y)$, hız $(v_x, v_y)$ ve yönelim $(\theta)$ takibi. |
| **Human Motion Prediction** | **Sosyal Kuvvet Modeli (SFM)** *(Helbing & Molnár)* tabanlı ileri yönlü yörünge projeksiyonu | İnsan-insan, insan-duvar ve insan-robot itici kuvvetlerini hesaba katarak $T_p = 3.0\text{ s}$ ufukta olası insan yörüngelerinin tahmini. |
| **Intent Inference** | **Bayesyen Niyet Çıkarımı (Bayesian Intent Filter)** | Hız değişimi, yönelim ve kapı/grup yakınlığına göre insan durumunun `{Yürüyor, Duruyor/Sohbet, Kapıdan Geçecek, Robota Yol Veriyor}` sınıflarına olasılıksal atanması. |
| **Proxemics & Social Cost Map** | **Asimetrik Gaussian Kişisel Alan** *(Kirby et al.)* + **F-Formation Grup Alanı** | Yürüyen insanın önünde hızla orantılı uzayan eliptik maliyet alanı ve sohbet gruplarının merkezini kapatan sosyal maliyet katmanı (`costmap_2d`). |
| **Global & Local Navigation** | `GlobalPlanner (A*)` + **Sosyal Duyarlı `TEB Local Planner`** + Hız Regülatörü | Global rotanın sosyal maliyet haritası üzerinde oluşturulması ve lokal yörüngenin esnek zaman bantlarıyla optimize edilip insan yakınında hızın düşürülmesi. |
| **Task Planning & HRI** | **Behavior Tree (`py_trees_ros`)** + Dinamik Öncelik Kuyruğu | Çoklu evrak/kargo görev sıralaması, acil kullanıcı komutuyla görev kesme (*preemption*), dar kapıda bekleme/geri çekilme ve HRI durum yayını. |

---

## 04. Yöntem Seçim Gerekçeleri ve Alternatifler

Proje tasarımında deterministik kabullerin sınırları ve literatürdeki alternatif yaklaşımlar karşılaştırılarak yöntem seçimi yapılmıştır:

### 1. İnsan Hareket Tahmini: Deterministik vs. Sosyal / Olasılıksal Modeller
* **Sabit Hız Modeli (Constant Velocity - CV):** Hesaplama maliyeti düşüktür ancak insanların koridor kesişimlerinde yavaşlamasını, dar kapılara yönelmesini veya ani dönüşlerini yakalayamaz.
* **Derin Öğrenme Tabanlı Modeller (Social-LSTM, Trajectron++):** Karmaşık kalabalık örüntülerini öğrenebilir ancak yüksek veri seti bağımlılığı vardır, gerçek zamanlı CPU çalışmasında gecikme yaratabilir ve kampüs içi özel mimariye genellenmesi zordur.
* **Seçim Gerekçesi (SFM + Bayesyen Niyet Çıkarımı):** Sosyal Kuvvet Modeli fiziksel ve sosyal etkileşimleri açıklanabilir parametrelerle gerçek zamanlı çözer; üzerine eklenen Bayesyen niyet filtresi belirsiz insan davranışlarını (durma, yol verme, kapıya yönelme) olasılık dağılımı olarak lokal planlayıcıya aktarır.

### 2. Kişisel Alan (Proxemics) Modelleri: İzotropik vs. Asimetrik ve Grup Duyarlı
* **İzotropik (Dairesel) Enflasyon:** Standart `costmap_2d` engel şişirme yaklaşımıdır. Duran ve koşan insana her yönden aynı mesafeyi uygular; insanın yürüme yönündeki rahatsızlık hissini ve grup içi sosyal bağı temsil edemez.
* **Seçim Gerekçesi (Hıza Duyarlı Asimetrik Gaussian + F-Formation):** İnsanın hareket yönünde $(\sigma_{\text{front}} \propto v)$ uzayan, arkasında ve yanlarında daha dar kalan iki parçalı Gaussian fonksiyonu ile hem güvenlik korunur hem de dar kampüs koridorlarının tamamen tıkanması önlenir. Ayrıca birbirine dönük duran insanların oluşturduğu *o-space* (grup merkezi) yüksek maliyetle kapatılarak grubun etrafından dolaşılması sağlanır.

### 3. Alternatif Navigasyon Stratejileri
| Strateji | Güçlü Yönleri | Sınırları / Zayıf Yönleri | Projedeki Konumu |
| :--- | :--- | :--- | :--- |
| **Klasik Geometrik DWA** | Hızlı, kararlı, düşük işlem yükü | İnsanları statik/basit engel görür, sosyal normları ihlal eder | **Baseline (Karşılaştırma Bazı)** |
| **ORCA / RVO** | Çoklu ajanlarda çarpışmasız simetrik kaçınma | İnsanın da robotla aynı matematiksel kurala göre %50 kaçınma yapacağını varsayar; dalgın öğrencilerde güvensizdir | Değerlendirilen alternatif |
| **DRL (Deep RL Social Nav)** | Uçtan uca öğrenilmiş politikalar | Yüksek eğitim maliyeti, açıklanabilirliği düşük; buna karşın Social Costmap yapısı Ubuntu 20.04 / RTX 3050 donanımında gerçek zamanlı ve deterministik güvenlik sınırıyla çalışır | Kapsam dışı bırakıldı |
| **Social Costmap + Tahminli TEB + Hız Regülasyonu** | Açıklanabilir Proxemics katmanı, yumuşak yörünge deformasyonu, deterministik güvenlik sınırı | Kalabalıkta aşırı muhafazakâr parametre seçilirse *robot donması* yaşanabilir (BT ile çözülür) | **Seçilen Ana Yöntem** |

### 4. Görev Planlama: Sonlu Durum Makinesi (FSM) vs. Behavior Tree (BT)
* Klasik **FSM (`SMACH`)** yapılarında durum sayısı arttıkça (yeni görev gelmesi, batarya kontrolü, dar kapıda bekleme, yol tıkanıklığı kurtarma) durum geçişleri $O(N^2)$ karmaşıklığa ulaşır.
* **Behavior Tree (`py_trees`)** modüler, hiyerarşik ve reaktif *tick* mekanizması sayesinde acil kullanıcı komutlarını ve anlık sosyal etkileşim davranışlarını (*Yield / Pass / Reroute*) mevcut mimariyi bozmadan çalıştırır.

---

## 05. Sistem Mimarisi ve Temel Çalışma Akışı

Sistem, ROS Noetic üzerinde modüler düğümler (*nodes*) halinde çalışacak şekilde tasarlanmıştır:

```mermaid
flowchart TD
    subgraph SIM["Gazebo 11 & PedSim Kampüs Simülasyonu"]
        W["Kampüs Koridor Dünyası\n(Dar Kapılar, Kesişimler)"]
        PED["PedSim İnsan Ajanları\n(Gruplar, Yürüyenler, Bekleyenler)"]
        ROB["Hizmet Robotu\n(LiDAR, RGB-D, Odometri)"]
    end

    subgraph PERC["Algılama ve Tahmin Katmanı (İP-2)"]
        DET["Human Tracker Node\n(Kalman Filter)"]
        PRED["Motion & Intent Predictor\n(SFM + Bayesian Intent)"]
    end

    subgraph PLAN["Karar, Görev ve HRI Katmanı (İP-4)"]
        CMD["Kullanıcı Görev Arayüzü\n(/delivery_request)"]
        BT["Behavior Tree Task Manager\n(py_trees_ros)"]
        HRI["HRI Durum & Niyet Bildirimi\n(Görsel/Sesli Gösterge & /hri_state)"]
    end

    subgraph NAV["Sosyal Navigasyon Katmanı (İP-3)"]
        SCM["Social & Group Costmap Layer\n(Asymmetric Gaussian + F-Formation)"]
        MB["move_base\n(Global A* + TEB Local Planner)"]
        VEL["Sosyal Hız Regülatörü\n(/cmd_vel filtreleme)"]
    end

    subgraph EVAL["Kayıt ve Değerlendirme (İP-5)"]
        MET["Metrics & Logger Node\n(Proxemics, Konfor, Verimlilik)"]
    end

    ROB --> DET
    PED --> DET
    DET --> PRED
    CMD --> BT
    PRED --> BT
    PRED --> SCM
    BT --> MB
    BT --> HRI
    SCM --> MB
    MB --> VEL
    VEL --> ROB
    DET --> MET
    ROB --> MET
    BT --> MET
```

### Temel Çalışma Döngüsü
1. **Algılama (`human_tracker_node`):** Robot sensörleri ve simülasyon algılayıcılarından gelen verilerle koridordaki bireyler ve sohbet grupları konum/hız vektörleriyle izlenir.
2. **Tahmin (`intent_predictor_node`):** Her insan için önümüzdeki $3\text{ s}$ içindeki olası yörünge ve davranış niyeti (`walking`, `grouping`, `door_crossing`, `yielding`) hesaplanır.
3. **Görev ve Etkileşim Yönetimi (`bt_task_manager_node`):** Behavior Tree aktif teslimat kuyruğunu yürütür. Dar kapıda karşıdan gelen insan algılandığında *Yield (Bekle ve Yol Ver)* dalını tetikler; kullanıcıdan yüksek öncelikli yeni evrak komutu gelirse aktif hedefi kesintisiz günceller ve HRI durumunu yayınlar.
4. **Sosyal Navigasyon (`social_costmap` + `move_base`):** Kişisel alanlar ve grup bölgeleri maliyet haritasına işlenir; TEB planlayıcı sosyal maliyeti minimize eden yumuşak bir rota üretir ve insan yakınında robotun maksimum hızı kademeli olarak sınırlandırılır.
5. **Ölçüm (`metrics_evaluator_node`):** Tüm görev boyunca konfor ihlalleri ve görev verimlilik metrikleri gerçek zamanlı kaydedilerek `results/` altına aktarılır.

---

## 06. Geliştirme Araçları ve Simülasyon Ortamı

* **İşletim Sistemi:** Ubuntu 20.04 LTS (Focal Fossa) / WSL2 / Docker destekli ortam
* **Robotik Ara Katman (Middleware):** ROS Noetic Ninjemys
* **3B Fizik ve Kalabalık Simülatörü:** Gazebo 11 (Classic) + `pedsim_ros` (Sosyal kuvvet tabanlı yaya simülasyonu)
* **Robot Platformu:** Özgün tasarlanmış diferansiyel sürüşlü kampüs teslimat robotu ([`campus_service_robot.urdf`](simulation/models/campus_service_robot.urdf) — $0.44\text{ m}$ gövde çapı, $0.96\text{ m}$ yükseklik, kilitli evrak kabini, 360° LiDAR, üst direk RGB-D kamera ve 360° HRI durum LED halkası; detaylı mekanik/kinematik/devrilme hesapları için [`docs/robot_design_specs.md`](docs/robot_design_specs.md); opsiyonel `TurtleBot3 Waffle Pi` desteği)
* **Görselleştirme:** RViz (Sosyal maliyet haritası, tahmin edilen insan yörüngeleri, grup alanları ve HRI durum işaretçileri)
* **Programlama Dilleri ve Kütüphaneler:** Python 3.8 (`rospy`, `py_trees`, `numpy`, `scipy`, `matplotlib`, `pandas`) ve C++ (`costmap_2d`, `tf2`)

### Canlı ROS Noetic + Gazebo 11 + RViz Görünümleri (Ubuntu 20.04)

| Gazebo 11 3B Kampüs Koridoru ve Aktörler | Üst Direk RGB-D Kamera & YOLOv8 Algılama |
| :---: | :---: |
| ![Gazebo 11 Kampüs Koridoru](assets/gazebo_campus_corridor.png) | ![RGB-D YOLOv8 İnsan Tespiti](assets/robot_rgbd_yolo_view.png) |

![RViz Canlı Sosyal Maliyet Haritası, F-Formation ve Görev Kesmesi](assets/rviz_social_nav_live.gif)

---

## 07. Kurulum ve Projeyi Çalıştırma Adımları

### 1. Ön Koşullar ve ROS Bağımlılıkları
Ubuntu 20.04 üzerinde ROS Noetic ve gerekli navigasyon paketlerini yükleyin:
```bash
sudo apt update
sudo apt install -y ros-noetic-desktop-full \
  ros-noetic-navigation \
  ros-noetic-teb-local-planner \
  ros-noetic-turtlebot3 \
  ros-noetic-turtlebot3-simulations \
  ros-noetic-py-trees-ros \
  python3-pip
```

### 2. Repository ve Catkin Çalışma Alanı Kurulumu
```bash
# Depoyu klonlayın ve Python bağımlılıklarını kurun
git clone https://github.com/evinylmz/proje19-social-navigation.git
cd proje19-social-navigation
pip3 install -r requirements.txt

# ROS paketi ve simülasyon klasörünü catkin_ws içine bağlayın
mkdir -p ~/catkin_ws/src
ln -s "$(pwd)/src/campus_social_nav" ~/catkin_ws/src/campus_social_nav
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source ~/catkin_ws/devel/setup.bash
```

### 3. Simülasyonu ve Görev Yöneticisini Çalıştırma

#### A) ROS Noetic + Gazebo 11 Tam Yığın Çalıştırma (Ubuntu 20.04)
```bash
# Terminal 1: Kampüs Gazebo dünyası, statik harita, algılama/tahmin, sosyal navigasyon ve BT görev yöneticisi
export TURTLEBOT3_MODEL=waffle_pi
# Gerçek sensör algılama moduyla (YOLOv8 / OpenCV RGB-D + LiDAR) 3B Gazebo aktörlerini izlemek için:
roslaunch campus_social_nav campus_social_navigation.launch use_builtin_crowd:=false use_sensor_detector:=true mode:=social

# Terminal 2: Çalışma anında yeni/acil teslimat görevi gönderin (Örnek)
rostopic pub -1 /campus_robot/new_task std_msgs/String "data: 'urgent_delivery:robotics_lab'"
```
> **Baseline Karşılaştırma Modu:** Geometrik baz navigasyonu test etmek için `mode:=geometric_baseline` veya `mode:=isotropic_proxemics` argümanıyla çalıştırabilirsiniz.

#### B) Hızlı Çapraz Platform Deney, Birim Test & Canlı Görsel Simülatör
Aynı `campus_social_nav_core` çekirdek algoritmalarını kullanarak 4 senaryo × 3 strateji karşılaştırmasını ve birim testlerini tek komutla çalıştırabilirsiniz:
```bash
# 12 koşumluk S1-S4 deney tablosunu ve SVG grafiklerini üret
python simulation/run_standalone_sim.py

# Çekirdek algoritmaların birim testlerini doğrula
python -m unittest discover -s tests -v
```
* **Canlı Etkileşimli Görsel Simülatör:** Tarayıcınızda [simulation/interactive_sim_viewer.html](simulation/interactive_sim_viewer.html) dosyasını açarak 4 stratejiyi (`DWA`, `RVO/ORCA`, `İzotropik`, `Sosyal Nav + BT`) canlı izleyebilir, koridora tıklayarak yeni sohbet eden öğrenciler ekleyebilir ve anlık acil teslimat komutu gönderebilirsiniz.
* **Robot Tasarım Hesapları, Teknik Rapor ve Sunum Planı:**
  * Mekanik, kinematik, tork ve devrilme kararlılığı analizi: [docs/robot_design_specs.md](docs/robot_design_specs.md)
  * Kuramsal denklemler ve *trade-off* raporu: [docs/project_report.md](docs/project_report.md)
  * 5 kişilik jüri sunum planı ve slaytları: [docs/presentation_outline.md](docs/presentation_outline.md) · [PowerPoint (.pptx)](docs/Proje19_G03_Sosyal_Navigasyon_Sunum.pptx) · [Sunum (.pdf)](docs/Proje19_G03_Sosyal_Navigasyon_Sunum.pdf)

---

## 08. Test, Deney, Metrik ve Örnek Çıktılar

### Geometrik Güvenlik vs. Sosyal Kabul Edilebilirlik Tartışması
Minimum engel mesafesi ($d_{\min} > r_{\text{robot}}$) ve çarpışmasızlık ($N_{\text{col}} = 0$) yalnızca **fiziksel güvenliği** garanti eder. Bir robot $0.35\text{ m}$ mesafeden hızla geçerek hiçbir insana çarpmadan hedefe ulaşabilir; ancak bu durum mahrem alanı ihlal eder, sohbet eden grupları böler ve insanlarda kaçınma stresi oluşturur. Bu nedenle projemizde geometrik metriklerin yanı sıra aşağıdaki **sosyal konfor metrikleri** tanımlanmıştır:

### Değerlendirme Metrikleri

1. **Verimlilik ve Görev Başarımı:**
   * **Görev Tamamlama Süresi ($T_{\text{goal}}$):** Teslimat başlangıcından bitişine geçen süre ($\text{s}$).
   * **Yol Verimliliği ($\eta_{\text{path}}$):** En kısa geometrik yolun gerçekte kat edilen yola oranı $\eta_{\text{path}} = L_{\text{opt}} / L_{\text{actual}} \in (0, 1]$.
2. **Geometrik Güvenlik:**
   * **Çarpışma Sayısı ($N_{\text{col}}$)** ve insanlara olan **Minimum Mesafe ($d_{\min}$)**.
3. **Sosyal Konfor ve Kabul Edilebilirlik:**
   * **Proxemics İhlal Süreleri:** Hall sınıflandırmasına göre Mahrem Alan ($d < 0.45\text{ m}$) ve Kişisel Alan ($0.45\text{ m} \le d < 1.2\text{ m}$) içinde geçirilen toplam süre ($T_{\text{intimate}}, T_{\text{personal}}$).
   * **Grup İhlal Sayısı ($N_{\text{group}}$):** Sohbet eden öğrenci gruplarının *o-space* etkileşim çemberine girilme sayısı.
   * **Hareket Yumuşaklığı (Jerk / Sarsıntı):** Robotun ani fren ve manevralarının ölçüsü $J = \frac{1}{T}\int_0^T \|\dddot{\mathbf{p}}(t)\|^2 dt$.

### Test Senaryoları ve 4 Stratejili Simülasyon Sonuçları (`results/experiment_summary.csv`)
Deneyler 4 temel kampüs senaryosunda (`S1`: Ders Çıkışı Kalabalık Koridor, `S2`: Sohbet Eden Öğrenci Grupları, `S3`: $1.1\text{ m}$ Dar Sınıf Kapısı Geçiş Önceliği, `S4`: Anlık Acil Komutla Görev Değişimi) **4 alternatif navigasyon stratejisiyle** (`M1`: Geometrik DWA, `M2`: Karşılıklı Hız Engelleri RVO/ORCA, `M3`: İzotropik Kişisel Alan, `M4`: Önerilen Sosyal Nav + Tahmin + BT) koşturulmuştur:

| Senaryo | Yöntem | $T_{\text{goal}}\ (\text{s})$ | $\eta_{\text{path}}$ | $d_{\min}\ (\text{m})$ | $T_{\text{intimate}}\ (\text{s})$ | $T_{\text{personal}}\ (\text{s})$ | $N_{\text{group}}$ |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **S1: Kalabalık Koridor** | M1: Geometrik DWA | 22.5 | 1.00 | 0.05 | 3.3 | 4.4 | 0 |
| **S1: Kalabalık Koridor** | M2: RVO / ORCA | 22.6 | 1.00 | 0.12 | 2.0 | 5.6 | 0 |
| **S1: Kalabalık Koridor** | M3: İzotropik Proxemics | 23.5 | 1.00 | 0.69 | 0.0 | 3.2 | 0 |
| **S1: Kalabalık Koridor** | **M4: Önerilen Sosyal Nav + BT** | **23.2** | **1.00** | **0.84** | **0.0** | **2.8** | **0** |
| **S2: Öğrenci Grupları** | M1: Geometrik DWA | 22.5 | 1.00 | 0.05 | 3.3 | 3.9 | 2 |
| **S2: Öğrenci Grupları** | M2: RVO / ORCA | 24.4 | 1.00 | 0.02 | 5.5 | 4.1 | 1 |
| **S2: Öğrenci Grupları** | M3: İzotropik Proxemics | 29.5 | 0.93 | 0.52 | 0.0 | 9.6 | 0 |
| **S2: Öğrenci Grupları** | **M4: Önerilen Sosyal Nav + BT** | **27.9** | **0.93** | **0.62** | **0.0** | **8.3** | **0** |
| **S3: Dar Kapı (1.1m)** | M1: Geometrik DWA | 10.2 | 1.00 | 0.01 | 2.3 | 1.8 | 0 |
| **S3: Dar Kapı (1.1m)** | M2: RVO / ORCA | 8.6 | 1.00 | 0.10 | 2.4 | 1.6 | 0 |
| **S3: Dar Kapı (1.1m)** | M3: İzotropik Proxemics | 12.6 | 1.00 | 0.25 | 1.5 | 2.9 | 0 |
| **S3: Dar Kapı (1.1m)** | **M4: Önerilen Sosyal Nav + BT** | **15.0** | **1.00** | **1.19** | **0.0** | **0.6** | **0** |
| **S4: Dinamik Yeni Görev** | M1: Geometrik DWA | 33.6 | 1.00 | 0.07 | 2.3 | 1.6 | 1 |
| **S4: Dinamik Yeni Görev** | M2: RVO / ORCA | 32.0 | 0.98 | 0.10 | 4.9 | 2.1 | 1 |
| **S4: Dinamik Yeni Görev** | M3: İzotropik Proxemics | 36.0 | 0.99 | 0.51 | 0.0 | 4.3 | 0 |
| **S4: Dinamik Yeni Görev** | **M4: Önerilen Sosyal Nav + BT** | **36.3** | **0.98** | **0.52** | **0.0** | **4.3** | **0** |

### Konfor, Hedefe Ulaşma ve Verimlilik Trade-Off Yorumu
* **Geometrik güvenliğin yetersizliği (`M1`):** Hiçbir senaryoda fiziksel çarpışma yapmamış ($N_{\text{col}} = 0$) ve en kısa yoldan ilerlemiştir; ancak insanlara **$1\text{–}7\text{ cm}$** kadar yaklaşmış, toplam **$11.2\text{ s}$ mahrem alan ihlali** yapmış ve sohbet eden öğrenci gruplarının ortasından **$3$ kez** geçmiştir.
* **Karşılıklı Hız Engellerinin (`M2: RVO/ORCA`) sınırları:** Hareketli koridor akışında (`S1`) `M1`'e göre dinamik kaçınmayı iyileştirse de ($d_{\min}: 0.05\text{ m} \rightarrow 0.12\text{ m}$), insanların %50 oranında kenara çekileceğini varsaydığı ve *F-formation* grup algısı olmadığı için durağan öğrenci gruplarının arasına girmiş (`S2`, `S4`) ve dar kapıda geçiş üstünlüğünü ihlal etmiştir (`S3`).
* **İzotropik (`M3`) vs. Önerilen Sosyal Navigasyon + BT (`M4`):** Sabit dairesel alan kullanan `M3`, yürüyen insanların arkasında gereksiz şişkinlik yarattığı için `S1` ve `S2`'de `M4`'ten daha yavaş kalmış; dar kapıda *yielding* davranışı olmadığı için `S3`'te $1.5\text{ s}$ mahrem alan ihlali yapmıştır. `M4` ise dar kapıda $4.8\text{ s}$ bekleyerek minimum insan mesafesini **$1.19\text{ m}$** düzeyine çıkarmış ve **4 senaryonun tamamında mahrem alan ile grup ihlallerini sıfırlamıştır ($0.0\text{ s}$, $0$ grup ihlali).**

![Senaryo Bazlı Yörünge Karşılaştırması](results/plots/scenario_trajectories.svg)

![Konfor ve Verimlilik Trade-Off Analizi](results/plots/tradeoff_comparison.svg)

---

## 09. Yol Haritası ve Düzenli İlerleme Günlüğü

### Proje Yol Haritası
* **Faz 1 (Kurulum & Tasarım):** GitHub depo düzeni, literatür taraması, sistem mimarisi ve kampüs Gazebo haritasının oluşturulması.
* **Faz 2 (Simülasyon & Algılama):** `pedsim_ros` kalabalık senaryolarının entegrasyonu, insan takip düğümü ve SFM/Bayesyen niyet tahmini modülünün geliştirilmesi.
* **Faz 3 (Sosyal Navigasyon):** Asimetrik Gaussian kişisel alan ve *F-formation* grup maliyet katmanının `move_base` + `TEB` ile entegrasyonu.
* **Faz 4 (Behavior Tree & HRI):** Çoklu teslimat görev planlayıcısı, dinamik komut kesmeleri, dar kapıda yol verme ve HRI göstergelerinin eklenmesi.
* **Faz 5 (Deneyler & Raporlama):** M1–M4 yöntemlerinin S1–S4 senaryolarında çoklu koşum testleri, konfor-verimlilik *trade-off* analizi ve final teslimi.

### İlerleme Günlüğü

| TARİH | YAPILAN ÇALIŞMA | MEVCUT DURUM / SORUN | SONRAKİ ADIM |
| :---: | :--- | :--- | :--- |
| `2026-11-11` | Proje konusu (`Konu 19`) seçimi, Grup `G03` kaydı ve ilk GitHub repo kurulumu. | İskelet dosya yapısı ve ilk `README.md` taslağı oluşturuldu. | Gazebo'da kampüs koridor ortamının ve robot modelinin ayağa kaldırılması. |
| `2026-11-26` | 5 kişilik iş paketleri netleştirildi; `campus_corridor.world`, 2B PGM haritası, Kalman takip, SFM + Bayesyen niyet çıkarımı, Asimetrik Gaussian/F-formation maliyet katmanı ve Behavior Tree kodlandı. | M1 (DWA), M2 (RVO/ORCA), M3 (İzotropik) ve M4 (Sosyal Nav + BT) stratejileri S1–S4 senaryolarında doğrulandı; `experiment_summary.csv` ve SVG grafikleri üretildi. | Özgün robot URDF modeli, tork/devrilme hesapları ve canlı etkileşimli simülatörün tamamlanması. |
| `2026-11-26` | ROS Noetic dahili kalabalık simülatörü (`campus_crowd_sim_node.py`), `move_base` + RViz konfigürasyonu, HTML5 canlı etkileşimli simülatör, birim testleri ve teknik rapor (`docs/project_report.md`) eklendi. | Tüm çekirdek modüller birim testlerinden geçti; hem ROS Noetic + Gazebo hem de bağımsız görsel simülasyon katmanı çalışır durumda. | Özgün robot URDF modeli, tork/devrilme hesapları ve RVO/ORCA karşılaştırmasının eklenmesi. |
| `2026-11-26` | Özgün `campus_service_robot.urdf` modeli, mekanik/kinematik/devrilme analizi (`robot_design_specs.md`), `RVO/ORCA` alternatif planlayıcısı, GitHub CI akışı ve 5 kişilik sunum planı tamamlandı. | 4 strateji × 4 senaryo (16 koşum) karşılaştırma tablosu ve 7 birim testi başarıyla doğrulandı. | 3B yürüyen Gazebo aktörleri, RGB-D/YOLO sensör algılama, PointCloud2 costmap köprüsü ve çoklu tekrarlı istatistiklerin eklenmesi. |
| `2026-11-26` | `campus_corridor.world` içine 3B yürüyen `<actor>` öğrenciler ve grup modelleri, URDF RGB-D derinlik kamerası, `rgbd_human_detector_node.py`, `PointCloud2` costmap köprüsü, `MoveBaseAction` + renkli HRI halkası ve 80 koşumluk `Mean ± Std` istatistiksel analiz (`experiment_summary_stats.csv`) eklendi. | 8 birim testi ve 80 Monte Carlo senaryo koşumu tamamlandı; M4 tüm rastgele tekrarlarda mahrem ve grup ihlallerini sıfırladı. | Ubuntu 20.04 üzerinde Gazebo + RViz ekran kaydının alınması ve CV dosyalarının eklenmesi. |
| `2026-12-02` | Ubuntu 20.04 üzerinde tam yığın ROS Noetic + Gazebo 11 + RViz doğrulaması yapıldı; URDF 360° LiDAR yuvası ve sarhoş tekerlek sürtünmesi, `GlobalPlanner` / `TebLocalPlannerROS` parametreleri ve `/map` statik duvar maskelemesi iyileştirildi; canlı Gazebo, RViz GIF ve YOLOv8 RGB-D ekran kayıtları `assets/` altına eklendi. | Robot gerçek 3B fizik ve sensör döngüsünde çok duraklı teslimat, *F-formation* etrafından sosyal kaçınma ve acil görev kesmesini hatasız yürütüyor. | Grup üyelerinin PDF CV dosyalarının `cv/` klasörüne eklenmesi ve jüri sunumu provası. |
| `2026-12-19` | İP-2 düzeltmeleri (kararlı kimlik ataması, tek kullanımlık tespitler, iki yönlü kapı tahmini), CI'ın Ubuntu 24.04'e sabitlenmesi ve İP-2 tahmin ufku deneyi (`simulation/run_horizon_experiment.py`). | Planlayıcı tahminin yalnızca ilk 1.8 s'sini kullanıyor; 1.8 s üzerindeki ufuklar navigasyonu değiştirmiyor. Kapı geçişi tahmin hatası bulunup düzeltildi; 11 birim testi geçiyor. Ayrıntılar: `results/README.md`. | Tahmin ufkunun 1.8 s'ye indirilmesi ya da planlayıcı örnekleme noktalarının genişletilmesi (İP-3 ile birlikte). |

---

## 10. Araştırma Kaynakları ve Referanslar

Detaylı literatür özetleri [literature_notes.md](references/literature_notes.md) dosyasında, BibTeX formatındaki kaynakça ise [references.bib](references/references.bib) içerisinde yer almaktadır.

1. **Hall, E. T. (1966).** *The Hidden Dimension.* Doubleday. *(Proxemics ve kişisel alan bölgelerinin kuramsal temeli)*
2. **Helbing, D., & Molnár, P. (1995).** Social force model for pedestrian dynamics. *Physical Review E*, 51(5), 4282–4286. *(İnsan hareket dinamiği ve etkileşim kuvvetleri modeli)*
3. **Kirby, R., Simmons, R., & Forlizzi, J. (2009).** COMPANION: A constraint-optimizing method for person-acceptable navigation. *IEEE RO-MAN*, 607–612. *(Asimetrik Gaussian kişisel alan ve insan uyumlu navigasyon kısıtları)*
4. **Kendon, A. (1990).** *Conducting Interaction: Patterns of Behavior in Focused Encounters.* Cambridge University Press. *(Grup etkileşimlerinde F-formation ve o-space kavramı)*
5. **Kruse, T., Pandey, A. K., Alami, R., & Kirsch, A. (2013).** Human-aware robot navigation: A survey. *Robotics and Autonomous Systems*, 61(12), 1726–1743. *(Konfor, doğallık ve sosyallik ölçütleri taraması)*
6. **Lu, D. V., Hershberger, D., & Smart, W. D. (2014).** Layered costmaps for context-sensitive navigation. *IEEE/RSJ IROS*, 709–715. *(Katmanlı sosyal maliyet haritası mimarisi)*
7. **Colledanchise, M., & Ögren, P. (2018).** *Behavior Trees in Robotics and AI: An Introduction.* CRC Press. *(Reaktif görev planlama ve Behavior Tree mimarisi)*
8. **Mavrogiannis, C., Baldini, F., Wang, A., et al. (2023).** Core challenges of social robot navigation: A survey. *ACM Transactions on Human-Robot Interaction*, 12(3), 1–39. *(Modern sosyal navigasyon metrikleri ve niyet tahmini zorlukları)*

