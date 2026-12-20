# Teknik Proje Raporu
## Kampüs Binası Sosyal Farkındalıklı Teslimat Robotu (*Human-Aware Service Robotics with Social Navigation*)

---

## 1. Giriş ve Motivasyon
Üniversite kampüsleri, hastaneler ve kamu binaları gibi insanlarla paylaşılan iç mekânlarda çalışan hizmet robotları için temel başarı ölçütü yalnızca hedef noktaya çarpışmasız ulaşmak değildir. Ders giriş ve çıkış saatlerinde yoğunlaşan koridorlarda insanlar sabit veya önceden programlanmış engeller gibi davranmaz; ikili-üçlü sohbet grupları (*F-formations*) oluşturur, duyuru panoları önünde aniden durur, dar sınıf kapılarından koridora çıkar veya robotla karşılaştıklarında geçiş önceliği (*right-of-way*) kararını beklerler.

Bu projede, kampüs birimleri (Öğrenci İşleri, Dekanlık, Robotik Laboratuvarı, Doğu Koridoru) arasında evrak ve kargo taşıyan bir mobil robot için **algılama, niyet tahmini, sosyal maliyet haritası, Behavior Tree tabanlı görev planlama ve insan-robot etkileşimi (HRI)** bileşenlerini bütünleştiren bir ROS Noetic mimarisi geliştirilmiştir.

---

## 2. Kuramsal Tartışma ve Tasarım Soruları

### 2.1 Geometrik Güvenlik Ölçütleri Sosyal Kabul Edilebilirliği Ne Ölçüde Temsil Eder?
Klasik robotik literatüründe güvenlik, çarpışma sayısının sıfır olması ($N_{\text{col}} = 0$) ve minimum mesafenin fiziksel temas sınırının üzerinde kalması ($d_{\min} > 0$) ile tanımlanır. Ancak deneylerimiz bu ölçütün **gerekli fakat yetersiz** olduğunu nicel olarak kanıtlamıştır:
* `M1 (Geometrik Baseline)` stratejisi $4$ senaryonun tamamında $N_{\text{col}} = 0$ elde etmesine rağmen insanlara **$1\text{–}7\text{ cm}$** mesafeden teğet geçmiş, toplam **$11.3\text{ s}$** boyunca Hall'un mahrem alan sınırını ($< 0.45\text{ m}$) ihlal etmiş ve sohbet eden öğrenci gruplarının ortasından **$3$ kez** geçmiştir.
* Bir insanın yanından $5\text{ cm}$ mesafeyle $0.85\text{ m/s}$ hızla geçen veya iki kişinin yüz yüze konuşmasını bölen bir robot, geometrik olarak "güvenli" olsa da psikolojik rahatsızlık, irkilme ve güvensizlik yaratır. Dolayısıyla sosyal kabul edilebilirlik; **Proxemics alan ihlal süreleri, grup bütünlüğüne saygı (*o-space* korunumu), görüş alanı farkındalığı ve hız yumuşaklığı** ile ölçülmelidir.

### 2.2 İnsan Davranışının Deterministik Kabul Edilmesinin Sınırları
Sabit hız (*Constant Velocity*) varsayımı insanı doğrusal hareket eden bir rijit cisim olarak kabul eder. Kampüs ortamında bu kabul üç temel noktada çöker:
1. **Kesişim ve Dar Kapılar (`S3`):** Sınıf içinden kapıya yürüyen öğrencinin koridora çıkıp çıkmayacağı yalnızca konumundan değil, yönelim ve kapı yakınlığından çıkarılabilir.
2. **Ani Karar Değişimleri (`S1`):** Yürüyen bir öğrencinin panonun önünde aniden durması deterministik doğrusal projeksiyonda yanlış pozitif/negatif maliyet bölgeleri üretir.
3. **Karşılıklı Etkileşim (Reciprocity):** Robot yaklaştığında bazı insanlar kenara çekilerek yol verirken (`YIELDING_TO_ROBOT`), dalgın öğrenciler yürümeye devam eder. Projemizde kullanılan **Sosyal Kuvvet Modeli (SFM) + Bayesyen Niyet Çıkarımı**, bu belirsizliği olasılık dağılımı üzerinden ele alarak lokal planlayıcıya öngörülü bir maliyet alanı sunar.

### 2.3 Kişisel Alan Modellerinin Çeşitliliği
* **İzotropik (Dairesel) Model (`M3`):** İnsanın çevresine her yönde eşit yarıçaplı Gaussian maliyet atar:
  $$C_{\text{iso}}(x, y) = A \exp\left(-\frac{(x - x_h)^2 + (y - y_h)^2}{2\sigma^2}\right)$$
  Bu model duran bireylerde makul çalışsa da yürüyen insanın önündeki rahatsızlık alanını küçük, arkasındaki alanı ise gereksiz büyük tutarak dar koridorları tıkar.
* **Hıza Duyarlı Asimetrik Gaussian + Grup Modeli (`M4`):** Kirby vd. (2009) ve Kendon (1990) yaklaşımları birleştirilerek insanın yerel koordinat ekseninde $(x_l, y_l)$ ön standart sapma hızla orantılı büyütülmüştür ($\sigma_{\text{front}} = \sigma_0 + k_v v_h$):
  $$C_{\text{asym}}(x_l, y_l) = A \exp\left(-\left(\frac{x_l^2}{2\sigma_x^2} + \frac{y_l^2}{2\sigma_{\text{side}}^2}\right)\right), \quad \sigma_x = \begin{cases}\sigma_{\text{front}}, & x_l \ge 0 \\ \sigma_{\text{back}}, & x_l < 0\end{cases}$$
  Ayrıca sohbet grubu üyelerinin merkezinde tanımlanan **o-space** maliyeti $C_{\text{group}}$ ile grup içi geçişler kapatılmıştır.

### 2.4 Alternatif Navigasyon Stratejilerinin Deneysel Karşılaştırılması
* **DWA (`M1`):** Yalnızca statik/anlık fiziksel engel mesafesini minimize eder; en hızlıdır ancak sosyal farkındalığı yoktur ($11.3\text{ s}$ mahrem ihlal, $3$ grup ihlali).
* **RVO / ORCA (`M2`):** Karşılıklı hız engelleri ile hareketli koridor akışında (`S1`) `M1`'e kıyasla minimum geçiş mesafesini artırmıştır ($0.05\text{ m} \rightarrow 0.13\text{ m}$). Ancak insanların da %50 oranında kaçınma yapacağını varsaydığı ve grup *o-space* kavramını bilmediği için durağan sohbet gruplarının arasına girmiş (`S2`: $5.2\text{ s}$ mahrem ihlal, $1$ grup ihlali) ve dar kapıda geçiş önceliği vermemiştir (`S3`: $2.3\text{ s}$ mahrem ihlal).
* **İzotropik Sosyal Maliyet (`M3`):** Bireysel dairesel mesafeyi koruyarak koridorda mahrem ihlali sıfırlamış, ancak yürüyen insanların arkasını gereksiz şişirdiği için yavaşlamış ve dar kapıda ($1.6\text{ s}$ mahrem ihlal) yetersiz kalmıştır.
* **Önerilen Bütünleşik Mimari (`M4`):** Asimetrik Gaussian + *F-formation* + SFM tahmin + Behavior Tree *yielding* birleşimi sayesinde 4 senaryonun tamamında **$0.0\text{ s}$ mahrem alan ihlali ve $0$ grup ihlali** elde etmiştir.

---

## 3. Deneysel Sonuçlar ve Konfor–Verimlilik Trade-Off Analizi

4 kampüs senaryosunda elde edilen nicel sonuçlar konfor ile görev tamamlama süresi arasındaki ödünleşimi (*trade-off*) açıkça ortaya koymaktadır:

1. **S1 (Ders Çıkışı Kalabalık Koridor):** `M4`, `M1`'e kıyasla görev süresini yalnızca **$+0.7\text{ s}$ ($\%3.1$)** artırırken minimum insan mesafesini **$0.05\text{ m} \rightarrow 0.84\text{ m}$** düzeyine çıkarmış ve $3.4\text{ s}$ olan mahrem alan ihlalini **$0.0\text{ s}$** yapmıştır. Yürüyen insanların arkasını gereksiz şişirmemesi sayesinde `M3`'ten ($23.5\text{ s}$) bile hızlı ($23.2\text{ s}$) tamamlanmıştır.
2. **S2 (Sohbet Eden Öğrenci Grupları):** `M1` en kısa geometrik hat üzerinden giderek her iki grubun da ortasından geçmiş ($N_{\text{group}} = 2$). `M4` grupların *o-space* bölgesini algılayıp koridorun açık şeridinden dolaşarak **$N_{\text{group}} = 0$** ve **$T_{\text{intimate}} = 0.0\text{ s}$** sağlamış; bunun karşılığında görev süresi $22.5\text{ s} \rightarrow 29.6\text{ s}$ ($+7.1\text{ s}$, $+\%31.7$) artmıştır. Bu, mutlak olarak en büyük süre maliyetidir.
3. **S3 ($1.1\text{ m}$ Dar Kapı ve Geçiş Önceliği):** Konfor-verimlilik dengesinin en çarpıcı görüldüğü senaryodur. `M1` kapıdan çıkan öğrencinin yanından $1\text{ cm}$ boşlukla zorla geçerken ($10.2\text{ s}$), `M4`'teki Behavior Tree `DOORWAY_CROSSING` niyetini tespit edip koridor kenarında beklemiş, HRI üzerinden *"Lütfen geçiniz"* sinyali üretmiş ve öğrenci çıktıktan sonra odaya girmiştir. **$4.8\text{ s}$'lik bekleme maliyeti karşılığında minimum mesafe $1.17\text{ m}$ olmuş ve mahrem alan ihlali sıfırlanmıştır.** Süre artışı oransal olarak en yüksek değerdir ($+\%47.3$).
4. **S4 (Dinamik Yeni Komut ve Yeniden Planlama):** Görev ortasında gelen `urgent_delivery:robotics_lab` komutu Behavior Tree'nin en yüksek öncelikli dalı tarafından yakalanmış, aktif hedef kesintisiz güncellenmiş ve ilk acil teslimat tamamlandıktan sonra kuyruktaki önceki göreve (`east_hall`) geri dönülmüştür. Bu senaryoda `M4`, `M1`'e kıyasla $+2.8\text{ s}$ ($+\%8.2$) daha uzun sürede tamamlarken mahrem alan ihlalini $2.3\text{ s}$'den $0.0\text{ s}$'ye, grup ihlalini $1$'den $0$'a indirmiş ve minimum mesafeyi $0.07\text{ m}$'den $0.53\text{ m}$'ye çıkarmıştır.

### 3.1 İstatistiksel Deney Sonuçları ve Eleştirel Trade-Off Analizi (İP-5)

*Hazırlayan: Elif Özdemir — İP-5: Sistem Entegrasyonu, Konfor–Verimlilik Metrikleri ve Analiz*

#### 3.1.1 Deney Düzeni

Dört navigasyon stratejisi (`M1` Geometrik DWA, `M2` RVO/ORCA, `M3` İzotropik Proxemics, `M4` Önerilen Sosyal Nav + BT) dört senaryoda (`S1` kalabalık koridor, `S2` sohbet eden öğrenci grupları, `S3` dar kapı, `S4` dinamik yeniden planlama) karşılaştırılmıştır. Her senaryo–yöntem çifti 5 farklı rastgele tohumla koşturulmuş (toplam $4 \times 4 \times 5 = 80$ koşum), yaya hızları ve durma noktaları her koşumda yaklaşık $\pm\%8$ oranında değiştirilmiştir. Sonuçlar `Ortalama ± Standart Sapma` olarak `results/experiment_summary_stats.csv` dosyasında, grafikler ise `results/plots/detailed_metrics_mean_std.png` dosyasında yer almaktadır.

**Tablo 1 — Senaryo bazında sonuçlar (5 tekrar, Ortalama ± Std)**

| Senaryo | Yöntem | $T_{\text{goal}}$ (s) | $d_{\min}$ (m) | Mahrem ihlal (s) | Kişisel ihlal (s) | Grup ihlali |
|---|---|---|---|---|---|---|
| `S1` | `M1` | 22.50 ± 0.00 | 0.051 ± 0.003 | 3.40 ± 0.06 | 4.28 | 0 |
|  | `M2` | 22.62 ± 0.07 | 0.126 ± 0.005 | 2.12 ± 0.12 | 5.54 | 0 |
|  | `M3` | 23.52 ± 0.04 | 0.688 ± 0.003 | 0.00 ± 0.00 | 3.18 | 0 |
|  | `M4` | 23.20 ± 0.09 | **0.844 ± 0.006** | **0.00 ± 0.00** | **2.68** | 0 |
| `S2` | `M1` | 22.50 ± 0.00 | 0.049 ± 0.004 | 3.40 ± 0.09 | 3.84 | 2 |
|  | `M2` | 24.10 ± 0.21 | 0.042 ± 0.016 | 5.18 ± 0.32 | 4.20 | 1 |
|  | `M3` | 29.10 ± 1.08 | 0.468 ± 0.126 | 0.60 ± 1.20 | 8.70 | 0 |
|  | `M4` | 29.64 ± 3.15 | **0.606 ± 0.044** | **0.00 ± 0.00** | 9.32 | **0** |
| `S3` | `M1` | 10.18 ± 0.04 | 0.016 ± 0.015 | 2.22 ± 0.07 | 1.86 | 0 |
|  | `M2` | 8.60 ± 0.06 | 0.109 ± 0.009 | 2.34 ± 0.05 | 1.62 | 0 |
|  | `M3` | 12.54 ± 0.20 | 0.223 ± 0.077 | 1.64 ± 0.48 | 2.86 | 0 |
|  | `M4` | 15.00 ± 0.33 | **1.167 ± 0.030** | **0.00 ± 0.00** | **0.66** | 0 |
| `S4` | `M1` | 33.60 ± 0.00 | 0.069 ± 0.006 | 2.28 ± 0.17 | 1.60 | 1 |
|  | `M2` | 31.66 ± 1.04 | 0.117 ± 0.027 | 4.66 ± 0.96 | 2.04 | 1 |
|  | `M3` | 36.60 ± 1.20 | 0.502 ± 0.023 | 0.00 ± 0.00 | 4.84 | 0 |
|  | `M4` | 36.36 ± 0.17 | **0.527 ± 0.003** | **0.00 ± 0.00** | 4.44 | **0** |

**Tablo 2 — Dört senaryonun toplamı**

| Yöntem | Toplam süre (s) | `M1`'e göre süre farkı | Toplam mahrem ihlal (s) | Toplam kişisel ihlal (s) | Toplam grup ihlali | $d_{\min}$ aralığı (m) |
|---|---|---|---|---|---|---|
| `M1` | 88.78 | — | 11.30 | 11.58 | 3 | 0.016 – 0.069 |
| `M2` | 86.98 | $-\%2.0$ | 14.30 | 13.40 | 2 | 0.042 – 0.126 |
| `M3` | 101.76 | $+\%14.6$ | 2.24 | 19.58 | 0 | 0.223 – 0.688 |
| `M4` | 104.20 | $+\%17.4$ | **0.00** | 17.10 | **0** | **0.527 – 1.167** |

#### 3.1.2 Bulgu 1 — Geometrik güvenlik, sosyal kabul edilebilirliği temsil etmiyor

`M1`, yalnızca çarpışmadan kaçınmayı hedefleyen bir yöntem olarak dört senaryoda da hedefe ulaştı. Ancak minimum insan mesafesi hiçbir senaryoda $0.07\text{ m}$'yi geçmedi; `S3` dar kapısında yalnızca $1.6 \pm 1.5\text{ cm}$ oldu. Dört senaryoda toplam **$11.3\text{ s}$** mahrem alan ($< 0.45\text{ m}$) ihlali ve **3** grup (*F-formation*) ihlali üretti. Yani `M1`, klasik bir güvenlik denetiminden "çarpışma yok" sonucuyla geçerken insanların fiilen rahatsız olacağı bir davranış sergiliyor.

`M2` (RVO/ORCA) yayaların hareketini öngördüğü hâlde sosyal açıdan `M1`'den daha iyi değil: toplam mahrem ihlal süresi $14.3\text{ s}$ ile dört yöntem içinde **en yüksek** değer. `S2`'de minimum mesafesi ($0.042\text{ m}$) `M1`'den bile düşük. Bu, çarpışma geometrisini iyileştirmenin sosyal konforu otomatik olarak iyileştirmediğini gösteriyor.

#### 3.1.3 Bulgu 2 — Konforun zaman maliyeti senaryoya bağlı

`M4`'ün `M1`'e göre ek süre maliyeti senaryodan senaryoya büyük farklılık gösteriyor:

- **`S1` (koridor):** $+0.70\text{ s}$ ($+\%3.1$). Neredeyse bedava bir konfor kazancı; $d_{\min}$ $0.05\text{ m}$'den $0.84\text{ m}$'ye çıkıyor.
- **`S4` (dinamik görev):** $+2.76\text{ s}$ ($+\%8.2$).
- **`S3` (dar kapı):** $+4.82\text{ s}$ ($+\%47.3$). **Oransal olarak en yüksek maliyet.** Robot kapıdan çıkan öğrenciye geçiş önceliği verip bekliyor ve $1.6\text{ cm}$ yerine $1.17\text{ m}$ mesafe koruyor.
- **`S2` (öğrenci grupları):** $+7.14\text{ s}$ ($+\%31.7$). **Mutlak olarak en yüksek maliyet.** Robot grupların ortasından geçmek yerine etraflarından dolaşıyor.

Dört senaryo toplamında `M4`, `M1`'den $\%17.4$ daha yavaş. Buna karşılık mahrem alan ihlalini $11.3\text{ s}$'den $0.0\text{ s}$'ye, grup ihlalini $3$'ten $0$'a indiriyor. Trade-off'un en ağır olduğu durumlar (`S2`, `S3`), sosyal normun en belirgin olduğu durumlardır: grup bütünlüğüne saygı ve kapıda geçiş önceliği.

#### 3.1.4 Bulgu 3 — Önerilen yöntem, sosyal güvenlikte istatistiksel olarak kararlı

`M4`, 20 koşumun **tamamında** $0.00 \pm 0.00\text{ s}$ mahrem ihlal ve $0$ grup ihlali verdi. Minimum mesafesinin standart sapması en fazla $0.044\text{ m}$. Yani rastgele yaya davranışı altında sosyal güvenlik garantisi bozulmuyor.

Buna karşın **görev süresi** `S2`'de belirgin şekilde değişken: $29.64 \pm 3.15\text{ s}$ (deneylerdeki en yüksek standart sapma). Grupların konumu ve yayaların hızı değiştiğinde robotun dolaşma rotası da değişiyor. Bu, önerilen yöntemin "güvenliği sabit tutup süreyi esnetme" eğiliminde olduğunu gösteriyor. Teslimat süresi garantisi gereken bir uygulamada bu değişkenlik ayrıca ele alınmalıdır.

#### 3.1.5 Bulgu 4 — Kişisel alan ihlal süresi de yanıltıcı bir ölçüt olabilir

Toplam kişisel alan ($< 1.20\text{ m}$) ihlal süresinde `M4` ($17.1\text{ s}$), `M1`'den ($11.6\text{ s}$) **daha kötü** görünüyor. En büyük fark `S2`'de: `M4` $9.32\text{ s}$ ile o senaryodaki en yüksek değere sahip.

Bu sonuç, `M4`'ün daha rahatsız edici olduğu anlamına gelmiyor. Bu metrik, robotun $1.2\text{ m}$ içinde **ne kadar süre** kaldığını ölçüyor; **ne kadar yaklaştığını** ölçmüyor. `M1` insanların santimetreler yanından hızla geçip kısa sürede uzaklaşırken, `M4` grupların etrafından daha yavaş ve uzun bir yayla dolaşıyor ($d_{\min} = 0.61\text{ m}$). Bu da $0.45$–$1.20\text{ m}$ bandında daha uzun süre kalmasına yol açıyor.

Bu bulgu, ödevin temel sorusunu bir adım öteye taşıyor: Yalnızca geometrik güvenlik ölçütleri değil, **tek boyutlu proxemics ölçütleri de** sosyal kabul edilebilirliği tek başına temsil edemiyor. Konfor değerlendirmesi en az iki boyutu birlikte ele almalı: **yakınlığın derinliği** ($d_{\min}$, mahrem ihlal) ve **maruz kalma süresi** (kişisel ihlal). Örneğin, ihlal süresini mesafeyle ağırlıklandıran bir ölçüt ($\int \max(0,\, 1.2 - d(t))\, dt$ gibi) iki boyutu tek bir değerde birleştirebilir.

Öte yandan `S2`'deki yüksek değer, sosyal maliyet haritasının gruplar etrafında $1.2\text{ m}$ boşluk bırakmadığını da gösteriyor. Koridor geometrisi buna izin vermiyor olabilir. Gruplar için *o-space* yarıçapının ayarlanması gelecek çalışma olarak önerilir.

#### 3.1.6 Ablasyon — Davranış Ağacı ve anizotropik model ne katıyor?

`M3` (izotropik proxemics) ile `M4` arasındaki fark, önerilen anizotropik maliyet modeli ile Davranış Ağacı'nın katkısını gösteriyor:

- **`S1` ve `S4`'te `M4` hem daha hızlı hem daha güvenli:** `S1`'de $0.32\text{ s}$, `S4`'te $0.24\text{ s}$ daha kısa süre; buna rağmen daha yüksek $d_{\min}$. İzotropik model yürüyen insanların arkasındaki boş alanı da gereksiz yere "pahalı" sayarken, anizotropik model bu alanı kullanabiliyor.
- **`S3`'te `M4` daha yavaş ($+2.46\text{ s}$) ama `M3`'ün $1.64\text{ s}$ mahrem ihlalini sıfırlıyor:** Bu kazanç, geçiş önceliğini tanıyan Davranış Ağacı'ndan geliyor. Yalnızca maliyet haritası kullanan `M3`, dar kapıda öğrenciyle karşılaşmaktan kaçınamıyor.
- **`S2`'de `M3`'ün $0.60 \pm 1.20\text{ s}$ mahrem ihlali**, bazı koşumlarda grup üyelerine fazla yaklaştığını gösteriyor. `M4` bunu da sıfırlıyor.

#### 3.1.7 Sınırlılıklar

1. Tablo 1'deki sonuçlar 2B Python simülatöründen alınmıştır. 3B Gazebo + `move_base` tekrarları Bölüm 3.1.9'da ayrıca raporlanmıştır.
2. Her koşul için 5 tekrar, ortalamaları raporlamak için yeterli olsa da istatistiksel anlamlılık testi için sınırlıdır.
3. RMS Jerk (sarsıntı) metriği yalnızca 3B deneylerde raporlanmıştır (Bölüm 3.1.9).
4. Sosyal konfor, gerçek insanlardan alınan geri bildirimle değil, Hall'un proxemics eşikleriyle ölçülmüştür. Bu eşikler kültüre ve bağlama göre değişebilir.

#### 3.1.8 Özet

Önerilen yöntem (`M4`), dört senaryonun tamamında ve 20 koşumun hepsinde mahrem alan ve grup ihlalini sıfırlarken toplam görev süresini $\%17.4$ artırmaktadır. Bu maliyetin büyük kısmı, sosyal normların en çok önem taşıdığı iki durumda (grupların etrafından dolaşma ve kapıda geçiş önceliği) ortaya çıkmaktadır. Deneyler ayrıca hem geometrik güvenlik ölçütlerinin hem de tek başına kullanılan süre tabanlı proxemics ölçütlerinin sosyal konforu eksik temsil ettiğini göstermektedir. Bu nedenle sosyal navigasyon değerlendirmesinde yakınlık derinliği ve maruz kalma süresinin birlikte ele alınması önerilmektedir.

#### 3.1.9 3B Gazebo Doğrulaması (İP-5)

2B bulguların gerçekçi bir robot yığınında da geçerli olup olmadığını görmek için deneyler Gazebo 11 + ROS Noetic + `move_base` ortamında tekrarlanmıştır (`simulation/run_gazebo_experiments.py`). Düzen: 4 senaryo × 3 yöntem (`M1` DWA, `M3` izotropik proxemics, `M4` sosyal + BT) × 5 tekrar = **60 koşum**. Her tekrarda insanların başlangıç konumu ve hızı farklı bir tohumla (seed = 42 + r, ±%8) rastgele bozulmuştur. Ham veri: `results/gazebo_runs.csv`, özet: `results/gazebo_summary_stats.csv`, grafikler: `results/plots/gazebo/`. (`M2` ORCA yalnızca 2B simülatörde uygulanmıştır.)

**Tablo 2 — 3B Gazebo sonuçları, 4 senaryonun ortalaması (her yöntem 20 koşum)**

| Yöntem | Başarı | $T_{goal}$ (s) | $d_{min}$ (m) | Mahrem ihlal (s) | Kişisel ihlal (s) | Grup ihlali | Çarpışma | RMS Jerk |
|---|---|---|---|---|---|---|---|---|
| `M1` Geometrik DWA | %100 | 33.7 | 0.22 | 4.4 | 4.4 | 1.00 | 2.00 | 1.91 |
| `M3` İzotropik | %100 | 49.5 | 0.39 | 5.4 | 16.2 | 0.05 | 0.35 | 3.52 |
| `M4` Sosyal + BT | %100 | 49.0 | 0.37 | 6.8 | 14.5 | 0.20 | 0.20 | 3.51 |

**Bulgular:**

- **Çarpışma ve grup ihlali belirgin şekilde azalıyor.** Koşum başına çarpışma `M1`'de 2.0 iken `M4`'te 0.2'ye (−%90), grup ihlali 1.0'dan 0.2'ye düşmüştür. En net örnek `S2`'dir: `M1` her koşumda öğrenci grubunun içinden geçerken ($d_{min} = 0$, 2 grup ihlali, 2 çarpışma) `M4` grubun etrafından dolaşmış, hiç çarpışma ve grup ihlali olmamıştır ($d_{min} = 0.42$ m).
- **Zaman maliyeti 3B'de daha yüksek.** `M4`, `M1`'e göre ortalama $+\%45$ daha uzun sürmüştür (S1: +20.9 s, S2: +16.7 s, S3: +3.6 s, S4: +20.0 s). 2B'deki $+\%17.4$'e göre artışın iki olası nedeni vardır: `M1`'in insanları algılamadan düz gitmesi (aşağıdaki sınırlılık 1) ve sosyal yöntemlerin `move_base` ile yavaşlayıp yeniden planlaması.
- **Kişisel alan paradoksu 3B'de de tekrarlandı.** `M4`'ün kişisel alan ihlal süresi `M1`'den uzundur (14.5 s vs 4.4 s). `M1` insanların arasından hızla geçtiği için kısa süre ama sıfır mesafeyle ihlal yaparken, `M4` yavaşlayıp bekledikleri için ihlal süresi uzar. Bu, Bulgu 4'ü bağımsız bir ortamda doğrulamaktadır.
- **Sosyal yöntemler daha sarsıntılı.** RMS Jerk `M1`'de 1.91, `M4`'te 3.51'dir. Kaçınma manevraları ve TEB planlayıcısının sık hız değişimleri yumuşaklığı düşürmektedir.
- **`S3` kapı senaryosunda üç yöntem de güvenli** (çarpışma 0, mahrem ihlal 0, $d_{min} \approx 0.87$ m); fark yalnızca süredir.

**3B'ye özgü sınırlılıklar (dürüst değerlendirme):**

1. 3B'deki insan modelleri kalabalık simülatörü tarafından kinematik olarak taşınan, yalnızca görsel modellerdir; robota yol vermezler ve lazer tarayıcı tarafından algılanmazlar. Bu nedenle `M1` insanları hiç görmeden düz gider (S1/S2'de süre sapması 0), sosyal yöntemler ise insan konumlarını takip topiğinden alır. Karşılaştırma bu açıdan sosyal yöntemlerin lehinedir.
2. İnsanlar robota doğru yürümeye devam ettiği için `S1` ve `S4`'te `M4` de ihlal yaşamıştır. Özellikle `S4`'te `M4`'ün mahrem ihlal süresi (16.9 s) `M1`'den (6.6 s) yüksektir: robot acil göreve geçip yeniden planlarken kalabalıkta yavaşlamakta ve yaklaşan insanlara daha uzun süre maruz kalmaktadır. 2B'deki “mahrem ihlal = 0” sonucu, insanların robottan kaçınmadığı 3B ortamda korunamamıştır.
3. Sonuç olarak 3B deneyler, 2B'deki ana yönü (daha az çarpışma ve grup ihlali karşılığında daha uzun süre) doğrularken, mahrem alan güvencesinin insan davranış modeline bağlı olduğunu göstermektedir. Reaktif insan modeli (ör. Social Force) eklenmesi bir sonraki adım olarak önerilmektedir.

---

## 4. Sonuç
Elde edilen bulgular, sosyal farkındalıklı navigasyonun yalnızca lokal bir engel kaçınma problemi olarak değil; **niyet tahmini, grup algısı ve görev düzeyinde geçiş önceliği (Behavior Tree + HRI)** ile birlikte ele alındığında hem güvenli hem de insanlarla uyumlu bir hizmet robotu davranışı ürettiğini göstermektedir.

