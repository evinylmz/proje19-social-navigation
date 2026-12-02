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
* `M1 (Geometrik Baseline)` stratejisi $4$ senaryonun tamamında $N_{\text{col}} = 0$ elde etmesine rağmen insanlara **$1\text{–}7\text{ cm}$** mesafeden teğet geçmiş, toplam **$11.2\text{ s}$** boyunca Hall'un mahrem alan sınırını ($< 0.45\text{ m}$) ihlal etmiş ve sohbet eden öğrenci gruplarının ortasından **$3$ kez** geçmiştir.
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
* **DWA (`M1`):** Yalnızca statik/anlık fiziksel engel mesafesini minimize eder; en hızlıdır ancak sosyal farkındalığı yoktur ($11.2\text{ s}$ mahrem ihlal, $3$ grup ihlali).
* **RVO / ORCA (`M2`):** Karşılıklı hız engelleri ile hareketli koridor akışında (`S1`) `M1`'e kıyasla minimum geçiş mesafesini artırmıştır ($0.05\text{ m} \rightarrow 0.12\text{ m}$). Ancak insanların da %50 oranında kaçınma yapacağını varsaydığı ve grup *o-space* kavramını bilmediği için durağan sohbet gruplarının arasına girmiş (`S2`: $5.5\text{ s}$ mahrem ihlal, $1$ grup ihlali) ve dar kapıda geçiş önceliği vermemiştir (`S3`: $2.4\text{ s}$ mahrem ihlal).
* **İzotropik Sosyal Maliyet (`M3`):** Bireysel dairesel mesafeyi koruyarak koridorda mahrem ihlali sıfırlamış, ancak yürüyen insanların arkasını gereksiz şişirdiği için yavaşlamış ve dar kapıda ($1.5\text{ s}$ mahrem ihlal) yetersiz kalmıştır.
* **Önerilen Bütünleşik Mimari (`M4`):** Asimetrik Gaussian + *F-formation* + SFM tahmin + Behavior Tree *yielding* birleşimi sayesinde 4 senaryonun tamamında **$0.0\text{ s}$ mahrem alan ihlali ve $0$ grup ihlali** elde etmiştir.

---

## 3. Deneysel Sonuçlar ve Konfor–Verimlilik Trade-Off Analizi

4 kampüs senaryosunda elde edilen nicel sonuçlar konfor ile görev tamamlama süresi arasındaki ödünleşimi (*trade-off*) açıkça ortaya koymaktadır:

1. **S1 (Ders Çıkışı Kalabalık Koridor):** `M4`, `M1`'e kıyasla görev süresini yalnızca **$+0.7\text{ s}$ ($\%3.1$)** artırırken minimum insan mesafesini **$0.05\text{ m} \rightarrow 0.84\text{ m}$** düzeyine çıkarmış ve $3.3\text{ s}$ olan mahrem alan ihlalini **$0.0\text{ s}$** yapmıştır. Yürüyen insanların arkasını gereksiz şişirmemesi sayesinde `M3`'ten ($23.5\text{ s}$) bile hızlı ($23.2\text{ s}$) tamamlanmıştır.
2. **S2 (Sohbet Eden Öğrenci Grupları):** `M1` en kısa geometrik hat üzerinden giderek her iki grubun da ortasından geçmiş ($N_{\text{group}} = 2$). `M4` grupların *o-space* bölgesini algılayıp koridorun açık şeridinden dolaşarak **$N_{\text{group}} = 0$** ve **$T_{\text{intimate}} = 0.0\text{ s}$** sağlamış; bunun karşılığında yol uzunluğu $\%7$ artarak süre $22.5\text{ s} \rightarrow 27.9\text{ s}$ olmuştur.
3. **S3 ($1.1\text{ m}$ Dar Kapı ve Geçiş Önceliği):** Konfor-verimlilik dengesinin en çarpıcı görüldüğü senaryodur. `M1` kapıdan çıkan öğrencinin yanından $1\text{ cm}$ boşlukla zorla geçerken ($10.2\text{ s}$), `M4`'teki Behavior Tree `DOORWAY_CROSSING` niyetini tespit edip koridor kenarında beklemiş, HRI üzerinden *"Lütfen geçiniz"* sinyali üretmiş ve öğrenci çıktıktan sonra odaya girmiştir. **$4.8\text{ s}$'lik bekleme maliyeti karşılığında minimum mesafe $1.19\text{ m}$ olmuş ve mahrem alan ihlali sıfırlanmıştır.**
4. **S4 (Dinamik Yeni Komut ve Yeniden Planlama):** Görev ortasında gelen `urgent_delivery:robotics_lab` komutu Behavior Tree'nin en yüksek öncelikli dalı tarafından yakalanmış, aktif hedef kesintisiz güncellenmiş ve ilk acil teslimat tamamlandıktan sonra kuyruktaki önceki göreve (`east_hall`) geri dönülmüştür.

---

## 4. Sonuç
Elde edilen bulgular, sosyal farkındalıklı navigasyonun yalnızca lokal bir engel kaçınma problemi olarak değil; **niyet tahmini, grup algısı ve görev düzeyinde geçiş önceliği (Behavior Tree + HRI)** ile birlikte ele alındığında hem güvenli hem de insanlarla uyumlu bir hizmet robotu davranışı ürettiğini göstermektedir.

