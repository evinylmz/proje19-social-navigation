# Literatür İnceleme Notları (`references/literature_notes.md`)

Bu doküman, proje yönergesinde araştırılması istenen 8 temel başlığın kuramsal çerçevesini ve projemizdeki karşılığını özetler.

---

## 1. Proxemics (Kişisel Alan Kuramı)
* **Kaynak:** Hall (1966) — *The Hidden Dimension*
* **Özeti:** İnsanların çevresindeki kişilerarası mesafeleri 4 eşmerkezli bölgeye ayırır:
  * **Mahrem Alan (Intimate Space):** $d < 0.45\text{ m}$ (Fiziksel temas ve yüksek rahatsızlık bölgesi — robot kesinlikle girmemelidir).
  * **Kişisel Alan (Personal Space):** $0.45\text{ m} \le d < 1.2\text{ m}$ (Yakın arkadaş etkileşimi — robot yalnızca zorunlu dar geçişlerde düşük hızla teğet geçebilir).
  * **Sosyal Alan (Social Space):** $1.2\text{ m} \le d < 3.6\text{ m}$ (Normal koridor geçiş bölgesi).
  * **Kamusal Alan (Public Space):** $d \ge 3.6\text{ m}$.
* **Sınırları:** Kültür, ortam yoğunluğu (kampüs koridoru vs. açık alan), insanın hareket hızı ve robota aşinalık düzeyi bu yarıçapları dinamik olarak değiştirir. Sabit dairesel yarıçap tek başına yetersizdir.

## 2. Social Cost Map & Grup Etkileşimi (F-Formations)
* **Kaynaklar:** Kirby et al. (2009), Kendon (1990), Lu et al. (2014)
* **Özeti:** Yürüyen bir insanın kişisel alanı hareket yönünde uzayan **Asimetrik Gaussian** fonksiyonuyla modellenir. Birden fazla insan karşılıklı durup sohbet ettiğinde (*F-formation*), ortalarında oluşan ortak etkileşim alanına **o-space** denir. Sosyal maliyet haritası hem bireylerin asimetrik alanlarını hem de grup merkezindeki *o-space* bölgesini yüksek maliyetlendirerek robotun grubun ortasından değil dışından dolaşmasını sağlar.

## 3. Human Motion Prediction & Intent Inference
* **Kaynaklar:** Helbing & Molnár (1995), Mavrogiannis et al. (2023)
* **Özeti:** İnsan hareketini sabit hızlı deterministik doğru parçası kabul etmek koridor kesişimlerinde ve kapı önlerinde başarısız olur. **Sosyal Kuvvet Modeli (SFM)** her yayayı hedefine çeken bir arzu kuvveti ve duvarlardan/diğer insanlardan iten sosyal kuvvetlerin bileşkesi olarak modeller. **Niyet çıkarımı (Intent Inference)** ise gözlenen hız ve yönelim geçmişinden insanın kapıya mı yöneleceğini, grupta mı duracağını yoksa robota yol mu vereceğini olasılıksal olarak kestirir.

## 4. Behavior Tree, Task Planning & HRI
* **Kaynaklar:** Colledanchise & Ögren (2018), Kruse et al. (2013)
* **Özeti:** Kampüs teslimat robotu yalnızca A noktasından B noktasına giden bir yerel planlayıcı değildir; kapıda yol verme (*yielding*), acil görev kesmesi (*preemption*) ve insanlara niyetini okunaklı (*legible*) biçimde gösterme (hız azaltma, kenara yanaşma, görsel/ekran durum mesajı) davranışlarını **Behavior Tree** üzerinden bütünleşik yürütür.

