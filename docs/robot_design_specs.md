# Kampüs Teslimat Robotu Mekanik, Kinematik ve Sensör Tasarımı (`docs/robot_design_specs.md`)

**Robot Tasarımı** dersi kapsamında geliştirilen kampüs evrak/kargo hizmet robotunun boyutlandırma, kinematik model, devrilme kararlılığı (*tip-over stability*), eyleyici tork hesabı ve HRI donanım yerleşimi aşağıda sunulmuştur. Modelin tam 3B URDF karşılığı [`simulation/models/campus_service_robot.urdf`](../simulation/models/campus_service_robot.urdf) dosyasında yer almaktadır.

---

## 1. Geometrik Boyutlandırma (Dar Koridor ve Kapı Uyumluluğu)
Kampüs binalarındaki standart sınıf/ofis kapıları $0.90\text{ m} \text{ – } 1.10\text{ m}$ genişliğindedir. Sosyal farkındalıklı manevralara olanak tanımak için **dairesel taban izi (*circular footprint*)** seçilmiştir; böylece robot dar geçitlerde yerinde dönerken (*turn-in-place*) süpürme yarıçapı büyümez:

| Parametre | Sembol | Değer | Tasarım Gerekçesi |
| :--- | :---: | :---: | :--- |
| **Gövde Çapı** | $D_r$ | $0.44\text{ m}$ ($r_r = 0.22\text{ m}$) | $1.10\text{ m}$ dar kapılarda her iki yanda $>0.30\text{ m}$ güvenli boşluk bırakır. |
| **Tekerlek Açıklığı (Track Width)** | $L$ | $0.36\text{ m}$ | Düzgün açısal hız kontrolü ve yanal devrilme direnci sağlar. |
| **Tekerlek Yarıçapı** | $R_w$ | $0.08\text{ m}$ | Koridor eşikleri ve kapı geçiş profillerini ($<15\text{ mm}$) sarsıntısız aşar. |
| **Toplam Yükseklik** | $H_r$ | $0.96\text{ m}$ | Ayaktaki öğrencilerin bel-göğüs hizasında ergonomik evrak teslimi ve görünürlük sağlar. |
| **Toplam Kütle (Yüklü)** | $m_{\text{total}}$ | $25.0\text{ kg}$ | $14\text{ kg}$ alt şasi/batarya + $4.5\text{ kg}$ kilitli evrak kabini + $4.5\text{ kg}$ evrak/kargo yükü + $2.0\text{ kg}$ tekerlek/sensör. |

---

## 2. Diferansiyel Sürüş Kinematik Modeli
Sağ ve sol tekerlek açısal hızları $(\omega_R, \omega_L)$ ile robotun doğrusal hızı $v$ ve açısal hızı $\omega$ arasındaki ileri ve ters kinematik bağıntılar:

$$v = \frac{R_w}{2}(\omega_R + \omega_L), \qquad \omega = \frac{R_w}{L}(\omega_R - \omega_L)$$

$$\omega_R = \frac{2v + \omega L}{2 R_w}, \qquad \omega_L = \frac{2v - \omega L}{2 R_w}$$

Dünya koordinat takımında $(x, y, \theta)$ durum denklemi:
$$\dot{x} = v \cos\theta, \qquad \dot{y} = v \sin\theta, \qquad \dot{\theta} = \omega$$

* **Maksimum Doğrusal Hız ($v_{\max}$):** $0.90\text{ m/s}$ (İnsan yürüyüş hızı $\approx 1.2\text{ m/s}$'nin biraz altında seçilerek koridorda tehdit algısı önlenmiştir; kişisel alan içinde $0.40\text{ m/s}$ bandına düşürülür).
* **Maksimum Tekerlek Devri:** $n_{\max} = \frac{60 \cdot v_{\max}}{2\pi R_w} = \frac{60 \cdot 0.90}{2\pi \cdot 0.08} \approx 107.4\text{ RPM}$.

---

## 3. Kütle Merkezi ve Ani Frenlemede Devrilme Kararlılığı (Tip-Over Analizi)
Yüksek evrak kabini olan hizmet robotlarında, koridora aniden çıkan bir insana çarpmamak için yapılan acil frenlemede ($a_{\text{brake}} = 1.5\text{ m/s}^2$) robotun öne devrilmemesi kritik bir tasarım kriteridir:

* Batarya ve tahrik motorları alt şasiye ($z_1 = 0.07\text{ m}$, $m_1 = 16.0\text{ kg}$) yerleştirilmiş, üst kabin ve yük ($z_2 = 0.42\text{ m}$, $m_2 = 9.0\text{ kg}$) hafif kompozit seçilmiştir.
* **Bileşke Kütle Merkezi Yüksekliği ($h_{\text{CoM}}$):**
  $$h_{\text{CoM}} = \frac{m_1 z_1 + m_2 z_2}{m_1 + m_2} = \frac{16.0(0.07) + 9.0(0.42)}{25.0} = 0.196\text{ m}$$
* Ön sarhoş tekerlek (*caster*) destek mesafesi $d_{\text{caster}} = 0.16\text{ m}$ iken, kritik devrilme ivmesi:
  $$a_{\text{crit}} = g \frac{d_{\text{caster}}}{h_{\text{CoM}}} = 9.81 \times \frac{0.16}{0.196} \approx 8.01\text{ m/s}^2$$
* **Devrilme Güvenlik Katsayısı:** $\text{SF}_{\text{tip}} = \frac{a_{\text{crit}}}{a_{\text{brake}}} = \frac{8.01}{1.50} = \mathbf{5.34} \gg 2.0$ *(Güvenli)*.

---

## 4. Tahrik Motoru Tork Hesabı
$\%5$ ($\alpha \approx 2.86^\circ$) engelli rampası çıkışı + $a_{\max} = 1.0\text{ m/s}^2$ ivmelenme + yuvarlanma direnci ($\mu_r = 0.02$) altında toplam itki kuvveti:

$$F_{\text{total}} = m_{\text{total}} \left(a_{\max} + g\sin\alpha + \mu_r g\cos\alpha\right) = 25.0 \left(1.0 + 0.49 + 0.196\right) \approx 42.15\text{ N}$$

İki tahrik tekerleğine eşit dağıldığında ($\eta_{\text{gear}} = 0.85$ verim ve $1.5$ emniyet katsayısıyla) tekerlek başına gereken tepe tork:
$$\tau_{\text{wheel}} = 1.5 \times \frac{(F_{\text{total}} / 2) \cdot R_w}{\eta_{\text{gear}}} = 1.5 \times \frac{21.08 \times 0.08}{0.85} \approx \mathbf{2.98\text{ N}\cdot\text{m}}$$
Gazebo URDF içerisinde `24V BLDC` redüktörlü göbek motorlarına karşılık gelecek biçimde tekerlek tork sınırı rahatlıkla bu değerin üzerinde tanımlanmıştır.

---

## 5. Sensör Yerleşimi ve HRI Donanım Katmanı
1. **360° 2B LiDAR (`z = 0.185 m`):** Bacak kümeleme (*leg detection*), statik duvar algılama ve lokal engel kaçınma için şasi ile evrak kabini arasındaki 360° açık sensör yuvasına konumlandırılmıştır.
2. **Üst Direk RGB-D Kamera (`z = 0.94 m`):** İnsan gövde yönelimi (*body yaw*), grup içi yüz yüze bakış (*F-formation*) ve el/kapı niyeti algısı için omuz hizasına yakın yerleştirilmiştir.
3. **360° HRI Durum LED Halkası (`z = 0.70 m`) ve Bilgi Ekranı:**
   * **Yeşil Akıcı Halka:** Normal sosyal navigasyon (*Teslimat sürüyor*).
   * **Kehribar Yanıp Sönen Halka:** Dar kapıda geçiş önceliği verme (*"Lütfen geçiniz, bekliyorum"*).
   * **Mavi Halka:** Kullanıcıdan yeni/acil teslimat komutu alındı ve rota güncellendi.

