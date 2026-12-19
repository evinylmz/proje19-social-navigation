# Deney Çıktıları ve Metrik Sonuçları (`results/`)

`metrics_evaluator_node.py` tarafından kaydedilen nicel simülasyon verileri ve karşılaştırma grafikleri bu dizinde saklanır:

* `experiment_summary.csv` — S1–S4 senaryoları ve M1–M4 stratejilerinin özet metrik satırları ($T_{\text{goal}}$, yol uzunluğu, $d_{\min}$, mahrem/kişisel alan ihlal süreleri, grup ihlalleri, çarpışma sayısı).
* `experiment_summary_stats.csv` — 80 Monte Carlo koşumu üzerinden hesaplanan `Mean ± Std` istatistiksel özet tablosu.
* `plots/` — Konfor, hedefe ulaşma ve verimlilik (*trade-off*) karşılaştırma grafikleri (`M1: Geometrik DWA`, `M2: RVO/ORCA`, `M3: İzotropik Proxemics`, `M4: Sosyal Navigasyon + BT`).

* `horizon_prediction_accuracy.csv`, `horizon_navigation_effect.csv` — İP-2 tahmin ufku deneyi (aşağıda).

## İP-2 Tahmin Ufku Deneyi

Yeniden üretmek için: `python3 simulation/run_horizon_experiment.py --seeds 5` (S1–S4, sosyal mod, 5 tekrar, ~3 dk).

**A. Tahmin doğruluğu.** Her takip adımında SFM tahmini, simüle yayaların gerçekte gittiği konumla karşılaştırıldı (ADE: ortalama, FDE: ufuk sonundaki konum hatası). Karşılaştırma için sabit hız (CV) tahmini kullanıldı. Hareket eden kişiler (hız ≥ 0.15 m/s, 4484 örnek):

| Ufuk | SFM ADE / FDE (m) | CV ADE / FDE (m) |
| :---: | :---: | :---: |
| 0.6 s | 0.049 / 0.073 | 0.026 / 0.037 |
| 1.2 s | 0.084 / 0.140 | 0.045 / 0.079 |
| 1.8 s | 0.115 / 0.197 | 0.068 / 0.133 |
| 2.4 s | 0.146 / 0.257 | 0.095 / 0.199 |
| 3.0 s | 0.177 / 0.323 | 0.126 / 0.277 |
| 4.0 s | 0.232 / 0.448 | 0.187 / 0.433 |

**B. Navigasyona etkisi.** Sosyal planlayıcı farklı ufuklarla (0 = tahminsiz) koşturuldu. Görev süresi ve $d_{\min}$ yalnızca S1'de ufuk 0 → 1.2 s arasında hafifçe değişiyor (d_min 0.81 → 0.84 m); **1.8 s ve üzerindeki tüm ufuklar birebir aynı sonucu veriyor**, S2 ve S4'te tahmin hiç fark yaratmıyor.

**Bulgular.**
1. Hata ufukla yaklaşık doğrusal büyüyor; 3 s ufukta hareket eden kişide uç hata ~0.32 m.
2. Planlayıcı (`proxemics.total_social_cost`) tahminin yalnızca 0.6 / 1.2 / 1.8 s noktalarını okuyor. Bu yüzden `intent_predictor_node`'daki 3.0 s ufkun 1.8 s'den sonrası navigasyonu etkilemiyor; 1.8 s yeterli ve daha ucuz. 3 s ufkun gerçekten kullanılması isteniyorsa örnekleme noktaları (İP-3) genişletilmeli.
3. Bu simülatörde SFM, S2 dışında sabit hız tahmininden daha kötü. S2'deki kısa hareketlerde (takipçinin ilk hız kestirimi) niyet bilgisi sayesinde SFM belirgin şekilde iyi (3 s FDE 0.86 m'ye karşı 1.97 m). Not: simüle yayalar hedefe düz yürüyen basit bir modelle hareket ettiği için sabit hız burada doğal olarak avantajlı; gerçek kalabalıkta sonuç farklı olabilir.
4. Deney, kapı geçişi tahminindeki bir hatayı ortaya çıkardı: kapıdan yeni geçen kişi, kapının hangi tarafında olduğuna bakıldığı için geldiği yöne geri yürüyecek gibi tahmin ediliyordu. Yön artık hız vektöründen belirleniyor; S3'te 3 s FDE 0.573 m'den 0.368 m'ye düştü (`test_sfm_keeps_direction_after_stepping_through_door`).
