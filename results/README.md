# Deney Çıktıları ve Metrik Sonuçları (`results/`)

`metrics_evaluator_node.py` tarafından kaydedilen nicel simülasyon verileri ve karşılaştırma grafikleri bu dizinde saklanır:

* `experiment_summary.csv` — S1–S4 senaryoları ve M1–M4 stratejilerinin özet metrik satırları ($T_{\text{goal}}$, yol uzunluğu, $d_{\min}$, mahrem/kişisel alan ihlal süreleri, grup ihlalleri, çarpışma sayısı).
* `experiment_summary_stats.csv` — 80 Monte Carlo koşumu üzerinden hesaplanan `Mean ± Std` istatistiksel özet tablosu.
* `plots/` — Konfor, hedefe ulaşma ve verimlilik (*trade-off*) karşılaştırma grafikleri (`M1: Geometrik DWA`, `M2: RVO/ORCA`, `M3: İzotropik Proxemics`, `M4: Sosyal Navigasyon + BT`).

