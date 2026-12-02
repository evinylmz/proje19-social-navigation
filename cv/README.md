# Grup G03 Üyeleri CV Klasörü (`cv/`)

Proje teslim kuralları gereği tüm grup üyelerinin güncel PDF CV dosyaları bu klasör altında tutulacaktır. Ana `README.md` tablosundaki bağlantılar aşağıdaki dosya adlarına göre hazırlandığından, dosyanızı **birebir aynı isimle** ekleyip `push` etmeniz yeterlidir (`README.md` dosyasını düzenlemenize gerek yoktur):

## Eklenecek PDF Dosya İsimleri
* `Evin_Yilmaz_CV.pdf`
* `Rojin_Topuz_CV.pdf`
* `Meltem_Can_CV.pdf`
* `Enes_Altunbas_CV.pdf`
* `Elif_Ozdemir_CV.pdf`

## Ekip Üyeleri İçin Hızlı Yükleme Adımları
```bash
git pull origin main
cp /dosya/yolu/Ad_Soyad_CV.pdf cv/
git add cv/
git commit -m "docs(cv): add Ad Soyad CV"
git push origin main
```
