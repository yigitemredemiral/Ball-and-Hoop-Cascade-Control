# Ball and Hoop – Malzeme Listesi (BOM)

Güncelleme: 12.12.2026. Bu listede **hiçbir şey "elde var" diye varsayılmadı**: düzeneğin çalışması için gereken her şey yazılı. Her satırın durumu:
- **GELDİ**: elinize ulaştı.
- **KONTROL**: Motorobit kolisinde olmalı ya da ekipte olabilir; elinize alıp bakın, yoksa alın.
- **ALINACAK**: alınması gerekiyor.

Fiyatlar 12.12.2026 Motorobit fiyatları (KDV dahil, yaklaşık).

## 1. Elektronik

| # | Parça | Adet | Durum | Ne işe yarıyor / not |
|---|---|---|---|---|
| 1 | 12 V redüktörlü, encoder'lı DC motor, ~175 rpm | 1 | **TAKILI** | Hoop'u döndürür, açısını da ölçer (336 sayım/tur) |
| 2 | AS5600 manyetik açı sensörü | 2 | **KULLANILMIYOR** | Yerine motorun encoder'ı kullanılıyor |
| 3 | TB6612FNG motor sürücü modülü | 1 | **GELDİ** (kendiniz aldınız) | Motoru PWM ile sürer |
| 4 | STM32F103C8 Blue Pill | 1 | **KONTROL** | Kontrol kartı. Yoksa: Motorobit "STM32F103C8T6 ARM Mini Geliştirme Kartı", ≈ 287 TL. Pinleri lehimli değilse lehimlenecek |
| 5 | FT232RL USB-UART modülü | 1 | **KONTROL** (Motorobit siparişi) | PC ile haberleşme ve firmware yükleme. Jumper **3.3 V**'ta olacak |
| 6 | FT232 için **mini-USB** veri kablosu (modülde mini-USB var) | 1 | **ALINACAK** | Modülle gelmiyor. Sadece şarj kablosu olmasın |
| 7 | 12 V 2 A adaptör, 5.5×2.1 mm uç | 1 | **KONTROL** (Motorobit siparişi) | Motor ve bütün devre |
| 8 | Klemensli dişi DC jak | 2 | **KONTROL** (Motorobit siparişi) | Adaptörü devreye bağlar; 1 yedek |
| 9 | 12 V → 5 V buck (düşürücü) modül, 3 A | 1 | **VAR** | Blue Pill'i besler. Ayarlıysa **bağlamadan önce çıkışı multimetreyle 5.0 V'a ayarlayın**. ≈ 60–100 TL |
| 10 | Breadboard, tam boy (≈ 165 × 55) | 1 | **VAR** | Kutunun tabanına, motorun arkasına bantla; Blue Pill ve TB6612 üstünde |
| 11 | Montaj kablosu (breadboard) + 4 renk ince çok damarlı kablo (≈ 0.25 mm², 4 × 65 cm; kol içinden yol ≈ 27 cm + kutu içi ≈ 25 cm) | – | **KONTROL** | Encoder ve kart bağlantıları |
| 12 | Motor için 2 damarlı kablo (≈ 30 cm, 0.5 mm²) | 1 | **KONTROL** | Motorun iki ucuna lehimlenip TB6612 A01/A02'ye gider |
| 13 | Havya, lehim, multimetre | – | **KONTROL** | Pin header ve motor kablosu lehimi; buck ayarı |
| 14 | USB webcam (Piranha 9635, 30 fps) | 1 | **KONTROL** (Oğuz) | Topun açısı |
| 15 | Laptop, en az 2 boş USB portu | 1 | **KONTROL** | FT232 + webcam. Port yetmezse USB çoklayıcı |

## 2. Top ve raylar

| # | Parça | Adet | Durum | Not |
|---|---|---|---|---|
| 16 | 25.4 mm çelik bilye (10'lu paket) | 1 | **GELDİ** | Biri boyanacak, kalanlar yedek |
| 17 | 3 mm EPDM O-ring fitil, 5 m | 1 | **GELDİ** | İki halka, her biri 559 mm (180 cm geldi) |
| 18 | Mat siyah sprey boya | 1 | **ALINACAK** | Bilye için (kamera beyaz hoop üstünde siyah topu arar). Hırdavat/kırtasiye |
| 19 | Japon yapıştırıcı (siyanoakrilat) | 1 | **ALINACAK** | O-ring uçlarını halka yapmak için |

## 3. Cıvata ve bağlantı (hırdavat)

| # | Parça | Adet | Nereye |
|---|---|---|---|
| 20 | M3×8 havşa başlı cıvata | 6 | Motor → kutunun ön duvarı (motorun ön yüzündeki dişli deliklere) |
| 20b | M3×12 havşa başlı cıvata + somun | 4 + 4 | Kapak → kutu: somunlar kutu köşelerindeki somun yuvalarına yandan sürülür |
| 21 | M3×16 cıvata + somun | 3 | Göbek (hub) → hoop |
| 22 | M3×8 setuskur cıvata (başsız, allen) + M3 somun | 2 + 2 | Göbek → motor mili (somunlar göbekteki yuvalara) |
| 23 | M3×20 cıvata + somun | 2 | (Kullanılmıyor) AS5600 kolu → kutu: somunlar ön duvardaki yuvalara (hoop takılmadan önce), cıvata içeriden |
| 23b | M3×20 cıvata + somun | 8 | Kutunun iki yarısını birleştirir: somun alttaki sütunların yan yuvasına, cıvata üstten |
| 24 | M3×12 cıvata + somun | 4 | Kamera kolu bağlantıları |
| 24b | M3×20 cıvata + somun | 4 | Kamera kutusunun kapağı (kulaklardan) |
| 24c | M3×30 cıvata + somun (ya da kameranın kendi pimi) | 1 | Kameranın kalan ucu → kutudaki iki yanak arası |
| 25 | Kablo bağı (cırt) | 3–4 | Kutunun içinde kabloları toplamak için. Webcam kablosu kamera kolundaki kanaldan gidiyor, bağa gerek yok |
| 26 | 2 × M4 cıvata + somun ve kontrplak taban **ya da** 1–2 işkence | – | Kutunun ön kenarını sabitlemek için (tabanın önünde iki M4 delik var) |
| 27 | Allen anahtar seti, 5.5 mm somun anahtarı | – | Montaj |

Hepsi **ALINACAK** (evde yoksa). Hiçbir yerde vida yok: hepsi cıvata + somun (motorun kendi dişli deliklerine giden 6 cıvata hariç, onların somunu motorun içinde). Hırdavatta M3 cıvata-somun karışık kutusu almak daha kolay.

## 4. 3D baskı (beyaz PLA, toplam ≈ 500 g)

Yazıcı (≥ 225 × 225 mm tabla) ve ≈ 0.8–0.9 kg mat beyaz PLA: **VAR**. STL dosyaları `cad/stl/` klasöründe.

Bütün parçalar **mat beyaz PLA** (parlak olmasın; kameranın gördüğü yerde koyu renk olmamalı).

| Parça | Boyut (mm) | Baskı ayarı |
|---|---|---|
| Hoop | 198 × 198 × 29 | Disk tabana gelecek şekilde. Disk aynı zamanda beyaz arka zemin |
| Hub (göbek) | 36 × 36 × 9 | **%100 doluluk** |
| Stand_Bottom (kutunun alt kısmı) | 190 × 188 × 36 | Taban tablaya; 3 duvar, %20 doluluk |
| Stand_Top (kutunun üst kısmı) | 190 × 118 × 121 | Kesik (alt) yüzü tablaya; 3 duvar, %20. Jak kovanı ve FTDI rafı desteksiz basılır |
| Lid (kapak) | 190 × 118 × 7 | Düz yüzü tablaya |
| AS5600_Arm (kullanılmıyor) | 35 × 76 × 136 | Yan yatırıp **destekle (support)** basın; içindeki kablo kanalına destek girmesin (sadece tabana temas eden destek) |
| Boom1 | 24 × 190 × 17 | – |
| Boom2_Camera | 112 × 186 × 139 | Kamera kutusunun alt yarısı dahil; tabanı tablaya, destek gerekmez |
| Camera_Lid | 112 × 56 × 21 | Ters çevirip (üst yüzü tablaya) basın |
| Cover_Base / Cover_Boom1 / Cover_Boom2 | 14 × 70 / 160 / 99 × 6 | Kablo kanalı kapakları, sıkı geçme. Ters çevirip basın; önce 20 mm'lik bir parça deneyin |

Standı basmadan önce motoru ölçün: mil eksenden kayıklığı (CAD'de 7 mm) ve ön yüzdeki dişli deliklerin çapı (CAD'de 31 mm). Farklıysa söyleyin, CAD düzeltilir.

## 5. Bağlantı şeması

| Nereden | Nereye |
|---|---|
| Adaptör 12 V → DC jak | TB6612 **VM** ve buck **IN+**; GND'ler buck IN− |
| Buck OUT+ (5.0 V) | Blue Pill **5V** pini |
| Blue Pill 3.3 V | TB6612 **VCC** |
| 5 V | Encoder besleme (mavi) |
| Blue Pill PA6 | TB6612 PWMA |
| Blue Pill PB12 / PB14 | TB6612 AIN1 / AIN2 |
| Blue Pill PB1 | TB6612 STBY |
| TB6612 A01 / A02 | Motor uçları |
| Blue Pill PB6 / PB7 | Encoder A (beyaz) / B (sarı) |
| Blue Pill PA9 (TX) / PA10 (RX) | FT232 RX / TX (çapraz) |
| Bütün GND'ler | Ortak (adaptör, buck, Blue Pill, TB6612, encoder (yeşil), FT232) |

FT232'nin VCC pinini bağlamayın; yalnızca TX, RX, GND.

Encoder'lı motorun kablo renkleri: **kırmızı** A01, **siyah** A02, **mavi** 5 V, **yeşil** GND, **beyaz** PB6, **sarı** PB7.

## Özet: şu an alınacaklar

1. FT232 için mini-USB veri kablosu (şarj kablosu değil)

Geri kalan her şey ekipte var (12.12.2026).
