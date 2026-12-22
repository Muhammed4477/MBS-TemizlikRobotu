# MBS-TemizlikRobotu — Dik Bir Platform Üzerinde Gezebilen Kablo Tahrikli Robot Temizleyici Tasarımı

> **İnönü Üniversitesi — Mühendislik Fakültesi**
> **Bilgisayar Mühendisliği Bölümü | 2024–2025 Bahar Dönemi**
> **Ders:** Mikrobilgisayar Sistemleri
> **Proje Türü:** Gömülü Sistemler & Robotik Tasarım Projesi

---

## 1. Amaç

Bu projenin amacı, **100 cm × 50 cm** boyutlarındaki dikey bir platform üzerinde yalnızca üst iki köşeye (**A** ve **B** noktaları) sabitlenmiş iki ipin gerilmesi/salınması yoluyla iki eksende hassas konumlanabilen, gövdesindeki döner temizlik motoru ile yüzeyi otonom olarak temizleyebilen **Arduino Uno tabanlı gömülü bir robot temizleyici** tasarlamak ve gerçeklemektir.

Proje kapsamında ders yönergesinde tanımlanan tüm işlevsel ve güvenlik gereksinimleri karşılanmıştır:
- **Buton 1 (Tam Otomatik Temizlik):** Robot orta noktadan `(50, 25)` başlayarak sağ üst köşeye (**A**) gider; temizlik motorunu çalıştırarak **A → B** yönünde temizliğe başlar, kademeli olarak aşağı inip zikzak (boustrophedon) tarama ile en sağ alt köşe olan **D** noktasına kadar yüzeyi temizler ve tekrar orta noktaya `(50, 25)` dönerek durur.
- **Buton 2 (L Noktası):** Robotu sol orta nokta olan **L** `(0, 25)` konumuna taşır.
- **Buton 3 (R Noktası):** Robotu alt orta nokta olan **R** `(50, 0)` konumuna taşır.
- **Sınır Güvenliği:** Yazılımsal çalışma alanı kırpması (workspace clamping) sayesinde robot hiçbir koşulda levha dışına çıkmaya çalışmaz ve kenarlara güvenli en yakın mesafeye kadar erişir.

---

## 2. Sistem Mimarisi ve Yöntem

Sistem, **çift kablolu düzlemsel robot (polargraph / V-plotter)** prensibiyle çalışır. Robotun şeffaf pleksiglas gövdesinin sol ve sağ üst kısımlarında yer alan iki adet makara, **28BYJ-48** step motorları ve **ULN2003** sürücü kartları aracılığıyla kontrol edilir.

### 2.1. Koordinat Sistemi ve Ters Kinematik

Levhanın sol alt köşesi **C** `(0, 0)` orijin kabul edildiğinde üst sabitleme noktaları **B** `(0, 50)` ve **A** `(100, 50)` olur. Robot merkezi $(x, y)$ konumundayken gövde üzerindeki makara ofsetleri $(d_x, d_y)$ de hesaba katılarak sol ve sağ ip uzunlukları Pisagor bağıntısıyla hesaplanır:

$$L_{\text{sol}}(x, y) = \sqrt{(x - d_x)^2 + \big(50 - (y + d_y)\big)^2}$$

$$L_{\text{sağ}}(x, y) = \sqrt{\big(100 - (x + d_x)\big)^2 + \big(50 - (y + d_y)\big)^2}$$

Hesaplanan ip uzunlukları, makara çevresi ($C = \pi D_{\text{makara}}$) ve 28BYJ-48 motorunun yarım adım (half-step) çözünürlüğü ($4096\text{ adım/tur}$) kullanılarak doğrudan mutlak adım sayısına dönüştürülür.

### 2.2. Doğrusal Yörünge İnterpolasyonu (Bresenham / DDA)

Kablo uzunlukları $(x, y)$ koordinatlarına doğrusal olmayan (karekök) biçimde bağlı olduğundan, uzun yatay geçişlerde iki motoru doğrudan hedef adıma sürmek robotun aşağı doğru yay çizmesine yol açar. Bu sorunu önlemek amacıyla geliştirilen `MotionPlanner` modülü:
1. Her doğrusal hareketi `1.0 cm`'lik alt segmentlere böler.
2. Her segment için mutlak hedef adım sayılarını ters kinematikten hesaplar (birikimli yuvarlama hatasını sıfırlar).
3. İki motoru **Bresenham / DDA** algoritmasıyla senkronize biçimde adımlayarak düz yatay ve dikey tarama çizgileri üretir.

---

## 3. Donanım Tasarımı

Prototipte hafiflik, taşınabilirlik ve kolay kalibrasyon hedeflenmiştir:

| Bileşen | Model / Özellik | Görevi |
| :--- | :--- | :--- |
| Mikrodenetleyici | Arduino Uno R3 (ATmega328P) | Kinematik hesaplama, FSM kontrolü ve motor sürümü |
| Hareket Motorları | 2× 28BYJ-48 Step Motor + ULN2003 Sürücü | Sol (`D2–D5`) ve sağ (`D6–D9`) makara ip sarımı |
| Temizlik Aktüatörü | 5V DC Motor + Mikrofiber/Sünger Ped | `D10` PWM çıkışı (MOSFET/transistör + geri besleme diyodu) |
| Kullanıcı Arayüzü | 3× Pushbutton (`A0`, `A1`, `A2`) | Dahili pull-up (`INPUT_PULLUP`) ile 3 görev modu + Acil Durdurma |
| Gövde & Güç | Pleksiglas kasa + 5V Powerbank | Kablosuz ve hafif dikey yüzey hareketi |

Detaylı devre bağlantı şeması ve güç bütçesi için [HARDWARE.md](HARDWARE.md) dokümanına bakınız.

---

## 4. Yazılım Mimarisi

Gömülü yazılım, klasik `delay()` tabanlı tek parça kod yerine modüler **C++17** sınıfları ve **Sonlu Durum Makinesi (FSM)** mimarisiyle tasarlanmıştır:

- **`config.h`**: Tüm pin eşlemeleri, `100×50 cm` levha sınırları, makara çapı/ofset kalibrasyonu ve derleme zamanı (`static_assert`) güvenlik doğrulamaları.
- **`src/kinematics/`**: Ters kinematik (IK), ileri kinematik (FK) ve çalışma alanı sınır koruması.
- **`src/motion/`**: `micros()` tabanlı bloklamasız 8 fazlı yarım-adım sürücüsü (`Stepper28BYJ`) ve segmentli doğrusal hareket planlayıcı (`MotionPlanner`).
- **`src/control/`**: Yazılımsal titreşim sönümlemeli buton yöneticisi (`ButtonManager`), powerbank akım dalgalanmalarını önleyen yumuşak kalkışlı PWM temizlik motoru kontrolcüsü (`CleaningMotor`) ve görev durum makinesi (`RobotFSM`).

---

## 5. Testler ve Sonuçlar

Sistem iki aşamada doğrulanmıştır:
1. **Fiziksel Prototip ve Dikey Tahta Testi:** Robot, `100 cm × 50 cm` koordinat ızgarası çizili beyaz tahta üzerinde asılarak `A (100, 50)`, `D (100, 0)`, `R (50, 0)` ve orta nokta geçişleri gözlemlenmiştir.
2. **Yazılım ve Kinematik Doğrulaması:** Tüm C++ modülleri `-Wall -Wextra -Werror` ile hatasız derlenmiş; tüm çalışma alanında ters/ileri kinematik dönüşüm hatasının `< 0.001 cm` olduğu, `A → B → ... → D → HOME` temizlik döngüsünün ve `L`/`R` hareketlerinin sınır korumasına tam uyduğu, hareket halindeyken acil durdurma sonrası ileri kinematik ile canlı konumun doğru kurtarıldığı doğrulanmıştır.

---

## Ek: Prototip ve Yönerge Görselleri

| Dikey Tahta Testi | Masaüstü Prototip Görünümü | Ders Proje Yönergesi |
| :---: | :---: | :---: |
| ![Dikey Tahta Testi](media/whiteboard_test.jpg) | ![Masaüstü Prototip](media/prototype_bench.jpg) | ![Proje Yönergesi](media/assignment_spec.jpg) |
