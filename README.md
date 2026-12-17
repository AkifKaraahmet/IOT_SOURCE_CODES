# Balon Takip Sistemi

Kamerasıyla **kırmızı balonu** tespit eden, Kalman filtresiyle takip eden ve iki hobi tipi servoyu kontrol ederek balonu görüntünün merkezinde tutan Raspberry Pi tabanlı bir pan-tilt mekanizmasıdır. Ayrıca diğer programların (IoT tarafının) kullanabilmesi için balonun konumunu standart çıktı akışına (stdout) yazdırır ve hata ayıklama amacıyla canlı video yayını sunar.

## Donanım

| Bileşen | Açıklama |
|---|---|
| Raspberry Pi | `libcamera` / `rpicam` destekli Raspberry Pi OS (Bookworm) |
| Kamera | Camera Module 3 Wide (`imx708_wide`) |
| Servolar | Pan ve tilt hareketleri için 2 adet hobi tipi servo. Sinyal pinleri: GPIO 18 (pan), GPIO 13 (tilt) |
| Montaj | Kamera pan-tilt mekanizmasına monte edilmiştir. Mevcut tasarımda kamera **90° döndürülmüştür**: pan servosu görüntüyü dikey, tilt servosu ise yatay olarak hareket ettirir (`AXES_SWAPPED = True`) |

Servoları ayrı bir 5 V güç kaynağından besleyin (Raspberry Pi'nin 5 V pininden değil) ve toprak (GND) bağlantılarını ortaklayın.

Servo kontrol yöntemi başlangıçta otomatik olarak seçilir:

1. Mevcutsa Linux donanımsal PWM (`/sys/class/pwm/pwmchip0`, kanal 0 = pan, kanal 1 = tilt). PWM overlay yapılandırmanız GPIO 18 ve GPIO 13 pinlerini bu kanallara yönlendirmelidir.
2. pigpio arka plan hizmeti çalışıyorsa `pigpio` donanım zamanlamalı PWM.
3. `PAN_PIN` / `TILT_PIN` üzerinde `gpiozero` yazılımsal PWM.

Standart hata akışındaki (stderr) `[SERVO] Using ...` satırı hangi yöntemin etkin olduğunu gösterir.

## Gereksinimler

```bash
sudo apt install python3-picamera2 python3-opencv python3-numpy python3-gpiozero
```

(`pigpio` isteğe bağlıdır.)

## Çalıştırma

```bash
python3 takip.py            # dengeli profil (varsayılan)
python3 takip.py fast       # daha yüksek FPS, daha kısa pozlama süresi
python3 takip.py wide       # tam görüş alanı, daha düşük FPS
```

Programı `Ctrl+C` ile durdurabilirsiniz. Program kapatıldığında servolar serbest bırakılır.

### Diğer programlar için çıktı

Veriler **stdout** akışına yazılır (tüm günlük kayıtları stderr akışına gönderildiğinden stdout yalnızca gerekli çıktıları içerir):

| Satır | Anlamı |
|---|---|
| `x,y` | Balonun piksel cinsinden konumu (görüntü 640x360 boyutundadır). Takip başladığında ve ardından en sık 0,1 saniyede bir gönderilir |
| `LOST` | Balon kaybedildiğinde bir kez gönderilir (balon takip ediliyorsa program kapatıldığında da gönderilir) |

### Canlı görüntü

Tarayıcıda `http://<pi-ip>:8080` adresini açın. Düğmeler **Kamera (Camera)** görüntüsü ile **Kırmızı Maske (HSV) (Red Mask)** görüntüsü arasında geçiş sağlar. Balonun tek parça, içi dolu beyaz bir bölge olarak göründüğünü kontrol etmek için maske görüntüsünü kullanın.

Görüntü üzerindeki işaretlerin anlamları:

| İşaret | Anlamı |
|---|---|
| Yeşil dikdörtgen | Balon mevcut karede tespit edildi (`TRACKING`) |
| Sarı dikdörtgen | Yeni tespit, henüz doğrulanmadı (`TENTATIVE`) |
| Turuncu X | Mevcut karede tespit yok; takip sistemi tahmine dayalı olarak devam ediyor (`GHOST`) |
| Mavi nokta | Ham tespit konumu (balonun yuvarlak kısmının merkezi) |
| Macenta nokta | Filtrelenmiş takip konumu |
| Ortadaki artı işareti | Kamera görüntüsünün merkezi. Kırmızı = merkezlenmedi, yeşil = merkeze kilitlendi (5 piksel tolerans içinde) |

## Kamera Profilleri

| Profil | Sensör modu | FPS | Pozlama | Görüş alanı | Kullanım amacı |
|---|---|---|---|---|---|
| `balanced` | 1536x864 (kırpılmış) | 60 | 10 ms | 79° x 49° | Varsayılan profil. 10 ms pozlama, lambaların oluşturduğu titreşimi önler (50 Hz şebeke frekansı) |
| `fast` | 1536x864 (kırpılmış) | 90 | 8 ms | 79° x 49° | Daha düşük gecikme; aydınlık bir ortam gerektirir |
| `wide` | 2304x1296 (tam sensör) | 56 | 10 ms | 102° x 67° | Daha geniş görüş alanı, balonun bulunmasını kolaylaştırır |

Kamera, 1536x864 modunda yaklaşık 120 FPS'ye kadar destek bildirmektedir (`rpicam-hello --list-cameras`). Daha yüksek FPS, yalnızca Python döngüsü bu hıza yetişebildiğinde fayda sağlar (`[DBG]` satırındaki `fps=` değerini kontrol edin). Ayrıca pozlama süresi bir kare süresinden kısa olmalıdır (120 FPS'de yaklaşık 8,3 ms).

Program başlangıçta otomatik pozlama ve beyaz dengesi ayarlarının kararlı hâle gelmesini bekler, ardından bu ayarları **kilitler**. Kararlı bir görüntü, kırmızı renk aralığının güvenilir kalmasını sağlar.

## Çalışma Mantığı

1. **Görüntü yakalama:** Kameradan 640x360 boyutunda görüntü kareleri alınır.
2. **Kırmızı maske:** HSV eşik değerleri uygulanır (renk tonu 0-10 ve 160-179, doygunluk en az `S_MIN`). Ardından morfolojik açma ve kapama işlemleri gerçekleştirilir.
3. **Bölge filtreleme:** Her bağlı bölgenin (blob) dışbükey zarfı üzerinde minimum alan, en-boy oranı, sınırlayıcı dikdörtgeni doldurma oranı (extent) ve dairesellik kriterleri uygulanır. Balonun merkezi yalnızca yuvarlak gövdesinden, mesafe dönüşümü (distance transform) kullanılarak belirlenir. Böylece balonun düğümü ve ipi merkez konumunu kaydırmaz.
4. **Takip:** Ölçüm kabul sınırlandırması (gating) içeren 6 durum değişkenli bir Kalman filtresi (konum, hız ve ivme) ile tahmin edilen konumun çevresinde bir arama penceresi (ROI, ilgi bölgesi) kullanılır. Takip durumları: `TRACKING`, `TENTATIVE`, `GHOST`, `LOST`.
5. **Servo kontrolü:** Her eksendeki piksel cinsinden konum hatası, küçük bir hıza dayalı ileri tahmin terimiyle birlikte servo hareket hızına dönüştürülür. Derece cinsinden tanımlanan, histerezisli bir ölü bölge (deadband), balon merkezlendiğinde servoların titremesini engeller. Servolar yalnızca `TRACKING` durumunda veya tespitin yapılamadığı bir kareden sonra en fazla 0,2 saniye boyunca hareket eder.

## Pan-Tilt Mekanizmasının Kalibrasyonu

Kameranın yönelimi, servoların hareket yönleri ve servo kazancı gerçek donanım üzerinde test betiğiyle (`python3 test/test_all.py all`) ölçülür ve `takip.py` dosyasının başında saklanır:

| Ayar | Anlamı |
|---|---|
| `AXES_SWAPPED` | Kamera pan-tilt mekanizması üzerinde 90° döndürülmüşse `True` |
| `PAN_DIR`, `TILT_DIR` | Balonu merkeze yönlendiren servo komutunun işareti. Servo balondan uzaklaşacak yönde dönüyorsa ilgili işareti tersine çevirin |
| `PAN_PX_PER_DEG_MEASURED`, `TILT_PX_PER_DEG_MEASURED` | Servo komutundaki her +1° değişim için görüntünün kaç piksel hareket ettiği |
| `TILT_CAMERA_MOVES` | Tilt servosu kamerayı da hareket ettiriyorsa `True` |

Servo darbe (pulse) aralığını, kamera montajını veya mekanik yapıyı değiştirirseniz ölçümleri yeniden yapın.

## Temel Ayarlar

| Ayar | Etkisi |
|---|---|
| `LOOP_GAIN` | Mekanizmanın balonu ne kadar hızlı merkezlediğini belirleyen kontrol döngüsü kazancı (1/s). Yüksek değer daha hızlı hareket sağlar ancak ileri geri salınıma neden olabilir |
| `MAX_SERVO_DPS` | Servo komutunun maksimum açısal değişim hızı (derece/saniye) |
| `KD_LEAD_S` | Hıza dayalı ileri tahmin süresi. Hareketli balonların takibini kolaylaştırır |
| `DEADBAND_ENTER_DEG` / `DEADBAND_EXIT_DEG` | İç eşik açısı içinde hareketi durdurur, daha büyük olan dış eşik aşıldığında hareketi yeniden başlatır |
| `S_MIN` | Kırmızı olarak kabul edilen minimum doygunluk. Cilt veya başka nesneler balon bölgesiyle birleşiyorsa değeri artırın |
| `MIN_AREA` | Piksel cinsinden kabul edilen en küçük bağlı bölge alanı (tespit mesafesini sınırlar) |
| `SERVO_GHOST_HOLD` | Tespitin yapılamadığı bir kareden sonra servoların hareket etmeye devam edeceği süre (saniye) |
| `PAN_MIN/MAX`, `TILT_MIN/MAX` | Servo derecesi cinsinden mekanik hareket sınırları |
| `STREAM_ENABLED`, `STREAM_FPS` | Canlı görüntünün açılıp kapatılması ve kare hızı. Yayını kapatmak işlemci (CPU) yükünü azaltır |
| `DRAW_ROI`, `DRAW_UNCERTAINTY` | Görüntü üzerine çizilen ek şekiller (varsayılan olarak kapalı) |
| `GIMBAL_CLOSED_LOOP` | Kamera pan-tilt mekanizması üzerindeyse `True`. `False` olduğunda servolar doğrudan kameranın görüş alanına göre yönlendirilir |

## Hata Ayıklama Satırını Okuma

Her 2 saniyede bir stderr akışına aşağıdaki gibi bir çıktı yazılır:

```
[DBG] fps=60.0 track=98% err=(2.1,1.8)px pan=84.2 tilt=95.7 {'nomask': 0, 'area': 3, 'aspect': 0, 'extent': 0, 'circ': 1, 'ok': 118}
```

| Alan | Anlamı |
|---|---|
| `fps` | Gerçek işlem döngüsü hızı. Kamera FPS değerinden çok düşükse darboğaz işlem döngüsüdür |
| `track` | Balonun tespit edildiği karelerin toplam karelere oranı |
| `err` | Balonun görüntü merkezinden piksel cinsinden ortalama uzaklığı (x, y) |
| `pan`, `tilt` | Mevcut servo açıları. Servo hareket sınırına ulaştığında `PAN-AT-LIMIT` / `TILT-AT-LIMIT` ifadesi eklenir |
| Sayaçlar | Bölgelerin reddedilme nedenleri: alanın çok küçük olması (`area`), uygun olmayan en-boy oranı (`aspect`), düşük doldurma oranı (`extent`), düşük dairesellik (`circ`), hiç kırmızı renk bulunmaması (`nomask`); ayrıca kabul edilen bölgeler (`ok`) |

## Sorun Giderme

| Sorun | Olası neden ve çözüm |
|---|---|
| Balon nadiren tespit ediliyor | Kırmızı Maske (Red Mask) görüntüsünü açın. Çoğunlukla `nomask` görülüyorsa HSV aralığı ortam aydınlatmasına uygun değildir. Çoğunlukla `circ` / `extent` görülüyorsa maske parçalanmıştır; aydınlatmayı veya HSV değerlerini düzeltin |
| El veya başka bir nesne balon bölgesiyle birleşiyor | `S_MIN` değerini artırın |
| Servolar hareket etmiyor | Güç beslemesini ve `[SERVO]` satırını kontrol edin. Donanımsal PWM kullanıldığında overlay yapılandırması GPIO 18 / 13 pinlerini pwmchip0 üzerindeki 0 / 1 kanallarına eşlemelidir |
| Bir servo hareket sınırına kadar gidiyor (`...-AT-LIMIT`) | `PAN_DIR` / `TILT_DIR` yönü yanlıştır veya ilgili servo kamerayı hareket ettirmiyordur |
| Pan-tilt mekanizması sürekli ileri geri salınıyor | `LOOP_GAIN` değerini azaltın, `DEADBAND_ENTER_DEG` değerini artırın ve `fps` değerinin kamera FPS değerinden çok düşük olmadığını kontrol edin |
| Pan-tilt mekanizması balonu yavaş takip ediyor | `LOOP_GAIN` ve `MAX_SERVO_DPS` değerlerini küçük adımlarla artırın |
| Dikey veya yatay eksendeki konum farkı ortadan kalkmıyor | İlgili servo kamerayı hareket ettirmiyordur: `TILT_CAMERA_MOVES` ayarını yapılandırın veya kalibrasyon ölçümlerini yeniden yapın |
| Düşük `fps` | `STREAM_ENABLED = False` olarak ayarlayın veya daha düşük FPS'li bir profil kullanın |

## Sınırlamalar

- Aynı anda yalnızca bir kırmızı nesneyi takip eder. Birden fazla kırmızı nesne varsa tahmin edilen konuma en yakın olanı takip eder.
- Tespit renk tabanlıdır. Bu nedenle güçlü renkli aydınlatma tespit işleminin başarısız olmasına neden olabilir.
- Servo açıları ölçülmez, komut olarak gönderilir. Pan-tilt mekanizması oluşabilecek farkları düzeltmek için kamera görüntüsüne dayanır.

## Dosyalar

| Dosya | Amacı |
|---|---|
| `takip.py` | Ana takip programı |
| `test/test_all.py` | Adım adım donanım testleri ve kalibrasyon |
| `README.md` | Bu doküman |
