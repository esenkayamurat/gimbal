# İleri Beslemeli İki Eksenli Stabilize Gimbal Platformu ve Yer Kontrol İstasyonu

YTÜ BLM4021 Gömülü Sistemler, 2026-2027 Güz, Takım 13: Murat Esenkaya, Furkan Negiz.

STM32F407 üzerinde iki eksenli (roll, pitch) servo gimbal. Platform IMU'su ile geri besleme (PID), taban IMU'su ile gecikme telafili ileri besleme. Raspberry Pi üzerinde yer istasyonu: telemetri kaydı, komutlar, otomatik test ve web arayüzü.

- Demo videosu: https://youtu.be/T3XGEG25saw
- Devre şeması ve pin planı: [`docs/Gimbal_Pin_Baglantilari.pdf`](docs/Gimbal_Pin_Baglantilari.pdf)
- Blok diyagramı, yazılım akışı ve sonuç grafikleri: [`docs/`](docs/)
- Ölçüm verileri: [`olcumler/`](olcumler/) (aşağıda "Ölçümler")

Sonuç (1 Hz, ±5° sarsıntı): platform sallantısının tabana oranı kontrol kapalıyken 1,01, yalnız geri beslemeyle 0,51, geri + ileri beslemeyle 0,19.

Kontrol çekirdeği (`firmware/core`, `firmware/app`) donanımdan bağımsızdır; önce bilgisayarda benzetim ve testlerle geliştirilip STM32 projesine aynen taşınmıştır.

## Çalıştırma

`build.bat` dosyasını çalıştırın. Gereken araçlar: `gcc`, Python, `numpy`, `matplotlib`.

Sırasıyla C testlerini, benzetimi ve Python protokol testlerini koşturur, ardından `build\sim_karsilastirma.png` grafiğini üretir.

## Klasörler

| Klasör | İçerik | STM32'ye gider mi? |
|---|---|---|
| `firmware/core/` | Tamamlayıcı filtre, PID + ileri besleme, servo dönüşümü, paket protokolü | Evet, aynen |
| `firmware/app/` | Modlar, komutlar, kalibrasyon, hata yönetimi, sarsıntı üreteci, telemetri | Evet, aynen |
| `firmware/board/` | STM32'ye özel: saat, I2C, PWM, USB, watchdog, ana döngü | Yalnızca kart |
| `sim/` | Sanal sarsıntı tablası, servo ve IMU modeli | Hayır |
| `tests/` | C ve Python testleri | Hayır |
| `groundstation/` | Yer istasyonu: seri okuma, komutlar, CSV kaydı, otomatik test, web arayüzü | Pi'ye gider |
| `tools/` | Grafik çizimi, Pi için hız ölçümü | `bench_parser.py` Pi'de çalıştırılır |

## Yer istasyonu

Donanımsız denemek için önce `build.bat`, sonra:

```
python groundstation\main.py --sim
```

Tarayıcıda `http://127.0.0.1:8000` adresini açın. Sanal düzenek gerçek C protokol ve kontrol kodunu çalıştırır (`sim/sim_device.c`).

Pi üzerinde:

```
pip3 install -r groundstation/requirements.txt
sudo usermod -aG dialout $USER     # bir kez; sonra oturumu yeniden açın
python3 tools/bench_parser.py      # Pi yetişiyor mu?
python3 groundstation/main.py --port /dev/serial0 --host 0.0.0.0
```

- `--host 0.0.0.0` telefon ve dizüstünden erişim içindir. Arayüzde parola yoktur, herkese açık ağda çalıştırmayın.
- Bölümün Pi 1 kartlarında WiFi yoktur; dizüstüne Ethernet kablosuyla veya USB WiFi adaptörüyle bağlanılır.
- Sayfa internet gerektirmez, dış kaynak kullanmaz.
- Kayıtlar `groundstation/logs/` altına tam hızda (250 Hz) yazılır.

Otomatik test Pi'den yönetilir: KAPALI, FB ve FB+FF evrelerini 10'ar saniye koşturur, ilk 3 saniyeyi hata hesabına katmaz ve sonucu CSV ile tabloya yazar.

## STM32 yazılımı

Derlemek ve karta yüklemek için STM32CubeIDE ve `STM32Cube_FW_F4` paketi yeterlidir, CubeMX gerekmez:

```
python firmware\build_stm32.py           # derler: build\stm32\gimbal.elf
python firmware\build_stm32.py --flash   # kart mini-USB ile bağlıyken yükler
```

CubeIDE'de adım adım hata ayıklamak için `gimbal.elf` dosyasını "STM32 Cortex-M C/C++ Application" olarak açın. Pi üzerinden yüklemek için: `st-flash write gimbal.bin 0x08000000`.

Mod, komut, kalibrasyon ve hata mantığı `firmware/app/` içindedir. Sanal düzenek de aynı kodu çalıştırdığı için bu kısım kartsız test edilir. Yalnızca `firmware/board/` donanıma bağlıdır.

### Bağlantılar

| Parça | STM32 pini | Not |
|---|---|---|
| Platform IMU | PB6 SCL, PB9 SDA (I2C1), 5V, GND | Hattı kart üzerindeki ses yongası da kullanır; yonga sıfırda tutulur |
| Taban IMU | PA8 SCL, PC9 SDA (I2C3), 5V, GND | AD0 bağlanmaz, iki IMU ayrı hatta |
| Roll servo sinyali | PE9 (TIM1_CH1) | Servo gücü adaptörden, ortak GND şart |
| Pitch servo sinyali | PE11 (TIM1_CH2) | |
| Sarsıntı servosu sinyali | PE13 (TIM1_CH3) | |
| Telemetri (Pi) | PA2 TX → Pi pin 10, PA3 RX ← Pi pin 8, GND ↔ Pi pin 6 | USART2, 230400 baud; Pi'de `/dev/serial0` |
| Telemetri (USB) | Micro-USB (CN5) | Pi'de `/dev/ttyACM*`; telemetri iki yoldan da gider |
| Besleme, programlama | Mini-USB (CN1) | |
| Ölçüm pini | PE5 | Döngü süresi, lojik analizör için |

Buton (PA0): PARK -> Geri besleme -> Geri + ileri -> Kapalı. LED'ler: mavi yanıp sönüyor = kalibrasyon, mavi = Park, yeşil = stabilize, turuncu = hedef açı takibi, kırmızı = IMU hatası.

### Servo test yazılımı

IMU ve USB olmadan yalnızca servoları sürer; devreye almanın 3. ve 4. adımı için:

```
python firmware\build_stm32.py --servo-test --flash
```

Yalnızca PE9 servosunu sürer; PE11 ve PE13 hep ortadadır. Kart açılınca 2 sn ortada bekler, sonra servo sabit hızla ±45° gidip gelir, dişliler hiç durmaz (yeşil LED). Mavi butonla: turuncu = yavaşça ±30° gidip gelme, mavi = ortada sabit (kol takmak için), tüm LED'ler = 3 sn arayla -45°, 0°, +45° (açıölçerle `us_per_deg` ölçümü için), sonra yeniden yeşil. Bitince ana yazılımı yeniden yükleyin.

### IMU test yazılımı

Servolar, USB ve kontrol olmadan iki MPU6050'yi okur:

```
python firmware\build_stm32.py --imu-test --flash
python tools\read_imu_test.py          # ölçümleri karttan okur (ST-LINK USB'si bağlıyken)
```

LED'ler seçili IMU'nun eğimini gösterir: düzken platform için mavi, taban için turuncu yavaşça yanıp söner; 10°'den fazla eğilince o yöndeki LED sabit yanar; IMU yanıt vermiyorsa kırmızı hızlı yanıp söner. Mavi buton platform ile taban IMU'su arasında geçirir.

## Devreye alma (bu sırayla)

Düzenek Kasım 2026'da bu adımlarla devreye alınmıştır. Yeniden kurarken her adımı geçmeden sonrakine başlamayın. Ayarlar `firmware/board/board_config.h` içindedir.

1. **Yalnız kart ve USB.** Yükleyin, IMU ve servo bağlamayın. Mavi LED yanıp sönmeli; IMU olmadan kalibrasyon bitmez, bu normaldir. Bilgisayarda seri port görünmeli. Yer istasyonu `--port` ile bağlanıp 250 Hz telemetri göstermeli. Döngü süresi 2000 µs'nin çok altında olmalı.
2. **IMU'lar.** Düzeneği hareket ettirmeden açın, 2 sn sonra mavi LED sabit yanmalı. Her IMU'yu elle eğin: roll ve pitch doğru grafikte, doğru işaretle değişmeli. Yanlışsa `BOARD_MOUNT_*` satırını düzeltin. Veri 5 dakika sonra da kaymamalı.
3. **Servolar, mekanik takılı değilken.** Servo gücünü bağlayın, kollarını takmayın. Hedef açıyla (Geri besleme modunda) servoların döndüğünü görün. Orta konumu ve derece başına darbeyi (`center_us`, `us_per_deg`) açıölçerle ölçün. Darbeler 1000–2000 µs ile sınırlıdır.
4. **Servo yönü (en kritik adım).** Kolları takın, sarsıntı kapalıyken Geri besleme moduna geçin ve platformu elle yana eğin. Servo eğimi **ters yönde** düzeltmeli. Daha çok eğiyorsa yön yanlıştır: hemen Park'a geçin veya güç kablosunu çekin, `direction` değerini -1 yapın. Bunu Kp ve Ki'yi düşürerek (0,3 ve 1) yapın.
5. **Sarsıntı tablası.** Bağlantıları elle kontrol edin. Genliği ±3°, frekansı 0,5 Hz seçip Kapalı modda çalıştırın. Bantlı bağlantılar oynamıyorsa kademeli artırın.
6. **Kontrol ayarı.** Geri beslemede Kp ve Ki'yi titreşim başlayana kadar artırıp biraz geri alın. Sonra Geri + ileri modunda τ'yu 0'dan başlayıp hata en küçük olana kadar değiştirin.
7. **Ölçümler.** Otomatik testi çalıştırın; rapordaki sonuçlar artık gerçek ölçüm olur.

## Benzetim sonuçlarını okurken

Sayılar **ölçüm değildir**, rapora sonuç olarak yazılmamalıdır. Servo ve IMU parametreleri tahmindir (`sim/plant.c`). Benzetim kodun doğru çalıştığını ve modların sıralamasını gösterir; gerçek düzenekte hatalar daha büyük çıkacaktır.

## Protokol

```
0xAA 0x55 | tip (1) | sıra no (2, LE) | uzunluk (1) | veri (en fazla 64) | CRC-16 (2, LE)
```

CRC-16/CCITT-FALSE tip alanından verinin sonuna kadar hesaplanır. Telemetri verisi 24 bayttır, ayrıntısı `proto_telemetry_pack` içindedir. Telemetri hızı 250 Hz'dir: 500 Hz döngüde her 2 adımda bir gönderilir.

## Filtreler

Tamamlayıcı filtre ve Madgwick (β = 0,033) her zaman birlikte çalışır; kontrolde hangisinin kullanılacağı arayüzden seçilir, geçişte açı sıçramaz. Başlangıçta tamamlayıcı seçilidir. Telemetri seçili olmayan filtrenin açısını ve iki filtrenin işlemci süresini de taşır.

Benzetimde karşılaştırma için `build\filter_compare.exe`, gerçek kayıtta karşılaştırma (rapordaki T2 testi) için:

```
python tools\compare_filters.py groundstation\logs\kayit.csv
```

Kaynak (IEEE): S. O. H. Madgwick, "An efficient orientation filter for inertial and inertial/magnetic sensor arrays," Univ. of Bristol, Tech. Rep., 2010.

## Ölçümler

Rapordaki gerçek ölçümler `olcumler/` klasöründedir (yer istasyonunun 250 Hz CSV kayıtları):

| Dosya | İçerik |
|---|---|
| `final_5deg_{0.5,1,2}Hz_tau30.csv` | ±5° sarsıntı, KAPALI / FB / FB+FF evreleri, τ = 30 ms |
| `tau_{0,30,65,100,140}ms_5deg_1Hz.csv` | 1 Hz'de τ taraması |
| `hareketsiz_5dk_park.csv` | 5 dakika hareketsiz kayıt (filtre gürültüsü ve kayma, T2) |
| `test_5deg_*.csv` | İlk denemeler; roll servo kablosu temassızdı, sonuç için kullanılmaz |

Oran = platform roll std / taban roll std; her evrenin ilk 3 saniyesi atılır.

## Bilinen sınırlar

- Roll servosunun kolu bir diş kaymıştır: servo ortadayken platform yaklaşık −31° durur. Bu yüzden ±10°'den büyük sarsıntılar ±45° servo sınırına dayanır.
- Yer istasyonunda parola yoktur; yalnızca güvenilen yerel ağda çalıştırın.
- Testler IMU'nun dönme ekseninden uzak olmasını basit modelliyor; gerçek titreşim ve mekanik boşluk benzetimde yok.
