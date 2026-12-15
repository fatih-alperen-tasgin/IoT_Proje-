# Akıllı Acil Durum Müdahale ve Konum Bildirim Sistemi (IoT_Proje)

ESP8266 NodeMCU tabanlı 3 birimli acil durum algılama, otonom müdahale (gaz vanası kapatma), konum bildirim (`ntfy`) ve EMQX Cloud Serverless (MQTT/WSS) tabanlı yerel web kontrol paneli projesidir.

---

## 1. Proje Mimarisi (3 Birimli Yapı)

Tüm birimler aynı ana taslaktan (`IoT_Proje.ino`) derlenir; kart rolü derleme sırasında `AKTIF_ROL` makrosu ile seçilir:

| Derleme Bayrağı | Rol | Dosya | Donanım ve Pin Özeti | Temel Görev |
| :--- | :--- | :--- | :--- | :--- |
| `-DAKTIF_ROL=1` | `ROL_MASTER` (Antre / Merkez) | `rol_master.h`, `konum_yedek.h` | NEO-6M GPS (`D2`/`D1`), Panik Butonu (`D5`), Uyarı LED (`D6`), Pasif Buzzer (`D7`) | İki katmanlı konum (`GPS_UYDU -> TANIMLI_KONUM`), merkezi sesli/ışıklı uyarı, panik ve `ntfy` bildirimi |
| `-DAKTIF_ROL=2` | `ROL_MUTFAK` (Mutfak) | `rol_mutfak.h` | LM35 (`A0`), IR Alev DO (`D1`), Panik Butonu (`D2`), MQ-2 Gaz DO (`D5`), SG90 Servo Vana (`D6`), Uyarı LED (`D7`) | Gaz/alev/sıcaklık algılama, otonom servo vana kapatma (`500–2400 us`, `detach()`), `ntfy` bildirimi |
| `-DAKTIF_ROL=3` | `ROL_SALON` (Salon) | `rol_salon.h` | MPU-6050 I2C (`SDA=D2/GPIO4`, `SCL=D7/GPIO13`), Su Sensörü (`A0`), Panik Butonu (`D5`), Uyarı LED (`D6`) | Deprem algılama ve ön rapor (`acildurum/rapor/deprem`), su baskını (`>= 200`), otonom `VANA_KAPAT`, `ntfy` bildirimi |

---

## 2. Kurulum ve `gizli_ayarlar.h` Oluşturma

Gerçek Wi-Fi, EMQX ve `ntfy` bilgileri güvenlik nedeniyle depoda tutulmaz. Kurulum için şablon dosyayı kopyalayın:

**Windows PowerShell:**
```powershell
Copy-Item gizli_ayarlar.ornek.h gizli_ayarlar.h
```

**Linux / macOS:**
```bash
cp gizli_ayarlar.ornek.h gizli_ayarlar.h
```

Ardından `gizli_ayarlar.h` dosyasını açıp kendi bilgilerinizi girin:

- `WIFI_AG_ADI` / `WIFI_SIFRESI`: 2.4 GHz Wi-Fi ağ adı ve şifresi
- `MQTT_SUNUCU` / `MQTT_PORT` (`8883`) / `MQTT_KULLANICI` / `MQTT_SIFRE`: EMQX Cloud Serverless TLS bağlantı bilgileri
- `NTFY_KANAL_ADI`: Yalnızca benzersiz `ntfy` kanal adı (`https://ntfy.sh/` ön ekini yazmayın)

> **Not:** `gizli_ayarlar.h` dosyası `.gitignore` içinde tanımlıdır; değişiklikleriniz Git'e eklenmez. Yedek konum koordinatlarını projenize göre düzenlemek isterseniz `konum_yedek.h` dosyasını güncelleyebilirsiniz.

---

## 3. Donanım ve Çalışma Kuralları

- **`GPIO15 / D8` Kullanılmaz:** ESP8266 açılış kilidini önlemek için hiçbir rolde `D8 (GPIO15)` pini kullanılmaz (derleme zamanı `static_assert` koruması mevcuttur).
- **Ortak `GND`:** Tüm sensörler, Mutfak servo motor beslemesi (`VIN` / harici 5V) ve NodeMCU aynı ortak toprak (`GND`) hattına bağlı olmalıdır.
- **Seri İzleme (`115200` baud):** Tüm loglar yazdırılabilir ASCII formatındadır (`guvenliSeriYazdir()`). Yazılım yüklerken seri monitör kapalı tutulmalıdır.
- **Bloklamasız Çalışma:** Kod tabanında `delay()` yoktur; tüm zamanlamalar ve süzgeçler `millis()` tabanlıdır.
- **Çevrimdışı Yerel Kontrol:** Wi-Fi veya EMQX yokken panik butonuna `2000 ms` uzun basarak ya da `115200` baud seri porttan `ALARM_SUSTUR` / `ALARM_SIFIRLA` yazarak yerel alarm kapatılabilir. Çevrimdışı tetiklenen alarmlar 4 kayıtlı sabit `ntfy` kuyruğunda bekletilir ve Wi-Fi gelince sırayla gönderilir.

---

## 4. Derleme ve Yükleme (`arduino-cli`)

**Gereksinimler:**
- `arduino-cli` ve `esp8266:esp8266` kart paketi (`esp8266:esp8266:nodemcuv2`)
- Kütüphaneler: `PubSubClient`, `ArduinoJson` (`Servo`, `Wire` ve `SoftwareSerial` ESP8266 çekirdeğiyle birlikte gelir)

**Derleme komutları (proje kök dizininde):**

```powershell
# 1) Master (Antre)
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 --warnings all --build-property "compiler.cpp.extra_flags=-DAKTIF_ROL=1" .

# 2) Mutfak
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 --warnings all --build-property "compiler.cpp.extra_flags=-DAKTIF_ROL=2" .

# 3) Salon
arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 --warnings all --build-property "compiler.cpp.extra_flags=-DAKTIF_ROL=3" .
```

**Karta yükleme örneği (`COM3` yerine kendi portunuzu yazın):**

```powershell
arduino-cli upload -p COM3 --fqbn esp8266:esp8266:nodemcuv2 .
```

*(Yükleme öncesinde ilgili rol bayrağıyla `compile` komutunu çalıştırmış olun veya `compile -u -p COM3` şeklinde birlikte çalıştırın.)*

---

## 5. Yerel Web Kontrol Paneli Kullanımı

`akilli_acil_durum_mudahale_ve_iot_kontrol_paneli.html` dosyası kurulum veya yerel sunucu gerektirmeden doğrudan tarayıcıda çalışır:

1. Dosyayı Chrome, Edge veya Firefox ile doğrudan açın.
2. **Simülasyon Modu:** Açılışta broker bağlantısı olmadan gaz, yangın, deprem, su baskını, vana ve harita senaryolarını test edebilirsiniz.
3. **Canlı Mod (EMQX WSS):** Sağ üstteki **EMQX MQTT Ayarları** düğmesine tıklayıp sunucu adresini, WebSocket TLS portunu (`8084`), kullanıcı adını ve şifreyi girerek bağlanın.
4. **Kontrol ve İzleme:**
   - Master, Mutfak ve Salon cihaz durumları, canlı telemetri ve birim bazlı alarm takibi
   - Kilitlenen konuma otomatik odaklanan Leaflet haritası
   - Uzaktan vana aç/kapat, `ALARM_SUSTUR`, `ALARM_SIFIRLA`, `KALIBRASYON_SIFIRLA` ve canlı test komutları (`GAZ_TESTI`, `YANGIN_TESTI`, `DEPREM_TESTI`, `SU_TESTI`, `SISTEM_TESTI`)
   - Deprem ön raporu (`Hafif` / `Orta` / `Siddetli`, `PGA`, süre) ve 6 sütunlu Türkçe olay kayıt tablosu + CSV dışa aktarımı
