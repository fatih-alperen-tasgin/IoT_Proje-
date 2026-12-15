# Oturum Devir Ozeti (DURUM.md)

## 1. Tamamlanan Isler
- **Konum Onceligi Sadelestirildi (`konum_yedek.h`, `rol_master.h`, `IoT_Proje.ino`, yerel web paneli):** `WIFI_AG` ve `GPS_SABIT_KONUM` yedekleme dallari kaldirildi; gecerli GPS uydu kilidi (`$GPGGA` kalite > 0 veya `$GPRMC` durum `A`) varsa canli GPS koordinati, kilit yoksa veya kayboldugunda (`$GPRMC` `V`, `$GPGGA` kalite `0` veya 30 sn zaman asimi) dogrudan tek yedek koordinat (`40.74224774342719, 30.32573381041425`) aktif olacak sekilde guncellendi.
- **Mutfak Unitesi (`rol_mutfak.h`) Guncel Devreye Gore Yenilendi ve `COM3` (FT232) Uzerinde Canli Dogrulandi:**
  - Pin eslemeleri (`LM35 -> A0`, `IR Alev DO -> D1`, `Panik Butonu -> D2`, `MQ-2 DO -> D5`, `Servo Vana -> D6 / attach(..., 500, 2400)`, `Uyari LED -> D7`, ortak GND, `GPIO15/D8` yok) ve tamamen `millis()` tabanli bloklamayan akis kurgulandi.
  - LM35 (`A0`) icin `3.2V` referans, ayarlanabilir katsayi/ofset, 8 orneklik kayan ortalama, `60.0C` esik / `55.0C` histerezis / `2000 ms` debounce, `30000 ms` alarm tekrar araligi ve `ALARM_IPTAL`/`ALARM_SIFIRLA` sonrasi susturma korumasi eklendi; MQ-2 ve IR Alev icin `400 ms` parazit suzgeci eklendi.
  - Panik butonu (`MUTFAK_PANIK_BUTONU`) basildiginda otomatik vana kapatma (`90°`), `ALARM_SUSTUR` ile LED susturma, `ALARM_SIFIRLA`/`ALARM_IPTAL`/`NORMALE_DON` ile tum alarm/panik/susturma/ntfy temizligi ve vana acma (`0°`), `GAZ_TESTI`/`YANGIN_TESTI`, `PANIK_PASIF`/`PANIK_AKTIF` ve `SISTEM_TESTI` akislari tamamlandi.
  - Baglanti kuruldugunda tek seferlik dogrulama bildirimi (`[MQTT] Hazir` + 2 kisa LED darbesi + durum/telemetri yayini) ve kopup yeniden baglanmada tekrar tetiklenme eklendi; `IoT_Proje.ino` icinde `WIFI_DENEME_MS` `15000 ms` yapildi ve duz metin/JSON komut normalizasyonu eklendi.
- **Seri Port Gurultu Korumasi ve Sade Log Formati (`IoT_Proje.ino`, `rol_mutfak.h`):** Tum seri loglar `0x20-0x7E` ASCII suzgecli tek parca `guvenliSeriYazdir()` uzerine alindi; vana hareketinde seri log/telemetri `150 ms` ertelenip `450 ms` sonunda servo `detach()` ile serbest birakildi; loglar `[DURUM]`, `[ALARM]`, `[NTFY]`, `[KOMUT]` ve `---` ayiricilariyla kisa ve tekrarsiz hale getirildi.
- **`ntfy` Mobil Bildirim Formatlama (`rol_mutfak.h`, `rol_master.h`):** Her iki rolden `Click` ve `Actions` ozel basliklari kaldirildi; kisa yazdirilabilir ASCII `Title` ve harita baglantisini (`https://maps.google.com/?q=...`) dogrudan `300` baytlik govde metninde tasiyan sade sirali TLS kuyrugu uygulandi. `COM3` uzerinde canli `SISTEM_TESTI` ile `[NTFY] Mutfak | Sebep=MUTFAK_SISTEM_TESTI | Durum=GONDERILDI (200)` dogrulandi.
- **Yerel Web Kontrol Paneli (`akilli_acil_durum_mudahale_ve_iot_kontrol_paneli.html`):** Yedek koordinat (`40.742248, 30.325734`), canli `GAZ_TESTI`/`YANGIN_TESTI` komut gonderimi ve 6 sutunlu (`Saat | Birim | Olay / Kaynak | Durum / Deger | Aksiyon | Seviye`) tekrar onlemeli okunabilir Turkce kayit tablosu + CSV disari aktarimi guncellendi (`node --check` 0 hata, 44/44 DOM ID, 16/16 birim testi).
- **Derleme ve Test Dogrulamalari:** `arduino-cli` (`esp8266:esp8266:nodemcuv2`, `PubSubClient 2.8`, `ArduinoJson 7.4.3`) ile `ROL_MUTFAK`, `ROL_MASTER` (`--warnings all` 0 uyari/0 hata) ve `ROL_SALON` derlemeleri hatasiz tamamlandi; `g++ -Wall -Wextra -Werror` konum, mutfak ve master birim testleri gecti.

## 2. Mevcut Durum ve Siradaki Tek Adim
- **Mevcut Durum:** Mutfak (`ROL_MUTFAK`) karti `COM3` (FT232) uzerinde guncel yazilimla yuklu ve canli dogrulanmis durumda (`24.1-25.0C`, `Vana=ACIK(0)`, EMQX canli, `SISTEM_TESTI` -> `ntfy HTTP 200`, `COM3` serbest). `ROL_MASTER` ve `ROL_SALON` derlemeleri guncel ve hatasiz; ancak Master ve Salon kartlarina son degisiklikler henuz fiziksel olarak yuklenmedi. `apps_script_panel/Panel.html` kullanici istegiyle bu turda sabit birakildi.
- **Siradaki Tek Adim:** Master (`ROL_MASTER`) kartini USB'ye baglayip guncel `ROL_MASTER` yazilimini yuklemek; `115200` baud seri monitorde `TANIMLI_KONUM` (`40.742248, 30.325734`) / `GPS_UYDU` gecisini, panik butonu ve `SISTEM_TESTI` ile yeni `Click`/`Actions`-siz `ntfy` bildirimini (`HTTP 200`) dogrulamak (ardindan Salon kartina `ROL_SALON` yukleyip 3 kartli entegrasyon testine gecmek).

## 3. Kritik Kararlar / Kisitlar
- **Donanim ve Zamanlama Sinirlari:** Kod tabaninda `delay()` yoktur (tum akislar `millis()` tabanlidir) ve `GPIO15/D8` hicbir rolde kullanilmaz. Mutfak servosu (`D6`, FT232 `VIN` + ortak GND) `500-2400 us` darbe araligiyla surulur, `150 ms` seri/telemetri erteleme ve `450 ms` sonra `detach()` kullanilir.
- **Konum Onceligi:** `WIFI_AG` ve `GPS_SABIT_KONUM` kullanilmaz; yalnizca `GPS_UYDU -> TANIMLI_KONUM (40.74224774342719, 30.32573381041425)` iki katmanli zincir gecerlidir.
- **Sirali TLS ve Sade `ntfy`:** ESP8266 heap siniri nedeniyle `ntfy` istegi EMQX TLS gecici kapatilarak sirali kuyruktan gonderilir; mobil uyumluluk icin `Click`/`Actions` basliklari kullanilmaz, harita URL'si dogrudan ASCII govde metnine yazilir.
- **Guvenlik ve Kapsam:** `gizli_ayarlar.h` acik metin kimlik bilgisi icerir, paylasim disi tutulmalidir. `apps_script_panel/Panel.html` yerel panelle henuz senkronlanmadi (istenirse ayri adimda guncellenir).

## 4. Ilgili Dosyalar
- `DURUM.md` — Guncel oturum devir ozeti.
- `MIMARI.md` — Dosya haritasi ve temel veri/komut yapilari.
- `KARARLAR.md` — Teknik kararlar, gerekceler ve vazgecilen alternatifler gunlugu.
- `IoT_Proje.ino` — Tek ana taslak, ortak Wi-Fi (`15 sn` deneme), EMQX TLS (`8883`), UDP (`4210`), `guvenliSeriYazdir()` ASCII filtresi ve komut normalizasyonu.
- `konum_yedek.h` — Iki katmanli `KonumYoneticisi` (`GPS_UYDU -> TANIMLI_KONUM`), checksum'li NMEA cozucu ve tek yedek koordinat.
- `rol_mutfak.h` — Mutfak (Slave 1): LM35 (`A0`), IR Alev (`D1`), Panik (`D2`), MQ-2 (`D5`), SG90 Servo (`D6`, `500-2400 us`, `detach`), LED (`D7`), sirali TLS `ntfy` ve tam komut destegi.
- `rol_master.h` — Master (Antre): GPS/yedek konum, pasif buzzer (`D7`), LED (`D6`), panik (`D5`) ve sadelestirilmis sirali TLS `ntfy`.
- `rol_salon.h` — Salon (Slave 2): MPU-6050 bloklamayan kalibrasyon/deprem algilama, su seviye, panik butonu, otonom `VANA_KAPAT`.
- `gizli_ayarlar.h` — Wi-Fi, EMQX Cloud Serverless ve `ntfy` kanal sabitleri.
- `akilli_acil_durum_mudahale_ve_iot_kontrol_paneli.html` — Guncel yerel web kontrol paneli (6 sutunlu Turkce kayit tablosu + canli test komutlari).
- `apps_script_panel/Kod.gs`, `apps_script_panel/Panel.html`, `apps_script_panel/appsscript.json` — Google Apps Script Web Uygulamasi (bu oturumda degistirilmedi).
