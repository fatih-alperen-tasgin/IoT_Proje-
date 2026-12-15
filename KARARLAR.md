# Teknik Kararlar ve Gerekce Gunlugu (KARARLAR.md)

- **Adim / Tarih:** Konum Onceligi Sadelestirme / 2026-12-13
- **Alinan Karar:** `WIFI_AG` ve `GPS_SABIT_KONUM` yedekleme katmanlari kaldirilarak iki katmanli `GPS_UYDU -> TANIMLI_KONUM (40.74224774342719, 30.32573381041425)` zincirine gecildi; `$GPRMC` `V` ve `$GPGGA` kalite `0` geldiginde aninda yedek konuma dusum eklendi.
- **Gerekcesi:** Uydu kilidi yokken veya kayboldugunda Wi-Fi tarama yukunu/belirsizligini ortadan kaldirip her zaman net ve sabit yedek koordinatin raporlanmasini saglamak.
- **Vazgecilen Alternatif:** Asenkron Wi-Fi AP taramasi (`WIFI_AG`) ve son GPS kilidini suresiz koruyan `GPS_SABIT_KONUM` katmani; gercek kilit kaybinda eski konumu gizledigi ve gereksiz karmasiklik olusturdugu icin elendi.

- **Adim / Tarih:** Mutfak Donanim Entegrasyonu ve Servo Darbe Siniri / 2026-12-13
- **Alinan Karar:** `rol_mutfak.h` guncel devreye (`LM35 -> A0`, `IR -> D1`, `Buton -> D2`, `MQ-2 DO -> D5`, `Servo -> D6`, `LED -> D7`) gore guncellendi; SG90 servo `attach(VANA_SERVO_PIN, 500, 2400)` darbe araligi, `150 ms` ertelenmis seri/telemetri ve `450 ms` sonra `detach()` ile suruldu.
- **Gerekcesi:** FT232/CH340C `VIN` beslemeli devrede tam `0°-90°` vana acisi saglamak, kondansator eklemeden servo hareket anindaki akim darbesinin UART TX ve `A0` ADC okumalarini bozmasini onlemek.
- **Vazgecilen Alternatif:** Varsayilan `attach(pin)` (`544-2400 us`) ile servoyu surekli bagli tutmak ve hareket aninda aninda `Serial.print` basmak; eksik aci, UART karakter bozulmasi ve bosta `A0` gurultusu urettigi icin elendi.

- **Adim / Tarih:** LM35 Kalibrasyon, Parazit Suzgeci ve Wi-Fi Yeniden Deneme / 2026-12-13
- **Alinan Karar:** LM35 icin `3.2V` NodeMCU bolucu referansi, 8 orneklik ortalama, `60C/55C` histerezis, `2000 ms` debounce, `30 sn` tekrar araligi ve `ALARM_IPTAL` susturma korumasi eklendi; MQ-2/IR icin `400 ms` suzgec ve `IoT_Proje.ino` icinde `WIFI_DENEME_MS = 15000` yapildi.
- **Gerekcesi:** Anlik ADC/acilis parazitlerinden kaynakli sahte yangin/sicaklik alarmlarini kesmek ve 7 saniye suren Wi-Fi el sikismasinin 5 saniyede bir `WiFi.begin()` ile yarida kesilmesini engellemek.
- **Vazgecilen Alternatif:** 4 orneklik filtre, 5 sn alarm tekrari ve `WIFI_DENEME_MS = 5000`; acilista sahte alarm ve surekli `BAGLANIYOR` dongusune yol actigi icin elendi.

- **Adim / Tarih:** `ntfy` Mobil Bildirim Sadelestirmesi / 2026-12-13
- **Alinan Karar:** Hem `rol_mutfak.h` hem `rol_master.h` icindeki `ntfy` POST isteklerinden `Click` ve `Actions` ozel basliklari kaldirildi; kisa ASCII `Title` ve harita URL'sini dogrudan `300` baytlik govde metninde tasiyan sirali TLS kuyrugu kullanildi.
- **Gerekcesi:** `Click` basligi bildirime tiklandiginda metni gostermeden haritayi aciyor, `Actions` basligi ise mobilde bildirimin dusmesine/format hatasina yol aciyordu; sade ASCII govdeyle `HTTP 200` ve mobilde tam okunabilirlik saglandi.
- **Vazgecilen Alternatif:** `Click` veya `Actions: view, ...` ozel basliklari kullanmak; mobil istemcide uyumluluk ve kullanilabilirlik sorunu olusturdugu icin elendi.

- **Adim / Tarih:** Seri Port ve Web Paneli Log Okunabilirligi / 2026-12-13
- **Alinan Karar:** Seri portta `guvenliSeriYazdir()` (`0x20-0x7E` ASCII suzgeci) ile kisa/tekrarsiz `[DURUM]`, `[ALARM]`, `[NTFY]`, `[KOMUT]` formatina; yerel web panelinde ise 6 sutunlu (`Saat | Birim | Olay / Kaynak | Durum / Deger | Aksiyon | Seviye`) tekrar onlemeli Turkce kayit tablosuna gecildi (`apps_script_panel/` kullanici tercihiyle sabit birakildi).
- **Gerekcesi:** Hem seri monitorde hem web panelinde "hangi birim + ne oldu + vana/alarm ne durumda" bilgisini ham kodlar ve mukerrer satirlar olmadan tek bakista okunabilir kilmak.
- **Vazgecilen Alternatif:** Cok parcali `Serial.print()` ciktisi ve ham `SNAKE_CASE` / `QoS 1` tablo satirlari; okunabilirligi dusurdugu ve UART bozulmasina acik oldugu icin elendi.
