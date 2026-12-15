/*
 * Slave Unite 1 Modulu (Mutfak - LM35 Sicaklik, MQ-2 Gaz DO, IR Alev DO, Panik, Servo Vana, Uyari LED)
 * Donanim: NodeMCU ESP8266 (FT232/CH340C), LM35 (A0), IR Alev DO (D1), Panik Butonu (D2), MQ-2 DO (D5), SG90 Servo (D6, VIN, 500-2400us), Uyari LED (D7)
 * Not: Tum birimler ortak GND hattini paylasir; GPIO15 (D8) ve bloklayan bekleme kullanilmaz.
 * Bu dosya yalnizca IoT_Proje.ino icinde AKTIF_ROL == ROL_MUTFAK seciliyken derlenir.
 */

#ifndef ROL_MUTFAK_H
#define ROL_MUTFAK_H

#include <Servo.h>
#include <ESP8266HTTPClient.h>
#include <math.h>

// --- KIMLIK VE KONU TANIMLARI ---
static const char* MUTFAK_CIHAZ_KIMLIGI  = "acildurum_mutfak_01";
static const char* MUTFAK_KONU_DURUM     = "acildurum/durum/mutfak";
static const char* MUTFAK_KONU_TELEMETRI = "acildurum/telemetri/mutfak";
static const char* MUTFAK_KONU_KOMUT     = "acildurum/komut/mutfak";

// --- PIN TANIMLARI (NodeMCU ESP8266 - GPIO15/D8 boot riski nedeniyle kullanilmadi) ---
static const uint8_t SICAKLIK_SENSOR_PIN     = A0; // A0 -> LM35 Analog Sicaklik Cikisi
static const uint8_t ALEV_SENSOR_PIN         = 5;  // D1 -> IR Alev Sensoru Dijital Cikisi (DO)
static const uint8_t BUTON_PIN               = 4;  // D2 -> Mutfak Panik Butonu (INPUT_PULLUP)
static const uint8_t GAZ_SENSOR_PIN          = 14; // D5 -> MQ-2 Gaz/Duman Sensoru Dijital Cikisi (DO)
static const uint8_t VANA_SERVO_PIN          = 12; // D6 -> SG90 180 Derece Servo Motor (Vana)
static const uint8_t UYARI_LED_PIN           = 13; // D7 -> Mutfak Uyari LED (+ 220 Ohm direnc)
static const uint8_t MUTFAK_YASAKLI_BOOT_PIN = 15; // D8 (GPIO15) -> Boot riski nedeniyle yasakli pin

static_assert(ALEV_SENSOR_PIN != MUTFAK_YASAKLI_BOOT_PIN &&
              BUTON_PIN       != MUTFAK_YASAKLI_BOOT_PIN &&
              GAZ_SENSOR_PIN  != MUTFAK_YASAKLI_BOOT_PIN &&
              VANA_SERVO_PIN  != MUTFAK_YASAKLI_BOOT_PIN &&
              UYARI_LED_PIN   != MUTFAK_YASAKLI_BOOT_PIN,
              "Mutfak pinlerinde GPIO15 (D8) kullanilamaz.");

static_assert(ALEV_SENSOR_PIN != BUTON_PIN &&
              ALEV_SENSOR_PIN != GAZ_SENSOR_PIN &&
              ALEV_SENSOR_PIN != VANA_SERVO_PIN &&
              ALEV_SENSOR_PIN != UYARI_LED_PIN &&
              BUTON_PIN       != GAZ_SENSOR_PIN &&
              BUTON_PIN       != VANA_SERVO_PIN &&
              BUTON_PIN       != UYARI_LED_PIN &&
              GAZ_SENSOR_PIN  != VANA_SERVO_PIN &&
              GAZ_SENSOR_PIN  != UYARI_LED_PIN &&
              VANA_SERVO_PIN  != UYARI_LED_PIN,
              "Mutfak dijital pinlerinde cakisma tespit edildi.");

// --- LM35 KALIBRASYON, ESIK VE ZAMANLAMA SABITLERI ---
// NodeMCU A0 dahili 220k/100k gerilim bolucu ust siniri ~3.2V (1.0V dogrudan ADC kartta 1.0f yapin)
static const float         LM35_ADC_REFERANS_V              = 3.2f;
static const float         LM35_ADC_MAKS_DEGER              = 1023.0f;
static const float         LM35_KALIBRASYON_KATSAYI         = 1.0f;   // Olcek ince ayari (varsayilan 1.0)
static const float         LM35_KALIBRASYON_OFSET_C         = 0.0f;   // Oda sicakligi ofseti (+/- C)
static const float         LM35_MIN_GECERLI_C               = 0.0f;
static const float         LM35_MAKS_GECERLI_C              = 150.0f;
static const int           LM35_ORNEK_SAYISI                = 8;      // Kayan ortalama penceresi (ADC gurultu filtresi)

static const float         SICAKLIK_ESIK_C                  = 60.0f;  // Yuksek sicaklik alarm esigi (C)
static const float         SICAKLIK_NORMAL_ESIK_C           = 55.0f;  // Alarm sifirlama histerezis esigi (C)
static const unsigned long SICAKLIK_DEBOUNCE_MS             = 2000;   // Anlik ADC sicramasini elemek icin sureklilik (ms)
static const unsigned long DIJITAL_SENSOR_DEBOUNCE_MS       = 400;    // Acilis/servo parazitini elemek icin MQ-2 sureklilik (ms)
static const unsigned long ALEV_ORNEKLEME_ARALIGI_MS        = 50;     // 20 Hz hizli IR alev ornekleme (cakmak alevi icin)
static const unsigned long ALEV_DEBOUNCE_MS                 = 200;    // Kararli alev algilama suzgeci (ms)
static const unsigned long ALEV_TITRESIM_TOL_MS             = 80;     // Cakmak alevi anlik kirpmasini tolere etme suresi (ms)

static const int           VANA_SERVO_MIN_US                = 500;    // CH340C/SG90 alt darbe siniri (us)
static const int           VANA_SERVO_MAKS_US               = 2400;   // CH340C/SG90 ust darbe siniri (us)
static const int           VANA_ACIK_ACISI                  = 0;      // Servo acik konum (derece)
static const int           VANA_KAPALI_ACISI                = 90;     // Servo kapali konum (derece)
static const unsigned long VANA_SERI_GECIKME_MS             = 150;    // Servo darbesi durulunca seri log/telemetri suresi (ms)
static const unsigned long VANA_SERVO_HAREKET_SURESI_MS     = 450;    // Hedef aciya ulasinca detach() suresi (ms)
static const bool          GAZ_AKTIF_SEVIYE                 = LOW;    // MQ-2 DO gazda LOW verir (gerekirse HIGH yapin)
static const bool          ALEV_AKTIF_SEVIYE                = LOW;    // IR Alev DO alevde LOW verir (gerekirse HIGH yapin)
static const float         MUTFAK_LOG_SICAKLIK_ESIK_C       = 2.0f;   // Durum logu sicaklik degisim esigi (C)
static const unsigned long MUTFAK_DURUM_LOG_MIN_ARALIK_MS   = 2000;   // Sicaklik degisimi loglari arasi min sure (ms)

static const unsigned long MUTFAK_ORNEKLEME_ARALIGI_MS      = 200;    // 5 Hz bloklamayan sensor tarama
static const unsigned long MUTFAK_TELEMETRI_ARALIGI_MS      = 3000;
static const unsigned long MUTFAK_ALARM_TEKRAR_MS           = 15000;  // Gaz/Alev alarm tekrar araligi (spam onleme)
static const unsigned long MUTFAK_SICAKLIK_ALARM_TEKRAR_MS  = 30000;  // Yuksek sicaklik alarm tekrar araligi (ms)
static const unsigned long MUTFAK_PANIK_TEKRAR_MS           = 1000;
static const unsigned long MUTFAK_NTFY_ARALIGI_MS           = 10000;  // ntfy bildirim spam onleme araligi (ms)
static const unsigned long MUTFAK_NTFY_ZAMAN_ASIMI_MS       = 8000;   // ntfy HTTPS zaman asimi (ms)
static const size_t        MUTFAK_NTFY_KUYRUK_KAPASITE      = 4;
static const size_t        MUTFAK_NTFY_SEBEP_SINIR          = 48;
static const size_t        MUTFAK_NTFY_BASLIK_SINIR         = 48;
static const size_t        MUTFAK_NTFY_GOVDE_SINIR          = 300;
static const unsigned long MUTFAK_UYARI_LED_PERIYOT_MS      = 350;
static const unsigned long MUTFAK_DOGRULAMA_LED_PERIYOT_MS  = 120;
static const uint8_t       MUTFAK_DOGRULAMA_LED_ADIM_SAYISI = 4;      // 2 kisa goz kirpma (HIGH/LOW x 2)

static Servo vanaServosu;

// --- DURUM DEGISKENLERI ---
static bool          vanaKapaliMi             = false;
static bool          panikButonuAktifMi       = true;
static bool          alarmAktifMi             = false;
static bool          alarmSusturulduMu        = false;
static bool          sonUyariPanikMi          = false;
static bool          sonGazAlgilandi          = false;
static bool          sonAlevDurumu            = false;
static bool          gazHamAktifMi            = false;
static bool          alevHamAktifMi           = false;
static int           sonAlevHamPinSeviye      = HIGH;
static unsigned long gazIlkTetikMs            = 0;
static unsigned long alevIlkTetikMs           = 0;
static unsigned long alevSonAktifMs           = 0;
static unsigned long sonAlevOrneklemeMs       = 0;
static bool          sonSicaklikAlarmMi       = false;
static bool          sicaklikEsikUstundeMi    = false;
static bool          sicaklikAlarmSusturuldu  = false;
static unsigned long sicaklikEsikBaslangicMs  = 0;
static int           sonHamSicaklikAdc        = 0;
static float         sonSicaklikC             = 0.0f;
static int           lm35HamOrnekleri[LM35_ORNEK_SAYISI] = {0, 0, 0, 0, 0, 0, 0, 0};
static int           lm35OrnekIndeks          = 0;
static int           lm35OrnekAdet            = 0;
static bool          uyariLedFazi             = false;
static bool          dogrulamaLedAktifMi      = false;
static uint8_t       dogrulamaLedAdim         = 0;
static unsigned long sonDogrulamaLedMs        = 0;
static bool          servoHareketAktifMi      = false;
static unsigned long servoHareketBaslangicMs  = 0;
static bool          ertelenmisHazirLoguVar   = false;
static bool          ertelenmisDurumLoguVar   = false;
static bool          ertelenmisDurumZorlaMi   = false;
static bool          ertelenmisTelemetriVar   = false;
static bool          ertelenmisKomutLoguVar   = false;
static char          ertelenmisKomutSatiri[160] = "";
static bool          ertelenmisAlarmLoguVar   = false;
static char          ertelenmisAlarmSebep[48] = "";
static bool          baglantiDogrulandiMi     = false;
static bool          ntfyGeciciYenidenBaglan  = false;
static bool          ilkNtfyGonderildiMi      = false;
static unsigned long sonNtfyZamaniMs          = 0;
static char          sonNtfySebep[MUTFAK_NTFY_SEBEP_SINIR] = "";
static char          ntfyKuyrukSebep[MUTFAK_NTFY_KUYRUK_KAPASITE][MUTFAK_NTFY_SEBEP_SINIR];
static char          ntfyKuyrukBaslik[MUTFAK_NTFY_KUYRUK_KAPASITE][MUTFAK_NTFY_BASLIK_SINIR];
static char          ntfyKuyrukGovde[MUTFAK_NTFY_KUYRUK_KAPASITE][MUTFAK_NTFY_GOVDE_SINIR];
static bool          ntfyKuyrukKritik[MUTFAK_NTFY_KUYRUK_KAPASITE] = {false, false, false, false};
static uint8_t       ntfyKuyrukAdet           = 0;
static bool          ilkOrneklemeYapildiMi    = false;
static bool          ilkAlarmGonderildiMi     = false;
static bool          ilkButonBasildiMi        = false;
static bool          butonBasiliMi            = false;
static bool          butonUzunBasmaIslendiMi  = false;
static unsigned long butonBaslangicMs         = 0;
static bool          ilkDurumLogYazildiMi     = false;
static bool          sonLogGaz                = false;
static bool          sonLogAlev               = false;
static bool          sonLogVanaKapali         = false;
static bool          sonLogAlarmAktif         = false;
static bool          sonLogAlarmSusturuldu    = false;
static bool          sonLogPanikAktif         = true;
static float         sonLogSicaklikC          = -100.0f;
static unsigned long sonDurumLogZamaniMs      = 0;
static char          sonYazilanDurumSatiri[192] = "";
static char          sonGonderilenSebep[32]   = "";
static char          sonIslenenKomut[32]      = "YOK";
static unsigned long sonOrneklemeMs           = 0;
static unsigned long sonTelemetriMs           = 0;
static unsigned long sonAlarmMs               = 0;
static unsigned long sonButonMs               = 0;
static unsigned long sonUyariLedMs            = 0;

struct MutfakTehlikeSonuc {
  bool        tehlikeVar;
  bool        otonomVanaKapat;
  const char* sebep;
  float       raporDegeri;
};

const char* rolAdi() { return "Mutfak Unitesi (Slave 1)"; }
const char* rolCihazKimligi() { return MUTFAK_CIHAZ_KIMLIGI; }
const char* rolDurumKonusu() { return MUTFAK_KONU_DURUM; }

static int lm35HamAdcSinirla(int hamAdc) {
  if (hamAdc < 0) {
    return 0;
  }
  if (hamAdc > 1023) {
    return 1023;
  }
  return hamAdc;
}

static float lm35HamDegerdenSantigratHesapla(
    int hamAdc,
    float referansV = LM35_ADC_REFERANS_V,
    float katsayi = LM35_KALIBRASYON_KATSAYI,
    float ofsetC = LM35_KALIBRASYON_OFSET_C) {
  int sinirliAdc = lm35HamAdcSinirla(hamAdc);
  if (isnan(referansV) || isinf(referansV) || referansV <= 0.0f) {
    referansV = LM35_ADC_REFERANS_V;
  }
  if (isnan(katsayi) || isinf(katsayi) || katsayi <= 0.0f) {
    katsayi = 1.0f;
  }
  if (isnan(ofsetC) || isinf(ofsetC)) {
    ofsetC = 0.0f;
  }

  float gerilimV = (static_cast<float>(sinirliAdc) / LM35_ADC_MAKS_DEGER) * referansV;
  float sicaklikC = (gerilimV * 100.0f * katsayi) + ofsetC; // LM35: 10 mV / C
  if (isnan(sicaklikC) || isinf(sicaklikC) || sicaklikC < LM35_MIN_GECERLI_C) {
    return LM35_MIN_GECERLI_C;
  }
  if (sicaklikC > LM35_MAKS_GECERLI_C) {
    return LM35_MAKS_GECERLI_C;
  }
  return sicaklikC;
}

static void lm35FiltreliOkumaGuncelle(int hamAdc) {
  int sinirliAdc = lm35HamAdcSinirla(hamAdc);
  lm35HamOrnekleri[lm35OrnekIndeks] = sinirliAdc;
  lm35OrnekIndeks = (lm35OrnekIndeks + 1) % LM35_ORNEK_SAYISI;
  if (lm35OrnekAdet < LM35_ORNEK_SAYISI) {
    lm35OrnekAdet++;
  }

  long hamToplam = 0;
  for (int i = 0; i < lm35OrnekAdet; i++) {
    hamToplam += lm35HamOrnekleri[i];
  }
  sonHamSicaklikAdc = (lm35OrnekAdet > 0) ? static_cast<int>((hamToplam + (lm35OrnekAdet / 2)) / lm35OrnekAdet) : sinirliAdc;
  sonSicaklikC = lm35HamDegerdenSantigratHesapla(sonHamSicaklikAdc);
}

static bool dijitalSensorDebounceGuncelle(
    bool hamAktifMi,
    bool& oncekiHamAktifMi,
    unsigned long& ilkTetikMs,
    unsigned long simdi) {
  if (!hamAktifMi) {
    oncekiHamAktifMi = false;
    return false;
  }
  if (!oncekiHamAktifMi) {
    oncekiHamAktifMi = true;
    ilkTetikMs = simdi;
    return false;
  }
  return ((simdi - ilkTetikMs) >= DIJITAL_SENSOR_DEBOUNCE_MS);
}

static bool alevSuzgeciGuncelle(
    bool hamAktifMi,
    bool& oncekiHamAktifMi,
    unsigned long& ilkTetikMs,
    unsigned long& sonAktifMs,
    unsigned long simdi) {
  if (hamAktifMi) {
    if (!oncekiHamAktifMi) {
      oncekiHamAktifMi = true;
      ilkTetikMs = simdi;
    }
    sonAktifMs = simdi;
    return ((simdi - ilkTetikMs) >= ALEV_DEBOUNCE_MS);
  }

  if (oncekiHamAktifMi && ((simdi - sonAktifMs) <= ALEV_TITRESIM_TOL_MS)) {
    return ((simdi - ilkTetikMs) >= ALEV_DEBOUNCE_MS);
  }

  oncekiHamAktifMi = false;
  return false;
}

static bool sicaklikAlarmDurumuGuncelle(float sicaklikC, unsigned long simdi) {
  if (isnan(sicaklikC) || isinf(sicaklikC)) {
    return sonSicaklikAlarmMi;
  }

  if (sicaklikC >= SICAKLIK_ESIK_C) {
    if (!sicaklikEsikUstundeMi) {
      sicaklikEsikUstundeMi = true;
      sicaklikEsikBaslangicMs = simdi;
    }
    if ((simdi - sicaklikEsikBaslangicMs) >= SICAKLIK_DEBOUNCE_MS) {
      sonSicaklikAlarmMi = true;
    }
  } else if (sicaklikC <= SICAKLIK_NORMAL_ESIK_C) {
    sicaklikEsikUstundeMi = false;
    sonSicaklikAlarmMi = false;
    sicaklikAlarmSusturuldu = false;
  } else if (!sonSicaklikAlarmMi) {
    sicaklikEsikUstundeMi = false;
  }

  return (sonSicaklikAlarmMi && !sicaklikAlarmSusturuldu);
}

static MutfakTehlikeSonuc mutfakTehlikeDegerlendir(bool alevVar, bool gazVar, bool sicaklikAlarmAktif, float sicaklikC) {
  if (alevVar) {
    return MutfakTehlikeSonuc{true, true, "YANGIN", 1.0f};
  }
  if (gazVar) {
    return MutfakTehlikeSonuc{true, true, "GAZ_KACAGI", 1.0f};
  }
  if (sicaklikAlarmAktif && !isnan(sicaklikC) && !isinf(sicaklikC)) {
    return MutfakTehlikeSonuc{true, true, "YUKSEK_SICAKLIK", sicaklikC};
  }
  return MutfakTehlikeSonuc{false, false, "", 0.0f};
}

static unsigned long sebepIcinTekrarAraligiAl(const char* sebep) {
  if (sebep != nullptr && strcmp(sebep, "YUKSEK_SICAKLIK") == 0) {
    return MUTFAK_SICAKLIK_ALARM_TEKRAR_MS;
  }
  if (sebep != nullptr && strcmp(sebep, "MUTFAK_PANIK_BUTONU") == 0) {
    return MUTFAK_PANIK_TEKRAR_MS;
  }
  return MUTFAK_ALARM_TEKRAR_MS;
}

static bool mutfakKomutKonusuMu(const char* konu) {
  if (konu == nullptr) {
    return false;
  }
  return (strcmp(konu, KONU_KOMUT) == 0 || strcmp(konu, MUTFAK_KONU_KOMUT) == 0);
}

static bool mutfakHedefUygunMu(const char* hedefMetni) {
  if (metinBosMu(hedefMetni)) {
    return true;
  }
  char temizHedef[24];
  komutMetniNormalizeEt(hedefMetni, temizHedef, sizeof(temizHedef));
  if (temizHedef[0] == '\0') {
    return true;
  }
  return (strcmp(temizHedef, "MUTFAK") == 0 ||
          strcmp(temizHedef, "HEPSI") == 0 ||
          strcmp(temizHedef, "ALL") == 0 ||
          strcmp(temizHedef, "ACILDURUM_MUTFAK_01") == 0);
}

static void dogrulamaLedBaslat(unsigned long simdi) {
  if (alarmAktifMi) {
    return;
  }
  dogrulamaLedAktifMi = true;
  dogrulamaLedAdim = 0;
  sonDogrulamaLedMs = simdi;
  digitalWrite(UYARI_LED_PIN, HIGH);
}

static void uyariLedGuncelle(unsigned long simdi) {
  if (alarmAktifMi) {
    dogrulamaLedAktifMi = false;
    if (alarmSusturulduMu) {
      uyariLedFazi = false;
      digitalWrite(UYARI_LED_PIN, LOW);
      return;
    }
    if (simdi - sonUyariLedMs >= MUTFAK_UYARI_LED_PERIYOT_MS) {
      sonUyariLedMs = simdi;
      uyariLedFazi = !uyariLedFazi;
      digitalWrite(UYARI_LED_PIN, uyariLedFazi ? HIGH : LOW);
    }
    return;
  }

  if (dogrulamaLedAktifMi) {
    if (simdi - sonDogrulamaLedMs >= MUTFAK_DOGRULAMA_LED_PERIYOT_MS) {
      sonDogrulamaLedMs = simdi;
      dogrulamaLedAdim++;
      if (dogrulamaLedAdim >= MUTFAK_DOGRULAMA_LED_ADIM_SAYISI) {
        dogrulamaLedAktifMi = false;
        digitalWrite(UYARI_LED_PIN, vanaKapaliMi ? HIGH : LOW);
      } else {
        digitalWrite(UYARI_LED_PIN, ((dogrulamaLedAdim % 2) == 0) ? HIGH : LOW);
      }
    }
    return;
  }

  uyariLedFazi = false;
  // Alarm pasifken vana kapaliysa LED sabit yanik kalir; vana aciksa soner
  digitalWrite(UYARI_LED_PIN, vanaKapaliMi ? HIGH : LOW);
}

static bool mutfakDurumSatiriOlustur(char* hedef, size_t hedefBoyut) {
  if (hedef == nullptr || hedefBoyut == 0) {
    return false;
  }

  float gosterimC = (isnan(sonSicaklikC) || isinf(sonSicaklikC)) ? 0.0f : sonSicaklikC;
  const char* gazMetni   = sonGazAlgilandi ? "ALARM" : "NORMAL";
  const char* alevMetni  = sonAlevDurumu ? "ALARM" : "NORMAL";
  const char* vanaMetni  = vanaKapaliMi ? "KAPALI(90)" : "ACIK(0)";
  const char* alarmMetni = !alarmAktifMi ? "PASIF" : (alarmSusturulduMu ? "SUSTURULDU" : "AKTIF");
  const char* panikMetni = panikButonuAktifMi ? "AKTIF" : "PASIF";

  int yazilan = snprintf(
    hedef,
    hedefBoyut,
    "[DURUM] Mutfak | Sicaklik=%.1fC | Gaz=%s | Alev=%s | Vana=%s | Alarm=%s | Panik=%s",
    static_cast<double>(gosterimC),
    gazMetni,
    alevMetni,
    vanaMetni,
    alarmMetni,
    panikMetni
  );
  if (yazilan < 0) {
    hedef[0] = '\0';
    return false;
  }
  hedef[hedefBoyut - 1] = '\0';
  return true;
}

static bool servoSeriBeklemeAktifMi(unsigned long simdi) {
  return (servoHareketAktifMi && (simdi - servoHareketBaslangicMs) < VANA_SERI_GECIKME_MS);
}

static void mutfakDurumSeriYazdir(bool zorlaYazdir) {
  unsigned long simdi = millis();
  if (servoSeriBeklemeAktifMi(simdi)) {
    ertelenmisDurumLoguVar = true;
    ertelenmisDurumZorlaMi = ertelenmisDurumZorlaMi || zorlaYazdir;
    return;
  }

  bool sicaklikDegisti = (!ilkDurumLogYazildiMi) ||
                         ((fabsf(sonSicaklikC - sonLogSicaklikC) >= MUTFAK_LOG_SICAKLIK_ESIK_C) &&
                          ((simdi - sonDurumLogZamaniMs) >= MUTFAK_DURUM_LOG_MIN_ARALIK_MS));
  bool durumDegisti    = (!ilkDurumLogYazildiMi) ||
                         (sonGazAlgilandi != sonLogGaz) ||
                         (sonAlevDurumu != sonLogAlev) ||
                         (vanaKapaliMi != sonLogVanaKapali) ||
                         (alarmAktifMi != sonLogAlarmAktif) ||
                         (alarmSusturulduMu != sonLogAlarmSusturuldu) ||
                         (panikButonuAktifMi != sonLogPanikAktif);

  if (!zorlaYazdir && !sicaklikDegisti && !durumDegisti) {
    return;
  }

  char satirTamponu[192];
  if (!mutfakDurumSatiriOlustur(satirTamponu, sizeof(satirTamponu))) {
    return;
  }

  // Ayni olay icinde birebir ayni durum satirini art arda tekrar basma
  if (ilkDurumLogYazildiMi && strcmp(satirTamponu, sonYazilanDurumSatiri) == 0) {
    return;
  }

  guvenliSeriYazdir(satirTamponu);
  metinGuvenliKopyala(sonYazilanDurumSatiri, sizeof(sonYazilanDurumSatiri), satirTamponu);

  ilkDurumLogYazildiMi  = true;
  sonDurumLogZamaniMs   = simdi;
  sonLogGaz             = sonGazAlgilandi;
  sonLogAlev            = sonAlevDurumu;
  sonLogVanaKapali      = vanaKapaliMi;
  sonLogAlarmAktif      = alarmAktifMi;
  sonLogAlarmSusturuldu = alarmSusturulduMu;
  sonLogPanikAktif      = panikButonuAktifMi;
  sonLogSicaklikC       = sonSicaklikC;
}

static void mutfakAlarmSeriYazdir(const char* sebep, bool ayiriciEkle = true) {
  if (ayiriciEkle) {
    olayAyiriciYazdir();
  }
  guvenliSeriFormatliYazdir(
    "[ALARM] Mutfak | Sebep=%s | Vana=%s",
    metinBosMu(sebep) ? "MUTFAK_ALARM" : sebep,
    vanaKapaliMi ? "KAPALI(90)" : "ACIK(0)"
  );
}

static void mutfakKomutLoglaVeyaErtele(const char* komut, const char* durumMetni) {
  unsigned long simdi = millis();
  if (servoSeriBeklemeAktifMi(simdi)) {
    snprintf(
      ertelenmisKomutSatiri,
      sizeof(ertelenmisKomutSatiri),
      "[KOMUT] %s -> %s",
      metinBosMu(komut) ? "BOS" : komut,
      metinBosMu(durumMetni) ? "-" : durumMetni
    );
    ertelenmisKomutSatiri[sizeof(ertelenmisKomutSatiri) - 1] = '\0';
    ertelenmisKomutLoguVar = true;
    return;
  }
  komutSeriYazdir(komut, durumMetni);
}

static void vanaDurumuAyarla(bool kapatilsinMi, bool telemetriPlanla = false) {
  unsigned long simdi = millis();
  vanaKapaliMi = kapatilsinMi;

  if (!vanaServosu.attached()) {
    vanaServosu.attach(VANA_SERVO_PIN, VANA_SERVO_MIN_US, VANA_SERVO_MAKS_US);
  }
  vanaServosu.write(vanaKapaliMi ? VANA_KAPALI_ACISI : VANA_ACIK_ACISI);
  servoHareketAktifMi = true;
  servoHareketBaslangicMs = simdi;

  // Servo akim darbesi sirasinda UART gurultusunu onlemek icin seri log ve telemetri 150 ms ertelenir
  ertelenmisDurumLoguVar = true;
  ertelenmisDurumZorlaMi = true;
  if (telemetriPlanla) {
    ertelenmisTelemetriVar = true;
  }
  uyariLedGuncelle(simdi);
}

void rolTelemetriGonder() {
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();

  JsonBelge belge;
  belge["cihaz"]          = "Mutfak";
  belge["sicaklikHamAdc"] = sonHamSicaklikAdc;
  belge["sicaklikC"]      = roundf(sonSicaklikC * 10.0f) / 10.0f;
  belge["sicaklikAlarm"]  = sonSicaklikAlarmMi;
  belge["gazAlgilandi"]   = sonGazAlgilandi;
  belge["alevAlgilandi"]  = sonAlevDurumu;
  belge["vanaKapali"]      = vanaKapaliMi;
  belge["alarmAktif"]      = alarmAktifMi;
  belge["alarmSusturuldu"] = alarmSusturulduMu;
  belge["panikAktif"]      = panikButonuAktifMi;
  belge["sonKomut"]        = sonIslenenKomut;
  belge["baglantiHazir"]   = baglantiDogrulandiMi;
  konumBilgisiBelgeyeEkle(belge, konum);

  mqttJsonYayinla(MUTFAK_KONU_TELEMETRI, belge, false);
}

static const char* mutfakNtfySebepEtiketi(const char* sebep) {
  if (metinBosMu(sebep)) {
    return "Acil Durum";
  }
  if (strcmp(sebep, "YANGIN") == 0) {
    return "Yangin";
  }
  if (strcmp(sebep, "YANGIN_TEST") == 0) {
    return "Yangin (Test)";
  }
  if (strcmp(sebep, "GAZ_KACAGI") == 0) {
    return "Gaz Kacagi";
  }
  if (strcmp(sebep, "GAZ_KACAGI_TEST") == 0) {
    return "Gaz Kacagi (Test)";
  }
  if (strcmp(sebep, "YUKSEK_SICAKLIK") == 0) {
    return "Yuksek Sicaklik";
  }
  if (strcmp(sebep, "MUTFAK_PANIK_BUTONU") == 0) {
    return "Panik Butonu";
  }
  if (strcmp(sebep, "MUTFAK_SISTEM_TESTI") == 0) {
    return "Sistem Testi";
  }
  return sebep;
}

static bool mutfakNtfySebepKritikMi(const char* sebep) {
  if (metinBosMu(sebep)) {
    return true;
  }
  return (strcmp(sebep, "MUTFAK_SISTEM_TESTI") != 0 && strcmp(sebep, "SISTEM_TESTI") != 0);
}

static void mutfakNtfyKuyrukTemizle() {
  for (size_t i = 0; i < MUTFAK_NTFY_KUYRUK_KAPASITE; i++) {
    ntfyKuyrukSebep[i][0]  = '\0';
    ntfyKuyrukBaslik[i][0] = '\0';
    ntfyKuyrukGovde[i][0]  = '\0';
    ntfyKuyrukKritik[i]    = false;
  }
  ntfyKuyrukAdet = 0;
}

static void mutfakNtfyKuyrukIndeksSil(uint8_t silIndeks) {
  if (ntfyKuyrukAdet == 0 || silIndeks >= ntfyKuyrukAdet) {
    return;
  }
  for (uint8_t i = silIndeks; (i + 1) < ntfyKuyrukAdet; i++) {
    metinGuvenliKopyala(ntfyKuyrukSebep[i], MUTFAK_NTFY_SEBEP_SINIR, ntfyKuyrukSebep[i + 1]);
    metinGuvenliKopyala(ntfyKuyrukBaslik[i], MUTFAK_NTFY_BASLIK_SINIR, ntfyKuyrukBaslik[i + 1]);
    metinGuvenliKopyala(ntfyKuyrukGovde[i], MUTFAK_NTFY_GOVDE_SINIR, ntfyKuyrukGovde[i + 1]);
    ntfyKuyrukKritik[i] = ntfyKuyrukKritik[i + 1];
  }
  ntfyKuyrukAdet--;
  ntfyKuyrukSebep[ntfyKuyrukAdet][0]  = '\0';
  ntfyKuyrukBaslik[ntfyKuyrukAdet][0] = '\0';
  ntfyKuyrukGovde[ntfyKuyrukAdet][0]  = '\0';
  ntfyKuyrukKritik[ntfyKuyrukAdet]    = false;
}

static bool mutfakNtfyMetniOlustur(
    char* hedef,
    size_t hedefBoyut,
    const char* cihazAdi,
    const char* sebep,
    const KonumPaketi& konum) {
  if (hedef == nullptr || hedefBoyut < 2) {
    return false;
  }
  const size_t etkinSinir  = (hedefBoyut > MUTFAK_NTFY_GOVDE_SINIR) ? MUTFAK_NTFY_GOVDE_SINIR : hedefBoyut;
  const char* guvenliCihaz = metinBosMu(cihazAdi) ? "Mutfak" : cihazAdi;
  const char* guvenliSebep = metinBosMu(sebep) ? "MUTFAK_ALARM" : sebep;
  const char* sebepEtiketi = mutfakNtfySebepEtiketi(guvenliSebep);
  const char* aksiyonMetni = vanaKapaliMi ? "Gaz Vanasi Kapatildi" : "Gaz Vanasi Acik";
  float gosterimC = (isnan(sonSicaklikC) || isinf(sonSicaklikC)) ? 0.0f : sonSicaklikC;

  char ustMetin[MUTFAK_NTFY_GOVDE_SINIR];
  int yazilan = snprintf(
    ustMetin,
    sizeof(ustMetin),
    "Birim: %s\nAlarm: %s\nAksiyon: %s\nSicaklik: %.1fC",
    guvenliCihaz,
    sebepEtiketi,
    aksiyonMetni,
    static_cast<double>(gosterimC)
  );
  if (yazilan <= 0) {
    hedef[0] = '\0';
    return false;
  }
  ustMetin[sizeof(ustMetin) - 1] = '\0';
  return ntfyKonumluGovdeOlustur(hedef, etkinSinir, ustMetin, konum, false);
}

static void mutfakNtfySirayaAl(const char* cihazAdi, const char* sebep) {
  const char* guvenliSebep = metinBosMu(sebep) ? "MUTFAK_ALARM" : sebep;
  if (metinBosMu(NTFY_KANAL_ADI)) {
    guvenliSeriFormatliYazdir("[NTFY] Mutfak | Sebep=%s | Durum=ATLANDI (KANAL_TANIMSIZ)", guvenliSebep);
    return;
  }

  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  char hazirGovde[MUTFAK_NTFY_GOVDE_SINIR];
  if (!mutfakNtfyMetniOlustur(hazirGovde, sizeof(hazirGovde), cihazAdi, guvenliSebep, konum)) {
    return;
  }

  const char* baslik = "Mutfak Acil Durum";
  bool kritikMi      = mutfakNtfySebepKritikMi(guvenliSebep);

  for (uint8_t i = 0; i < ntfyKuyrukAdet; i++) {
    if (strcmp(ntfyKuyrukSebep[i], guvenliSebep) == 0) {
      metinGuvenliKopyala(ntfyKuyrukBaslik[i], MUTFAK_NTFY_BASLIK_SINIR, baslik);
      metinGuvenliKopyala(ntfyKuyrukGovde[i], MUTFAK_NTFY_GOVDE_SINIR, hazirGovde);
      ntfyKuyrukKritik[i] = kritikMi;
      if (WiFi.status() != WL_CONNECTED) {
        guvenliSeriFormatliYazdir("[NTFY] Mutfak | Sebep=%s | Durum=KUYRUK_GUNCELLENDI (%u/4)",
                                  guvenliSebep, static_cast<unsigned>(ntfyKuyrukAdet));
      }
      return;
    }
  }

  if (ntfyKuyrukAdet >= MUTFAK_NTFY_KUYRUK_KAPASITE) {
    int cikarIndeks = -1;
    for (uint8_t i = 0; i < ntfyKuyrukAdet; i++) {
      if (!ntfyKuyrukKritik[i]) {
        cikarIndeks = static_cast<int>(i);
        break;
      }
    }
    if (cikarIndeks >= 0) {
      mutfakNtfyKuyrukIndeksSil(static_cast<uint8_t>(cikarIndeks));
    } else if (kritikMi) {
      mutfakNtfyKuyrukIndeksSil(0);
    } else {
      guvenliSeriFormatliYazdir("[NTFY] Mutfak | Sebep=%s | Durum=ATLANDI (KRITIK_KUYRUK_DOLU)", guvenliSebep);
      return;
    }
  }

  uint8_t hedefIndeks = ntfyKuyrukAdet;
  metinGuvenliKopyala(ntfyKuyrukSebep[hedefIndeks], MUTFAK_NTFY_SEBEP_SINIR, guvenliSebep);
  metinGuvenliKopyala(ntfyKuyrukBaslik[hedefIndeks], MUTFAK_NTFY_BASLIK_SINIR, baslik);
  metinGuvenliKopyala(ntfyKuyrukGovde[hedefIndeks], MUTFAK_NTFY_GOVDE_SINIR, hazirGovde);
  ntfyKuyrukKritik[hedefIndeks] = kritikMi;
  ntfyKuyrukAdet++;

  if (WiFi.status() != WL_CONNECTED) {
    guvenliSeriFormatliYazdir("[NTFY] Mutfak | Sebep=%s | Durum=KUYRUKTA (%u/4, WIFI_YOK)",
                              guvenliSebep, static_cast<unsigned>(ntfyKuyrukAdet));
  }
}

static void mutfakNtfyGonder(const char* sebep, const char* baslik, const char* govde, unsigned long simdi) {
  if (WiFi.status() != WL_CONNECTED || metinBosMu(NTFY_KANAL_ADI) || metinBosMu(govde)) {
    return;
  }
  const char* guvenliSebep = metinBosMu(sebep) ? "MUTFAK_ALARM" : sebep;
  char temizBaslik[MUTFAK_NTFY_BASLIK_SINIR] = "Mutfak Acil Durum";
  if (!metinBosMu(baslik)) {
    if (!guvenliAsciiTemizle(baslik, temizBaslik, sizeof(temizBaslik))) {
      metinGuvenliKopyala(temizBaslik, sizeof(temizBaslik), "Mutfak Acil Durum");
    }
  }
  const char* guvenliBaslik = temizBaslik;
  bool ayniSebepMi = (strcmp(sonNtfySebep, guvenliSebep) == 0);
  if (ilkNtfyGonderildiMi && ayniSebepMi && (simdi - sonNtfyZamaniMs < MUTFAK_NTFY_ARALIGI_MS)) {
    guvenliSeriFormatliYazdir(
      "[NTFY] Mutfak | Sebep=%s | Durum=ATLANDI (SPAM_ONLEME)",
      guvenliSebep
    );
    return;
  }

  char kanalTampon[64];
  ntfyKanalTemizle(NTFY_KANAL_ADI, kanalTampon, sizeof(kanalTampon));
  if (metinBosMu(kanalTampon)) {
    guvenliSeriFormatliYazdir("[NTFY] Mutfak | Sebep=%s | Durum=HATA (GECERSIZ_KANAL)", guvenliSebep);
    return;
  }

  ilkNtfyGonderildiMi = true;
  sonNtfyZamaniMs = simdi;
  metinGuvenliKopyala(sonNtfySebep, sizeof(sonNtfySebep), guvenliSebep);

  char adres[128];
  snprintf(adres, sizeof(adres), "https://ntfy.sh/%s", kanalTampon);

  // ESP8266 heap siniri nedeniyle EMQX TLS gecici serbest birakilir; ana dongu yeniden baglar
  if (mqttIstemci.connected() || guvenliIstemci.connected()) {
    ntfyGeciciYenidenBaglan = true;
    guvenliIstemci.flush();
    mqttIstemci.disconnect();
    guvenliIstemci.stop();
    yield();
  }

  WiFiClientSecure bildirimIstemci;
  bildirimIstemci.setInsecure();
  bildirimIstemci.setTimeout(MUTFAK_NTFY_ZAMAN_ASIMI_MS);

  HTTPClient httpIstemci;
  httpIstemci.setReuse(false);
  httpIstemci.setTimeout(MUTFAK_NTFY_ZAMAN_ASIMI_MS);

  if (httpIstemci.begin(bildirimIstemci, adres)) {
    httpIstemci.addHeader("Content-Type", "text/plain; charset=utf-8");
    httpIstemci.addHeader("Title", guvenliBaslik);
    httpIstemci.addHeader("Priority", "urgent");
    httpIstemci.addHeader("Tags", "warning");

    int yanitKodu = httpIstemci.POST(govde);
    if (yanitKodu > 0) {
      guvenliSeriFormatliYazdir(
        "[NTFY] Mutfak | Sebep=%s | Durum=GONDERILDI (%d)",
        guvenliSebep,
        yanitKodu
      );
    } else {
      char sslHata[64] = "";
      int sslKod = bildirimIstemci.getLastSSLError(sslHata, sizeof(sslHata));
      String hataMetni = httpIstemci.errorToString(yanitKodu);
      guvenliSeriFormatliYazdir(
        "[NTFY] Mutfak | Sebep=%s | Durum=HATA (%s, ssl=%d)",
        guvenliSebep,
        hataMetni.c_str(),
        sslKod
      );
    }
    httpIstemci.end();
  } else {
    guvenliSeriFormatliYazdir("[NTFY] Mutfak | Sebep=%s | Durum=HATA (HTTP_BASLATILAMADI)", guvenliSebep);
  }

  bildirimIstemci.stop();
  yield();
}

static void mutfakNtfyKuyrugunuIsle(unsigned long simdi) {
  if (ntfyKuyrukAdet == 0 || servoHareketAktifMi || WiFi.status() != WL_CONNECTED) {
    return;
  }
  char sebep[MUTFAK_NTFY_SEBEP_SINIR];
  char baslik[MUTFAK_NTFY_BASLIK_SINIR];
  char govde[MUTFAK_NTFY_GOVDE_SINIR];
  metinGuvenliKopyala(sebep, sizeof(sebep), ntfyKuyrukSebep[0]);
  metinGuvenliKopyala(baslik, sizeof(baslik), ntfyKuyrukBaslik[0]);
  metinGuvenliKopyala(govde, sizeof(govde), ntfyKuyrukGovde[0]);
  mutfakNtfyKuyrukIndeksSil(0);

  mutfakNtfyGonder(sebep, baslik, govde, simdi);
}

static void mutfakDurumVeTelemetriYayinla() {
  if (mqttIstemci.connected()) {
    mqttIstemci.publish(MUTFAK_KONU_DURUM, "CEVRIMICI", true);
  }
  rolTelemetriGonder();
}

static void vanaServoVeLogGuncelle(unsigned long simdi) {
  if (!servoSeriBeklemeAktifMi(simdi)) {
    if (ertelenmisHazirLoguVar) {
      ertelenmisHazirLoguVar = false;
      guvenliSeriFormatliYazdir(
        "[AG] Mutfak Hazir | Pin=A0,D1,D2,D5,D6,D7 | Esik=%.1fC | IR_D1=%s (Aktif=%s)",
        static_cast<double>(SICAKLIK_ESIK_C),
        (sonAlevHamPinSeviye == LOW) ? "LOW" : "HIGH",
        (ALEV_AKTIF_SEVIYE == LOW) ? "LOW" : "HIGH"
      );
    }
    bool blokBasladi = false;
    if (ertelenmisKomutLoguVar) {
      ertelenmisKomutLoguVar = false;
      olayAyiriciYazdir();
      guvenliSeriYazdir(ertelenmisKomutSatiri);
      blokBasladi = true;
    }
    if (ertelenmisAlarmLoguVar) {
      ertelenmisAlarmLoguVar = false;
      mutfakAlarmSeriYazdir(ertelenmisAlarmSebep, !blokBasladi);
    }
    if (ertelenmisDurumLoguVar) {
      bool zorla = ertelenmisDurumZorlaMi;
      ertelenmisDurumLoguVar = false;
      ertelenmisDurumZorlaMi = false;
      mutfakDurumSeriYazdir(zorla);
    }
    if (ertelenmisTelemetriVar) {
      ertelenmisTelemetriVar = false;
      mutfakDurumVeTelemetriYayinla();
    }
  }

  if (servoHareketAktifMi && (simdi - servoHareketBaslangicMs) >= VANA_SERVO_HAREKET_SURESI_MS) {
    if (vanaServosu.attached()) {
      vanaServosu.detach();
    }
    servoHareketAktifMi = false;
  }
}

static void mutfakBaglantiDogrulamasiTetikle(unsigned long simdi, bool durumYayinla) {
  if (baglantiDogrulandiMi) {
    return;
  }
  baglantiDogrulandiMi = true;
  dogrulamaLedBaslat(simdi);

  guvenliSeriYazdir("[MQTT] Hazir | Mutfak (komut ve telemetri aktif)");

  if (durumYayinla) {
    mutfakDurumVeTelemetriYayinla();
  }
}

static void mutfakBaglantiDogrulamasiKontrolEt(unsigned long simdi) {
  bool suAnBagliMi = (WiFi.status() == WL_CONNECTED && mqttIstemci.connected());
  if (!suAnBagliMi) {
    if (!ntfyGeciciYenidenBaglan) {
      baglantiDogrulandiMi = false;
    }
    return;
  }
  if (ntfyGeciciYenidenBaglan) {
    ntfyGeciciYenidenBaglan = false;
    baglantiDogrulandiMi = true;
    return;
  }
  mutfakBaglantiDogrulamasiTetikle(simdi, true);
}

static void mutfakAlarmYayinla(const char* sebep, float olcumDegeri) {
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  const char* guvenliSebep = metinBosMu(sebep) ? "MUTFAK_ALARM" : sebep;
  if (servoSeriBeklemeAktifMi(millis())) {
    metinGuvenliKopyala(ertelenmisAlarmSebep, sizeof(ertelenmisAlarmSebep), guvenliSebep);
    ertelenmisAlarmLoguVar = true;
  } else {
    mutfakAlarmSeriYazdir(guvenliSebep);
  }

  JsonBelge belge;
  belge["cihaz"]   = "Mutfak";
  belge["sebep"]   = guvenliSebep;
  belge["deger"]   = roundf(olcumDegeri * 10.0f) / 10.0f;
  belge["oncelik"] = "KRITIK";
  konumBilgisiBelgeyeEkle(belge, konum);

  if (!mqttJsonYayinla(KONU_ALARM, belge, false)) {
    belge["tur"] = "ALARM";
    if (yerelUdpJsonYayinla(belge)) {
      guvenliSeriFormatliYazdir("[ALARM] Mutfak | Sebep=%s | Kanal=UDP_YEDEK", guvenliSebep);
    }
  }
  mutfakNtfySirayaAl("Mutfak", guvenliSebep);
}

void rolMqttBaglandi() {
  mqttIstemci.subscribe(MUTFAK_KONU_KOMUT, 1);
  if (ntfyGeciciYenidenBaglan) {
    ntfyGeciciYenidenBaglan = false;
    baglantiDogrulandiMi = true;
    return;
  }
  baglantiDogrulandiMi = false;
  // IoT_Proje.ino hemen sonrasinda rolTelemetriGonder() cagirir (mukerrer yayin onlenir)
  mutfakBaglantiDogrulamasiTetikle(millis(), false);
}

void rolMqttMesajIsle(const char* konu, JsonDocument& belge) {
  if (!mutfakKomutKonusuMu(konu)) {
    return;
  }

  const char* hedefAlani = belge["hedef"] | (belge["cihaz"] | "");
  if (!mutfakHedefUygunMu(hedefAlani)) {
    return;
  }

  const char* hamKomut = belge["komut"] | (belge["command"] | (belge["cmd"] | ""));
  char komut[32];
  komutMetniNormalizeEt(hamKomut, komut, sizeof(komut));
  if (metinBosMu(komut)) {
    komutSeriYazdir("BOS", "GECERSIZ");
    return;
  }

  if (strcmp(komut, "VANA_KAPAT") == 0) {
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    vanaDurumuAyarla(true, true);
    mutfakKomutLoglaVeyaErtele(komut, "VANA_KAPANDI (Vana=KAPALI)");
  } else if (strcmp(komut, "VANA_AC") == 0) {
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    vanaDurumuAyarla(false, true);
    mutfakKomutLoglaVeyaErtele(komut, "VANA_ACILDI (Vana=ACIK)");
  } else if (strcmp(komut, "ALARM_SUSTUR") == 0) {
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    alarmSusturulduMu = true;
    if (WiFi.status() == WL_CONNECTED) {
      mutfakNtfyKuyrukTemizle();
    }
    uyariLedGuncelle(millis());
    mutfakKomutLoglaVeyaErtele(komut, "UYARI_SUSTURULDU");
    mutfakDurumSeriYazdir(true);
    mutfakDurumVeTelemetriYayinla();
  } else if (strcmp(komut, "PANIK_PASIF") == 0) {
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    panikButonuAktifMi = false;
    if (sonUyariPanikMi) {
      alarmAktifMi = false;
      alarmSusturulduMu = false;
      sonUyariPanikMi = false;
      if (WiFi.status() == WL_CONNECTED) {
        mutfakNtfyKuyrukTemizle();
      }
      uyariLedGuncelle(millis());
    }
    mutfakKomutLoglaVeyaErtele(komut, "PANIK_PASIF");
    mutfakDurumSeriYazdir(true);
    mutfakDurumVeTelemetriYayinla();
  } else if (strcmp(komut, "PANIK_AKTIF") == 0) {
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    panikButonuAktifMi = true;
    mutfakKomutLoglaVeyaErtele(komut, "PANIK_AKTIF");
    mutfakDurumSeriYazdir(true);
    mutfakDurumVeTelemetriYayinla();
  } else if (strcmp(komut, "ALARM_SIFIRLA") == 0 ||
             strcmp(komut, "ALARM_IPTAL") == 0 ||
             strcmp(komut, "NORMALE_DON") == 0 ||
             strcmp(komut, "NORMAL") == 0) {
    bool cevrimdisiNtfyKoru = (ntfyKuyrukAdet > 0 && WiFi.status() != WL_CONNECTED);
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    alarmAktifMi = false;
    alarmSusturulduMu = false;
    sonUyariPanikMi = false;
    panikButonuAktifMi = true;
    dogrulamaLedAktifMi = false;
    if (!cevrimdisiNtfyKoru) {
      mutfakNtfyKuyrukTemizle();
    }
    ilkAlarmGonderildiMi = false;
    sonGonderilenSebep[0] = '\0';
    if (sonSicaklikAlarmMi) {
      // Sicaklik esik altina inene kadar ayni sicaklik alarmi tekrar spam yapmaz
      sicaklikAlarmSusturuldu = true;
    }
    uyariLedFazi = false;
    digitalWrite(UYARI_LED_PIN, LOW);
    vanaDurumuAyarla(false, true);
    mutfakKomutLoglaVeyaErtele(
      komut,
      cevrimdisiNtfyKoru ? "NORMALE_DONDU (Vana=ACIK, NTFY_BEKLEMEDE)" : "NORMALE_DONDU (Vana=ACIK)"
    );
  } else if (strcmp(komut, "GAZ_TESTI") == 0 ||
             strcmp(komut, "TEST_GAZ") == 0 ||
             strcmp(komut, "GAZ_KACAGI_TEST") == 0 ||
             strcmp(komut, "GAZ_KACAGI") == 0) {
    unsigned long simdi = millis();
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    alarmAktifMi = true;
    alarmSusturulduMu = false;
    sonUyariPanikMi = false;
    vanaDurumuAyarla(true, true);
    uyariLedFazi = true;
    sonUyariLedMs = simdi;
    digitalWrite(UYARI_LED_PIN, HIGH);
    ilkAlarmGonderildiMi = true;
    sonAlarmMs = simdi;
    metinGuvenliKopyala(sonGonderilenSebep, sizeof(sonGonderilenSebep), "GAZ_KACAGI_TEST");
    mutfakKomutLoglaVeyaErtele(komut, "GAZ_TESTI (Vana=KAPALI)");
    mutfakAlarmYayinla("GAZ_KACAGI_TEST", 1023.0f);
  } else if (strcmp(komut, "YANGIN_TESTI") == 0 ||
             strcmp(komut, "TEST_YANGIN") == 0 ||
             strcmp(komut, "ALEV_TESTI") == 0) {
    unsigned long simdi = millis();
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    alarmAktifMi = true;
    alarmSusturulduMu = false;
    sonUyariPanikMi = false;
    vanaDurumuAyarla(true, true);
    uyariLedFazi = true;
    sonUyariLedMs = simdi;
    digitalWrite(UYARI_LED_PIN, HIGH);
    ilkAlarmGonderildiMi = true;
    sonAlarmMs = simdi;
    metinGuvenliKopyala(sonGonderilenSebep, sizeof(sonGonderilenSebep), "YANGIN_TEST");
    mutfakKomutLoglaVeyaErtele(komut, "YANGIN_TESTI (Vana=KAPALI)");
    mutfakAlarmYayinla("YANGIN_TEST", 1.0f);
  } else if (strcmp(komut, "SISTEM_TESTI") == 0 || strcmp(komut, "DURUM_SORGULA") == 0) {
    metinGuvenliKopyala(sonIslenenKomut, sizeof(sonIslenenKomut), komut);
    dogrulamaLedBaslat(millis());
    mutfakKomutLoglaVeyaErtele(komut, "MUTFAK_DOGRULANDI");
    mutfakDurumSeriYazdir(true);
    mutfakDurumVeTelemetriYayinla();
    if (strcmp(komut, "SISTEM_TESTI") == 0) {
      mutfakNtfySirayaAl("Mutfak", "MUTFAK_SISTEM_TESTI");
    }
  } else {
    olayAyiriciYazdir();
    guvenliSeriFormatliYazdir("[KOMUT] BILINMEYEN -> %s", komut);
  }
}

static void mutfakTehlikeAkisiniIsle(unsigned long simdi) {
  bool aktifSicaklikTehlikesi = sicaklikAlarmDurumuGuncelle(sonSicaklikC, simdi);
  MutfakTehlikeSonuc sonuc = mutfakTehlikeDegerlendir(
      sonAlevDurumu, sonGazAlgilandi, aktifSicaklikTehlikesi, sonSicaklikC);

  // Gaz, alev veya surekli yuksek sicaklik tehlikesinde vana gecikmesiz kapatilir
  if (sonuc.otonomVanaKapat && !vanaKapaliMi) {
    vanaDurumuAyarla(true);
  }

  if (sonuc.tehlikeVar) {
    bool yeniSebepMi = (strcmp(sonGonderilenSebep, sonuc.sebep) != 0);
    if (!alarmAktifMi || yeniSebepMi) {
      alarmSusturulduMu = false;
      uyariLedFazi = true;
      sonUyariLedMs = simdi;
      digitalWrite(UYARI_LED_PIN, HIGH);
    }
    alarmAktifMi = true;
    sonUyariPanikMi = false;

    unsigned long tekrarAraligiMs = sebepIcinTekrarAraligiAl(sonuc.sebep);
    bool alarmGonderilebilir = (!ilkAlarmGonderildiMi || yeniSebepMi || (simdi - sonAlarmMs >= tekrarAraligiMs));
    if (alarmGonderilebilir) {
      ilkAlarmGonderildiMi = true;
      sonAlarmMs = simdi;
      metinGuvenliKopyala(sonGonderilenSebep, sizeof(sonGonderilenSebep), sonuc.sebep);
      mutfakAlarmYayinla(sonuc.sebep, sonuc.raporDegeri);
      if (servoSeriBeklemeAktifMi(simdi)) {
        ertelenmisTelemetriVar = true;
      } else {
        rolTelemetriGonder();
      }
    }
  }
}

static bool mutfakAlevSensorunuTara(unsigned long simdi) {
  int hamPinSeviye = digitalRead(ALEV_SENSOR_PIN);
  bool hamAlev     = (hamPinSeviye == (ALEV_AKTIF_SEVIYE ? HIGH : LOW));
  bool oncekiAlev  = sonAlevDurumu;

  sonAlevDurumu = alevSuzgeciGuncelle(hamAlev, alevHamAktifMi, alevIlkTetikMs, alevSonAktifMs, simdi);

  if (hamPinSeviye != sonAlevHamPinSeviye) {
    sonAlevHamPinSeviye = hamPinSeviye;
    if (!servoSeriBeklemeAktifMi(simdi)) {
      guvenliSeriFormatliYazdir(
        "[DURUM] Mutfak | IR_D1=%s (Aktif=%s) | Alev=%s",
        (hamPinSeviye == LOW) ? "LOW" : "HIGH",
        (ALEV_AKTIF_SEVIYE == LOW) ? "LOW" : "HIGH",
        sonAlevDurumu ? "ALARM" : (hamAlev ? "DOGRULANIYOR" : "NORMAL")
      );
    }
  }

  return (!oncekiAlev && sonAlevDurumu);
}

static void mutfakSensorleriTara(unsigned long simdi) {
  lm35FiltreliOkumaGuncelle(analogRead(SICAKLIK_SENSOR_PIN));
  bool hamGaz = (digitalRead(GAZ_SENSOR_PIN) == GAZ_AKTIF_SEVIYE);
  sonGazAlgilandi = dijitalSensorDebounceGuncelle(hamGaz, gazHamAktifMi, gazIlkTetikMs, simdi);
  mutfakTehlikeAkisiniIsle(simdi);
}

static void mutfakPanikButonKontrolEt(unsigned long simdi) {
  bool suAnBasiliMi = (digitalRead(BUTON_PIN) == LOW);
  if (suAnBasiliMi) {
    if (!butonBasiliMi) {
      butonBasiliMi = true;
      butonUzunBasmaIslendiMi = false;
      butonBaslangicMs = simdi;
    } else if (!butonUzunBasmaIslendiMi && (simdi - butonBaslangicMs >= BUTON_UZUN_BASMA_MS)) {
      butonUzunBasmaIslendiMi = true;
      JsonBelge belge;
      belge["komut"] = "ALARM_SIFIRLA";
      rolMqttMesajIsle(KONU_KOMUT, belge);
    }
    return;
  }

  if (!butonBasiliMi) {
    return;
  }
  butonBasiliMi = false;
  unsigned long basiliSureMs = simdi - butonBaslangicMs;
  if (butonUzunBasmaIslendiMi || basiliSureMs < BUTON_KISA_MIN_MS) {
    return;
  }

  if (!panikButonuAktifMi) {
    return;
  }

  if (!ilkButonBasildiMi || (simdi - sonButonMs >= BUTON_DEBOUNCE_MS)) {
    ilkButonBasildiMi = true;
    sonButonMs = simdi;
    alarmAktifMi = true;
    alarmSusturulduMu = false;
    sonUyariPanikMi = true;

    // Panik butonu tetiklendiginde vana otomatik kapatilir (90 derece)
    if (!vanaKapaliMi) {
      vanaDurumuAyarla(true);
    }

    uyariLedFazi = true;
    sonUyariLedMs = simdi;
    digitalWrite(UYARI_LED_PIN, HIGH);

    bool yeniSebepMi = (strcmp(sonGonderilenSebep, "MUTFAK_PANIK_BUTONU") != 0);
    bool panikGonderilebilir = (!ilkAlarmGonderildiMi || yeniSebepMi || (simdi - sonAlarmMs >= MUTFAK_PANIK_TEKRAR_MS));
    if (panikGonderilebilir) {
      ilkAlarmGonderildiMi = true;
      sonAlarmMs = simdi;
      metinGuvenliKopyala(sonGonderilenSebep, sizeof(sonGonderilenSebep), "MUTFAK_PANIK_BUTONU");
      mutfakAlarmYayinla("MUTFAK_PANIK_BUTONU", 1.0f);
      mutfakDurumSeriYazdir(true);
      if (servoSeriBeklemeAktifMi(simdi)) {
        ertelenmisTelemetriVar = true;
      } else {
        mutfakDurumVeTelemetriYayinla();
      }
    }
  }
}

void rolKurulum() {
  // LM393 acik kolektor cikisli IR alev modulu icin INPUT_PULLUP kararlilik saglar
  pinMode(ALEV_SENSOR_PIN, INPUT_PULLUP);
  pinMode(GAZ_SENSOR_PIN, INPUT);
  pinMode(BUTON_PIN, INPUT_PULLUP);
  pinMode(UYARI_LED_PIN, OUTPUT);
  digitalWrite(UYARI_LED_PIN, LOW);

  // Ilk sensor okumalarini bloklamadan al (acilis parazitinde aninda alarm verme)
  unsigned long simdi = millis();
  lm35FiltreliOkumaGuncelle(analogRead(SICAKLIK_SENSOR_PIN));
  sonGazAlgilandi     = false;
  sonAlevDurumu       = false;
  sonAlevHamPinSeviye = digitalRead(ALEV_SENSOR_PIN);
  gazHamAktifMi       = (digitalRead(GAZ_SENSOR_PIN) == GAZ_AKTIF_SEVIYE);
  alevHamAktifMi      = (sonAlevHamPinSeviye == (ALEV_AKTIF_SEVIYE ? HIGH : LOW));
  gazIlkTetikMs       = simdi;
  alevIlkTetikMs      = simdi;
  alevSonAktifMs      = simdi;
  sonAlevOrneklemeMs  = simdi;
  sicaklikAlarmDurumuGuncelle(sonSicaklikC, simdi);

  vanaDurumuAyarla(false, false);
  ertelenmisHazirLoguVar = true;
}

void rolDongu() {
  unsigned long simdi = millis();
  vanaServoVeLogGuncelle(simdi);
  mutfakBaglantiDogrulamasiKontrolEt(simdi);
  mutfakNtfyKuyrugunuIsle(simdi);

  if (simdi - sonAlevOrneklemeMs >= ALEV_ORNEKLEME_ARALIGI_MS) {
    sonAlevOrneklemeMs = simdi;
    if (mutfakAlevSensorunuTara(simdi)) {
      mutfakTehlikeAkisiniIsle(simdi);
      mutfakDurumSeriYazdir(true);
    }
  }

  if (!ilkOrneklemeYapildiMi || (simdi - sonOrneklemeMs >= MUTFAK_ORNEKLEME_ARALIGI_MS)) {
    ilkOrneklemeYapildiMi = true;
    sonOrneklemeMs = simdi;
    mutfakSensorleriTara(simdi);
    mutfakDurumSeriYazdir(false);
  }

  mutfakPanikButonKontrolEt(simdi);
  uyariLedGuncelle(simdi);

  if (simdi - sonTelemetriMs >= MUTFAK_TELEMETRI_ARALIGI_MS) {
    sonTelemetriMs = simdi;
    rolTelemetriGonder();
  }
}

#endif // ROL_MUTFAK_H
