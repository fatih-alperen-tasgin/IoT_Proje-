/*
 * Slave Unite 2 Modulu (Salon - MPU-6050 Deprem, Su Baskini, Panik Butonu, Uyari LED, ntfy Bildirim)
 * Donanim: NodeMCU ESP8266
 *   - MPU-6050 I2C     : SDA -> D2 (GPIO4), SCL -> D7 (GPIO13)
 *   - Su Seviyesi      : A0 (Analog)
 *   - Salon Panik      : D5 (GPIO14, INPUT_PULLUP)
 *   - Lokal Uyari LED  : D6 (GPIO12, + 220 Ohm direnc)
 * Not: GPIO15 (D8) boot riski nedeniyle kesinlikle kullanilmaz; tum zamanlamalar millis() tabanlidir.
 * Bu dosya yalnizca IoT_Proje.ino icinde AKTIF_ROL == ROL_SALON seciliyken derlenir.
 */

#ifndef ROL_SALON_H
#define ROL_SALON_H

#include <Wire.h>
#include <ESP8266HTTPClient.h>
#include <math.h>

// --- KIMLIK VE KONU TANIMLARI ---
static const char* SALON_CIHAZ_KIMLIGI     = "acildurum_salon_01";
static const char* SALON_KONU_DURUM        = "acildurum/durum/salon";
static const char* SALON_KONU_TELEMETRI    = "acildurum/telemetri/salon";
static const char* SALON_KONU_DEPREM_RAPOR = "acildurum/rapor/deprem";

// --- PIN TANIMLARI (NodeMCU ESP8266 - GPIO15/D8 boot riski nedeniyle kullanilmadi) ---
static const uint8_t I2C_SDA_PIN      = 4;   // D2 (GPIO4)  -> MPU-6050 SDA
static const uint8_t BUTON_PIN        = 14;  // D5 (GPIO14) -> Salon Panik Butonu (INPUT_PULLUP)
static const uint8_t UYARI_LED_PIN    = 12;  // D6 (GPIO12) -> Lokal Uyari LED (+ 220 Ohm direnc)
static const uint8_t I2C_SCL_PIN      = 13;  // D7 (GPIO13) -> MPU-6050 SCL
static const uint8_t SU_SENSOR_PIN    = A0;  // A0          -> Su Seviyesi Sensoru Analog Cikis
static const uint8_t YASAKLI_BOOT_PIN = 15;  // D8 (GPIO15) -> Boot riski nedeniyle yasakli pin

static_assert(I2C_SDA_PIN   != YASAKLI_BOOT_PIN &&
              BUTON_PIN     != YASAKLI_BOOT_PIN &&
              UYARI_LED_PIN != YASAKLI_BOOT_PIN &&
              I2C_SCL_PIN   != YASAKLI_BOOT_PIN,
              "GPIO15 (D8) boot riski nedeniyle kullanilamaz.");

static_assert(BUTON_PIN     != I2C_SDA_PIN &&
              BUTON_PIN     != UYARI_LED_PIN &&
              BUTON_PIN     != I2C_SCL_PIN &&
              I2C_SDA_PIN   != UYARI_LED_PIN &&
              I2C_SDA_PIN   != I2C_SCL_PIN &&
              UYARI_LED_PIN != I2C_SCL_PIN,
              "Salon dijital pinlerinde cakisma tespit edildi.");

// --- MPU-6050 REGISTER VE OLCEK SABITLERI ---
static const uint8_t MPU6050_ADRES         = 0x68;
static const uint8_t REG_CONFIG            = 0x1A;  // Dahili DLPF filtresi
static const uint8_t REG_ACCEL_CONFIG      = 0x1C;  // Ivme olcum araligi
static const uint8_t REG_ACCEL_XOUT_H      = 0x3B;  // X, Y, Z ham ivme baslangic adresi
static const uint8_t REG_PWR_MGMT_1        = 0x6B;  // Guc yonetimi
static const uint8_t DLPF_10HZ_AYARI       = 0x05;  // 10 Hz alcak geciren filtre (5 Hz icin 0x06)
static const uint8_t ARALIK_2G_AYARI       = 0x00;  // +/-2g en yuksek hassasiyet
static const float   IVME_OLCEK_2G         = 16384.0f;

// --- ESIK, KALIBRASYON VE ZAMANLAMA SABITLERI ---
static const float         ESIK_HAFIF_G                  = 0.08f; // P-dalgasi / hafif sarsinti esigi (g)
static const float         ESIK_KRITIK_G                 = 0.15f; // Orta sarsinti + otonom vana kesme (g)
static const float         ESIK_SIDDETLI_G               = 0.35f; // Siddetli deprem sinifi (g)
static const float         KALIBRASYON_MIN_VEKTOR_G      = 0.50f; // Duragan yercekimi alt siniri (g)
static const float         KALIBRASYON_MAKS_VEKTOR_G     = 1.60f; // Duragan yercekimi ust siniri (g)
static const float         KALIBRASYON_MAKS_EKSEN_G      = 2.10f; // Tek eksen ham olcum ust siniri (g)
static const float         KALIBRASYON_MAKS_YAYILIM_G    = 0.35f; // Kalibrasyon sirasinda izinli maks sapma (g)
static const int           SU_ADC_MIN_DEGER              = 0;
static const int           SU_ADC_MAKS_DEGER             = 1023;
static const int           SU_ESIK_DEGERI                = 200;   // 0-1023 arasi su baskini esigi
static const int           SALON_LOG_SU_DEGISIM_ESIK     = 50;    // Durum logu icin anlamli su degisimi
static const float         SALON_LOG_IVME_DEGISIM_ESIK_G = 0.05f; // Durum logu icin anlamli ivme degisimi
static const int           KALIBRASYON_ORNEK_SAYISI      = 200;   // Acilista 200 orneklik ortalama
static const int           KALIBRASYON_MIN_BASARILI      = 50;    // Kalibrasyon icin en az basarili ornek
static const uint8_t       KALIBRASYON_MAKS_OTODENEME    = 3;     // Acilista basarisizsa otomatik deneme limiti

static const unsigned long MPU_UYANMA_SURESI_MS           = 50;    // MPU-6050 uyanma beklemesi
static const unsigned long MPU_OTODENEME_ARALIGI_MS       = 5000;  // Basarisiz acilis kalibrasyonu yeniden deneme suresi
static const unsigned long KALIBRASYON_ORNEK_MS           = 10;    // Kalibrasyon ornek araligi
static const unsigned long ORNEKLEME_ARALIGI_MS           = 20;    // 50 Hz ivme ve sensor okuma
static const unsigned long SUREKLILIK_SURESI_MS           = 400;   // Tek darbeyi elemek icin min. sure
static const unsigned long DALGA_BOSLUK_TOL_MS            = 250;   // Salinim sifir gecisi toleransi
static const unsigned long OLAY_SESSIZLIK_MS              = 3000;  // Sarsinti bittikten sonra on rapor suresi
static const unsigned long DEPREM_RAPOR_MIN_SURE_MS       = 400;   // On rapor icin en az sarsinti suresi
static const unsigned long DEPREM_RAPOR_TEKRAR_ESIK_MS    = 5000;  // Iki deprem on raporu arasi min sure
static const unsigned long SU_PARAZIT_SUZGEC_MS           = 400;   // Su sensoru anlik sicrama suzgeci
static const unsigned long SALON_TELEMETRI_ARALIGI_MS     = 3000;
static const unsigned long SALON_ALARM_TEKRAR_MS          = 5000;
static const unsigned long SALON_PANIK_TEKRAR_MS          = 1000;
static const unsigned long SALON_TEST_LED_SURESI_MS       = 1000;
static const unsigned long SALON_DURUM_LOG_MIN_ARALIK_MS  = 2000;
static const unsigned long SALON_NTFY_ARALIGI_MS          = 10000; // Ayni sebep icin ntfy spam onleme araligi
static const unsigned long SALON_NTFY_ZAMAN_ASIMI_MS      = 8000;  // ntfy HTTPS zaman asimi
static const size_t        SALON_NTFY_KUYRUK_KAPASITE     = 4;     // Sabit boyutlu cevrimdisi ntfy kuyrugu
static const size_t        SALON_NTFY_SEBEP_SINIR         = 48;
static const size_t        SALON_NTFY_BASLIK_SINIR        = 48;
static const size_t        SALON_NTFY_GOVDE_SINIR         = 300;   // ntfy govde tampon boyutu (bayt)

// --- KALIBRASYON VE OLCUM DEGISKENLERI ---
static bool          mpuHazirMi                = false;
static bool          mpuKalibreEdildiMi        = false;
static bool          mpuUyanmaBekleniyorMu     = false;
static unsigned long mpuUyanmaBaslangicMs      = 0;
static uint8_t       mpuOtoDenemeSayisi        = 0;
static unsigned long sonMpuOtoDenemeMs         = 0;
static bool          kalibrasyonAktifMi        = false;
static int           kalibrasyonDenemeSayisi   = 0;
static int           kalibrasyonBasariliSayisi = 0;
static double        kalibrasyonToplamX        = 0.0;
static double        kalibrasyonToplamY        = 0.0;
static double        kalibrasyonToplamZ        = 0.0;
static float         kalibrasyonMinX           = 0.0f;
static float         kalibrasyonMaksX          = 0.0f;
static float         kalibrasyonMinY           = 0.0f;
static float         kalibrasyonMaksY          = 0.0f;
static float         kalibrasyonMinZ           = 0.0f;
static float         kalibrasyonMaksZ          = 0.0f;
static unsigned long sonKalibrasyonOrnekMs     = 0;
static float         bazX                      = 0.0f;
static float         bazY                      = 0.0f;
static float         bazZ                      = 1.0f;

static float         sonAnlikIvmeG             = 0.0f;
static float         sonDikeyIvmeG             = 0.0f;
static float         sonYatayIvmeG             = 0.0f;
static float         sonZirveIvmeG             = 0.0f;
static int           sonSuSeviyesi             = 0;
static bool          sonSuBaskiniAktifMi       = false;
static bool          suTestiAktifMi            = false;
static bool          depremTestiAktifMi        = false;
static bool          suEsikUstundeMi           = false;
static unsigned long suIlkEsikMs               = 0;
static bool          lokalUyariAktifMi         = false;
static bool          panikButonuAktifMi        = true;
static bool          sonUyariPanikMi           = false;
static bool          bilinenVanaKapaliMi       = false;
static bool          testModuAktifMi           = false;
static unsigned long testBaslangicMs           = 0;
static bool          ilkAlarmGonderildiMi      = false;
static bool          ilkButonBasildiMi         = false;
static bool          butonBasiliMi             = false;
static bool          butonUzunBasmaIslendiMi   = false;
static unsigned long butonBaslangicMs          = 0;
static char          sonGonderilenSebep[32]    = "";

// --- NTFY SABIT BOYUTLU 4 ELEMANLI SIRALI TLS KUYRUGU (DINAMIK HEAP YOK) ---
static bool          ntfyGeciciYenidenBaglan   = false;
static bool          ilkNtfyGonderildiMi       = false;
static unsigned long sonNtfyZamaniMs           = 0;
static char          sonNtfySebep[SALON_NTFY_SEBEP_SINIR] = "";
static char          ntfyKuyrukSebep[SALON_NTFY_KUYRUK_KAPASITE][SALON_NTFY_SEBEP_SINIR];
static char          ntfyKuyrukBaslik[SALON_NTFY_KUYRUK_KAPASITE][SALON_NTFY_BASLIK_SINIR];
static char          ntfyKuyrukGovde[SALON_NTFY_KUYRUK_KAPASITE][SALON_NTFY_GOVDE_SINIR];
static bool          ntfyKuyrukKritik[SALON_NTFY_KUYRUK_KAPASITE] = {false, false, false, false};
static uint8_t       ntfyKuyrukAdet            = 0;

// --- DEPREM OLAYI VE ON RAPOR KUYRUK TAKIBI ---
static bool          sarsintiTakipAktifMi      = false;
static bool          depremOlayiAktifMi        = false;
static bool          olaydaVanaKapatildiMi     = false;
static bool          olayRaporYayinlandiMi     = false;
static bool          ilkDepremRaporuGonderildi = false;
static unsigned long sonDepremRaporMs          = 0;
static uint32_t      depremOlaySayaci          = 0;
static unsigned long sarsintiIlkMs             = 0;
static unsigned long sonSarsintiPikMs          = 0;
static unsigned long sonSessizlikReferansMs    = 0;
static unsigned long olayBaslangicMs           = 0;
static float         olayZirvePgaG             = 0.0f;
static float         olayZirveDikeyG           = 0.0f;
static float         olayZirveYatayG           = 0.0f;
static float         sonRaporPgaG              = 0.0f;
static float         sonRaporSureSn            = 0.0f;

static bool          depremRaporBekliyorMu     = false;
static bool          bekleyenRaporNtfyGonder   = false;
static uint32_t      bekleyenRaporOlayId       = 0;
static float         bekleyenRaporPgaG         = 0.0f;
static float         bekleyenRaporDikeyG       = 0.0f;
static float         bekleyenRaporYatayG       = 0.0f;
static float         bekleyenRaporSureSn       = 0.0f;
static bool          bekleyenRaporVanaKapali   = false;

// --- DURUM LOGU TEKRAR ONLEME TAKIBI ---
static bool          ilkSalonDurumLogYazildiMi = false;
static bool          sonLogMpuHazirMi          = false;
static bool          sonLogKalibreAktifMi      = false;
static bool          sonLogDepremAktifMi       = false;
static bool          sonLogSuBaskiniMi         = false;
static bool          sonLogVanaKapaliMi        = false;
static bool          sonLogLokalUyariMi        = false;
static bool          sonLogPanikAktifMi        = true;
static int           sonLogSuSeviyesi          = -1;
static float         sonLogIvmeG               = -1.0f;
static unsigned long sonSalonDurumLogMs        = 0;
static char          sonSalonDurumSatiri[192]  = "";

// --- ZAMANLAYICILAR ---
static unsigned long sonOrneklemeMs            = 0;
static unsigned long sonTelemetriMs            = 0;
static unsigned long sonAlarmMs                = 0;
static unsigned long sonButonMs                = 0;

const char* rolAdi() { return "Salon Unitesi (Slave 2 - MPU-6050)"; }
const char* rolCihazKimligi() { return SALON_CIHAZ_KIMLIGI; }
const char* rolDurumKonusu() { return SALON_KONU_DURUM; }

static float salonGuvenliFloat(float deger) {
  if (isnan(deger) || isinf(deger)) {
    return 0.0f;
  }
  return deger;
}

static bool salonGecerliIvmeOrnegiMi(float ax, float ay, float az) {
  if (!isfinite(ax) || !isfinite(ay) || !isfinite(az)) {
    return false;
  }
  if (fabsf(ax) > KALIBRASYON_MAKS_EKSEN_G ||
      fabsf(ay) > KALIBRASYON_MAKS_EKSEN_G ||
      fabsf(az) > KALIBRASYON_MAKS_EKSEN_G) {
    return false;
  }
  float vektorG = sqrtf((ax * ax) + (ay * ay) + (az * az));
  if (!isfinite(vektorG)) {
    return false;
  }
  return (vektorG >= KALIBRASYON_MIN_VEKTOR_G && vektorG <= KALIBRASYON_MAKS_VEKTOR_G);
}

static int salonAnalogSinirla(int hamDeger) {
  if (hamDeger < SU_ADC_MIN_DEGER) {
    return SU_ADC_MIN_DEGER;
  }
  if (hamDeger > SU_ADC_MAKS_DEGER) {
    return SU_ADC_MAKS_DEGER;
  }
  return hamDeger;
}

static bool salonSureklilikSuzgeciGuncelle(
    bool hamAktifMi,
    unsigned long simdi,
    unsigned long esikSureMs,
    bool& oncekiHamAktifMi,
    unsigned long& ilkTetikMs) {
  if (!hamAktifMi) {
    oncekiHamAktifMi = false;
    return false;
  }
  if (!oncekiHamAktifMi) {
    oncekiHamAktifMi = true;
    ilkTetikMs = simdi;
  }
  return ((simdi - ilkTetikMs) >= esikSureMs);
}

static bool salonAlarmTekrarIzinliMi(const char* sebep, unsigned long simdi, unsigned long tekrarAraligiMs) {
  if (!ilkAlarmGonderildiMi) {
    return true;
  }
  if (!metinBosMu(sebep) && strcmp(sonGonderilenSebep, sebep) != 0) {
    return true;
  }
  return ((simdi - sonAlarmMs) >= tekrarAraligiMs);
}

static bool salonHedefUygunMu(const char* hedefMetni) {
  if (metinBosMu(hedefMetni)) {
    return true;
  }
  char temizHedef[24];
  komutMetniNormalizeEt(hedefMetni, temizHedef, sizeof(temizHedef));
  if (temizHedef[0] == '\0') {
    return true;
  }
  return (strcmp(temizHedef, "SALON") == 0 ||
          strcmp(temizHedef, "HEPSI") == 0 ||
          strcmp(temizHedef, "ALL") == 0 ||
          strcmp(temizHedef, "ACILDURUM_SALON_01") == 0);
}

static const char* siddetSinifiBelirle(float pgaG) {
  float guvenliPgaG = salonGuvenliFloat(pgaG);
  if (guvenliPgaG >= ESIK_SIDDETLI_G) {
    return "SIDDETLI";
  }
  if (guvenliPgaG >= ESIK_KRITIK_G) {
    return "ORTA_KRITIK";
  }
  if (guvenliPgaG >= ESIK_HAFIF_G) {
    return "HAFIF_P_DALGASI";
  }
  return "NORMAL";
}

static const char* salonDepremSinifEtiketi(float pgaG) {
  float guvenliPgaG = salonGuvenliFloat(pgaG);
  if (guvenliPgaG >= ESIK_SIDDETLI_G) {
    return "Siddetli";
  }
  if (guvenliPgaG >= ESIK_KRITIK_G) {
    return "Orta";
  }
  if (guvenliPgaG >= ESIK_HAFIF_G) {
    return "Hafif";
  }
  return "Normal";
}

static const char* salonVanaDurumuMetni() {
  return (bilinenVanaKapaliMi || olaydaVanaKapatildiMi) ? "KAPALI" : "ACIK";
}

static float salonAktifDepremSureSnAl(unsigned long simdi) {
  if (depremOlayiAktifMi) {
    unsigned long referansMs = (sonSarsintiPikMs >= olayBaslangicMs) ? sonSarsintiPikMs : simdi;
    unsigned long sureMs     = referansMs - olayBaslangicMs;
    if (sureMs < SUREKLILIK_SURESI_MS) {
      sureMs = simdi - olayBaslangicMs;
    }
    return salonGuvenliFloat(static_cast<float>(sureMs) / 1000.0f);
  }
  return salonGuvenliFloat(sonRaporSureSn);
}

static const char* salonNtfyBaslikAl(const char* sebep) {
  if (metinBosMu(sebep)) {
    return "Salon Acil Durum";
  }
  if (strcmp(sebep, "DEPREM_ON_RAPORU") == 0) {
    return "Salon: Deprem On Raporu";
  }
  if (strcmp(sebep, "DEPREM_KRITIK") == 0) {
    return "Salon: Kritik Deprem";
  }
  if (strcmp(sebep, "DEPREM_KRITIK_TEST") == 0) {
    return "Salon: Deprem Testi";
  }
  if (strcmp(sebep, "DEPREM_P_DALGASI") == 0) {
    return "Salon: Sarsinti";
  }
  if (strcmp(sebep, "SU_BASKINI") == 0) {
    return "Salon: Su Baskini";
  }
  if (strcmp(sebep, "SU_BASKINI_TEST") == 0) {
    return "Salon: Su Baskini Test";
  }
  if (strcmp(sebep, "SALON_PANIK_BUTONU") == 0) {
    return "Salon: Panik";
  }
  if (strcmp(sebep, "SALON_SISTEM_TESTI") == 0 || strcmp(sebep, "SISTEM_TESTI") == 0) {
    return "Salon: Sistem Testi";
  }
  return "Salon Acil Durum";
}

static const char* salonNtfySebepEtiketi(const char* sebep) {
  if (metinBosMu(sebep)) {
    return "Acil Durum";
  }
  if (strcmp(sebep, "DEPREM_ON_RAPORU") == 0) {
    return "Deprem On Raporu";
  }
  if (strcmp(sebep, "DEPREM_KRITIK") == 0) {
    return "Deprem (Kritik)";
  }
  if (strcmp(sebep, "DEPREM_KRITIK_TEST") == 0) {
    return "Deprem (Test)";
  }
  if (strcmp(sebep, "DEPREM_P_DALGASI") == 0) {
    return "Deprem / P-Dalgasi";
  }
  if (strcmp(sebep, "SU_BASKINI") == 0) {
    return "Su Baskini";
  }
  if (strcmp(sebep, "SU_BASKINI_TEST") == 0) {
    return "Su Baskini (Test)";
  }
  if (strcmp(sebep, "SALON_PANIK_BUTONU") == 0) {
    return "Panik Butonu";
  }
  if (strcmp(sebep, "SALON_SISTEM_TESTI") == 0 || strcmp(sebep, "SISTEM_TESTI") == 0) {
    return "Sistem Testi";
  }
  return sebep;
}

static bool salonNtfySebepKritikMi(const char* sebep) {
  if (metinBosMu(sebep)) {
    return true;
  }
  return (strcmp(sebep, "SALON_SISTEM_TESTI") != 0 && strcmp(sebep, "SISTEM_TESTI") != 0);
}

static void salonNtfyKuyrukTemizle() {
  for (size_t i = 0; i < SALON_NTFY_KUYRUK_KAPASITE; i++) {
    ntfyKuyrukSebep[i][0]  = '\0';
    ntfyKuyrukBaslik[i][0] = '\0';
    ntfyKuyrukGovde[i][0]  = '\0';
    ntfyKuyrukKritik[i]    = false;
  }
  ntfyKuyrukAdet = 0;
}

static void salonNtfyKuyrukIndeksSil(uint8_t silIndeks) {
  if (ntfyKuyrukAdet == 0 || silIndeks >= ntfyKuyrukAdet) {
    return;
  }
  for (uint8_t i = silIndeks; (i + 1) < ntfyKuyrukAdet; i++) {
    metinGuvenliKopyala(ntfyKuyrukSebep[i], SALON_NTFY_SEBEP_SINIR, ntfyKuyrukSebep[i + 1]);
    metinGuvenliKopyala(ntfyKuyrukBaslik[i], SALON_NTFY_BASLIK_SINIR, ntfyKuyrukBaslik[i + 1]);
    metinGuvenliKopyala(ntfyKuyrukGovde[i], SALON_NTFY_GOVDE_SINIR, ntfyKuyrukGovde[i + 1]);
    ntfyKuyrukKritik[i] = ntfyKuyrukKritik[i + 1];
  }
  ntfyKuyrukAdet--;
  ntfyKuyrukSebep[ntfyKuyrukAdet][0]  = '\0';
  ntfyKuyrukBaslik[ntfyKuyrukAdet][0] = '\0';
  ntfyKuyrukGovde[ntfyKuyrukAdet][0]  = '\0';
  ntfyKuyrukKritik[ntfyKuyrukAdet]    = false;
}

static bool salonNtfyMetniOlustur(
    char* hedef,
    size_t hedefBoyut,
    const char* cihazAdi,
    const char* sebep,
    const KonumPaketi& konum,
    unsigned long simdi) {
  if (hedef == nullptr || hedefBoyut < 2) {
    return false;
  }

  const size_t etkinSinir   = (hedefBoyut > SALON_NTFY_GOVDE_SINIR) ? SALON_NTFY_GOVDE_SINIR : hedefBoyut;
  const char* guvenliCihaz  = metinBosMu(cihazAdi) ? "Salon" : cihazAdi;
  const char* guvenliSebep  = metinBosMu(sebep) ? "SALON_ALARM" : sebep;
  const char* sebepEtiketi  = salonNtfySebepEtiketi(guvenliSebep);
  const char* vanaMetni     = salonVanaDurumuMetni();
  float gosterimIvmeG       = salonGuvenliFloat(sonAnlikIvmeG);
  char olcumSatiri[112]     = "";
  const bool depremSebebiMi = (strcmp(guvenliSebep, "DEPREM_KRITIK") == 0 ||
                               strcmp(guvenliSebep, "DEPREM_KRITIK_TEST") == 0 ||
                               strcmp(guvenliSebep, "DEPREM_P_DALGASI") == 0 ||
                               strcmp(guvenliSebep, "DEPREM_ON_RAPORU") == 0);

  if (depremSebebiMi) {
    bool kesinRaporMu = (strcmp(guvenliSebep, "DEPREM_ON_RAPORU") == 0 ||
                         strcmp(guvenliSebep, "DEPREM_KRITIK_TEST") == 0);
    float pgaG = salonGuvenliFloat(
      (kesinRaporMu && sonRaporPgaG > 0.0f)
        ? sonRaporPgaG
        : ((olayZirvePgaG > 0.0f) ? olayZirvePgaG
                                  : ((sonRaporPgaG > 0.0f) ? sonRaporPgaG : gosterimIvmeG))
    );
    float sureSn = kesinRaporMu
                     ? salonGuvenliFloat(sonRaporSureSn)
                     : salonAktifDepremSureSnAl(simdi);
    snprintf(
      olcumSatiri,
      sizeof(olcumSatiri),
      "On Rapor: %s | Sure: %.1f sn | PGA: %.3f g",
      salonDepremSinifEtiketi(pgaG),
      static_cast<double>(sureSn),
      static_cast<double>(pgaG)
    );
  } else if (strcmp(guvenliSebep, "SU_BASKINI") == 0 || strcmp(guvenliSebep, "SU_BASKINI_TEST") == 0) {
    snprintf(
      olcumSatiri,
      sizeof(olcumSatiri),
      "Olcum: Su=%d/1023 (Esik %d) | Ivme=%.3f g",
      sonSuSeviyesi,
      SU_ESIK_DEGERI,
      static_cast<double>(gosterimIvmeG)
    );
  } else if (strcmp(guvenliSebep, "SALON_PANIK_BUTONU") == 0) {
    snprintf(
      olcumSatiri,
      sizeof(olcumSatiri),
      "Olcum: Su=%d/1023 | Ivme=%.3f g",
      sonSuSeviyesi,
      static_cast<double>(gosterimIvmeG)
    );
  } else {
    const char* mpuDurum = mpuHazirMi ? (mpuKalibreEdildiMi ? "HAZIR" : "KALIBRASYON") : "YOK";
    snprintf(
      olcumSatiri,
      sizeof(olcumSatiri),
      "Olcum: MPU=%s | Su=%d/1023 | Ivme=%.3f g",
      mpuDurum,
      sonSuSeviyesi,
      static_cast<double>(gosterimIvmeG)
    );
  }
  olcumSatiri[sizeof(olcumSatiri) - 1] = '\0';

  char ustMetin[SALON_NTFY_GOVDE_SINIR];
  int yazilan = snprintf(
    ustMetin,
    sizeof(ustMetin),
    "Birim: %s\nOlay: %s\n%s\nVana: %s",
    guvenliCihaz,
    sebepEtiketi,
    olcumSatiri,
    vanaMetni
  );
  if (yazilan <= 0) {
    hedef[0] = '\0';
    return false;
  }
  ustMetin[sizeof(ustMetin) - 1] = '\0';
  return ntfyKonumluGovdeOlustur(hedef, etkinSinir, ustMetin, konum, false);
}

static void salonNtfySirayaAl(const char* cihazAdi, const char* sebep) {
  const char* guvenliSebep = metinBosMu(sebep) ? "SALON_ALARM" : sebep;
  if (metinBosMu(NTFY_KANAL_ADI)) {
    guvenliSeriFormatliYazdir("[NTFY] Salon | Sebep=%s | Durum=ATLANDI (KANAL_TANIMSIZ)", guvenliSebep);
    return;
  }

  unsigned long simdi = millis();
  KonumPaketi konum   = konumYoneticisi.mevcutKonumuGetir();
  char hazirGovde[SALON_NTFY_GOVDE_SINIR];
  if (!salonNtfyMetniOlustur(hazirGovde, sizeof(hazirGovde), cihazAdi, guvenliSebep, konum, simdi)) {
    guvenliSeriFormatliYazdir("[NTFY] Salon | Sebep=%s | Durum=HATA (METIN_OLUSTURULAMADI)", guvenliSebep);
    return;
  }

  const char* baslik = salonNtfyBaslikAl(guvenliSebep);
  bool kritikMi      = salonNtfySebepKritikMi(guvenliSebep);

  // Kuyrukta ayni sebep zaten bekliyorsa en guncel olcumle yerinde guncelle (spam onleme)
  for (uint8_t i = 0; i < ntfyKuyrukAdet; i++) {
    if (strcmp(ntfyKuyrukSebep[i], guvenliSebep) == 0) {
      metinGuvenliKopyala(ntfyKuyrukBaslik[i], SALON_NTFY_BASLIK_SINIR, baslik);
      metinGuvenliKopyala(ntfyKuyrukGovde[i], SALON_NTFY_GOVDE_SINIR, hazirGovde);
      ntfyKuyrukKritik[i] = kritikMi;
      if (WiFi.status() != WL_CONNECTED) {
        guvenliSeriFormatliYazdir("[NTFY] Salon | Sebep=%s | Durum=KUYRUK_GUNCELLENDI (%u/4)",
                                  guvenliSebep, static_cast<unsigned>(ntfyKuyrukAdet));
      }
      return;
    }
  }

  // Kuyruk doluysa kritik olmayan en eski kaydi cikar; hepsi kritikse kritik yeni kayit en eskiyi ezer
  if (ntfyKuyrukAdet >= SALON_NTFY_KUYRUK_KAPASITE) {
    int cikarIndeks = -1;
    for (uint8_t i = 0; i < ntfyKuyrukAdet; i++) {
      if (!ntfyKuyrukKritik[i]) {
        cikarIndeks = static_cast<int>(i);
        break;
      }
    }
    if (cikarIndeks >= 0) {
      salonNtfyKuyrukIndeksSil(static_cast<uint8_t>(cikarIndeks));
    } else if (kritikMi) {
      salonNtfyKuyrukIndeksSil(0);
    } else {
      guvenliSeriFormatliYazdir("[NTFY] Salon | Sebep=%s | Durum=ATLANDI (KRITIK_KUYRUK_DOLU)", guvenliSebep);
      return;
    }
  }

  uint8_t hedefIndeks = ntfyKuyrukAdet;
  metinGuvenliKopyala(ntfyKuyrukSebep[hedefIndeks], SALON_NTFY_SEBEP_SINIR, guvenliSebep);
  metinGuvenliKopyala(ntfyKuyrukBaslik[hedefIndeks], SALON_NTFY_BASLIK_SINIR, baslik);
  metinGuvenliKopyala(ntfyKuyrukGovde[hedefIndeks], SALON_NTFY_GOVDE_SINIR, hazirGovde);
  ntfyKuyrukKritik[hedefIndeks] = kritikMi;
  ntfyKuyrukAdet++;

  if (WiFi.status() != WL_CONNECTED) {
    guvenliSeriFormatliYazdir("[NTFY] Salon | Sebep=%s | Durum=KUYRUKTA (%u/4, WIFI_YOK)",
                              guvenliSebep, static_cast<unsigned>(ntfyKuyrukAdet));
  }
}

static void salonNtfyGonder(const char* sebep, const char* baslik, const char* govde, unsigned long simdi) {
  if (WiFi.status() != WL_CONNECTED || metinBosMu(NTFY_KANAL_ADI) || metinBosMu(govde)) {
    return;
  }
  const char* guvenliSebep = metinBosMu(sebep) ? "SALON_ALARM" : sebep;
  char temizBaslik[SALON_NTFY_BASLIK_SINIR] = "Salon Acil Durum";
  if (!metinBosMu(baslik)) {
    if (!guvenliAsciiTemizle(baslik, temizBaslik, sizeof(temizBaslik))) {
      metinGuvenliKopyala(temizBaslik, sizeof(temizBaslik), "Salon Acil Durum");
    }
  }
  const char* guvenliBaslik = temizBaslik;
  bool ayniSebepMi = (strcmp(sonNtfySebep, guvenliSebep) == 0);
  if (ilkNtfyGonderildiMi && ayniSebepMi && (simdi - sonNtfyZamaniMs < SALON_NTFY_ARALIGI_MS)) {
    guvenliSeriFormatliYazdir(
      "[NTFY] Salon | Sebep=%s | Durum=ATLANDI (SPAM_ONLEME)",
      guvenliSebep
    );
    return;
  }

  char kanalTampon[64];
  ntfyKanalTemizle(NTFY_KANAL_ADI, kanalTampon, sizeof(kanalTampon));
  if (metinBosMu(kanalTampon)) {
    guvenliSeriFormatliYazdir("[NTFY] Salon | Sebep=%s | Durum=HATA (GECERSIZ_KANAL)", guvenliSebep);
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
  bildirimIstemci.setTimeout(SALON_NTFY_ZAMAN_ASIMI_MS);

  HTTPClient httpIstemci;
  httpIstemci.setReuse(false);
  httpIstemci.setTimeout(SALON_NTFY_ZAMAN_ASIMI_MS);

  if (httpIstemci.begin(bildirimIstemci, adres)) {
    httpIstemci.addHeader("Content-Type", "text/plain; charset=utf-8");
    httpIstemci.addHeader("Title", guvenliBaslik);
    httpIstemci.addHeader("Priority", "urgent");
    httpIstemci.addHeader("Tags", "warning");

    int yanitKodu = httpIstemci.POST(govde);
    if (yanitKodu > 0) {
      guvenliSeriFormatliYazdir(
        "[NTFY] Salon | Sebep=%s | Durum=GONDERILDI (%d)",
        guvenliSebep,
        yanitKodu
      );
    } else {
      char sslHata[64] = "";
      int sslKod = bildirimIstemci.getLastSSLError(sslHata, sizeof(sslHata));
      String hataMetni = httpIstemci.errorToString(yanitKodu);
      guvenliSeriFormatliYazdir(
        "[NTFY] Salon | Sebep=%s | Durum=HATA (%s, ssl=%d)",
        guvenliSebep,
        hataMetni.c_str(),
        sslKod
      );
    }
    httpIstemci.end();
  } else {
    guvenliSeriFormatliYazdir("[NTFY] Salon | Sebep=%s | Durum=HATA (HTTP_BASLATILAMADI)", guvenliSebep);
  }

  bildirimIstemci.stop();
  yield();

  // TLS bekleme suresi devam eden deprem sessizlik sayacini erken bitirmesin
  if (depremOlayiAktifMi) {
    sonSessizlikReferansMs = millis();
  }
}

static void salonNtfyKuyrugunuIsle(unsigned long simdi) {
  // MQTT bagliysa bekleyen deprem on raporunu once MQTT'ye ilet; MQTT kopuksa Wi-Fi gelince ntfy'yi bloklama
  if (depremRaporBekliyorMu && mqttIstemci.connected()) {
    return;
  }
  if (ntfyKuyrukAdet == 0 || WiFi.status() != WL_CONNECTED) {
    return;
  }

  char sebep[SALON_NTFY_SEBEP_SINIR];
  char baslik[SALON_NTFY_BASLIK_SINIR];
  char govde[SALON_NTFY_GOVDE_SINIR];
  metinGuvenliKopyala(sebep, sizeof(sebep), ntfyKuyrukSebep[0]);
  metinGuvenliKopyala(baslik, sizeof(baslik), ntfyKuyrukBaslik[0]);
  metinGuvenliKopyala(govde, sizeof(govde), ntfyKuyrukGovde[0]);
  salonNtfyKuyrukIndeksSil(0);

  salonNtfyGonder(sebep, baslik, govde, simdi);
}

static bool salonDurumSatiriOlustur(char* hedef, size_t hedefBoyut) {
  if (hedef == nullptr || hedefBoyut == 0) {
    return false;
  }

  const char* mpuMetni   = mpuHazirMi ? (kalibrasyonAktifMi ? "KALIBRASYON" : (mpuKalibreEdildiMi ? "HAZIR" : "BEKLIYOR"))
                                      : (mpuUyanmaBekleniyorMu ? "BASLATILIYOR" : "YOK");
  const char* suMetni    = sonSuBaskiniAktifMi ? "ALARM" : "NORMAL";
  const char* vanaMetni  = salonVanaDurumuMetni();
  const char* uyariMetni = lokalUyariAktifMi ? "AKTIF" : "PASIF";
  const char* panikMetni = panikButonuAktifMi ? "AKTIF" : "PASIF";
  float gosterimIvmeG    = salonGuvenliFloat(sonAnlikIvmeG);

  int yazilan = snprintf(
    hedef,
    hedefBoyut,
    "[DURUM] Salon | MPU=%s | Ivme=%.3fg | Su=%d(%s) | Vana=%s | Uyari=%s | Panik=%s",
    mpuMetni,
    static_cast<double>(gosterimIvmeG),
    sonSuSeviyesi,
    suMetni,
    vanaMetni,
    uyariMetni,
    panikMetni
  );
  if (yazilan < 0) {
    hedef[0] = '\0';
    return false;
  }
  hedef[hedefBoyut - 1] = '\0';
  return true;
}

static void salonDurumSeriYazdir(bool zorlaYazdir) {
  unsigned long simdi = millis();
  float gosterimIvmeG = salonGuvenliFloat(sonAnlikIvmeG);
  bool vanaKapali     = (bilinenVanaKapaliMi || olaydaVanaKapatildiMi);
  bool depremAktif    = (depremOlayiAktifMi || depremTestiAktifMi);

  bool ivmeDegisti = (!ilkSalonDurumLogYazildiMi) ||
                     ((fabsf(gosterimIvmeG - sonLogIvmeG) >= SALON_LOG_IVME_DEGISIM_ESIK_G) &&
                      ((simdi - sonSalonDurumLogMs) >= SALON_DURUM_LOG_MIN_ARALIK_MS));
  bool suDegisti   = (!ilkSalonDurumLogYazildiMi) ||
                     ((abs(sonSuSeviyesi - sonLogSuSeviyesi) >= SALON_LOG_SU_DEGISIM_ESIK) &&
                      ((simdi - sonSalonDurumLogMs) >= SALON_DURUM_LOG_MIN_ARALIK_MS));
  bool durumDegisti = (!ilkSalonDurumLogYazildiMi) ||
                      (mpuHazirMi != sonLogMpuHazirMi) ||
                      (kalibrasyonAktifMi != sonLogKalibreAktifMi) ||
                      (depremAktif != sonLogDepremAktifMi) ||
                      (sonSuBaskiniAktifMi != sonLogSuBaskiniMi) ||
                      (vanaKapali != sonLogVanaKapaliMi) ||
                      (lokalUyariAktifMi != sonLogLokalUyariMi) ||
                      (panikButonuAktifMi != sonLogPanikAktifMi);

  if (!zorlaYazdir && !ivmeDegisti && !suDegisti && !durumDegisti) {
    return;
  }

  char satirTamponu[192];
  if (!salonDurumSatiriOlustur(satirTamponu, sizeof(satirTamponu))) {
    return;
  }
  if (ilkSalonDurumLogYazildiMi && strcmp(satirTamponu, sonSalonDurumSatiri) == 0) {
    return;
  }

  guvenliSeriYazdir(satirTamponu);
  metinGuvenliKopyala(sonSalonDurumSatiri, sizeof(sonSalonDurumSatiri), satirTamponu);

  ilkSalonDurumLogYazildiMi = true;
  sonSalonDurumLogMs        = simdi;
  sonLogMpuHazirMi          = mpuHazirMi;
  sonLogKalibreAktifMi      = kalibrasyonAktifMi;
  sonLogDepremAktifMi       = depremAktif;
  sonLogSuBaskiniMi         = sonSuBaskiniAktifMi;
  sonLogVanaKapaliMi        = vanaKapali;
  sonLogLokalUyariMi        = lokalUyariAktifMi;
  sonLogPanikAktifMi        = panikButonuAktifMi;
  sonLogSuSeviyesi          = sonSuSeviyesi;
  sonLogIvmeG               = gosterimIvmeG;
}

static bool mpuRegisterYaz(uint8_t kayitAdresi, uint8_t deger) {
  Wire.beginTransmission(MPU6050_ADRES);
  Wire.write(kayitAdresi);
  Wire.write(deger);
  return (Wire.endTransmission() == 0);
}

static bool mpuHamIvmeOku(float& axG, float& ayG, float& azG) {
  if (IVME_OLCEK_2G <= 0.0f) {
    return false;
  }

  Wire.beginTransmission(MPU6050_ADRES);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t okunan = Wire.requestFrom(static_cast<int>(MPU6050_ADRES), 6, static_cast<int>(true));
  if (okunan != 6) {
    return false;
  }

  uint8_t xUst = static_cast<uint8_t>(Wire.read());
  uint8_t xAlt = static_cast<uint8_t>(Wire.read());
  uint8_t yUst = static_cast<uint8_t>(Wire.read());
  uint8_t yAlt = static_cast<uint8_t>(Wire.read());
  uint8_t zUst = static_cast<uint8_t>(Wire.read());
  uint8_t zAlt = static_cast<uint8_t>(Wire.read());

  int16_t hamX = static_cast<int16_t>((static_cast<uint16_t>(xUst) << 8) | xAlt);
  int16_t hamY = static_cast<int16_t>((static_cast<uint16_t>(yUst) << 8) | yAlt);
  int16_t hamZ = static_cast<int16_t>((static_cast<uint16_t>(zUst) << 8) | zAlt);

  float xG = static_cast<float>(hamX) / IVME_OLCEK_2G;
  float yG = static_cast<float>(hamY) / IVME_OLCEK_2G;
  float zG = static_cast<float>(hamZ) / IVME_OLCEK_2G;
  if (!isfinite(xG) || !isfinite(yG) || !isfinite(zG)) {
    return false;
  }

  axG = xG;
  ayG = yG;
  azG = zG;
  return true;
}

static bool mpuUyanmaBaslat(unsigned long simdi) {
  // Fiziksel I2C hatti acikca verilir: SDA=D2(GPIO4), SCL=D7(GPIO13)
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  if (!mpuRegisterYaz(REG_PWR_MGMT_1, 0x00)) {
    mpuUyanmaBekleniyorMu = false;
    mpuHazirMi = false;
    return false;
  }

  mpuUyanmaBekleniyorMu = true;
  mpuUyanmaBaslangicMs  = simdi;
  return true;
}

static bool mpuKalibrasyonBaslat(unsigned long simdi) {
  if (!mpuHazirMi) {
    return false;
  }

  kalibrasyonAktifMi        = true;
  kalibrasyonDenemeSayisi   = 0;
  kalibrasyonBasariliSayisi = 0;
  kalibrasyonToplamX        = 0.0;
  kalibrasyonToplamY        = 0.0;
  kalibrasyonToplamZ        = 0.0;
  kalibrasyonMinX           = 0.0f;
  kalibrasyonMaksX          = 0.0f;
  kalibrasyonMinY           = 0.0f;
  kalibrasyonMaksY          = 0.0f;
  kalibrasyonMinZ           = 0.0f;
  kalibrasyonMaksZ          = 0.0f;
  sonKalibrasyonOrnekMs     = simdi;

  // Yeni kalibrasyon oncesi eski sarsinti takip durumunu temizle
  sarsintiTakipAktifMi      = false;
  depremOlayiAktifMi        = false;
  depremTestiAktifMi        = false;
  olaydaVanaKapatildiMi     = false;
  olayRaporYayinlandiMi     = false;
  sonAnlikIvmeG             = 0.0f;
  sonDikeyIvmeG             = 0.0f;
  sonYatayIvmeG             = 0.0f;
  sonZirveIvmeG             = 0.0f;

  guvenliSeriFormatliYazdir(
    "[DURUM] Salon | MPU=KALIBRASYON_BASLADI | SDA=D2(%u) | SCL=D7(%u)",
    static_cast<unsigned>(I2C_SDA_PIN),
    static_cast<unsigned>(I2C_SCL_PIN)
  );
  return true;
}

static bool mpuKalibrasyonOrnekEkle(float ax, float ay, float az) {
  if (!salonGecerliIvmeOrnegiMi(ax, ay, az)) {
    return false;
  }
  if (kalibrasyonBasariliSayisi == 0) {
    kalibrasyonMinX = kalibrasyonMaksX = ax;
    kalibrasyonMinY = kalibrasyonMaksY = ay;
    kalibrasyonMinZ = kalibrasyonMaksZ = az;
  } else {
    if (ax < kalibrasyonMinX)  kalibrasyonMinX  = ax;
    if (ax > kalibrasyonMaksX) kalibrasyonMaksX = ax;
    if (ay < kalibrasyonMinY)  kalibrasyonMinY  = ay;
    if (ay > kalibrasyonMaksY) kalibrasyonMaksY = ay;
    if (az < kalibrasyonMinZ)  kalibrasyonMinZ  = az;
    if (az > kalibrasyonMaksZ) kalibrasyonMaksZ = az;
  }
  kalibrasyonToplamX += static_cast<double>(ax);
  kalibrasyonToplamY += static_cast<double>(ay);
  kalibrasyonToplamZ += static_cast<double>(az);
  kalibrasyonBasariliSayisi++;
  return true;
}

static bool mpuKalibrasyonuTamamla(unsigned long simdi) {
  if (kalibrasyonBasariliSayisi <= 0 || kalibrasyonBasariliSayisi < KALIBRASYON_MIN_BASARILI) {
    if (!mpuKalibreEdildiMi) {
      mpuHazirMi = false;
      sonMpuOtoDenemeMs = simdi;
    }
    guvenliSeriFormatliYazdir(
      "[DURUM] Salon | MPU=KALIBRASYON_HATASI | Neden=YETERSIZ_ORNEK (%d/%d)",
      kalibrasyonBasariliSayisi,
      KALIBRASYON_ORNEK_SAYISI
    );
    return false;
  }

  float yayilimX = kalibrasyonMaksX - kalibrasyonMinX;
  float yayilimY = kalibrasyonMaksY - kalibrasyonMinY;
  float yayilimZ = kalibrasyonMaksZ - kalibrasyonMinZ;
  if (!isfinite(yayilimX) || !isfinite(yayilimY) || !isfinite(yayilimZ) ||
      yayilimX > KALIBRASYON_MAKS_YAYILIM_G ||
      yayilimY > KALIBRASYON_MAKS_YAYILIM_G ||
      yayilimZ > KALIBRASYON_MAKS_YAYILIM_G) {
    if (!mpuKalibreEdildiMi) {
      mpuHazirMi = false;
      sonMpuOtoDenemeMs = simdi;
    }
    guvenliSeriYazdir("[DURUM] Salon | MPU=KALIBRASYON_REDDEDILDI | Neden=ASIRI_SAPMA");
    return false;
  }

  double ornekSayisi = static_cast<double>(kalibrasyonBasariliSayisi);
  double ortX = kalibrasyonToplamX / ornekSayisi;
  double ortY = kalibrasyonToplamY / ornekSayisi;
  double ortZ = kalibrasyonToplamZ / ornekSayisi;

  float yeniBazX = static_cast<float>(ortX);
  float yeniBazY = static_cast<float>(ortY);
  float yeniBazZ = static_cast<float>(ortZ);
  if (!salonGecerliIvmeOrnegiMi(yeniBazX, yeniBazY, yeniBazZ)) {
    if (!mpuKalibreEdildiMi) {
      mpuHazirMi = false;
      sonMpuOtoDenemeMs = simdi;
    }
    guvenliSeriYazdir("[DURUM] Salon | MPU=KALIBRASYON_REDDEDILDI | Neden=GECERSIZ_BAZ_VEKTOR");
    return false;
  }

  bazX = yeniBazX;
  bazY = yeniBazY;
  bazZ = yeniBazZ;
  mpuHazirMi = true;
  mpuKalibreEdildiMi = true;
  mpuOtoDenemeSayisi = 0;

  guvenliSeriFormatliYazdir(
    "[DURUM] Salon | MPU=KALIBRE | Ornek=%d/%d | BazX=%.4f | BazY=%.4f | BazZ=%.4f",
    kalibrasyonBasariliSayisi,
    KALIBRASYON_ORNEK_SAYISI,
    static_cast<double>(bazX),
    static_cast<double>(bazY),
    static_cast<double>(bazZ)
  );
  salonDurumSeriYazdir(true);
  return true;
}

static bool mpuKurulumVeKalibrasyonGuncelle(unsigned long simdi) {
  if (mpuUyanmaBekleniyorMu) {
    if (simdi - mpuUyanmaBaslangicMs < MPU_UYANMA_SURESI_MS) {
      return true;
    }

    mpuUyanmaBekleniyorMu = false;
    if (!mpuRegisterYaz(REG_CONFIG, DLPF_10HZ_AYARI) ||
        !mpuRegisterYaz(REG_ACCEL_CONFIG, ARALIK_2G_AYARI)) {
      mpuHazirMi = false;
      sonMpuOtoDenemeMs = simdi;
      guvenliSeriYazdir("[DURUM] Salon | MPU=YAPILANDIRMA_HATASI");
      return false;
    }

    mpuHazirMi = true;
    mpuKalibrasyonBaslat(simdi);
    return true;
  }

  if (!kalibrasyonAktifMi) {
    // Acilista kart elde sallandigi icin kalibrasyon reddedildiyse en fazla 3 kez otomatik dene
    if (!mpuKalibreEdildiMi &&
        mpuOtoDenemeSayisi < KALIBRASYON_MAKS_OTODENEME &&
        (simdi - sonMpuOtoDenemeMs >= MPU_OTODENEME_ARALIGI_MS)) {
      mpuOtoDenemeSayisi++;
      sonMpuOtoDenemeMs = simdi;
      mpuUyanmaBaslat(simdi);
    }
    return false;
  }

  if (simdi - sonKalibrasyonOrnekMs < KALIBRASYON_ORNEK_MS) {
    return true;
  }
  sonKalibrasyonOrnekMs = simdi;

  float ax = 0.0f;
  float ay = 0.0f;
  float az = 0.0f;
  if (mpuHamIvmeOku(ax, ay, az)) {
    mpuKalibrasyonOrnekEkle(ax, ay, az);
  }
  kalibrasyonDenemeSayisi++;

  if (kalibrasyonDenemeSayisi < KALIBRASYON_ORNEK_SAYISI) {
    return true;
  }

  kalibrasyonAktifMi = false;
  mpuKalibrasyonuTamamla(simdi);
  return false;
}

void rolTelemetriGonder() {
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  float guvenliAnlik = salonGuvenliFloat(sonAnlikIvmeG);
  float guvenliZirve = salonGuvenliFloat(sonZirveIvmeG);
  float guvenliDikey = salonGuvenliFloat(sonDikeyIvmeG);
  float guvenliYatay = salonGuvenliFloat(sonYatayIvmeG);

  JsonBelge belge;
  belge["cihaz"]             = "Salon";
  belge["suSeviyesi"]        = sonSuSeviyesi;
  belge["suBaskini"]         = sonSuBaskiniAktifMi;
  belge["titresimAlgilandi"] = (depremOlayiAktifMi || depremTestiAktifMi);
  belge["lokalUyari"]        = lokalUyariAktifMi;
  belge["panikAktif"]        = panikButonuAktifMi;
  belge["mpuHazir"]          = mpuHazirMi;
  belge["kalibre"]           = mpuKalibreEdildiMi;
  belge["vanaDurumu"]        = salonVanaDurumuMetni();
  belge["anlikIvmeG"]        = roundf(guvenliAnlik * 1000.0f) / 1000.0f;
  belge["zirveIvmeG"]        = roundf(guvenliZirve * 1000.0f) / 1000.0f;
  belge["dikeyIvmeG"]        = roundf(guvenliDikey * 1000.0f) / 1000.0f;
  belge["yatayIvmeG"]        = roundf(guvenliYatay * 1000.0f) / 1000.0f;
  belge["depremSeviyesi"]    = siddetSinifiBelirle(guvenliZirve);
  konumBilgisiBelgeyeEkle(belge, konum);

  mqttJsonYayinla(SALON_KONU_TELEMETRI, belge, false);
  if (!depremTestiAktifMi) {
    sonZirveIvmeG = guvenliAnlik;
  }
}

static void salonAlarmYayinla(const char* sebep, float olcumDegeri, const char* oncelik) {
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  const char* guvenliSebep   = metinBosMu(sebep) ? "SALON_ALARM" : sebep;
  const char* guvenliOncelik = metinBosMu(oncelik) ? "KRITIK" : oncelik;
  float guvenliDeger         = salonGuvenliFloat(olcumDegeri);
  alarmSeriYazdir("Salon", guvenliSebep, konum);

  JsonBelge belge;
  belge["cihaz"]      = "Salon";
  belge["sebep"]      = guvenliSebep;
  belge["deger"]      = roundf(guvenliDeger * 1000.0f) / 1000.0f;
  belge["oncelik"]    = guvenliOncelik;
  belge["vanaDurumu"] = salonVanaDurumuMetni();
  konumBilgisiBelgeyeEkle(belge, konum);

  if (!mqttJsonYayinla(KONU_ALARM, belge, false)) {
    belge["tur"] = "ALARM";
    if (yerelUdpJsonYayinla(belge)) {
      guvenliSeriFormatliYazdir("[ALARM] Salon | Sebep=%s | Kanal=UDP_YEDEK", guvenliSebep);
    }
  }

  metinGuvenliKopyala(sonGonderilenSebep, sizeof(sonGonderilenSebep), guvenliSebep);
  salonNtfySirayaAl("Salon", guvenliSebep);
}

static void mutfakVanaKapatKomutuGonder() {
  bilinenVanaKapaliMi = true;

  JsonBelge belge;
  belge["komut"]  = "VANA_KAPAT";
  belge["kaynak"] = "Salon_MPU6050";

  if (mqttJsonYayinla(KONU_KOMUT, belge, false)) {
    komutSeriYazdir("VANA_KAPAT", "OTONOM_MQTT_GONDERILDI");
    return;
  }

  belge["tur"]    = "KOMUT";
  belge["kaynak"] = "Salon_Yerel_UDP";
  if (yerelUdpJsonYayinla(belge)) {
    komutSeriYazdir("VANA_KAPAT", "OTONOM_UDP_GONDERILDI");
  }
}

static bool bekleyenDepremRaporunuYayinla() {
  if (!depremRaporBekliyorMu || !mqttIstemci.connected()) {
    return false;
  }

  float guvenliPga   = salonGuvenliFloat(bekleyenRaporPgaG);
  float guvenliDikey = salonGuvenliFloat(bekleyenRaporDikeyG);
  float guvenliYatay = salonGuvenliFloat(bekleyenRaporYatayG);
  float guvenliSure  = salonGuvenliFloat(bekleyenRaporSureSn);
  const char* siddet = siddetSinifiBelirle(guvenliPga);
  const char* vana   = bekleyenRaporVanaKapali ? "KAPALI" : salonVanaDurumuMetni();
  KonumPaketi konum  = konumYoneticisi.mevcutKonumuGetir();

  JsonBelge belge;
  belge["cihaz"]         = "Salon";
  belge["olayId"]        = bekleyenRaporOlayId;
  belge["pgaG"]          = roundf(guvenliPga * 1000.0f) / 1000.0f;
  belge["zirveDikeyG"]   = roundf(guvenliDikey * 1000.0f) / 1000.0f;
  belge["zirveYatayG"]   = roundf(guvenliYatay * 1000.0f) / 1000.0f;
  belge["sureSn"]        = roundf(guvenliSure * 10.0f) / 10.0f;
  belge["tahminiSiddet"] = siddet;
  belge["vanaKapatildi"] = bekleyenRaporVanaKapali;
  belge["vanaDurumu"]    = vana;
  konumBilgisiBelgeyeEkle(belge, konum);

  if (!mqttJsonYayinla(SALON_KONU_DEPREM_RAPOR, belge, false)) {
    return false;
  }

  depremRaporBekliyorMu = false;
  guvenliSeriFormatliYazdir(
    "[DURUM] Salon | DepremOnRapor (#%lu) | Sinif=%s | PGA=%.3fg | Sure=%.1fsn | Vana=%s",
    static_cast<unsigned long>(bekleyenRaporOlayId),
    salonDepremSinifEtiketi(guvenliPga),
    static_cast<double>(guvenliPga),
    static_cast<double>(guvenliSure),
    vana
  );
  if (bekleyenRaporNtfyGonder) {
    bekleyenRaporNtfyGonder = false;
    salonNtfySirayaAl("Salon", "DEPREM_ON_RAPORU");
  }
  return true;
}

static bool depremOnRaporuUygunMu(unsigned long sureMs, float pgaG, unsigned long simdi) {
  float guvenliPga = salonGuvenliFloat(pgaG);
  if (olayRaporYayinlandiMi) {
    return false;
  }
  if (sureMs < DEPREM_RAPOR_MIN_SURE_MS || guvenliPga < ESIK_HAFIF_G) {
    return false;
  }
  if (ilkDepremRaporuGonderildi && (simdi - sonDepremRaporMs < DEPREM_RAPOR_TEKRAR_ESIK_MS)) {
    return false;
  }
  return true;
}

static bool depremOnRaporuYayinla(unsigned long sureMs, unsigned long simdi, bool ntfyGonder = true) {
  float guvenliPga = salonGuvenliFloat(olayZirvePgaG);
  if (!depremOnRaporuUygunMu(sureMs, guvenliPga, simdi)) {
    return false;
  }

  float sureSn       = salonGuvenliFloat(static_cast<float>(sureMs) / 1000.0f);
  float guvenliDikey = salonGuvenliFloat(olayZirveDikeyG);
  float guvenliYatay = salonGuvenliFloat(olayZirveYatayG);

  depremOlaySayaci++;
  olayRaporYayinlandiMi     = true;
  ilkDepremRaporuGonderildi = true;
  sonDepremRaporMs          = simdi;
  sonRaporPgaG              = guvenliPga;
  sonRaporSureSn            = sureSn;

  bekleyenRaporOlayId       = depremOlaySayaci;
  bekleyenRaporPgaG         = guvenliPga;
  bekleyenRaporDikeyG       = guvenliDikey;
  bekleyenRaporYatayG       = guvenliYatay;
  bekleyenRaporSureSn       = sureSn;
  bekleyenRaporVanaKapali   = olaydaVanaKapatildiMi;
  bekleyenRaporNtfyGonder   = ntfyGonder;
  depremRaporBekliyorMu     = true;

  if (bekleyenDepremRaporunuYayinla()) {
    return true;
  }

  // MQTT veya Wi-Fi kopuksa bekleyen deprem on raporu ntfy kuyruguna hemen konum snapshot'i ile alinir
  if (ntfyGonder) {
    bekleyenRaporNtfyGonder = false;
    salonNtfySirayaAl("Salon", "DEPREM_ON_RAPORU");
  }

  guvenliSeriFormatliYazdir(
    "[DURUM] Salon | DepremOnRapor (#%lu) | Durum=KUYRUKTA_MQTT_BEKLENIYOR",
    static_cast<unsigned long>(depremOlaySayaci)
  );
  return true;
}

void rolMqttBaglandi() {
  // Salon unitesi yalnizca ortak KONU_KOMUT konusunu dinler (ana taslak abone olur).
  if (bekleyenDepremRaporunuYayinla()) {
    // Kuyruktaki deprem on raporu yeniden baglanti aninda gonderildi
  }
  if (ntfyGeciciYenidenBaglan) {
    ntfyGeciciYenidenBaglan = false;
    return;
  }
  salonDurumSeriYazdir(true);
}

static void salonYerelAlarmSifirla(const char* komutAdi) {
  bool cevrimdisiNtfyKoru = (ntfyKuyrukAdet > 0 && WiFi.status() != WL_CONNECTED);

  lokalUyariAktifMi     = false;
  sonUyariPanikMi       = false;
  bilinenVanaKapaliMi   = false;
  olaydaVanaKapatildiMi = false;
  olayRaporYayinlandiMi = false;
  if (!cevrimdisiNtfyKoru) {
    depremRaporBekliyorMu   = false;
    bekleyenRaporNtfyGonder = false;
    salonNtfyKuyrukTemizle();
  }
  testModuAktifMi       = false;
  suTestiAktifMi        = false;
  depremTestiAktifMi    = false;
  sonSuBaskiniAktifMi   = false;
  depremOlayiAktifMi    = false;
  sarsintiTakipAktifMi  = false;
  sonAnlikIvmeG         = 0.0f;
  sonDikeyIvmeG         = 0.0f;
  sonYatayIvmeG         = 0.0f;
  sonZirveIvmeG         = 0.0f;
  olayZirvePgaG         = 0.0f;
  olayZirveDikeyG       = 0.0f;
  olayZirveYatayG       = 0.0f;
  sonGonderilenSebep[0] = '\0';
  sonNtfySebep[0]       = '\0';
  digitalWrite(UYARI_LED_PIN, LOW);

  komutSeriYazdir(
    metinBosMu(komutAdi) ? "ALARM_SIFIRLA" : komutAdi,
    cevrimdisiNtfyKoru ? "LOKAL_UYARI_SIFIRLANDI (NTFY_BEKLEMEDE)" : "LOKAL_UYARI_SIFIRLANDI"
  );
  salonDurumSeriYazdir(true);
  rolTelemetriGonder();
}

void rolMqttMesajIsle(const char* konu, JsonDocument& belge) {
  if (metinBosMu(konu) || strcmp(konu, KONU_KOMUT) != 0) {
    return;
  }
  const char* hedefMetni = belge["hedef"] | "";
  if (!salonHedefUygunMu(hedefMetni)) {
    return;
  }
  const char* hamKomut = belge["komut"] | "";
  if (metinBosMu(hamKomut)) {
    return;
  }

  char komut[32];
  komutMetniNormalizeEt(hamKomut, komut, sizeof(komut));
  if (metinBosMu(komut)) {
    return;
  }

  if (strcmp(komut, "VANA_KAPAT") == 0) {
    bilinenVanaKapaliMi = true;
    salonDurumSeriYazdir(false);
    return;
  }
  if (strcmp(komut, "VANA_AC") == 0) {
    bilinenVanaKapaliMi = false;
    olaydaVanaKapatildiMi = false;
    salonDurumSeriYazdir(false);
    return;
  }

  if (strcmp(komut, "ALARM_SUSTUR") == 0) {
    lokalUyariAktifMi = false;
    testModuAktifMi   = false;
    digitalWrite(UYARI_LED_PIN, LOW);
    komutSeriYazdir(komut, "LOKAL_UYARI_SUSTURULDU");
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  } else if (strcmp(komut, "ALARM_SIFIRLA") == 0 ||
             strcmp(komut, "ALARM_IPTAL") == 0 ||
             strcmp(komut, "NORMALE_DON") == 0) {
    salonYerelAlarmSifirla(komut);
  } else if (strcmp(komut, "PANIK_PASIF") == 0) {
    panikButonuAktifMi = false;
    if (sonUyariPanikMi) {
      lokalUyariAktifMi = false;
      sonUyariPanikMi   = false;
      digitalWrite(UYARI_LED_PIN, LOW);
    }
    komutSeriYazdir(komut, "PANIK_BUTONU_PASIF");
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  } else if (strcmp(komut, "PANIK_AKTIF") == 0) {
    panikButonuAktifMi = true;
    komutSeriYazdir(komut, "PANIK_BUTONU_AKTIF");
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  } else if (strcmp(komut, "SU_TESTI") == 0 || strcmp(komut, "SU_BASKINI_TEST") == 0) {
    unsigned long simdi = millis();
    suTestiAktifMi      = true;
    sonSuBaskiniAktifMi = true;
    if (sonSuSeviyesi < 290) {
      sonSuSeviyesi = 290;
    }
    lokalUyariAktifMi   = true;
    sonUyariPanikMi     = false;
    digitalWrite(UYARI_LED_PIN, HIGH);
    ilkAlarmGonderildiMi = true;
    sonAlarmMs          = simdi;
    komutSeriYazdir(komut, "SU_TESTI_BASLADI");
    salonAlarmYayinla("SU_BASKINI_TEST", static_cast<float>(sonSuSeviyesi), "KRITIK");
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  } else if (strcmp(komut, "DEPREM_TESTI") == 0 || strcmp(komut, "DEPREM_KRITIK_TEST") == 0) {
    unsigned long simdi   = millis();
    depremTestiAktifMi    = true;
    lokalUyariAktifMi     = true;
    sonUyariPanikMi       = false;
    olaydaVanaKapatildiMi = true;
    bilinenVanaKapaliMi   = true;
    olayRaporYayinlandiMi = false;
    sonAnlikIvmeG         = 0.220f;
    sonDikeyIvmeG         = 0.140f;
    sonYatayIvmeG         = 0.170f;
    sonZirveIvmeG         = 0.220f;
    olayZirvePgaG         = 0.220f;
    olayZirveDikeyG       = 0.140f;
    olayZirveYatayG       = 0.170f;
    sonRaporPgaG          = 0.220f;
    sonRaporSureSn        = 1.8f;
    digitalWrite(UYARI_LED_PIN, HIGH);
    ilkAlarmGonderildiMi  = true;
    sonAlarmMs            = simdi;
    komutSeriYazdir(komut, "DEPREM_TESTI_BASLADI");
    mutfakVanaKapatKomutuGonder();
    // On raporu MQTT'ye yayinla; tek seferlik ntfy asagidaki DEPREM_KRITIK_TEST ile gonderilir
    depremOnRaporuYayinla(1800, simdi, false);
    salonAlarmYayinla("DEPREM_KRITIK_TEST", 0.220f, "KRITIK");
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  } else if (strcmp(komut, "SISTEM_TESTI") == 0) {
    testModuAktifMi = true;
    testBaslangicMs = millis();
    digitalWrite(UYARI_LED_PIN, HIGH);
    komutSeriYazdir(komut, "TEST_BASLADI");
    salonNtfySirayaAl("Salon", "SALON_SISTEM_TESTI");
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  } else if (strcmp(komut, "KALIBRASYON_SIFIRLA") == 0) {
    unsigned long simdi = millis();
    mpuOtoDenemeSayisi = 0;
    if (kalibrasyonAktifMi || mpuUyanmaBekleniyorMu) {
      komutSeriYazdir(komut, "KALIBRASYON_ZATEN_AKTIF");
    } else if (!mpuHazirMi) {
      if (mpuUyanmaBaslat(simdi)) {
        komutSeriYazdir(komut, "MPU_YENIDEN_BASLATILDI");
      } else {
        komutSeriYazdir(komut, "MPU_BULUNAMADI");
        guvenliSeriYazdir("[DURUM] Salon | MPU=BULUNAMADI");
      }
    } else {
      mpuKalibrasyonBaslat(simdi);
      komutSeriYazdir(komut, "KALIBRASYON_BASLADI");
    }
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  }
}

static void sismikVeriyiIsle(unsigned long simdi) {
  if (depremTestiAktifMi || !mpuHazirMi || !mpuKalibreEdildiMi) {
    return;
  }

  float ax = 0.0f;
  float ay = 0.0f;
  float az = 0.0f;

  if (!mpuHamIvmeOku(ax, ay, az)) {
    mpuHazirMi = false;
    guvenliSeriYazdir("[DURUM] Salon | MPU=I2C_OKUMA_HATASI");
    return;
  }

  float dx = ax - bazX;
  float dy = ay - bazY;
  float dz = az - bazZ;

  sonDikeyIvmeG = salonGuvenliFloat(fabsf(dz));
  sonYatayIvmeG = salonGuvenliFloat(sqrtf((dx * dx) + (dy * dy)));
  sonAnlikIvmeG = salonGuvenliFloat(sqrtf((dx * dx) + (dy * dy) + (dz * dz)));

  if (sonAnlikIvmeG > sonZirveIvmeG) {
    sonZirveIvmeG = sonAnlikIvmeG;
  }

  if (sonAnlikIvmeG >= ESIK_HAFIF_G) {
    if (!sarsintiTakipAktifMi) {
      sarsintiTakipAktifMi = true;
      sarsintiIlkMs = simdi;
    }
    sonSarsintiPikMs       = simdi;
    sonSessizlikReferansMs = simdi;

    if (!depremOlayiAktifMi && (simdi - sarsintiIlkMs >= SUREKLILIK_SURESI_MS)) {
      depremOlayiAktifMi    = true;
      olayBaslangicMs       = sarsintiIlkMs;
      olayZirvePgaG         = sonAnlikIvmeG;
      olayZirveDikeyG       = sonDikeyIvmeG;
      olayZirveYatayG       = sonYatayIvmeG;
      olaydaVanaKapatildiMi = false;
      olayRaporYayinlandiMi = false;
    }

    if (depremOlayiAktifMi) {
      if (sonAnlikIvmeG > olayZirvePgaG)   olayZirvePgaG   = sonAnlikIvmeG;
      if (sonDikeyIvmeG > olayZirveDikeyG) olayZirveDikeyG = sonDikeyIvmeG;
      if (sonYatayIvmeG > olayZirveYatayG) olayZirveYatayG = sonYatayIvmeG;

      lokalUyariAktifMi = true;
      sonUyariPanikMi   = false;
      digitalWrite(UYARI_LED_PIN, HIGH);

      if (olayZirvePgaG >= ESIK_KRITIK_G && !olaydaVanaKapatildiMi) {
        olaydaVanaKapatildiMi = true;
        mutfakVanaKapatKomutuGonder();
      }

      const char* alarmSebebi = (olayZirvePgaG >= ESIK_KRITIK_G) ? "DEPREM_KRITIK" : "DEPREM_P_DALGASI";
      const char* oncelik     = (olayZirvePgaG >= ESIK_KRITIK_G) ? "KRITIK" : "UYARI";
      if (salonAlarmTekrarIzinliMi(alarmSebebi, simdi, SALON_ALARM_TEKRAR_MS)) {
        ilkAlarmGonderildiMi = true;
        sonAlarmMs = simdi;
        salonAlarmYayinla(alarmSebebi, olayZirvePgaG, oncelik);
        salonDurumSeriYazdir(true);
        rolTelemetriGonder();
      }
    }
    return;
  }

  if (sarsintiTakipAktifMi && !depremOlayiAktifMi && (simdi - sonSarsintiPikMs > DALGA_BOSLUK_TOL_MS)) {
    sarsintiTakipAktifMi = false;
  }

  if (depremOlayiAktifMi && (simdi - sonSessizlikReferansMs >= OLAY_SESSIZLIK_MS)) {
    unsigned long toplamSureMs = sonSarsintiPikMs - olayBaslangicMs;
    depremOnRaporuYayinla(toplamSureMs, simdi, true);
    depremOlayiAktifMi   = false;
    sarsintiTakipAktifMi = false;
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  }
}

static void digerSensorleriTara(unsigned long simdi) {
  int hamSu = analogRead(SU_SENSOR_PIN);
  int olculenSu = salonAnalogSinirla(hamSu);
  sonSuSeviyesi = (suTestiAktifMi && olculenSu < 290) ? 290 : olculenSu;

  bool hamSuEsikUstunde = (olculenSu >= SU_ESIK_DEGERI);
  bool gercekSuBaskini = salonSureklilikSuzgeciGuncelle(
    hamSuEsikUstunde,
    simdi,
    SU_PARAZIT_SUZGEC_MS,
    suEsikUstundeMi,
    suIlkEsikMs
  );
  sonSuBaskiniAktifMi = suTestiAktifMi || gercekSuBaskini;

  if (gercekSuBaskini && salonAlarmTekrarIzinliMi("SU_BASKINI", simdi, SALON_ALARM_TEKRAR_MS)) {
    ilkAlarmGonderildiMi = true;
    sonAlarmMs = simdi;
    lokalUyariAktifMi = true;
    sonUyariPanikMi   = false;
    digitalWrite(UYARI_LED_PIN, HIGH);
    salonAlarmYayinla("SU_BASKINI", static_cast<float>(sonSuSeviyesi), "KRITIK");
    salonDurumSeriYazdir(true);
    rolTelemetriGonder();
  }
}

static void salonButonKontrolEt(unsigned long simdi) {
  bool suAnBasiliMi = (digitalRead(BUTON_PIN) == LOW);
  if (suAnBasiliMi) {
    if (!butonBasiliMi) {
      butonBasiliMi           = true;
      butonUzunBasmaIslendiMi = false;
      butonBaslangicMs        = simdi;
    } else if (!butonUzunBasmaIslendiMi && (simdi - butonBaslangicMs >= BUTON_UZUN_BASMA_MS)) {
      butonUzunBasmaIslendiMi = true;
      salonYerelAlarmSifirla("YEREL_BUTON_2SN");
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

  if (panikButonuAktifMi && (!ilkButonBasildiMi || (simdi - sonButonMs >= BUTON_DEBOUNCE_MS))) {
    ilkButonBasildiMi = true;
    sonButonMs = simdi;
    if (salonAlarmTekrarIzinliMi("SALON_PANIK_BUTONU", simdi, SALON_PANIK_TEKRAR_MS)) {
      ilkAlarmGonderildiMi = true;
      sonAlarmMs = simdi;
      lokalUyariAktifMi = true;
      sonUyariPanikMi   = true;
      digitalWrite(UYARI_LED_PIN, HIGH);
      salonAlarmYayinla("SALON_PANIK_BUTONU", 1.0f, "KRITIK");
      salonDurumSeriYazdir(true);
      rolTelemetriGonder();
    }
  }
}

static void testModuLedGuncelle(unsigned long simdi) {
  if (!testModuAktifMi) {
    return;
  }
  if ((simdi - testBaslangicMs) >= SALON_TEST_LED_SURESI_MS) {
    testModuAktifMi = false;
    if (!lokalUyariAktifMi) {
      digitalWrite(UYARI_LED_PIN, LOW);
    }
  }
}

void rolKurulum() {
  pinMode(BUTON_PIN, INPUT_PULLUP);
  pinMode(UYARI_LED_PIN, OUTPUT);
  digitalWrite(UYARI_LED_PIN, LOW);

  unsigned long simdi = millis();
  sonMpuOtoDenemeMs = simdi;
  if (!mpuUyanmaBaslat(simdi)) {
    guvenliSeriYazdir("[DURUM] Salon | MPU=BULUNAMADI");
  }
}

void rolDongu() {
  unsigned long simdi = millis();
  bool mpuHazirlaniyor = mpuKurulumVeKalibrasyonGuncelle(simdi);

  testModuLedGuncelle(simdi);
  bekleyenDepremRaporunuYayinla();
  salonButonKontrolEt(simdi);

  if (simdi - sonOrneklemeMs >= ORNEKLEME_ARALIGI_MS) {
    sonOrneklemeMs = simdi;
    if (!mpuHazirlaniyor) {
      sismikVeriyiIsle(simdi);
    }
    digerSensorleriTara(simdi);
    salonDurumSeriYazdir(false);
  }

  if (simdi - sonTelemetriMs >= SALON_TELEMETRI_ARALIGI_MS) {
    sonTelemetriMs = simdi;
    rolTelemetriGonder();
  }

  salonNtfyKuyrugunuIsle(simdi);
}

#endif // ROL_SALON_H
