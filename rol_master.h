/*
 * Master Unite Modulu (Antre / Ag Gecidi)
 * Donanim: NodeMCU ESP8266, NEO-6M GPS (D2/D1), 14mm Pasif Buzzer (D7), Durum LED (D6), Panik Butonu (D5)
 * Konum Onceligi: 1. GPS Uydu -> 2. Tanimli Yedek Konum (konum_yedek.h)
 * Bu dosya yalnizca IoT_Proje.ino icinde AKTIF_ROL == ROL_MASTER seciliyken derlenir.
 */

#ifndef ROL_MASTER_H
#define ROL_MASTER_H

#include <ESP8266HTTPClient.h>

// --- KIMLIK VE KONU TANIMLARI ---
static const char* MASTER_CIHAZ_KIMLIGI  = "acildurum_master_01";
static const char* MASTER_KONU_DURUM     = "acildurum/durum/master";
static const char* MASTER_KONU_TELEMETRI = "acildurum/telemetri/master";

// --- PIN TANIMLARI (GPIO15/D8 boot riski nedeniyle kullanilmadi; GPS D2/D1 konum_yedek.h icindedir) ---
static const uint8_t BUZZER_PIN              = 13; // D7 -> 14mm Pasif Buzzer (+)
static const uint8_t LED_PIN                 = 12; // D6 -> Durum LED (+)
static const uint8_t BUTON_PIN               = 14; // D5 -> Master Panik Butonu (INPUT_PULLUP)
static const uint8_t MASTER_YASAKLI_BOOT_PIN = 15; // D8 (GPIO15) -> Boot riski nedeniyle yasakli pin

static_assert(BUZZER_PIN != MASTER_YASAKLI_BOOT_PIN &&
              LED_PIN    != MASTER_YASAKLI_BOOT_PIN &&
              BUTON_PIN  != MASTER_YASAKLI_BOOT_PIN,
              "Master pinlerinde GPIO15 (D8) kullanilamaz.");

static_assert(BUZZER_PIN != LED_PIN &&
              BUZZER_PIN != BUTON_PIN &&
              LED_PIN    != BUTON_PIN &&
              BUZZER_PIN != KONUM_MASTER_GPS_RX_PIN &&
              BUZZER_PIN != KONUM_MASTER_GPS_TX_PIN &&
              LED_PIN    != KONUM_MASTER_GPS_RX_PIN &&
              LED_PIN    != KONUM_MASTER_GPS_TX_PIN &&
              BUTON_PIN  != KONUM_MASTER_GPS_RX_PIN &&
              BUTON_PIN  != KONUM_MASTER_GPS_TX_PIN,
              "Master dijital pinlerinde cakisma tespit edildi.");

// --- PASIF BUZZER FREKANS VE ZAMANLAMA SABITLERI ---
static const uint16_t      BUZZER_FREKANS_ALARM_HZ     = 2400;
static const uint16_t      BUZZER_FREKANS_TEST_HZ      = 2000;
static const unsigned long MASTER_TELEMETRI_ARALIGI_MS = 5000;
static const unsigned long BUZZER_PERIYOT_MS           = 400;
static const unsigned long TEST_SURESI_MS                = 1000;
static const unsigned long BILDIRIM_ARALIGI_MS           = 10000;
static const size_t        MASTER_NTFY_KUYRUK_KAPASITE   = 4;
static const size_t        MASTER_NTFY_SEBEP_SINIR       = 48;
static const size_t        MASTER_NTFY_BASLIK_SINIR      = 48;
static const size_t        MASTER_NTFY_GOVDE_SINIR       = 300;

// --- DURUM DEGISKENLERI ---
static bool alarmAktifMi               = false;
static bool alarmSusturulduMu          = false;
static bool panikButonuAktifMi         = true;
static bool testModuAktifMi            = false;
static bool buzzerDurumu               = false;
static bool buzzerCalisiyorMu          = false;
static bool ilkButonBasildiMi          = false;
static bool butonBasiliMi              = false;
static bool butonUzunBasmaIslendiMi    = false;
static unsigned long butonBaslangicMs  = 0;
static bool ilkBildirimGonderildiMi    = false;
static char sonNtfySebep[MASTER_NTFY_SEBEP_SINIR] = "";
static char ntfyKuyrukSebep[MASTER_NTFY_KUYRUK_KAPASITE][MASTER_NTFY_SEBEP_SINIR];
static char ntfyKuyrukBaslik[MASTER_NTFY_KUYRUK_KAPASITE][MASTER_NTFY_BASLIK_SINIR];
static char ntfyKuyrukGovde[MASTER_NTFY_KUYRUK_KAPASITE][MASTER_NTFY_GOVDE_SINIR];
static bool ntfyKuyrukKritik[MASTER_NTFY_KUYRUK_KAPASITE] = {false, false, false, false};
static uint8_t ntfyKuyrukAdet          = 0;
static char sonOlayBilgisi[48]         = "NORMAL";

static unsigned long sonTelemetriZamani  = 0;
static unsigned long sonButonZamani      = 0;
static unsigned long sonBuzzerZamani     = 0;
static unsigned long testBaslangicZamani = 0;
static unsigned long sonBildirimZamani   = 0;

const char* rolAdi() { return "Master Unite (Antre)"; }
const char* rolCihazKimligi() { return MASTER_CIHAZ_KIMLIGI; }
const char* rolDurumKonusu() { return MASTER_KONU_DURUM; }

static void buzzerCal(uint16_t frekansHz) {
  tone(BUZZER_PIN, frekansHz);
  buzzerCalisiyorMu = true;
}

static void buzzerSustur() {
  if (buzzerCalisiyorMu) {
    noTone(BUZZER_PIN);
    buzzerCalisiyorMu = false;
  }
  digitalWrite(BUZZER_PIN, LOW);
}

static const char* masterNtfySebepEtiketi(const char* sebep) {
  if (metinBosMu(sebep)) {
    return "Acil Durum";
  }
  if (strcmp(sebep, "MASTER_PANIK_BUTONU") == 0) {
    return "Panik Butonu";
  }
  if (strcmp(sebep, "MUTFAK_PANIK_BUTONU") == 0) {
    return "Mutfak Panik Butonu";
  }
  if (strcmp(sebep, "SALON_PANIK_BUTONU") == 0) {
    return "Salon Panik Butonu";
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
  if (strcmp(sebep, "SU_BASKINI") == 0) {
    return "Su Baskini";
  }
  if (strcmp(sebep, "SU_BASKINI_TEST") == 0) {
    return "Su Baskini (Test)";
  }
  if (strcmp(sebep, "DEPREM_ON_RAPORU") == 0) {
    return "Deprem On Raporu";
  }
  if (strcmp(sebep, "DEPREM_KRITIK") == 0 ||
      strcmp(sebep, "DEPREM_KRITIK_TEST") == 0 ||
      strcmp(sebep, "DEPREM_P_DALGASI") == 0) {
    return "Deprem / Sarsinti";
  }
  if (strcmp(sebep, "SISTEM_TESTI_BASARILI") == 0 ||
      strcmp(sebep, "SISTEM_TESTI") == 0 ||
      strcmp(sebep, "MUTFAK_SISTEM_TESTI") == 0 ||
      strcmp(sebep, "SALON_SISTEM_TESTI") == 0) {
    return "Sistem Testi";
  }
  return sebep;
}

static bool masterNtfySebepKritikMi(const char* sebep) {
  if (metinBosMu(sebep)) {
    return true;
  }
  return (strcmp(sebep, "SISTEM_TESTI_BASARILI") != 0 && strcmp(sebep, "SISTEM_TESTI") != 0);
}

static void masterNtfyKuyrukTemizle() {
  for (size_t i = 0; i < MASTER_NTFY_KUYRUK_KAPASITE; i++) {
    ntfyKuyrukSebep[i][0]  = '\0';
    ntfyKuyrukBaslik[i][0] = '\0';
    ntfyKuyrukGovde[i][0]  = '\0';
    ntfyKuyrukKritik[i]    = false;
  }
  ntfyKuyrukAdet = 0;
}

static void masterNtfyKuyrukIndeksSil(uint8_t silIndeks) {
  if (ntfyKuyrukAdet == 0 || silIndeks >= ntfyKuyrukAdet) {
    return;
  }
  for (uint8_t i = silIndeks; (i + 1) < ntfyKuyrukAdet; i++) {
    metinGuvenliKopyala(ntfyKuyrukSebep[i], MASTER_NTFY_SEBEP_SINIR, ntfyKuyrukSebep[i + 1]);
    metinGuvenliKopyala(ntfyKuyrukBaslik[i], MASTER_NTFY_BASLIK_SINIR, ntfyKuyrukBaslik[i + 1]);
    metinGuvenliKopyala(ntfyKuyrukGovde[i], MASTER_NTFY_GOVDE_SINIR, ntfyKuyrukGovde[i + 1]);
    ntfyKuyrukKritik[i] = ntfyKuyrukKritik[i + 1];
  }
  ntfyKuyrukAdet--;
  ntfyKuyrukSebep[ntfyKuyrukAdet][0]  = '\0';
  ntfyKuyrukBaslik[ntfyKuyrukAdet][0] = '\0';
  ntfyKuyrukGovde[ntfyKuyrukAdet][0]  = '\0';
  ntfyKuyrukKritik[ntfyKuyrukAdet]    = false;
}

static bool masterNtfyMetniOlustur(
    char* hedef,
    size_t hedefBoyut,
    const char* cihazAdi,
    const char* sebep,
    const KonumPaketi& konum) {
  if (hedef == nullptr || hedefBoyut < 2) {
    return false;
  }
  const size_t etkinSinir  = (hedefBoyut > MASTER_NTFY_GOVDE_SINIR) ? MASTER_NTFY_GOVDE_SINIR : hedefBoyut;
  const char* guvenliCihaz = metinBosMu(cihazAdi) ? "Sistem" : cihazAdi;
  const char* guvenliSebep = metinBosMu(sebep) ? "ACIL_DURUM" : sebep;
  const char* sebepEtiketi = masterNtfySebepEtiketi(guvenliSebep);

  char ustMetin[MASTER_NTFY_GOVDE_SINIR];
  int yazilan = snprintf(
    ustMetin,
    sizeof(ustMetin),
    "Birim: %s\nAlarm: %s",
    guvenliCihaz,
    sebepEtiketi
  );
  if (yazilan <= 0) {
    hedef[0] = '\0';
    return false;
  }
  ustMetin[sizeof(ustMetin) - 1] = '\0';
  return ntfyKonumluGovdeOlustur(hedef, etkinSinir, ustMetin, konum, true);
}

static void ntfyBildirimSirayaAl(const char* cihazAdi, const char* sebep) {
  const char* guvenliSebep = metinBosMu(sebep) ? "ACIL_DURUM" : sebep;
  if (metinBosMu(NTFY_KANAL_ADI)) {
    guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=ATLANDI (KANAL_TANIMSIZ)", guvenliSebep);
    return;
  }

  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  char hazirGovde[MASTER_NTFY_GOVDE_SINIR];
  if (!masterNtfyMetniOlustur(hazirGovde, sizeof(hazirGovde), cihazAdi, guvenliSebep, konum)) {
    return;
  }

  const char* baslik = "Acil Durum Uyarisi";
  bool kritikMi      = masterNtfySebepKritikMi(guvenliSebep);

  for (uint8_t i = 0; i < ntfyKuyrukAdet; i++) {
    if (strcmp(ntfyKuyrukSebep[i], guvenliSebep) == 0) {
      metinGuvenliKopyala(ntfyKuyrukBaslik[i], MASTER_NTFY_BASLIK_SINIR, baslik);
      metinGuvenliKopyala(ntfyKuyrukGovde[i], MASTER_NTFY_GOVDE_SINIR, hazirGovde);
      ntfyKuyrukKritik[i] = kritikMi;
      if (WiFi.status() != WL_CONNECTED) {
        guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=KUYRUK_GUNCELLENDI (%u/4)",
                                  guvenliSebep, static_cast<unsigned>(ntfyKuyrukAdet));
      }
      return;
    }
  }

  if (ntfyKuyrukAdet >= MASTER_NTFY_KUYRUK_KAPASITE) {
    int cikarIndeks = -1;
    for (uint8_t i = 0; i < ntfyKuyrukAdet; i++) {
      if (!ntfyKuyrukKritik[i]) {
        cikarIndeks = static_cast<int>(i);
        break;
      }
    }
    if (cikarIndeks >= 0) {
      masterNtfyKuyrukIndeksSil(static_cast<uint8_t>(cikarIndeks));
    } else if (kritikMi) {
      masterNtfyKuyrukIndeksSil(0);
    } else {
      guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=ATLANDI (KRITIK_KUYRUK_DOLU)", guvenliSebep);
      return;
    }
  }

  uint8_t hedefIndeks = ntfyKuyrukAdet;
  metinGuvenliKopyala(ntfyKuyrukSebep[hedefIndeks], MASTER_NTFY_SEBEP_SINIR, guvenliSebep);
  metinGuvenliKopyala(ntfyKuyrukBaslik[hedefIndeks], MASTER_NTFY_BASLIK_SINIR, baslik);
  metinGuvenliKopyala(ntfyKuyrukGovde[hedefIndeks], MASTER_NTFY_GOVDE_SINIR, hazirGovde);
  ntfyKuyrukKritik[hedefIndeks] = kritikMi;
  ntfyKuyrukAdet++;

  if (WiFi.status() != WL_CONNECTED) {
    guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=KUYRUKTA (%u/4, WIFI_YOK)",
                              guvenliSebep, static_cast<unsigned>(ntfyKuyrukAdet));
  }
}

static void ntfyBildirimGonder(const char* sebep, const char* baslik, const char* govde) {
  if (WiFi.status() != WL_CONNECTED || metinBosMu(NTFY_KANAL_ADI) || metinBosMu(govde)) {
    return;
  }

  unsigned long simdi = millis();
  const char* guvenliSebep = metinBosMu(sebep) ? "ACIL_DURUM" : sebep;
  char temizBaslik[MASTER_NTFY_BASLIK_SINIR] = "Acil Durum Uyarisi";
  if (!metinBosMu(baslik)) {
    if (!guvenliAsciiTemizle(baslik, temizBaslik, sizeof(temizBaslik))) {
      metinGuvenliKopyala(temizBaslik, sizeof(temizBaslik), "Acil Durum Uyarisi");
    }
  }
  const char* guvenliBaslik = temizBaslik;
  bool ayniSebepMi = (strcmp(sonNtfySebep, guvenliSebep) == 0);
  if (ilkBildirimGonderildiMi && ayniSebepMi && (simdi - sonBildirimZamani < BILDIRIM_ARALIGI_MS)) {
    guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=ATLANDI (SPAM_ONLEME)", guvenliSebep);
    return;
  }
  ilkBildirimGonderildiMi = true;
  sonBildirimZamani = simdi;
  metinGuvenliKopyala(sonNtfySebep, sizeof(sonNtfySebep), guvenliSebep);

  char kanalTampon[64];
  ntfyKanalTemizle(NTFY_KANAL_ADI, kanalTampon, sizeof(kanalTampon));
  if (metinBosMu(kanalTampon)) {
    guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=HATA (GECERSIZ_KANAL)", guvenliSebep);
    return;
  }

  char adres[128];
  snprintf(adres, sizeof(adres), "https://ntfy.sh/%s", kanalTampon);

  // ESP8266'da iki es zamanli BearSSL TLS oturumu heap'i tuketir (~20KB x 2).
  // EMQX TLS oturumu gecici olarak temizce kapatilir; ana dongu otomatik yeniden baglar.
  if (mqttIstemci.connected() || guvenliIstemci.connected()) {
    guvenliIstemci.flush();
    mqttIstemci.disconnect();
    guvenliIstemci.stop();
    yield();
  }

  WiFiClientSecure bildirimIstemci;
  bildirimIstemci.setInsecure();
  bildirimIstemci.setTimeout(8000);

  HTTPClient httpIstemci;
  httpIstemci.setReuse(false);
  httpIstemci.setTimeout(8000);

  if (httpIstemci.begin(bildirimIstemci, adres)) {
    httpIstemci.addHeader("Content-Type", "text/plain; charset=utf-8");
    httpIstemci.addHeader("Title", guvenliBaslik);
    httpIstemci.addHeader("Priority", "urgent");
    httpIstemci.addHeader("Tags", "warning");

    int yanitKodu = httpIstemci.POST(govde);
    if (yanitKodu > 0) {
      guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=GONDERILDI (%d)", guvenliSebep, yanitKodu);
    } else {
      char sslHata[64] = "";
      int sslKod = bildirimIstemci.getLastSSLError(sslHata, sizeof(sslHata));
      String hataMetni = httpIstemci.errorToString(yanitKodu);
      guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=HATA (%s, ssl=%d)", guvenliSebep, hataMetni.c_str(), sslKod);
    }
    httpIstemci.end();
  } else {
    guvenliSeriFormatliYazdir("[NTFY] Master | Sebep=%s | Durum=HATA (HTTP_BASLATILAMADI)", guvenliSebep);
  }

  bildirimIstemci.stop();
  yield();
}

static void ntfyKuyrugunuIsle() {
  if (ntfyKuyrukAdet == 0 || WiFi.status() != WL_CONNECTED) {
    return;
  }
  char sebep[MASTER_NTFY_SEBEP_SINIR];
  char baslik[MASTER_NTFY_BASLIK_SINIR];
  char govde[MASTER_NTFY_GOVDE_SINIR];
  metinGuvenliKopyala(sebep, sizeof(sebep), ntfyKuyrukSebep[0]);
  metinGuvenliKopyala(baslik, sizeof(baslik), ntfyKuyrukBaslik[0]);
  metinGuvenliKopyala(govde, sizeof(govde), ntfyKuyrukGovde[0]);
  masterNtfyKuyrukIndeksSil(0);

  ntfyBildirimGonder(sebep, baslik, govde);
}

static void masterAlarmYayinla(const char* cihazAdi, const char* sebep, int deger) {
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  const char* guvenliCihaz = metinBosMu(cihazAdi) ? "Master" : cihazAdi;
  const char* guvenliSebep = metinBosMu(sebep) ? "BILINMEYEN" : sebep;
  alarmSeriYazdir(guvenliCihaz, guvenliSebep, konum);

  JsonBelge belge;
  belge["cihaz"]   = guvenliCihaz;
  belge["sebep"]   = guvenliSebep;
  belge["deger"]   = deger;
  belge["oncelik"] = "KRITIK";
  konumBilgisiBelgeyeEkle(belge, konum);

  if (!mqttJsonYayinla(KONU_ALARM, belge, false)) {
    belge["tur"] = "ALARM";
    if (yerelUdpJsonYayinla(belge)) {
      guvenliSeriYazdir("[ALARM] Master | Kanal=UDP_YEDEK");
    }
  }
  ntfyBildirimSirayaAl(guvenliCihaz, guvenliSebep);
}

void rolTelemetriGonder() {
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();

  JsonBelge belge;
  konumBilgisiBelgeyeEkle(belge, konum);
  belge["gpsGecerli"]      = (konum.kaynak == KonumKaynak::GPS_UYDU);
  belge["uyduSayisi"]      = konum.uyduSayisi;
  belge["alarmAktif"]      = alarmAktifMi;
  belge["alarmSusturuldu"] = alarmSusturulduMu;
  belge["panikAktif"]      = panikButonuAktifMi;
  belge["sonOlay"]         = sonOlayBilgisi;

  mqttJsonYayinla(MASTER_KONU_TELEMETRI, belge, false);
}

void rolMqttBaglandi() {
  mqttIstemci.subscribe(KONU_ALARM, 1);
}

static void masterYerelAlarmSifirla(const char* komutAdi) {
  bool cevrimdisiNtfyKoru = (ntfyKuyrukAdet > 0 && WiFi.status() != WL_CONNECTED);
  alarmAktifMi = false;
  alarmSusturulduMu = false;
  testModuAktifMi = false;
  if (!cevrimdisiNtfyKoru) {
    masterNtfyKuyrukTemizle();
  }
  buzzerDurumu = false;
  buzzerSustur();
  digitalWrite(LED_PIN, LOW);
  metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi),
                      panikButonuAktifMi ? "NORMAL" : "PANIK_PASIF");
  komutSeriYazdir(
    metinBosMu(komutAdi) ? "ALARM_SIFIRLA" : komutAdi,
    cevrimdisiNtfyKoru ? "ALARM_TEMIZLENDI (NTFY_BEKLEMEDE)" : "ALARM_TEMIZLENDI"
  );
}

static bool masterHedefUygunMu(const char* hedefMetni) {
  if (metinBosMu(hedefMetni)) {
    return true;
  }
  char temizHedef[24];
  komutMetniNormalizeEt(hedefMetni, temizHedef, sizeof(temizHedef));
  if (temizHedef[0] == '\0') {
    return true;
  }
  return (strcmp(temizHedef, "MASTER") == 0 ||
          strcmp(temizHedef, "HEPSI") == 0 ||
          strcmp(temizHedef, "ALL") == 0 ||
          strcmp(temizHedef, "ACILDURUM_MASTER_01") == 0);
}

void rolMqttMesajIsle(const char* konu, JsonDocument& belge) {
  if (metinBosMu(konu)) {
    return;
  }
  if (strcmp(konu, KONU_ALARM) == 0) {
    const char* cihaz = belge["cihaz"] | "Sensor";
    const char* sebep = belge["sebep"] | "ACIL_DURUM";

    // Master kendi yayinladigi panik mesajini geri alirsa tekrar isleme
    if (strcmp(cihaz, "Master") == 0 && alarmAktifMi && strcmp(sonOlayBilgisi, sebep) == 0) {
      return;
    }

    if (!panikButonuAktifMi && strstr(sebep, "PANIK") != nullptr) {
      komutSeriYazdir(sebep, "PANIK_PASIF_YOKSAYILDI");
      return;
    }

    alarmAktifMi = true;
    alarmSusturulduMu = false;
    metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi), sebep);
    alarmSeriYazdir(cihaz, sonOlayBilgisi, konumYoneticisi.mevcutKonumuGetir());
    // Yerel UDP yedeginden gelen uzak alarmlar da konum snapshot'i ile ntfy kuyruguna alinir
    ntfyBildirimSirayaAl(cihaz, sebep);
    if (mqttIstemci.connected()) {
      rolTelemetriGonder();
    }
    return;
  }

  if (strcmp(konu, KONU_KOMUT) == 0) {
    const char* hedefMetni = belge["hedef"] | "";
    if (!masterHedefUygunMu(hedefMetni)) {
      return;
    }
    const char* hamKomut = belge["komut"] | "";
    char komut[32];
    komutMetniNormalizeEt(hamKomut, komut, sizeof(komut));
    if (metinBosMu(komut)) {
      komutSeriYazdir("BOS", "GECERSIZ");
      return;
    }

    if (strcmp(komut, "ALARM_SUSTUR") == 0) {
      alarmSusturulduMu = true;
      buzzerSustur();
      komutSeriYazdir(komut, "BUZZER_SUSTURULDU");
    } else if (strcmp(komut, "ALARM_SIFIRLA") == 0 ||
               strcmp(komut, "ALARM_IPTAL") == 0 ||
               strcmp(komut, "NORMALE_DON") == 0) {
      masterYerelAlarmSifirla(komut);
    } else if (strcmp(komut, "PANIK_PASIF") == 0) {
      panikButonuAktifMi = false;
      if (WiFi.status() == WL_CONNECTED) {
        masterNtfyKuyrukTemizle();
      }
      if (alarmAktifMi && strstr(sonOlayBilgisi, "PANIK") != nullptr) {
        alarmAktifMi = false;
        alarmSusturulduMu = false;
        buzzerDurumu = false;
        buzzerSustur();
        digitalWrite(LED_PIN, LOW);
        metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi), "PANIK_PASIF");
      } else if (!alarmAktifMi) {
        buzzerSustur();
        digitalWrite(LED_PIN, LOW);
        metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi), "PANIK_PASIF");
      }
      komutSeriYazdir(komut, "PANIK_BUTONU_PASIF");
    } else if (strcmp(komut, "PANIK_AKTIF") == 0) {
      panikButonuAktifMi = true;
      if (!alarmAktifMi && strcmp(sonOlayBilgisi, "PANIK_PASIF") == 0) {
        metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi), "NORMAL");
      }
      komutSeriYazdir(komut, "PANIK_BUTONU_AKTIF");
    } else if (strcmp(komut, "SISTEM_TESTI") == 0) {
      testModuAktifMi = true;
      testBaslangicZamani = millis();
      buzzerCal(BUZZER_FREKANS_TEST_HZ);
      digitalWrite(LED_PIN, HIGH);
      metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi), "SISTEM_TESTI");
      komutSeriYazdir(komut, "TEST_BASLADI");
      ntfyBildirimSirayaAl("Master", "SISTEM_TESTI_BASARILI");
    } else if (strcmp(komut, "KONUM_SIFIRLA") == 0) {
      konumYoneticisi.konumuSifirla();
      komutSeriYazdir(komut, "YEDEK_KONUM_AKTIF");
      konumDurumunuBildir("SIFIRLANDI", true);
      gpsDurumunuBildir(millis(), true);
    } else {
      komutSeriYazdir(komut, "DIGER_ROL");
    }
    rolTelemetriGonder();
  }
}

static void masterButonKontrolEt() {
  unsigned long simdi = millis();
  bool suAnBasiliMi = (digitalRead(BUTON_PIN) == LOW);
  if (suAnBasiliMi) {
    if (!butonBasiliMi) {
      butonBasiliMi = true;
      butonUzunBasmaIslendiMi = false;
      butonBaslangicMs = simdi;
    } else if (!butonUzunBasmaIslendiMi && (simdi - butonBaslangicMs >= BUTON_UZUN_BASMA_MS)) {
      butonUzunBasmaIslendiMi = true;
      masterYerelAlarmSifirla("YEREL_BUTON_2SN");
      rolTelemetriGonder();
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

  if (panikButonuAktifMi && (!ilkButonBasildiMi || (simdi - sonButonZamani >= BUTON_DEBOUNCE_MS))) {
    ilkButonBasildiMi = true;
    sonButonZamani = simdi;
    alarmAktifMi = true;
    alarmSusturulduMu = false;
    metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi), "MASTER_PANIK_BUTONU");
    masterAlarmYayinla("Master", "MASTER_PANIK_BUTONU", 1);
    rolTelemetriGonder();
  }
}

static void uyariCikislariniGuncelle() {
  unsigned long simdi = millis();

  if (testModuAktifMi) {
    if (simdi - testBaslangicZamani >= TEST_SURESI_MS) {
      testModuAktifMi = false;
      buzzerSustur();
      digitalWrite(LED_PIN, LOW);
      metinGuvenliKopyala(sonOlayBilgisi, sizeof(sonOlayBilgisi),
                          panikButonuAktifMi ? "NORMAL" : "PANIK_PASIF");
      rolTelemetriGonder();
    }
    return;
  }

  if (!alarmAktifMi) {
    buzzerSustur();
    digitalWrite(LED_PIN, LOW);
    return;
  }

  if (alarmSusturulduMu && buzzerCalisiyorMu) {
    buzzerSustur();
  }

  if (simdi - sonBuzzerZamani >= BUZZER_PERIYOT_MS) {
    sonBuzzerZamani = simdi;
    buzzerDurumu = !buzzerDurumu;
    digitalWrite(LED_PIN, buzzerDurumu ? HIGH : LOW);
    if (!alarmSusturulduMu && buzzerDurumu) {
      buzzerCal(BUZZER_FREKANS_ALARM_HZ);
    } else {
      buzzerSustur();
    }
  }
}

void rolKurulum() {
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTON_PIN, INPUT_PULLUP);
  noTone(BUZZER_PIN);
  buzzerCalisiyorMu = false;
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_PIN, LOW);
}

void rolDongu() {
  ntfyKuyrugunuIsle();
  masterButonKontrolEt();
  uyariCikislariniGuncelle();

  if (millis() - sonTelemetriZamani >= MASTER_TELEMETRI_ARALIGI_MS) {
    sonTelemetriZamani = millis();
    rolTelemetriGonder();
  }
}

#endif // ROL_MASTER_H
