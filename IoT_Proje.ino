/*
 * Akilli Acil Durum Mudahale ve Konum Bildirim Sistemi
 * Birlesik Arduino Taslagi (Tek Taslak - 3 Cihaz Rolu)
 * Donanim: NodeMCU ESP8266
 * Protokol: MQTT over TLS (EMQX Cloud Serverless) + Yerel UDP Yedegi + ntfy.sh
 * Konum Oncelik Zinciri: 1. GPS Uydu Kilidi (Master) -> 2. Tanimli Yedek Konum
 *
 * Kullanim:
 * 1) Asagidaki AKTIF_ROL satirini yukleme yapacaginiz karta gore secin:
 *    - ROL_MASTER : Antre (GPS/Yedek Konum, Buzzer, LED, Panik Butonu, ntfy Bildirim)
 *    - ROL_MUTFAK : Mutfak (LM35 Sicaklik, MQ-2 Gaz DO, IR Alev DO, Panik, SG90 Servo Vana, Uyari LED)
 *    - ROL_SALON  : Salon (MPU-6050 Deprem, Su Seviye, Panik Butonu, Uyari LED, Yedek Konum)
 * 2) gizli_ayarlar.h dosyasindan Wi-Fi, EMQX ve ntfy bilgilerinizi kontrol edin.
 * 3) Kartinizi secip yukleyin. Diger kartlar icin sadece AKTIF_ROL satirini degistirin.
 *
 * Gerekli Arduino Kutuphaneleri:
 * - ESP8266WiFi, ESP8266HTTPClient, WiFiUdp, Wire, Servo, SoftwareSerial (ESP8266 dahili)
 * - PubSubClient (Nick O'Leary)
 * - ArduinoJson (Benoit Blanchon, v6 veya v7)
 * (Not: Harici TinyGPS++ kutuphanesine gerek yoktur; dahili NMEA cozucu konum_yedek.h icindedir.)
 */

// --- CIHAZ ROLU SECIMI ---
#define ROL_MASTER 1
#define ROL_MUTFAK 2
#define ROL_SALON  3

// Yukleme yapacaginiz karta gore yalnizca asagidaki satiri degistirin:
#ifndef AKTIF_ROL
  #define AKTIF_ROL ROL_MUTFAK
#endif

#if (AKTIF_ROL != ROL_MASTER) && (AKTIF_ROL != ROL_MUTFAK) && (AKTIF_ROL != ROL_SALON)
  #error "Gecersiz AKTIF_ROL secimi! ROL_MASTER, ROL_MUTFAK veya ROL_SALON secin."
#endif

#include <ESP8266WiFi.h>
#include <WiFiClientSecure.h>
#include <WiFiUdp.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <math.h>
#include <stdarg.h>
#include "gizli_ayarlar.h"
#include "konum_yedek.h"

// ArduinoJson v6 ve v7 uyumlulugu
#if defined(ARDUINOJSON_VERSION_MAJOR) && (ARDUINOJSON_VERSION_MAJOR >= 7)
  using JsonBelge = JsonDocument;
#else
  using JsonBelge = StaticJsonDocument<512>;
#endif

// --- ORTAK MQTT KONULARI, YEREL UDP VE ZAMANLAMA SABITLERI ---
static const char* KONU_ALARM                  = "acildurum/alarm";
static const char* KONU_KOMUT                  = "acildurum/komut";
static const uint16_t YEREL_UDP_PORT           = 4210;
static const unsigned long WIFI_DENEME_MS      = 15000;
static const unsigned long YENIDEN_BAGLAN_MS   = 4000;
static const unsigned long BUTON_DEBOUNCE_MS   = 300;
static const unsigned long BUTON_KISA_MIN_MS   = 50;
static const unsigned long BUTON_UZUN_BASMA_MS = 2000;
static const size_t MAKS_MESAJ_BOYUTU          = 512;
static const size_t SERI_KOMUT_TAMPON_BOYUTU   = 64;

// --- ORTAK AG VE KONUM NESNELERI ---
WiFiClientSecure guvenliIstemci;
PubSubClient mqttIstemci(guvenliIstemci);
WiFiUDP yerelUdp;
KonumYoneticisi konumYoneticisi(aktifBirimKonumAyariAl());

static unsigned long sonWifiDenemeMs = 0;
static unsigned long sonMqttDenemeMs = 0;
static bool ilkWifiDenemesiYapildi   = false;
static bool ilkMqttDenemesiYapildi   = false;
static bool ayarlarGecerliMi         = false;
static bool udpDinlemeAktifMi        = false;
static bool wifiBaglantiBildirildiMi = false;
static bool wifiAraniyorBildirildiMi = false;
static int  sonWifiDurumKodu         = -1;
static bool mqttDenemeBildirildiMi   = false;
static bool oncekiMqttBagliMi        = false;
static int  sonMqttHataKodu          = 0;
static char   seriKomutTampon[SERI_KOMUT_TAMPON_BOYUTU] = "";
static size_t seriKomutIndeks        = 0;
static bool   seriKomutTasti         = false;

// --- AKTIF KONUM DEGISIM TAKIBI (TEKRARSIZ [KONUM] LOGU) ---
static const double KONUM_KOORD_DEGISIM_ESIGI = 0.00005;
static bool         konumIlkLogYazildiMi      = false;
static bool         oncekiGpsKilitliMi        = false;
static bool         sonSeriSatirAyiriciMi     = false;
static char         sonLogKaynak[24]          = "";
static char         sonLogDetayAnahtar[52]    = "";
static double       sonLogEnlem               = 0.0;
static double       sonLogBoylam              = 0.0;

// --- GPS ASAMA TAKIBI (TEKRARSIZ [GPS] LOGU) ---
static bool         gpsIlkLogYazildiMi        = false;
static GpsAsama     sonGpsAsama               = GpsAsama::BASLATILIYOR;
static uint8_t      sonGpsLogUydu             = 255;
static char         sonGpsLogKaynak[24]       = "";
static double       sonGpsLogEnlem            = 0.0;
static double       sonGpsLogBoylam           = 0.0;

// --- ORTAK YARDIMCI FONKSIYONLAR ---
bool metinBosMu(const char* metin) {
  return (metin == nullptr || metin[0] == '\0');
}

void metinGuvenliKopyala(char* hedef, size_t hedefBoyut, const char* kaynak) {
  if (hedef == nullptr || hedefBoyut == 0) {
    return;
  }
  if (kaynak == nullptr) {
    hedef[0] = '\0';
    return;
  }
  snprintf(hedef, hedefBoyut, "%s", kaynak);
}

bool guvenliAsciiTemizle(const char* kaynak, char* hedef, size_t hedefBoyut) {
  if (kaynak == nullptr || hedef == nullptr || hedefBoyut < 2) {
    return false;
  }
  size_t yaz = 0;
  for (size_t i = 0; kaynak[i] != '\0' && (yaz + 1) < hedefBoyut; i++) {
    unsigned char bayt = static_cast<unsigned char>(kaynak[i]);
    if (bayt >= 0x20 && bayt <= 0x7E) {
      hedef[yaz++] = static_cast<char>(bayt);
    }
  }
  hedef[yaz] = '\0';
  return (yaz > 0);
}

bool guvenliNtfyAsciiKopyala(const char* kaynak, char* hedef, size_t hedefBoyut) {
  if (kaynak == nullptr || hedef == nullptr || hedefBoyut < 2) {
    return false;
  }
  size_t yaz = 0;
  for (size_t i = 0; kaynak[i] != '\0' && (yaz + 1) < hedefBoyut; i++) {
    unsigned char bayt = static_cast<unsigned char>(kaynak[i]);
    if ((bayt >= 0x20 && bayt <= 0x7E) || bayt == '\n') {
      hedef[yaz++] = static_cast<char>(bayt);
    }
  }
  hedef[yaz] = '\0';
  return (yaz > 0);
}

static const size_t ORTAK_NTFY_GOVDE_SINIR = 300;

bool ntfyKoordinatGecerliMi(double enlem, double boylam) {
  if (isnan(enlem) || isinf(enlem) || isnan(boylam) || isinf(boylam)) {
    return false;
  }
  return (enlem >= -90.0 && enlem <= 90.0 && boylam >= -180.0 && boylam <= 180.0);
}

void ntfyGuvenliKoordinatAl(const KonumPaketi& konum, double& enlem, double& boylam) {
  if (ntfyKoordinatGecerliMi(konum.enlem, konum.boylam)) {
    enlem  = konum.enlem;
    boylam = konum.boylam;
  } else {
    enlem  = KONUM_YEDEK_ENLEM;
    boylam = KONUM_YEDEK_BOYLAM;
  }
}

// Konum/harita satirinin 300 baytlik ntfy sinirinda kesilmesini onler; gerekirse ust metni kisaltir.
bool ntfyKonumluGovdeOlustur(
    char* hedef,
    size_t hedefBoyut,
    const char* ustMetin,
    const KonumPaketi& konum,
    bool konumSatiriEkle) {
  if (hedef == nullptr || hedefBoyut < 2) {
    return false;
  }
  const size_t etkinSinir = (hedefBoyut > ORTAK_NTFY_GOVDE_SINIR) ? ORTAK_NTFY_GOVDE_SINIR : hedefBoyut;
  const size_t maksKarakter = etkinSinir - 1;

  double enlem = KONUM_YEDEK_ENLEM;
  double boylam = KONUM_YEDEK_BOYLAM;
  ntfyGuvenliKoordinatAl(konum, enlem, boylam);

  char hamKonum[112];
  char temizKonum[112];
  bool uzunKonumKullan = konumSatiriEkle;
  if (uzunKonumKullan) {
    int yaz = snprintf(
      hamKonum,
      sizeof(hamKonum),
      "Konum: %.6f, %.6f\nHarita: https://maps.google.com/?q=%.6f,%.6f",
      enlem,
      boylam,
      enlem,
      boylam
    );
    if (yaz <= 0 || static_cast<size_t>(yaz) >= maksKarakter) {
      uzunKonumKullan = false;
    }
  }
  if (!uzunKonumKullan) {
    int yaz = snprintf(
      hamKonum,
      sizeof(hamKonum),
      "Harita: https://maps.google.com/?q=%.6f,%.6f",
      enlem,
      boylam
    );
    if (yaz <= 0) {
      hedef[0] = '\0';
      return false;
    }
  }
  hamKonum[sizeof(hamKonum) - 1] = '\0';
  if (!guvenliNtfyAsciiKopyala(hamKonum, temizKonum, sizeof(temizKonum))) {
    hedef[0] = '\0';
    return false;
  }

  size_t konumUzunluk = strlen(temizKonum);
  if (konumUzunluk >= maksKarakter) {
    return guvenliNtfyAsciiKopyala(temizKonum, hedef, etkinSinir);
  }

  // Ust metin icin kalan butce: toplam sinir - konum blogu - ayirici '\n'
  size_t ustButce = (maksKarakter > (konumUzunluk + 1)) ? (maksKarakter - konumUzunluk - 1) : 0;
  char temizUst[ORTAK_NTFY_GOVDE_SINIR] = "";
  if (!metinBosMu(ustMetin) && ustButce > 0) {
    guvenliNtfyAsciiKopyala(ustMetin, temizUst, ustButce + 1);
    size_t ustUzunluk = strlen(temizUst);
    while (ustUzunluk > 0 && (temizUst[ustUzunluk - 1] == '\n' || temizUst[ustUzunluk - 1] == ' ')) {
      temizUst[--ustUzunluk] = '\0';
    }
  }

  int toplamYazilan = 0;
  if (temizUst[0] != '\0') {
    toplamYazilan = snprintf(hedef, etkinSinir, "%s\n%s", temizUst, temizKonum);
  } else {
    toplamYazilan = snprintf(hedef, etkinSinir, "%s", temizKonum);
  }
  if (toplamYazilan <= 0) {
    hedef[0] = '\0';
    return false;
  }
  hedef[etkinSinir - 1] = '\0';
  return (hedef[0] != '\0');
}

void komutMetniNormalizeEt(const char* ham, char* hedef, size_t hedefBoyut) {
  if (hedef == nullptr || hedefBoyut == 0) {
    return;
  }
  hedef[0] = '\0';
  if (ham == nullptr) {
    return;
  }
  while (*ham == ' ' || *ham == '\t' || *ham == '\r' || *ham == '\n') {
    ham++;
  }
  size_t i = 0;
  while (ham[i] != '\0' && (i + 1) < hedefBoyut) {
    char c = ham[i];
    if (c >= 'a' && c <= 'z') {
      c = static_cast<char>(c - ('a' - 'A'));
    }
    hedef[i] = c;
    i++;
  }
  while (i > 0 && (hedef[i - 1] == ' ' || hedef[i - 1] == '\t' ||
                   hedef[i - 1] == '\r' || hedef[i - 1] == '\n')) {
    i--;
  }
  hedef[i] = '\0';
}

void ntfyKanalTemizle(const char* hamKanal, char* hedef, size_t hedefBoyut) {
  if (hedef == nullptr || hedefBoyut == 0) {
    return;
  }
  hedef[0] = '\0';
  if (hamKanal == nullptr) {
    return;
  }
  const char* temiz = hamKanal;
  while (*temiz == ' ' || *temiz == '\t') {
    temiz++;
  }
  const char* httpsOnEk = "https://ntfy.sh/";
  const char* httpOnEk  = "http://ntfy.sh/";
  if (strncmp(temiz, httpsOnEk, strlen(httpsOnEk)) == 0) {
    temiz += strlen(httpsOnEk);
  } else if (strncmp(temiz, httpOnEk, strlen(httpOnEk)) == 0) {
    temiz += strlen(httpOnEk);
  }
  while (*temiz == '/' || *temiz == ' ' || *temiz == '\t') {
    temiz++;
  }
  metinGuvenliKopyala(hedef, hedefBoyut, temiz);
  size_t uzunluk = strlen(hedef);
  while (uzunluk > 0 &&
         (hedef[uzunluk - 1] == ' ' ||
          hedef[uzunluk - 1] == '\t' ||
          hedef[uzunluk - 1] == '\r' ||
          hedef[uzunluk - 1] == '\n' ||
          hedef[uzunluk - 1] == '/')) {
    hedef[--uzunluk] = '\0';
  }
}

void guvenliSeriYazdir(const char* metin) {
  if (metinBosMu(metin)) {
    return;
  }
  char temizTampon[256];
  if (!guvenliAsciiTemizle(metin, temizTampon, sizeof(temizTampon))) {
    return;
  }
  sonSeriSatirAyiriciMi = (strcmp(temizTampon, "---") == 0);
  Serial.println(temizTampon);
}

void olayAyiriciYazdir() {
  if (!sonSeriSatirAyiriciMi) {
    guvenliSeriYazdir("---");
  }
}

void guvenliSeriFormatliYazdir(const char* bicim, ...) {
  if (metinBosMu(bicim)) {
    return;
  }
  char hamTampon[256];
  va_list argumanlar;
  va_start(argumanlar, bicim);
  int yazilan = vsnprintf(hamTampon, sizeof(hamTampon), bicim, argumanlar);
  va_end(argumanlar);
  if (yazilan <= 0) {
    return;
  }
  hamTampon[sizeof(hamTampon) - 1] = '\0';
  guvenliSeriYazdir(hamTampon);
}

void konumBilgisiBelgeyeEkle(JsonDocument& belge, const KonumPaketi& konum) {
  belge["enlem"]       = konum.enlem;
  belge["boylam"]      = konum.boylam;
  belge["konumKaynak"] = KonumYoneticisi::aktifKaynakEtiketi(konum);
  belge["konumDetay"]  = konum.detay;
}

void konumDetayAnahtarCikar(char* hedef, size_t hedefBoyut, const String& detay) {
  if (hedef == nullptr || hedefBoyut == 0) {
    return;
  }
  const char* metin = detay.c_str();
  if (metin == nullptr) {
    hedef[0] = '\0';
    return;
  }
  size_t i = 0;
  while (metin[i] != '\0' && (i + 1) < hedefBoyut) {
    hedef[i] = metin[i];
    i++;
  }
  hedef[i] = '\0';
}

void konumSeriSatiriYazdir(const char* durumEtiketi, const KonumPaketi& konum) {
  guvenliSeriFormatliYazdir(
    "[KONUM] %s | %s | %.6f, %.6f",
    metinBosMu(durumEtiketi) ? "AKTIF" : durumEtiketi,
    KonumYoneticisi::aktifKaynakEtiketi(konum),
    konum.enlem,
    konum.boylam
  );
}

void konumDurumunuBildir(const char* ozelDurum, bool zorlaYazdir) {
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  const char* aktifKaynak = KonumYoneticisi::aktifKaynakEtiketi(konum);
  bool simdiGpsKilitli = konumYoneticisi.gpsKilitliMi();

  char yeniDetayAnahtar[sizeof(sonLogDetayAnahtar)];
  konumDetayAnahtarCikar(yeniDetayAnahtar, sizeof(yeniDetayAnahtar), konum.detay);

  bool kaynakDegisti = (strcmp(aktifKaynak, sonLogKaynak) != 0);
  bool detayDegisti  = (strcmp(yeniDetayAnahtar, sonLogDetayAnahtar) != 0);
  bool koordDegisti  = (!konumIlkLogYazildiMi) ||
                       (fabs(konum.enlem - sonLogEnlem) >= KONUM_KOORD_DEGISIM_ESIGI) ||
                       (fabs(konum.boylam - sonLogBoylam) >= KONUM_KOORD_DEGISIM_ESIGI);
  bool yeniKilitAnimi    = (!oncekiGpsKilitliMi && simdiGpsKilitli);
  bool kilitKaybolduMu   = (oncekiGpsKilitliMi && !simdiGpsKilitli);

  if (!zorlaYazdir && konumIlkLogYazildiMi && !yeniKilitAnimi && !kilitKaybolduMu &&
      !kaynakDegisti && !detayDegisti && !koordDegisti) {
    oncekiGpsKilitliMi = simdiGpsKilitli;
    return;
  }

  const char* durumEtiketi = ozelDurum;
  if (metinBosMu(durumEtiketi)) {
    if (yeniKilitAnimi) {
      durumEtiketi = "KILITLENDI";
    } else if (kilitKaybolduMu) {
      durumEtiketi = "YEDEK_KONUM";
    } else if (!konumIlkLogYazildiMi || kaynakDegisti || detayDegisti) {
      durumEtiketi = "AKTIF";
    } else {
      durumEtiketi = "GUNCELLENDI";
    }
  }

  konumSeriSatiriYazdir(durumEtiketi, konum);

  konumIlkLogYazildiMi = true;
  oncekiGpsKilitliMi   = simdiGpsKilitli;
  metinGuvenliKopyala(sonLogKaynak, sizeof(sonLogKaynak), aktifKaynak);
  metinGuvenliKopyala(sonLogDetayAnahtar, sizeof(sonLogDetayAnahtar), yeniDetayAnahtar);
  sonLogEnlem  = konum.enlem;
  sonLogBoylam = konum.boylam;
}

void gpsDurumunuBildir(uint32_t simdiMs, bool zorlaYedekModu) {
  if (!konumYoneticisi.gpsDonanimiHazirMi() && !zorlaYedekModu) {
    return;
  }
  KonumPaketi konum = konumYoneticisi.mevcutKonumuGetir();
  GpsAsama asama = zorlaYedekModu ? GpsAsama::YEDEK_KONUM : konumYoneticisi.gpsAsamasiAl(simdiMs);
  const char* aktifKaynak = KonumYoneticisi::aktifKaynakEtiketi(konum);
  uint8_t uydu = konumYoneticisi.uyduSayisiAl();

  bool asamaDegisti = (!gpsIlkLogYazildiMi) || (asama != sonGpsAsama);
  bool uyduDegisti = ((asama == GpsAsama::UYDU_ARANIYOR || asama == GpsAsama::KILITLENDI) &&
                      (uydu != sonGpsLogUydu));
  bool koordDegisti = (asama == GpsAsama::KILITLENDI &&
                       (fabs(konum.enlem - sonGpsLogEnlem) >= KONUM_KOORD_DEGISIM_ESIGI ||
                        fabs(konum.boylam - sonGpsLogBoylam) >= KONUM_KOORD_DEGISIM_ESIGI));
  bool yedekKaynakDegisti = (asama == GpsAsama::YEDEK_KONUM &&
                             strcmp(aktifKaynak, sonGpsLogKaynak) != 0);

  if (!zorlaYedekModu && !asamaDegisti && !uyduDegisti && !koordDegisti && !yedekKaynakDegisti) {
    return;
  }

  if (asama == GpsAsama::NMEA_BEKLENIYOR) {
    guvenliSeriYazdir("[GPS] asama=NMEA_DINLENIYOR | durum=VERI_BEKLENIYOR");
  } else if (asama == GpsAsama::NMEA_GELIYOR) {
    guvenliSeriYazdir("[GPS] asama=NMEA_DINLENIYOR | durum=VERI_GELIYOR");
  } else if (asama == GpsAsama::UYDU_ARANIYOR) {
    guvenliSeriFormatliYazdir("[GPS] asama=UYDU_ARANIYOR | durum=FIX_YOK | uydu=%u", static_cast<unsigned>(uydu));
  } else if (asama == GpsAsama::KILITLENDI) {
    guvenliSeriFormatliYazdir(
      "[GPS] asama=KILITLENDI | durum=GPS_UYDU | uydu=%u | lat=%.6f | lon=%.6f",
      static_cast<unsigned>(uydu), konum.enlem, konum.boylam
    );
  } else {
    guvenliSeriFormatliYazdir("[GPS] asama=YEDEK_KONUM | durum=%s", aktifKaynak);
  }

  gpsIlkLogYazildiMi = true;
  sonGpsAsama        = asama;
  sonGpsLogUydu      = uydu;
  metinGuvenliKopyala(sonGpsLogKaynak, sizeof(sonGpsLogKaynak), aktifKaynak);
  sonGpsLogEnlem     = konum.enlem;
  sonGpsLogBoylam    = konum.boylam;
}

void alarmSeriYazdir(const char* birim, const char* sebep, const KonumPaketi& konum) {
  const char* birimMetni = metinBosMu(birim) ? konumYoneticisi.birimAdi() : birim;
  const char* kaynakMetni = KonumYoneticisi::aktifKaynakEtiketi(konum);
  const char* sebepMetni = !metinBosMu(sebep) ? sebep : konum.detay.c_str();
  olayAyiriciYazdir();
  guvenliSeriFormatliYazdir(
    "[ALARM] %s | Sebep=%s | Kaynak=%s",
    birimMetni,
    metinBosMu(sebepMetni) ? "BILINMEYEN" : sebepMetni,
    kaynakMetni
  );
}

void komutSeriYazdir(const char* komut, const char* durumMetni) {
  olayAyiriciYazdir();
  guvenliSeriFormatliYazdir(
    "[KOMUT] %s -> %s",
    metinBosMu(komut) ? "BOS" : komut,
    metinBosMu(durumMetni) ? "-" : durumMetni
  );
}

bool mqttJsonYayinla(const char* konu, const JsonDocument& belge, bool kaliciMi) {
  if (!mqttIstemci.connected() || metinBosMu(konu)) {
    return false;
  }
  char ciktiTamponu[MAKS_MESAJ_BOYUTU];
  size_t uzunluk = serializeJson(belge, ciktiTamponu, sizeof(ciktiTamponu));
  if (uzunluk == 0 || uzunluk >= sizeof(ciktiTamponu)) {
    guvenliSeriYazdir("[MQTT] uyari=JSON_TAMPON_ASIMI");
    return false;
  }
  return mqttIstemci.publish(konu, ciktiTamponu, kaliciMi);
}

bool yerelUdpJsonYayinla(const JsonDocument& belge) {
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }
  char ciktiTamponu[MAKS_MESAJ_BOYUTU];
  size_t uzunluk = serializeJson(belge, ciktiTamponu, sizeof(ciktiTamponu));
  if (uzunluk == 0 || uzunluk >= sizeof(ciktiTamponu)) {
    guvenliSeriYazdir("[UDP] uyari=MESAJ_TAMPON_ASIMI");
    return false;
  }

  IPAddress yayinAdresi(255, 255, 255, 255);
  if (yerelUdp.beginPacket(yayinAdresi, YEREL_UDP_PORT) != 1) {
    return false;
  }
  yerelUdp.write((const uint8_t*)ciktiTamponu, uzunluk);
  return (yerelUdp.endPacket() == 1);
}

bool temelAyarlariDogrula() {
  if (metinBosMu(WIFI_AG_ADI)) {
    guvenliSeriYazdir("[AG] hata=WIFI_AG_ADI_BOS");
    return false;
  }
  if (metinBosMu(MQTT_SUNUCU) || MQTT_PORT == 0) {
    guvenliSeriYazdir("[MQTT] hata=SUNUCU_VEYA_PORT_GECERSIZ");
    return false;
  }
  return true;
}

// --- SECILEN ROL MODULUNU DAHIL ET ---
#if AKTIF_ROL == ROL_MASTER
  #include "rol_master.h"
#elif AKTIF_ROL == ROL_MUTFAK
  #include "rol_mutfak.h"
#elif AKTIF_ROL == ROL_SALON
  #include "rol_salon.h"
#endif

// --- ORTAK MQTT VE YEREL UDP MESAJ ALICILARI ---
void mqttMesajAlindi(char* konu, byte* veri, unsigned int uzunluk) {
  if (metinBosMu(konu) || veri == nullptr || uzunluk == 0) {
    return;
  }
  if (uzunluk >= MAKS_MESAJ_BOYUTU) {
    guvenliSeriYazdir("[MQTT] uyari=GELEN_MESAJ_TAMPON_ASIMI");
    return;
  }

  char gelenMetin[MAKS_MESAJ_BOYUTU];
  memcpy(gelenMetin, veri, uzunluk);
  gelenMetin[uzunluk] = '\0';

  JsonBelge belge;
  DeserializationError hata = deserializeJson(belge, gelenMetin);
  bool komutKonusuMu = (strcmp(konu, KONU_KOMUT) == 0) ||
                       (strncmp(konu, KONU_KOMUT, strlen(KONU_KOMUT)) == 0 &&
                        konu[strlen(KONU_KOMUT)] == '/');

  if (hata || !belge.is<JsonObject>()) {
    if (komutKonusuMu) {
      // Duz metin komut payload'larini (orn. "VANA_KAPAT") JSON belgeye normalize et
      size_t bas = 0;
      size_t son = uzunluk;
      while (bas < son && (gelenMetin[bas] == ' ' || gelenMetin[bas] == '\t' ||
                           gelenMetin[bas] == '\r' || gelenMetin[bas] == '\n' ||
                           gelenMetin[bas] == '"')) {
        bas++;
      }
      while (son > bas && (gelenMetin[son - 1] == ' ' || gelenMetin[son - 1] == '\t' ||
                           gelenMetin[son - 1] == '\r' || gelenMetin[son - 1] == '\n' ||
                           gelenMetin[son - 1] == '"')) {
        son--;
      }
      if (son > bas) {
        gelenMetin[son] = '\0';
        belge.clear();
        belge["komut"] = (const char*)(gelenMetin + bas);
        rolMqttMesajIsle(konu, belge);
        return;
      }
    }
    guvenliSeriFormatliYazdir(
      "[MQTT] uyari=GECERSIZ_JSON | konu=%s | detay=%s",
      konu,
      hata ? hata.c_str() : "NESNE_DEGIL"
    );
    return;
  }

  rolMqttMesajIsle(konu, belge);
}

void yerelSeriKomutSatiriniIsle(const char* hamSatir) {
  if (metinBosMu(hamSatir)) {
    return;
  }
  char temizKomut[32];
  komutMetniNormalizeEt(hamSatir, temizKomut, sizeof(temizKomut));
  if (temizKomut[0] == '\0') {
    return;
  }

  if (strcmp(temizKomut, "ALARM_SUSTUR") == 0 || strcmp(temizKomut, "ALARM_SIFIRLA") == 0) {
    JsonBelge belge;
    belge["komut"] = temizKomut;
    rolMqttMesajIsle(KONU_KOMUT, belge);
    return;
  }

  komutSeriYazdir(temizKomut, "SERI_DESTEKLENMEZ");
}

void yerelSeriKomutKontrolEt() {
  size_t okunanBayt = 0;
  while (Serial.available() > 0 && okunanBayt < SERI_KOMUT_TAMPON_BOYUTU) {
    int ham = Serial.read();
    if (ham < 0) {
      break;
    }
    okunanBayt++;
    char c = static_cast<char>(ham);
    if (c == '\r' || c == '\n') {
      if (seriKomutTasti) {
        seriKomutTasti  = false;
        seriKomutIndeks = 0;
        seriKomutTampon[0] = '\0';
        komutSeriYazdir("SERI", "SATIR_COK_UZUN");
      } else if (seriKomutIndeks > 0) {
        seriKomutTampon[seriKomutIndeks] = '\0';
        seriKomutIndeks = 0;
        yerelSeriKomutSatiriniIsle(seriKomutTampon);
      }
      continue;
    }
    if (!seriKomutTasti) {
      if ((seriKomutIndeks + 1) < sizeof(seriKomutTampon)) {
        seriKomutTampon[seriKomutIndeks++] = c;
      } else {
        seriKomutTasti = true;
      }
    }
  }
}

void yerelUdpKontrolEt() {
  if (!udpDinlemeAktifMi || WiFi.status() != WL_CONNECTED) {
    return;
  }

  int paketBoyutu = yerelUdp.parsePacket();
  if (paketBoyutu <= 0) {
    return;
  }
  if ((size_t)paketBoyutu >= MAKS_MESAJ_BOYUTU) {
    yerelUdp.flush();
    return;
  }

  char gelenMetin[MAKS_MESAJ_BOYUTU];
  int okunan = yerelUdp.read(gelenMetin, MAKS_MESAJ_BOYUTU - 1);
  if (okunan <= 0) {
    return;
  }
  gelenMetin[okunan] = '\0';

  JsonBelge belge;
  if (deserializeJson(belge, gelenMetin)) {
    return;
  }

  const char* tur = belge["tur"] | "";
  if (strcmp(tur, "KOMUT") == 0) {
    rolMqttMesajIsle(KONU_KOMUT, belge);
  } else if (strcmp(tur, "ALARM") == 0) {
    rolMqttMesajIsle(KONU_ALARM, belge);
  }
}

// --- ORTAK WI-FI VE MQTT BAGLANTI YONETIMI ---
void wifiBaglantisiKontrolEt() {
  if (!ayarlarGecerliMi) {
    return;
  }

  if (WiFi.status() == WL_CONNECTED) {
    wifiAraniyorBildirildiMi = false;
    sonWifiDurumKodu = WL_CONNECTED;
    if (!wifiBaglantiBildirildiMi) {
      wifiBaglantiBildirildiMi = true;
      String ipMetni = WiFi.localIP().toString();
      olayAyiriciYazdir();
      guvenliSeriFormatliYazdir(
        "[AG] Baglandi | IP=%s | RSSI=%d dBm",
        ipMetni.c_str(),
        static_cast<int>(WiFi.RSSI())
      );
    }

    if (!udpDinlemeAktifMi) {
      udpDinlemeAktifMi = (yerelUdp.begin(YEREL_UDP_PORT) == 1);
      if (udpDinlemeAktifMi) {
        guvenliSeriFormatliYazdir("[UDP] Dinliyor | Port=%u", static_cast<unsigned>(YEREL_UDP_PORT));
      }
    }
    return;
  }

  wifiBaglantiBildirildiMi = false;
  udpDinlemeAktifMi = false;
  int guncelWifiKod = static_cast<int>(WiFi.status());
  unsigned long simdi = millis();
  if (!ilkWifiDenemesiYapildi || (simdi - sonWifiDenemeMs >= WIFI_DENEME_MS)) {
    ilkWifiDenemesiYapildi = true;
    sonWifiDenemeMs = simdi;
    if (!wifiAraniyorBildirildiMi || guncelWifiKod != sonWifiDurumKodu) {
      wifiAraniyorBildirildiMi = true;
      sonWifiDurumKodu = guncelWifiKod;
      guvenliSeriFormatliYazdir("[AG] Baglaniyor (kod=%d)", guncelWifiKod);
    }
    WiFi.begin(WIFI_AG_ADI, (WIFI_SIFRESI != nullptr) ? WIFI_SIFRESI : "");
  } else if (guncelWifiKod != sonWifiDurumKodu) {
    sonWifiDurumKodu = guncelWifiKod;
    guvenliSeriFormatliYazdir("[AG] Bekleniyor (kod=%d)", guncelWifiKod);
  }
}

void mqttBaglantisiKontrolEt() {
  if (!ayarlarGecerliMi || WiFi.status() != WL_CONNECTED) {
    if (oncekiMqttBagliMi) {
      oncekiMqttBagliMi = false;
      guvenliSeriFormatliYazdir("[MQTT] Koptu | %s", rolAdi());
    }
    return;
  }
  if (mqttIstemci.connected()) {
    oncekiMqttBagliMi = true;
    return;
  }
  if (oncekiMqttBagliMi) {
    oncekiMqttBagliMi = false;
    guvenliSeriFormatliYazdir("[MQTT] Koptu | %s", rolAdi());
  }
  unsigned long simdi = millis();
  if (ilkMqttDenemesiYapildi && (simdi - sonMqttDenemeMs < YENIDEN_BAGLAN_MS)) {
    return;
  }
  ilkMqttDenemesiYapildi = true;
  sonMqttDenemeMs = simdi;

  if (!mqttDenemeBildirildiMi) {
    mqttDenemeBildirildiMi = true;
    guvenliSeriFormatliYazdir("[MQTT] Baglaniyor | %s", rolAdi());
  }

  const char* kullanici = metinBosMu(MQTT_KULLANICI) ? nullptr : MQTT_KULLANICI;
  const char* sifre     = metinBosMu(MQTT_SIFRE) ? nullptr : MQTT_SIFRE;

  bool baglandi = mqttIstemci.connect(
    rolCihazKimligi(),
    kullanici,
    sifre,
    rolDurumKonusu(),
    1,
    true,
    "CEVRIMDISI"
  );

  if (baglandi) {
    mqttDenemeBildirildiMi = false;
    oncekiMqttBagliMi = true;
    sonMqttHataKodu = 0;
    guvenliSeriFormatliYazdir("[MQTT] Baglandi | %s", rolAdi());
    mqttIstemci.publish(rolDurumKonusu(), "CEVRIMICI", true);
    mqttIstemci.subscribe(KONU_KOMUT, 1);
    rolMqttBaglandi();
    rolTelemetriGonder();
  } else {
    int hataKodu = mqttIstemci.state();
    if (hataKodu != sonMqttHataKodu) {
      sonMqttHataKodu = hataKodu;
      guvenliSeriFormatliYazdir("[MQTT] Hata | Kod=%d", hataKodu);
    }
  }
}

void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  rolKurulum();
  unsigned long baslangicMs = millis();
  konumYoneticisi.baslat(baslangicMs);
  if (konumYoneticisi.gpsDonanimiHazirMi()) {
    guvenliSeriYazdir("[GPS] asama=BASLATILIYOR | durum=SERI_HAT_HAZIR");
  }

  ayarlarGecerliMi = temelAyarlariDogrula();
  if (ayarlarGecerliMi) {
    WiFi.begin(WIFI_AG_ADI, (WIFI_SIFRESI != nullptr) ? WIFI_SIFRESI : "");
    ilkWifiDenemesiYapildi = true;
    sonWifiDenemeMs = millis();

    // Guvenlik Notu: setInsecure() yalnizca gelistirme/prototip icindir.
    // Uretim ortaminda EMQX kok sertifikasi (Root CA) tanimlanmalidir.
    guvenliIstemci.setInsecure();
    mqttIstemci.setServer(MQTT_SUNUCU, MQTT_PORT);
    mqttIstemci.setCallback(mqttMesajAlindi);
    mqttIstemci.setBufferSize(MAKS_MESAJ_BOYUTU);
  }

  olayAyiriciYazdir();
  guvenliSeriFormatliYazdir("[AG] Baslatildi | %s", rolAdi());
  konumDurumunuBildir("AKTIF", true);
  gpsDurumunuBildir(millis(), false);
}

void loop() {
  unsigned long simdiMs = millis();
  konumYoneticisi.guncelle(simdiMs);
  konumDurumunuBildir(nullptr, false);
  gpsDurumunuBildir(simdiMs, false);
  wifiBaglantisiKontrolEt();
  mqttBaglantisiKontrolEt();

  if (mqttIstemci.connected()) {
    mqttIstemci.loop();
  }
  yerelSeriKomutKontrolEt();
  yerelUdpKontrolEt();

  rolDongu();
}
