/*
 * Akilli Acil Durum Mudahale ve Konum Bildirim Sistemi
 * Ortak 2 Katmanli Konum Oncelik Zinciri Modulu
 *
 * Oncelik Sirasi (Tum Uniteler Icin Ortak):
 * 1) GPS_UYDU      : Yalnizca GPS donanimi olan birimde (Master, D2/D1) gecerli NMEA kilidi varsa
 * 2) TANIMLI_KONUM : Kilit yoksa veya kayboldugunda dogrudan birime ozel yedek sabit koordinat
 *
 * Not: GPIO15 (D8) pini boot riski nedeniyle kullanilmaz. Tum zamanlamalar millis() tabanlidir.
 */

#ifndef KONUM_YEDEK_H
#define KONUM_YEDEK_H

#include <Arduino.h>
#include <SoftwareSerial.h>
#include <math.h>
#include <memory>
#include <stdlib.h>

// --- KONUM ZAMANLAMA VE SINIR SABITLERI ---
static const uint32_t KONUM_GPS_BAUD                  = 9600;
static const uint32_t KONUM_GPS_ZAMAN_ASIMI_MS        = 30000;
static const uint32_t KONUM_NMEA_AKIS_ZAMAN_ASIMI_MS  = 5000;
static const size_t   KONUM_MAKS_NMEA_UZUNLUK         = 120;
static const uint8_t  KONUM_YASAKLI_BOOT_PIN          = 15; // GPIO15 (D8) boot riski

// Tek yedek sabit koordinat (GPS uydu kilidi yokken veya kayboldugunda kullanilir)
static const double   KONUM_YEDEK_ENLEM               = 40.74224774342719;
static const double   KONUM_YEDEK_BOYLAM              = 30.32573381041425;

// GPS pinleri (NodeMCU: D2=GPIO4 -> GPS TX, D1=GPIO5 -> GPS RX)
static const uint8_t  KONUM_MASTER_GPS_RX_PIN         = 4;
static const uint8_t  KONUM_MASTER_GPS_TX_PIN         = 5;

enum class KonumKaynak : uint8_t {
  GPS_UYDU      = 1,
  TANIMLI_KONUM = 2
};

enum class GpsAsama : uint8_t {
  BASLATILIYOR    = 0,
  NMEA_BEKLENIYOR = 1,
  NMEA_GELIYOR    = 2,
  UYDU_ARANIYOR   = 3,
  KILITLENDI      = 4,
  YEDEK_KONUM     = 5
};

struct BirimKonumAyar {
  const char* birimAdi;
  bool        gpsVarMi;
  uint8_t     gpsRxPin;
  uint8_t     gpsTxPin;
  double      varsayilanEnlem;
  double      varsayilanBoylam;
  const char* konumEtiketi;
};

struct KonumPaketi {
  KonumKaynak kaynak;
  double      enlem;
  double      boylam;
  uint8_t     uyduSayisi;
  String      detay;
};

inline BirimKonumAyar aktifBirimKonumAyariAl() {
#if defined(AKTIF_ROL) && defined(ROL_MUTFAK) && (AKTIF_ROL == ROL_MUTFAK)
  return BirimKonumAyar{
    "MUTFAK",
    false,
    0,
    0,
    KONUM_YEDEK_ENLEM,
    KONUM_YEDEK_BOYLAM,
    "MUTFAK_TANIMLI_KONUM"
  };
#elif defined(AKTIF_ROL) && defined(ROL_SALON) && (AKTIF_ROL == ROL_SALON)
  return BirimKonumAyar{
    "SALON",
    false,
    0,
    0,
    KONUM_YEDEK_ENLEM,
    KONUM_YEDEK_BOYLAM,
    "SALON_TANIMLI_KONUM"
  };
#else
  return BirimKonumAyar{
    "MASTER",
    true,
    KONUM_MASTER_GPS_RX_PIN,
    KONUM_MASTER_GPS_TX_PIN,
    KONUM_YEDEK_ENLEM,
    KONUM_YEDEK_BOYLAM,
    "MASTER_TANIMLI_KONUM"
  };
#endif
}

class KonumYoneticisi {
public:
  explicit KonumYoneticisi(const BirimKonumAyar& ayar) : ayar_(ayar) {}

  void baslat(uint32_t baslangicMs = 0) {
    nmeaSatir_.reserve(KONUM_MAKS_NMEA_UZUNLUK + 4);
    nmeaAktif_              = false;
    nmeaTasti_              = false;
    gpsSeriHazir_           = false;
    gpsIlkBeklemeBitti_     = false;
    nmeaVeriGeldi_          = false;
    gecerliNmeaSatirGeldi_  = false;
    gpsBaslangicMs_         = baslangicMs;
    sonNmeaBaytMs_          = 0;

    if (ayar_.gpsVarMi &&
        ayar_.gpsRxPin != KONUM_YASAKLI_BOOT_PIN &&
        ayar_.gpsTxPin != KONUM_YASAKLI_BOOT_PIN) {
      gpsSeri_.reset(new SoftwareSerial(ayar_.gpsRxPin, ayar_.gpsTxPin));
      if (gpsSeri_) {
        gpsSeri_->begin(KONUM_GPS_BAUD);
        gpsSeriHazir_ = true;
      }
    }
  }

  void guncelle(uint32_t simdiMs) {
    if (ayar_.gpsVarMi && gpsSeri_) {
      gpsOku(simdiMs);
    }
  }

  KonumPaketi mevcutKonumuGetir() const {
    KonumPaketi paket;
    paket.kaynak     = KonumKaynak::TANIMLI_KONUM;
    paket.enlem      = ayar_.varsayilanEnlem;
    paket.boylam     = ayar_.varsayilanBoylam;
    paket.uyduSayisi = sonUyduSayisi_;
    paket.detay      = (ayar_.konumEtiketi != nullptr) ? ayar_.konumEtiketi : "TANIMLI_KONUM";

    if (ayar_.gpsVarMi && gpsKilitli_) {
      paket.kaynak = KonumKaynak::GPS_UYDU;
      paket.enlem  = sonGpsEnlem_;
      paket.boylam = sonGpsBoylam_;
      paket.detay  = "GPS_FIX";
      return paket;
    }

    return paket;
  }

  bool gpsKilitliMi() const {
    return (ayar_.gpsVarMi && gpsKilitli_);
  }

  bool gpsDonanimiHazirMi() const {
    return (ayar_.gpsVarMi && gpsSeriHazir_);
  }

  uint8_t uyduSayisiAl() const {
    return sonUyduSayisi_;
  }

  GpsAsama gpsAsamasiAl(uint32_t simdiMs) const {
    if (!ayar_.gpsVarMi || !gpsSeriHazir_) {
      return GpsAsama::YEDEK_KONUM;
    }
    if (gpsKilitli_) {
      return GpsAsama::KILITLENDI;
    }
    bool nmeaAkisiAktif = nmeaVeriGeldi_ &&
                          ((simdiMs - sonNmeaBaytMs_) <= KONUM_NMEA_AKIS_ZAMAN_ASIMI_MS);
    if (nmeaAkisiAktif) {
      return gecerliNmeaSatirGeldi_ ? GpsAsama::UYDU_ARANIYOR : GpsAsama::NMEA_GELIYOR;
    }
    if (!gpsIlkBeklemeBitti_ && !nmeaVeriGeldi_ &&
        ((simdiMs - gpsBaslangicMs_) < KONUM_NMEA_AKIS_ZAMAN_ASIMI_MS)) {
      return GpsAsama::NMEA_BEKLENIYOR;
    }
    return GpsAsama::YEDEK_KONUM;
  }

  void konumuSifirla() {
    gpsKilitli_            = false;
    gpsIlkBeklemeBitti_    = true;
    nmeaVeriGeldi_         = false;
    gecerliNmeaSatirGeldi_ = false;
    sonNmeaBaytMs_         = 0;
    sonGpsKilitMs_         = 0;
    sonGpsEnlem_           = 0.0;
    sonGpsBoylam_          = 0.0;
    sonUyduSayisi_         = 0;
  }

  const char* birimAdi() const {
    return (ayar_.birimAdi != nullptr) ? ayar_.birimAdi : "BIRIM";
  }

  static const char* kaynakAdi(KonumKaynak kaynak) {
    if (kaynak == KonumKaynak::GPS_UYDU) {
      return "GPS_UYDU";
    }
    return "TANIMLI_KONUM";
  }

  static const char* aktifKaynakEtiketi(const KonumPaketi& paket) {
    return kaynakAdi(paket.kaynak);
  }

private:
  BirimKonumAyar ayar_;
  std::unique_ptr<SoftwareSerial> gpsSeri_;

  bool     nmeaAktif_             = false;
  bool     nmeaTasti_             = false;
  bool     gpsSeriHazir_          = false;
  bool     gpsIlkBeklemeBitti_    = false;
  bool     nmeaVeriGeldi_         = false;
  bool     gecerliNmeaSatirGeldi_ = false;
  uint32_t gpsBaslangicMs_        = 0;
  uint32_t sonNmeaBaytMs_         = 0;
  String   nmeaSatir_             = "";
  bool     gpsKilitli_            = false;
  uint32_t sonGpsKilitMs_         = 0;
  double   sonGpsEnlem_           = 0.0;
  double   sonGpsBoylam_          = 0.0;
  uint8_t  sonUyduSayisi_         = 0;

  static int hexBasamakDegeri(char krk) {
    if (krk >= '0' && krk <= '9') {
      return krk - '0';
    }
    if (krk >= 'A' && krk <= 'F') {
      return 10 + (krk - 'A');
    }
    if (krk >= 'a' && krk <= 'f') {
      return 10 + (krk - 'a');
    }
    return -1;
  }

  static bool nmeaChecksumGecerliMi(const String& satir) {
    if (satir.length() < 9 || satir.charAt(0) != '$') {
      return false;
    }

    int yildizKonum = satir.indexOf('*');
    if (yildizKonum < 6 || (yildizKonum + 3) != static_cast<int>(satir.length())) {
      return false;
    }

    int ustBasamak = hexBasamakDegeri(satir.charAt(yildizKonum + 1));
    int altBasamak = hexBasamakDegeri(satir.charAt(yildizKonum + 2));
    if (ustBasamak < 0 || altBasamak < 0) {
      return false;
    }

    uint8_t beklenen = static_cast<uint8_t>((ustBasamak << 4) | altBasamak);
    uint8_t hesaplanan = 0;
    for (int i = 1; i < yildizKonum; i++) {
      hesaplanan ^= static_cast<uint8_t>(satir.charAt(i));
    }
    return (hesaplanan == beklenen);
  }

  static bool tamSayiAyristir(const String& metin, long& cikti) {
    String temiz = metin;
    temiz.trim();
    if (temiz.length() == 0) {
      return false;
    }
    char* bitis = nullptr;
    long deger = strtol(temiz.c_str(), &bitis, 10);
    if (bitis == temiz.c_str() || *bitis != '\0') {
      return false;
    }
    cikti = deger;
    return true;
  }

  static bool nmeaOndalikYap(const String& ham, const String& yon, bool enlemMi, double& cikti) {
    String temizHam = ham;
    temizHam.trim();
    String temizYon = yon;
    temizYon.trim();

    if (temizHam.length() == 0 || temizYon.length() != 1) {
      return false;
    }

    char yonKrk = temizYon.charAt(0);
    if (enlemMi) {
      if (yonKrk != 'N' && yonKrk != 'S') {
        return false;
      }
    } else {
      if (yonKrk != 'E' && yonKrk != 'W') {
        return false;
      }
    }

    char* bitis = nullptr;
    double deger = strtod(temizHam.c_str(), &bitis);
    if (bitis == temizHam.c_str() || *bitis != '\0' || isnan(deger) || isinf(deger) || deger < 0.0) {
      return false;
    }

    int derece = static_cast<int>(deger / 100.0);
    double dakika = deger - (static_cast<double>(derece) * 100.0);
    if (dakika < 0.0 || dakika >= 60.0) {
      return false;
    }

    double sonuc = static_cast<double>(derece) + (dakika / 60.0);
    if (yonKrk == 'S' || yonKrk == 'W') {
      sonuc = -sonuc;
    }

    double maksSinir = enlemMi ? 90.0 : 180.0;
    if (isnan(sonuc) || isinf(sonuc) || sonuc < -maksSinir || sonuc > maksSinir) {
      return false;
    }

    cikti = sonuc;
    return true;
  }

  static String alanAl(const String& satir, int hedefNo) {
    if (hedefNo < 0 || satir.length() == 0) {
      return "";
    }
    int bas = 0;
    int sira = 0;
    int toplamUzunluk = static_cast<int>(satir.length());
    while (bas <= toplamUzunluk) {
      int virgul = satir.indexOf(',', bas);
      String parca;
      if (virgul < 0) {
        parca = satir.substring(bas);
        bas = toplamUzunluk + 1;
      } else {
        parca = satir.substring(bas, virgul);
        bas = virgul + 1;
      }
      if (sira == hedefNo) {
        int yildiz = parca.indexOf('*');
        if (yildiz >= 0) {
          parca = parca.substring(0, yildiz);
        }
        return parca;
      }
      sira++;
    }
    return "";
  }

  void gpsKilidiKaydet(double yeniEnlem, double yeniBoylam, uint32_t simdiMs) {
    sonGpsEnlem_      = yeniEnlem;
    sonGpsBoylam_     = yeniBoylam;
    gpsKilitli_       = true;
    sonGpsKilitMs_    = simdiMs;
  }

  void satirCoz(const String& satir, uint32_t simdiMs) {
    if (!nmeaChecksumGecerliMi(satir)) {
      return;
    }
    gecerliNmeaSatirGeldi_ = true;

    if (satir.startsWith("$GPGGA") || satir.startsWith("$GNGGA")) {
      String uyduMetni = alanAl(satir, 7);
      long uyduSayisi = 0;
      if (tamSayiAyristir(uyduMetni, uyduSayisi) && uyduSayisi >= 0 && uyduSayisi <= 32) {
        sonUyduSayisi_ = static_cast<uint8_t>(uyduSayisi);
      }

      String kalite = alanAl(satir, 6);
      long kaliteDegeri = 0;
      if (!tamSayiAyristir(kalite, kaliteDegeri) || kaliteDegeri <= 0) {
        gpsKilitli_ = false;
        return;
      }

      double yeniEnlem = 0.0;
      double yeniBoylam = 0.0;
      if (!nmeaOndalikYap(alanAl(satir, 2), alanAl(satir, 3), true, yeniEnlem)) {
        return;
      }
      if (!nmeaOndalikYap(alanAl(satir, 4), alanAl(satir, 5), false, yeniBoylam)) {
        return;
      }

      gpsKilidiKaydet(yeniEnlem, yeniBoylam, simdiMs);
      return;
    }

    if (satir.startsWith("$GPRMC") || satir.startsWith("$GNRMC")) {
      String durumKodu = alanAl(satir, 2);
      durumKodu.trim();
      if (durumKodu != "A") {
        if (durumKodu == "V") {
          gpsKilitli_ = false;
        }
        return;
      }

      double yeniEnlem = 0.0;
      double yeniBoylam = 0.0;
      if (!nmeaOndalikYap(alanAl(satir, 3), alanAl(satir, 4), true, yeniEnlem)) {
        return;
      }
      if (!nmeaOndalikYap(alanAl(satir, 5), alanAl(satir, 6), false, yeniBoylam)) {
        return;
      }

      gpsKilidiKaydet(yeniEnlem, yeniBoylam, simdiMs);
    }
  }

  void gpsOku(uint32_t simdiMs) {
    while (gpsSeri_ && gpsSeri_->available() > 0) {
      int bayt = gpsSeri_->read();
      if (bayt < 0) {
        return;
      }
      nmeaVeriGeldi_ = true;
      sonNmeaBaytMs_ = simdiMs;
      char krk = static_cast<char>(bayt);
      if (krk == '$') {
        nmeaAktif_ = true;
        nmeaTasti_ = false;
        nmeaSatir_ = "$";
        continue;
      }
      if (!nmeaAktif_) {
        continue;
      }
      if (krk == '\n') {
        if (!nmeaTasti_) {
          nmeaSatir_.trim();
          satirCoz(nmeaSatir_, simdiMs);
        }
        nmeaAktif_ = false;
        nmeaTasti_ = false;
        nmeaSatir_ = "";
        continue;
      }
      if (krk != '\r') {
        if (nmeaSatir_.length() < KONUM_MAKS_NMEA_UZUNLUK) {
          nmeaSatir_ += krk;
        } else {
          nmeaTasti_ = true;
        }
      }
    }

    if (gpsKilitli_ && (simdiMs - sonGpsKilitMs_) > KONUM_GPS_ZAMAN_ASIMI_MS) {
      gpsKilitli_ = false;
      sonUyduSayisi_ = 0;
    }
  }
};

#endif // KONUM_YEDEK_H
