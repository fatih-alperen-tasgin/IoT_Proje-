/*
 * Akilli Acil Durum Mudahale ve Konum Bildirim Sistemi
 * Ornek Ag, EMQX Cloud Serverless ve ntfy Ayar Sablonu
 *
 * Kullanim:
 * 1) Bu dosyayi ayni klasorde "gizli_ayarlar.h" adiyla kopyalayin.
 * 2) Asagidaki yer tutucu degerleri kendi gercek ag, EMQX ve ntfy bilgilerinizle doldurun.
 * 3) NTFY_KANAL_ADI alanina yalnizca kanal adini yazin ("https://ntfy.sh/" on ekini eklemeyin).
 * 4) Gercek "gizli_ayarlar.h" dosyasi .gitignore ile korunur; kesinlikle Git'e eklemeyin.
 * 5) Yedek konum koordinatlarini degistirmek isterseniz konum_yedek.h dosyasini guncelleyin.
 */

#ifndef GIZLI_AYARLAR_H
#define GIZLI_AYARLAR_H

#include <stdint.h>

// --- WI-FI AYARLARI ---
static const char* WIFI_AG_ADI    = "WIFI_AG_ADINIZ";
static const char* WIFI_SIFRESI   = "WIFI_SIFRENIZ";

// --- EMQX CLOUD SERVERLESS AYARLARI (TLS Port: 8883) ---
static const char* MQTT_SUNUCU    = "cluster-adresiniz.emqxsl.com";
static const uint16_t MQTT_PORT   = 8883;
static const char* MQTT_KULLANICI = "emqx_kullanici_adiniz";
static const char* MQTT_SIFRE     = "emqx_sifreniz";

// --- NTFY ANLIK BILDIRIM AYARI ---
// Yalnizca benzersiz kanal adini girin (ornek: "acildurum_ornek_kanal") ve telefondan abone olun.
static const char* NTFY_KANAL_ADI = "acildurum_ornek_kanal";

#endif // GIZLI_AYARLAR_H
