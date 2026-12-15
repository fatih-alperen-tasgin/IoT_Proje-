/**
 * Akilli Acil Durum Mudahale ve IoT Kontrol Paneli
 * Google Apps Script Web Uygulamasi Giris Noktasi
 */
function doGet(e) {
  return HtmlService.createHtmlOutputFromFile('Panel')
    .setTitle('Akıllı Acil Durum Müdahale ve IoT Kontrol Paneli')
    .addMetaTag('viewport', 'width=device-width, initial-scale=1')
    .setXFrameOptionsMode(HtmlService.XFrameOptionsMode.ALLOWALL);
}
