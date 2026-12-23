/*
  Navigate - PONTE NMEA 2000 -> ESP-NOW
  Scheda: ESP32-WROOM-32 ("ESP32 Dev Module") + transceiver CAN SN65HVD230 (lo stesso del simulatore N2K)

  Ascolta la rete NMEA 2000 della barca SENZA TRASMETTERE NULLA (modo "solo ascolto": non chiede un
  indirizzo, non risponde alle richieste, non manda dati) e ritrasmette in ESP-NOW broadcast, canale 1,
  come il Giroscopio Esp-Now, quello che serve al nodo Navigate:

  una volta al secondo, solo i valori ricevuti negli ultimi 5 secondi:
    $IIDPT,12.3,0.4*hh                       profondità sotto il trasduttore (m), offset (m)
    $IIVHW,,T,,M,5.2,N,9.6,K*hh              velocità sull'acqua (nodi, km/h)
    $IIMWV,42.0,R,14.2,N,A*hh                vento apparente: angolo dalla prua (0-360), nodi
    $IIMWV,61.0,T,10.1,N,A*hh                vento reale riferito alla prua (dagli strumenti o calcolato)
    $IIMWD,301.0,T,,M,10.1,N,5.2,M*hh        direzione del vento reale (vera o magnetica), nodi, m/s
    $IIMTW,17.5,C*hh                         temperatura dell'acqua
    $IIXDR,C,21.0,C,AIRTEMP,P,1.0132,B,BARO,U,12.60,V,BATTERY*hh   aria, pressione (bar), batteria
    $PNVN2K,123,45*hh                        contatore, messaggi NMEA 2000 al secondo (dice "ci sono")

  come bussola, 10 volte al secondo, se sulla rete c'è la prua (PGN 127250), con le STESSE frasi del
  Giroscopio Esp-Now: il nodo la usa come la bussola esterna, senza impostazioni.
    $HCHDM,231.4,M*hh                        prua magnetica (con deviazione; da vera a magnetica se c'è la variazione)
    $IIXDR,A,2.3,D,PITCH,A,-12.1,D,ROLL*hh   beccheggio e rollio (PGN 127257, se c'è)
    $TIROT,35.2,A*hh                         accostata, gradi/minuto (PGN 127251, se c'è)
    $PNVIMU,1234,3*hh                        contatore, "calibrazione" sempre 3 (la prua è degli strumenti)
  Con un giroscopio Esp-Now acceso sulla stessa barca il nodo sentirebbe due bussole: in quel caso tenere
  acceso uno solo dei due, oppure mettere BUSSOLA a false qui sotto e ricompilare.

  appena arrivano dalla rete, le navi AIS (PGN 129038, 129039, 129794, 129809, 129810), rimesse come
  frasi !AIVDM (tipi 1, 18, 5, 24): si leggono come da un ricevitore AIS qualunque.

  Il vento reale: se gli strumenti lo mandano (PGN 130306 riferito alla prua o al nord) si usa quello;
  altrimenti si calcola dal vento apparente e dalla velocità sull'acqua. La direzione (MWD) serve la prua
  (PGN 127250): senza prua sulla rete il nodo la calcola con la propria bussola o con il GPS.

  Collegamenti (come il simulatore N2K):
    ESP32 3V3 -> SN65HVD230 3V3     GND -> GND     GPIO5 -> CTX     GPIO4 -> CRX
    SN65HVD230 CANH/CANL -> rete NMEA 2000 (bianco = CAN-H, blu = CAN-L), GND in comune.
  Sulla rete della barca le resistenze da 120 ohm ci sono già (i terminatori): non aggiungerne.

  SIMULATORE (immagine ponte-n2k-sim-espnow.bin, compilata con -DSIMULATORE): lo stesso programma
  SENZA modulo CAN inventa i dati di una barca in navigazione (fondale, velocità, vento, temperature,
  pressione, batteria, prua come bussola) e li manda al nodo come farebbe il ponte. Serve per le prove al
  banco. Navi AIS finte: dal monitor seriale (115200) scrivere "ais <lat> <lon>" (es. ais 43.5 13.6),
  vicino alla posizione del nodo: due navi, una delle quali in rotta di collisione; "ais off" le toglie.

  Librerie: "NMEA2000-library" e "NMEA2000_esp32" di Timo Lappalainen (ttlappalainen).
  Senza compilare: si installa dalla pagina flasher Navigate, voce "Ponte NMEA 2000".
*/

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
// Piedini del transceiver CAN (con PlatformIO li imposta platformio.ini; qui per l'IDE Arduino)
#ifndef ESP32_CAN_TX_PIN
#define ESP32_CAN_TX_PIN GPIO_NUM_5
#endif
#ifndef ESP32_CAN_RX_PIN
#define ESP32_CAN_RX_PIN GPIO_NUM_4
#endif
#include <NMEA2000_CAN.h>
#include <N2kMessages.h>
#include "ais_vdm.h"

#define FW_VERSION "0.3.1"
#ifdef SIMULATORE
#include <Preferences.h>
#endif

// ------------------ IMPOSTAZIONI ------------------
#define CANALE_ESPNOW   1        // deve essere uguale su trasmettitore e ricevitori
#define FRESCO_MS       5000UL   // un valore più vecchio di così non si manda più
#define BUSSOLA         true     // false: la prua della rete NON viene mandata come bussola
#define BUSSOLA_HZ      10       // pacchetti bussola al secondo, come il giroscopio
#define BUSSOLA_MS      2000UL   // prua più vecchia di così: niente pacchetti bussola
// --------------------------------------------------

static uint8_t indirizzoBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Ultimo valore ricevuto di ogni grandezza e quando (millis, 0 = mai)
struct Valore { double v = 0; unsigned long ms = 0; };
static Valore profondita, offsetTrasd, stw, awa, aws, twa, tws, twd, aria, acqua, pressione, batteria, prua;
static bool twdMagnetica = false, pruaMagnetica = true;
static Valore variazione, beccheggio, rollio, accostata;
static int istanzaBatteria = 255;    // si tiene la batteria con l'istanza più bassa (di solito 0, servizi)

static uint32_t contatoreBussola = 0, contatore = 0, n2kRicevuti = 0, n2kAlSecondo = 0, aisInviati = 0, pacchettiInviati = 0, invioFalliti = 0;
static uint8_t seqAis = 0;

// ms: l'ora esatta (mai 0). Con "millis() | 1" il valore poteva risultare "nel futuro" di 1 ms e quindi
// vecchio se letto nello stesso millisecondo: con il simulatore gli strumenti non partivano mai.
static void tieni(Valore &x, double v) { if (!N2kIsNA(v)) { x.v = v; x.ms = millis(); if (!x.ms) x.ms = 1; } }
static bool fresco(const Valore &x) { return x.ms && (long)(millis() - x.ms) < (long)FRESCO_MS; }
static double gradi360(double rad) { double d = fmod(rad * 180.0 / M_PI, 360.0); return d < 0 ? d + 360 : d; }
static double nodi(double ms) { return ms * 1.943844; }

// Aggiunge una frase NMEA con checksum al buffer
static int aggiungiFrase(char *buf, int pos, int cap, const char *corpo) {
  uint8_t ck = 0;
  for (const char *c = corpo; *c; c++) ck ^= (uint8_t)*c;
  int n = snprintf(buf + pos, cap - pos, "$%s*%02X\r\n", corpo, ck);
  return (n > 0 && pos + n < cap) ? pos + n : pos;
}

static void invia(const char *buf, int n) {
  if (n <= 0) return;
  if (esp_now_send(indirizzoBroadcast, (const uint8_t *)buf, n) == ESP_OK) pacchettiInviati++;
  else invioFalliti++;
}

// ---------- Navi AIS: appena arrivano, una frase (o due frammenti) per pacchetto ----------
static void inviaAis(const AisBits &a) {
  char buf[250];
  int n = aisVdm(a, buf, sizeof buf, seqAis);
  seqAis = (seqAis + 1) % 10;
  if (n > 0) { invia(buf, n); aisInviati++; }
}

static void ais129038(const tN2kMsg &m) {
  uint8_t id, sec, sid; tN2kAISRepeat rep; uint32_t mmsi; double lat, lon, cog, sog, hdg, rot;
  bool acc, raim; tN2kAISNavStatus st; tN2kAISTransceiverInformation info;
  if (!ParseN2kPGN129038(m, id, rep, mmsi, lat, lon, acc, raim, sec, cog, sog, hdg, rot, st, info, sid)) return;
  AisBits a; aisType1(a, mmsi, lat, lon, sog, cog, hdg, rot, (uint8_t)st, acc, sec); inviaAis(a);
}

static void ais129039(const tN2kMsg &m) {
  uint8_t id, sec, sid; tN2kAISRepeat rep; uint32_t mmsi; double lat, lon, cog, sog, hdg;
  bool acc, raim, disp, dsc, band, msg22, state; tN2kAISTransceiverInformation info; tN2kAISUnit unit; tN2kAISMode mode;
  if (!ParseN2kPGN129039(m, id, rep, mmsi, lat, lon, acc, raim, sec, cog, sog, info, hdg, unit, disp, dsc, band, msg22, mode, state, sid)) return;
  AisBits a; aisType18(a, mmsi, lat, lon, sog, cog, hdg, acc, sec); inviaAis(a);
}

static void ais129794(const tN2kMsg &m) {
  uint8_t id, tipo, sid; tN2kAISRepeat rep; uint32_t mmsi, imo; char nominativo[8], nome[21], dest[21];
  double lung, larg, dxStbd, dxBow, etaT, pescaggio; uint16_t etaD; tN2kAISVersion ver; tN2kGNSStype gnss;
  tN2kAISDTE dte; tN2kAISTransceiverInformation info;
  if (!ParseN2kPGN129794(m, id, rep, mmsi, imo, nominativo, sizeof nominativo, nome, sizeof nome, tipo, lung, larg,
                         dxStbd, dxBow, etaD, etaT, pescaggio, dest, sizeof dest, ver, gnss, dte, info, sid)) return;
  AisBits a; aisType5(a, mmsi, N2kIsNA(imo) ? 0 : imo, nominativo, nome, tipo, lung, larg, dxStbd, dxBow, pescaggio, dest); inviaAis(a);
}

static void ais129809(const tN2kMsg &m) {
  uint8_t id, sid; tN2kAISRepeat rep; uint32_t mmsi; char nome[21]; tN2kAISTransceiverInformation info;
  if (!ParseN2kPGN129809(m, id, rep, mmsi, nome, sizeof nome, info, sid)) return;
  AisBits a; aisType24A(a, mmsi, nome); inviaAis(a);
}

static void ais129810(const tN2kMsg &m) {
  uint8_t id, tipo, sid; tN2kAISRepeat rep; uint32_t mmsi, madre; char vend[8], nominativo[8];
  double lung, larg, dxStbd, dxBow; tN2kAISTransceiverInformation info;
  if (!ParseN2kPGN129810(m, id, rep, mmsi, tipo, vend, sizeof vend, nominativo, sizeof nominativo, lung, larg,
                         dxStbd, dxBow, madre, info, sid)) return;
  AisBits a; aisType24B(a, mmsi, tipo, nominativo, lung, larg, dxStbd, dxBow); inviaAis(a);
}

// ---------- Strumenti: si tiene l'ultimo valore, si manda una volta al secondo ----------
static void temperatura(tN2kTempSource src, double k) {
  if (N2kIsNA(k)) return;
  if (src == N2kts_SeaTemperature) tieni(acqua, k - 273.15);
  else if (src == N2kts_OutsideTemperature) tieni(aria, k - 273.15);
}

static void ricevuto(const tN2kMsg &m) {
  n2kRicevuti++;
  unsigned char sid, ist; double a, b, c; tN2kTempSource ts; tN2kPressureSource ps; tN2kHumiditySource hs;
  switch (m.PGN) {
    case 128267: if (ParseN2kPGN128267(m, sid, a, b, c)) { tieni(profondita, a); tieni(offsetTrasd, N2kIsNA(b) ? 0 : b); } break;
    case 128259: { tN2kSpeedWaterReferenceType t; if (ParseN2kPGN128259(m, sid, a, b, t)) tieni(stw, a); } break;
    case 130306: {
      tN2kWindReference ref;
      if (!ParseN2kPGN130306(m, sid, a, b, ref) || N2kIsNA(a) || N2kIsNA(b)) break;
      if (ref == N2kWind_Apparent) { tieni(aws, a); tieni(awa, b); }
      else if (ref == N2kWind_True_water || ref == N2kWind_True_boat) { tieni(tws, a); tieni(twa, b); }
      else if (ref == N2kWind_True_North || ref == N2kWind_Magnetic) { tieni(tws, a); tieni(twd, b); twdMagnetica = ref == N2kWind_Magnetic; }
    } break;
    case 127250: {
      tN2kHeadingReference ref; double dev, var;
      if (ParseN2kPGN127250(m, sid, a, dev, var, ref) && !N2kIsNA(a)) {
        if (ref == N2khr_magnetic && !N2kIsNA(dev)) a += dev;
        tieni(prua, a); pruaMagnetica = ref != N2khr_true; tieni(variazione, var);
      }
    } break;
    case 127257: { double yaw; if (ParseN2kPGN127257(m, sid, yaw, a, b)) { tieni(beccheggio, a); tieni(rollio, b); } } break;
    case 127251: if (ParseN2kPGN127251(m, sid, a)) tieni(accostata, a); break;
    case 130316: { double set; if (ParseN2kPGN130316(m, sid, ist, ts, a, set)) temperatura(ts, a); } break;
    case 130312: { double set; if (ParseN2kPGN130312(m, sid, ist, ts, a, set)) temperatura(ts, a); } break;
    case 130310: if (ParseN2kPGN130310(m, sid, a, b, c)) { if (!N2kIsNA(a)) tieni(acqua, a - 273.15); if (!N2kIsNA(b)) tieni(aria, b - 273.15); tieni(pressione, c); } break;
    case 130311: if (ParseN2kPGN130311(m, sid, ts, a, hs, b, c)) { temperatura(ts, a); tieni(pressione, c); } break;
    case 130314: if (ParseN2kPGN130314(m, sid, ist, ps, a) && ps == N2kps_Atmospheric) tieni(pressione, a); break;
    case 127508: {
      double v, i, t;
      if (ParseN2kPGN127508(m, ist, v, i, t, sid) && !N2kIsNA(v) && (ist <= istanzaBatteria || !fresco(batteria))) {
        istanzaBatteria = ist; tieni(batteria, v);
      }
    } break;
    case 129038: ais129038(m); break;
    case 129039: ais129039(m); break;
    case 129794: ais129794(m); break;
    case 129809: ais129809(m); break;
    case 129810: ais129810(m); break;
  }
}

static void inviaStrumenti() {
  char buf[250], c[96];
  int p = 0;
  const bool vApp = fresco(awa) && fresco(aws);
  // Vento reale riferito alla prua: dagli strumenti o calcolato da apparente e velocità sull'acqua
  bool vReale = fresco(twa) && fresco(tws);
  double twaD = 0, twsKn = 0;
  if (vReale) { twaD = gradi360(twa.v); twsKn = nodi(tws.v); }
  else if (vApp && fresco(stw)) {
    const double x = aws.v * sin(awa.v), y = aws.v * cos(awa.v) - stw.v;
    twaD = gradi360(atan2(x, y)); twsKn = nodi(sqrt(x * x + y * y)); vReale = true;
  }
  if (fresco(profondita)) { snprintf(c, sizeof c, "IIDPT,%.1f,%.1f", profondita.v, offsetTrasd.v); p = aggiungiFrase(buf, p, sizeof buf, c); }
  if (fresco(stw)) { snprintf(c, sizeof c, "IIVHW,,T,,M,%.1f,N,%.1f,K", nodi(stw.v), stw.v * 3.6); p = aggiungiFrase(buf, p, sizeof buf, c); }
  if (vApp) { snprintf(c, sizeof c, "IIMWV,%.1f,R,%.1f,N,A", gradi360(awa.v), nodi(aws.v)); p = aggiungiFrase(buf, p, sizeof buf, c); }
  if (vReale) { snprintf(c, sizeof c, "IIMWV,%.1f,T,%.1f,N,A", twaD, twsKn); p = aggiungiFrase(buf, p, sizeof buf, c); }
  // Direzione del vento reale: dagli strumenti, o prua + angolo del vento reale
  double twdD = -1; bool mag = false;
  if (fresco(twd) && fresco(tws)) { twdD = gradi360(twd.v); mag = twdMagnetica; twsKn = nodi(tws.v); }
  else if (vReale && fresco(prua)) {
    twdD = fmod(gradi360(prua.v) + twaD, 360.0); mag = pruaMagnetica;
    if (mag && fresco(variazione)) { twdD = fmod(twdD + gradi360(variazione.v), 360.0); mag = false; }
  }
  if (twdD >= 0) {
    if (mag) snprintf(c, sizeof c, "IIMWD,,T,%.1f,M,%.1f,N,%.1f,M", twdD, twsKn, twsKn / 1.943844);
    else snprintf(c, sizeof c, "IIMWD,%.1f,T,,M,%.1f,N,%.1f,M", twdD, twsKn, twsKn / 1.943844);
    p = aggiungiFrase(buf, p, sizeof buf, c);
  }
  if (fresco(acqua)) { snprintf(c, sizeof c, "IIMTW,%.1f,C", acqua.v); p = aggiungiFrase(buf, p, sizeof buf, c); }
  if (fresco(aria) || fresco(pressione) || fresco(batteria)) {
    int q = snprintf(c, sizeof c, "IIXDR");
    if (fresco(aria)) q += snprintf(c + q, sizeof c - q, ",C,%.1f,C,AIRTEMP", aria.v);
    if (fresco(pressione)) q += snprintf(c + q, sizeof c - q, ",P,%.4f,B,BARO", pressione.v / 100000.0);
    if (fresco(batteria)) q += snprintf(c + q, sizeof c - q, ",U,%.2f,V,BATTERY", batteria.v);
    p = aggiungiFrase(buf, p, sizeof buf, c);
  }
  snprintf(c, sizeof c, "PNVN2K,%lu,%lu", (unsigned long)contatore++, (unsigned long)n2kAlSecondo);
  p = aggiungiFrase(buf, p, sizeof buf, c);
  invia(buf, p);
}

// ---------- Bussola: la prua della rete con le frasi del Giroscopio Esp-Now ----------
static void inviaBussola() {
  if (!BUSSOLA || !prua.ms || millis() - prua.ms > BUSSOLA_MS) return;
  double hdm = gradi360(prua.v);
  if (!pruaMagnetica) {
    if (!fresco(variazione)) return;       // prua vera senza variazione: non si può dare la magnetica
    hdm = fmod(hdm - gradi360(variazione.v) + 360.0, 360.0);
  }
  char buf[200], c[80];
  int p = 0;
  snprintf(c, sizeof c, "HCHDM,%.1f,M", hdm);
  p = aggiungiFrase(buf, p, sizeof buf, c);
  if (fresco(beccheggio) && fresco(rollio)) {
    snprintf(c, sizeof c, "IIXDR,A,%.1f,D,PITCH,A,%.1f,D,ROLL", beccheggio.v * 180 / M_PI, rollio.v * 180 / M_PI);
    p = aggiungiFrase(buf, p, sizeof buf, c);
  }
  if (fresco(accostata)) {
    snprintf(c, sizeof c, "TIROT,%.1f,A", accostata.v * 180 / M_PI * 60);
    p = aggiungiFrase(buf, p, sizeof buf, c);
  }
  snprintf(c, sizeof c, "PNVIMU,%lu,3", (unsigned long)contatoreBussola++);
  p = aggiungiFrase(buf, p, sizeof buf, c);
  invia(buf, p);
}

// ---------- Stato del CAN (registri del controller TWAI della ESP32, come nel simulatore) ----------
static volatile uint32_t *const CAN_SR = (volatile uint32_t *)0x3FF6B008;
static volatile uint32_t *const CAN_RXERR = (volatile uint32_t *)0x3FF6B038;

static void stato() {
  Serial.printf("NMEA 2000: %lu msg/s  %s", (unsigned long)n2kAlSecondo,
                n2kAlSecondo ? "" : "(nessun messaggio: fili CAN-H/CAN-L, GND, rete accesa?) ");
#ifndef SIMULATORE
  if (*CAN_SR & 0x40) Serial.printf("errori sul cavo (rx %u) ", (unsigned)(*CAN_RXERR & 0xFF));
#endif
  Serial.printf("| AIS inviati %lu | pacchetti ESP-NOW %lu, falliti %lu\r\n",
                (unsigned long)aisInviati, (unsigned long)pacchettiInviati, (unsigned long)invioFalliti);
  Serial.print("  ");
  if (fresco(profondita)) Serial.printf("fondale %.1f m  ", profondita.v + (offsetTrasd.v > 0 ? offsetTrasd.v : 0));
  if (fresco(stw)) Serial.printf("STW %.1f kn  ", nodi(stw.v));
  if (prua.ms && millis() - prua.ms <= BUSSOLA_MS) Serial.printf("prua %03.0f %s%s  ", gradi360(prua.v), pruaMagnetica ? "M" : "V", BUSSOLA ? " (mandata come bussola)" : "");
  if (fresco(awa)) Serial.printf("vento app. %03.0f/%.1f kn  ", gradi360(awa.v), nodi(aws.v));
  if (fresco(acqua)) Serial.printf("acqua %.1f C  ", acqua.v);
  if (fresco(aria)) Serial.printf("aria %.1f C  ", aria.v);
  if (fresco(pressione)) Serial.printf("%.1f hPa  ", pressione.v / 100);
  if (fresco(batteria)) Serial.printf("batteria %.2f V", batteria.v);
  Serial.println();
}


#ifdef SIMULATORE
// ---------- Simulatore: dati inventati, senza CAN ----------
static Preferences pref;
static double aisLat0 = NAN, aisLon0 = NAN;
static unsigned long aisT0 = 0;

static void simulaStrumenti() {
  const double t = millis() / 1000.0;
  n2kRicevuti += 40;   // per il conteggio "messaggi al secondo"
  tieni(profondita, 9.0 + 3.0 * sin(t / 40.0) + 0.2 * sin(t * 1.3));
  tieni(offsetTrasd, 0.4);
  tieni(stw, (5.2 + 0.6 * sin(t / 25.0)) / 1.943844);
  tieni(awa, (38.0 + 8.0 * sin(t / 17.0)) * M_PI / 180);
  tieni(aws, (14.0 + 3.0 * sin(t / 11.0)) / 1.943844);
  tieni(prua, fmod(120.0 + 30.0 * sin(t / 90.0) + 360.0, 360.0) * M_PI / 180);
  pruaMagnetica = true;
  tieni(beccheggio, (2.0 * sin(t * 0.9)) * M_PI / 180);
  tieni(rollio, (-12.0 + 4.0 * sin(t * 0.6)) * M_PI / 180);
  tieni(accostata, (30.0 / 90.0 * cos(t / 90.0)) * M_PI / 180 / 60 * 60);  // rad/s
  tieni(acqua, 17.5 + 0.1 * sin(t / 60.0));
  tieni(aria, 21.0 + 0.5 * sin(t / 120.0));
  tieni(pressione, 101320 + 50 * sin(t / 300.0));
  tieni(batteria, 12.6 + 0.1 * sin(t / 30.0));
}

// Due navi attorno al punto dato con "ais": A (classe A, 12 kn) punta verso il punto e lo incrocia
// dopo circa 10 minuti, B (classe B, 6 kn) gli gira intorno a 1,5 miglia.
static void simulaAis(bool statici) {
  if (isnan(aisLat0)) return;
  const double t = (millis() - aisT0) / 1000.0, kLon = cos(aisLat0 * M_PI / 180);
  const double vA = 12 / 1.943844, dA = 2.0 * 1852 - vA * fmod(t, 1200.0);   // da 2 miglia a nord-est, va a sud-ovest
  const double latA = aisLat0 + dA * cos(M_PI / 4) / 111120, lonA = aisLon0 + dA * sin(M_PI / 4) / (111120 * kLon);
  AisBits a; aisType1(a, 247000101, latA, lonA, vA, 225 * M_PI / 180, 225 * M_PI / 180, 0, 0, true, (uint8_t)(millis() / 1000 % 60)); inviaAis(a);
  const double w = (6 / 1.943844) / (1.5 * 1852), ang = w * t;   // angolo sul cerchio
  const double latB = aisLat0 + 1.5 * 1852 * cos(ang) / 111120, lonB = aisLon0 + 1.5 * 1852 * sin(ang) / (111120 * kLon);
  const double cogB = fmod(ang + M_PI / 2, 2 * M_PI);
  AisBits b; aisType18(b, 247000202, latB, lonB, 6 / 1.943844, cogB, cogB, true, (uint8_t)(millis() / 1000 % 60)); inviaAis(b);
  if (statici) {
    AisBits c; aisType5(c, 247000101, 0, "IABC1", "SIM CARGO", 70, 120, 20, 10, 30, 6.5, "ANCONA"); inviaAis(c);
    AisBits d; aisType24A(d, 247000202, "SIM VELA"); inviaAis(d);
    AisBits e; aisType24B(e, 247000202, 36, "IXYZ2", 12, 4, 2, 4); inviaAis(e);
  }
}

static void comandoSeriale() {
  static String riga;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') { if (riga.length() < 60) riga += ch; continue; }
    riga.trim();
    if (riga.startsWith("ais")) {
      double la, lo;
      if (riga.indexOf("off") > 0) { aisLat0 = aisLon0 = NAN; pref.remove("lat"); pref.remove("lon"); Serial.println("navi AIS tolte"); }
      else if (sscanf(riga.c_str() + 3, "%lf %lf", &la, &lo) == 2 && fabs(la) <= 90 && fabs(lo) <= 180) {
        aisLat0 = la; aisLon0 = lo; aisT0 = millis(); pref.putDouble("lat", la); pref.putDouble("lon", lo);
        Serial.printf("navi AIS attorno a %.5f %.5f\r\n", la, lo);
      } else Serial.println("uso: ais <lat> <lon>   oppure   ais off");
    } else if (riga.length()) Serial.println("comandi: ais <lat> <lon>, ais off");
    riga = "";
  }
}
#endif

void setup() {
  Serial.begin(115200);
  delay(300);
#ifdef SIMULATORE
  Serial.println("\nNavigate - SIMULATORE NMEA 2000 -> ESP-NOW, versione " FW_VERSION " (dati inventati, senza CAN)");
#else
  Serial.println("\nNavigate - Ponte NMEA 2000 -> ESP-NOW, versione " FW_VERSION " (solo ascolto)");
#endif

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(CANALE_ESPNOW, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW non parte: riavvio");
    delay(2000);
    ESP.restart();
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, indirizzoBroadcast, 6);
  peer.channel = CANALE_ESPNOW;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  Serial.print("MAC: ");
  Serial.println(WiFi.macAddress());

#ifdef SIMULATORE
  pref.begin("sim", false);
  if (pref.isKey("lat") && pref.isKey("lon")) { aisLat0 = pref.getDouble("lat", NAN); aisLon0 = pref.getDouble("lon", NAN); }
  aisT0 = millis();
  Serial.println("Navi AIS finte: scrivere ais <lat> <lon> (vicino al nodo), ais off per toglierle");
  return;
#endif
  // Solo ascolto: niente richiesta di indirizzo, niente risposte, niente dati sulla rete della barca
  NMEA2000.SetMode(tNMEA2000::N2km_ListenOnly);
  NMEA2000.EnableForward(false);
  NMEA2000.SetMsgHandler(ricevuto);
  if (!NMEA2000.Open()) Serial.println("CAN non ancora aperto: riprova da solo");
}

void loop() {
#ifdef SIMULATORE
  comandoSeriale();
#else
  NMEA2000.ParseMessages();
#endif
  static unsigned long tInvio = 0, tStato = 0, tBussola = 0;
  static uint32_t ricevutiPrima = 0;
  const unsigned long now = millis();
  if (now - tInvio >= 1000) {
    tInvio = now;
    n2kAlSecondo = n2kRicevuti - ricevutiPrima;
    ricevutiPrima = n2kRicevuti;
#ifdef SIMULATORE
    simulaStrumenti();
    static uint32_t secondi = 0;
    if (secondi % 10 == 0) simulaAis(secondi % 60 == 0);
    secondi++;
#endif
    inviaStrumenti();
  }
  if (now - tBussola >= 1000 / BUSSOLA_HZ) { tBussola = now; inviaBussola(); }
  if (now - tStato >= 5000) { tStato = now; stato(); }
}
