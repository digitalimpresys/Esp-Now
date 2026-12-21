// Navigate - codifica delle navi AIS lette dall'NMEA 2000 in frasi NMEA 0183 !AIVDM (ITU-R M.1371).
// L'NMEA 2000 porta i dati AIS già decodificati (PGN 129038, 129039, 129794, 129809, 129810): qui si
// rimettono nella forma "armata" a 6 bit che usano tutti i ricevitori AIS, così il nodo (e domani
// OpenCPN o Signal K) li legge come da un ricevitore AIS qualsiasi.
//   tipo 1  posizione classe A        tipo 18 posizione classe B
//   tipo 5  dati statici classe A     tipo 24 dati statici classe B (parte A nome, parte B nominativo)
// Valori "non disponibile" come vuole la norma: SOG 102.3, COG 360, prua 511, lat 91, lon 181.
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

struct AisBits {
  uint8_t b[54] = {0};   // fino a 424 bit (tipo 5)
  int n = 0;
  void put(uint32_t v, int bits) {
    for (int i = bits - 1; i >= 0; i--, n++)
      if ((v >> i) & 1) b[n >> 3] |= 0x80 >> (n & 7);
  }
  void putSigned(int32_t v, int bits) { put((uint32_t)v & ((bits == 32) ? 0xFFFFFFFFu : ((1u << bits) - 1)), bits); }
  // Testo a 6 bit: '@' (0) riempie; minuscole in maiuscole, caratteri fuori tabella come spazio
  void putText(const char *s, int chars) {
    int len = s ? (int)strlen(s) : 0;
    while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '@')) len--;
    for (int i = 0; i < chars; i++) {
      int c = i < len ? (unsigned char)s[i] : '@';
      if (c >= 'a' && c <= 'z') c -= 32;
      if (c < 32 || c > 95) c = ' ';
      put(c >= 64 ? c - 64 : c, 6);
    }
  }
  int get6(int i) const {
    int v = 0;
    for (int k = 0; k < 6; k++, i++) v = (v << 1) | ((i < n && (b[i >> 3] & (0x80 >> (i & 7)))) ? 1 : 0);
    return v;
  }
};

static inline uint32_t aisClamp(double v, double lo, double hi) { return (uint32_t)lround(v < lo ? lo : (v > hi ? hi : v)); }
static inline bool aisNA(double v) { return !(v > -1e8 && v < 1e8); }   // N2kDoubleNA = -1e9, e i NaN

static inline uint32_t aisSog(double ms) { return aisNA(ms) ? 1023 : aisClamp(ms * 1.943844 * 10, 0, 1022); }
static inline uint32_t aisCog(double rad) {
  if (aisNA(rad)) return 3600;
  double d = fmod(rad * 180 / M_PI, 360); if (d < 0) d += 360;
  return (uint32_t)lround(d * 10) % 3600;
}
static inline uint32_t aisHdg(double rad) {
  if (aisNA(rad)) return 511;
  double d = fmod(rad * 180 / M_PI, 360); if (d < 0) d += 360;
  return (uint32_t)lround(d) % 360;
}
static inline int32_t aisLon(double deg) { return aisNA(deg) || fabs(deg) > 180 ? 181 * 600000 : (int32_t)lround(deg * 600000); }
static inline int32_t aisLat(double deg) { return aisNA(deg) || fabs(deg) > 90 ? 91 * 600000 : (int32_t)lround(deg * 600000); }
// Accostata: ROT_AIS = 4.733 * sqrt(gradi/minuto), con segno; -128 = non disponibile
static inline int32_t aisRot(double radS) {
  if (aisNA(radS)) return -128;
  double dm = radS * 180 / M_PI * 60;
  double r = 4.733 * sqrt(fabs(dm));
  if (r > 126) r = 126;
  return dm < 0 ? -(int32_t)lround(r) : (int32_t)lround(r);
}
static inline uint32_t aisDim(double m, uint32_t max) { return aisNA(m) || m < 0 ? 0 : aisClamp(m, 0, max); }

// Classe A, tipo 1
static inline void aisType1(AisBits &a, uint32_t mmsi, double lat, double lon, double sogMs, double cogRad,
                            double hdgRad, double rotRadS, uint8_t navStatus, bool accuracy, uint8_t seconds) {
  a.put(1, 6); a.put(0, 2); a.put(mmsi, 30);
  a.put(navStatus > 15 ? 15 : navStatus, 4);
  a.putSigned(aisRot(rotRadS), 8);
  a.put(aisSog(sogMs), 10); a.put(accuracy, 1);
  a.putSigned(aisLon(lon), 28); a.putSigned(aisLat(lat), 27);
  a.put(aisCog(cogRad), 12); a.put(aisHdg(hdgRad), 9);
  a.put(seconds > 63 ? 60 : seconds, 6);
  a.put(0, 2); a.put(0, 3); a.put(0, 1); a.put(0, 19);
}

// Classe B, tipo 18
static inline void aisType18(AisBits &a, uint32_t mmsi, double lat, double lon, double sogMs, double cogRad,
                             double hdgRad, bool accuracy, uint8_t seconds) {
  a.put(18, 6); a.put(0, 2); a.put(mmsi, 30);
  a.put(0, 8);
  a.put(aisSog(sogMs), 10); a.put(accuracy, 1);
  a.putSigned(aisLon(lon), 28); a.putSigned(aisLat(lat), 27);
  a.put(aisCog(cogRad), 12); a.put(aisHdg(hdgRad), 9);
  a.put(seconds > 63 ? 60 : seconds, 6);
  a.put(0, 2); a.put(1, 1); a.put(0, 1); a.put(0, 1); a.put(0, 1); a.put(0, 1); a.put(0, 1); a.put(0, 1);
  a.put(0, 20);
}

// Classe A, tipo 5 (dati statici e di viaggio). Misure dal punto di riferimento dell'antenna.
static inline void aisType5(AisBits &a, uint32_t mmsi, uint32_t imo, const char *callsign, const char *name,
                            uint8_t shipType, double length, double beam, double refStbd, double refBow,
                            double draughtM, const char *dest) {
  a.put(5, 6); a.put(0, 2); a.put(mmsi, 30);
  a.put(0, 2); a.put(imo, 30);
  a.putText(callsign, 7); a.putText(name, 20);
  a.put(shipType, 8);
  double toStern = aisNA(length) || aisNA(refBow) ? -1 : length - refBow;
  double toPort = aisNA(beam) || aisNA(refStbd) ? -1 : beam - refStbd;
  a.put(aisDim(refBow, 511), 9); a.put(aisDim(toStern, 511), 9);
  a.put(aisDim(toPort, 63), 6); a.put(aisDim(refStbd, 63), 6);
  a.put(1, 4);                   // GPS
  a.put(0, 4); a.put(0, 5); a.put(24, 5); a.put(60, 6);   // ETA non disponibile
  a.put(aisNA(draughtM) ? 0 : aisClamp(draughtM * 10, 0, 255), 8);
  a.putText(dest, 20);
  a.put(0, 1); a.put(0, 1);
}

// Classe B, tipo 24 parte A (nome)
static inline void aisType24A(AisBits &a, uint32_t mmsi, const char *name) {
  a.put(24, 6); a.put(0, 2); a.put(mmsi, 30); a.put(0, 2);
  a.putText(name, 20);
  a.put(0, 8);
}

// Classe B, tipo 24 parte B (tipo di nave, nominativo, misure)
static inline void aisType24B(AisBits &a, uint32_t mmsi, uint8_t shipType, const char *callsign,
                              double length, double beam, double refStbd, double refBow) {
  a.put(24, 6); a.put(0, 2); a.put(mmsi, 30); a.put(1, 2);
  a.put(shipType, 8);
  a.putText("", 7);              // costruttore e modello: non servono
  a.putText(callsign, 7);
  double toStern = aisNA(length) || aisNA(refBow) ? -1 : length - refBow;
  double toPort = aisNA(beam) || aisNA(refStbd) ? -1 : beam - refStbd;
  a.put(aisDim(refBow, 511), 9); a.put(aisDim(toStern, 511), 9);
  a.put(aisDim(toPort, 63), 6); a.put(aisDim(refStbd, 63), 6);
  a.put(0, 6);
}

// Scrive in out le frasi !AIVDM (una, o più frammenti di al massimo 60 caratteri), separate da \r\n.
// seqId (0-9) distingue i messaggi spezzati in più frasi. Ritorna i caratteri scritti, 0 se non ci stanno.
static inline int aisVdm(const AisBits &a, char *out, int cap, uint8_t seqId) {
  const int chars = (a.n + 5) / 6, fill = chars * 6 - a.n;
  const int perFrag = 60, frags = (chars + perFrag - 1) / perFrag;
  int pos = 0;
  for (int f = 0; f < frags; f++) {
    char body[96];
    int p = 0;
    if (frags > 1) p = snprintf(body, sizeof body, "AIVDM,%d,%d,%d,A,", frags, f + 1, seqId % 10);
    else p = snprintf(body, sizeof body, "AIVDM,1,1,,A,");
    for (int i = f * perFrag; i < chars && i < (f + 1) * perFrag; i++) {
      int v = a.get6(i * 6) + 48;
      if (v > 87) v += 8;
      body[p++] = (char)v;
    }
    p += snprintf(body + p, sizeof body - p, ",%d", f == frags - 1 ? fill : 0);
    uint8_t ck = 0;
    for (int i = 0; i < p; i++) ck ^= (uint8_t)body[i];
    if (pos + p + 7 >= cap) return 0;
    pos += snprintf(out + pos, cap - pos, "!%.*s*%02X\r\n", p, body, ck);
  }
  return pos;
}
