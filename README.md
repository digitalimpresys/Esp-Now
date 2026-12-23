# Esp-Now

Sorgenti dei trasmettitori e ricevitori ESP-NOW del sistema di navigazione **Navigate**.
Ogni dispositivo ha la sua cartella, che si apre con PlatformIO (`platformio.ini`) o con l'IDE Arduino (lo sketch `.ino`).

Chi non vuole compilare li installa dalla pagina flasher Navigate ([digitalimpresys.github.io/Navigate-Flasher](https://digitalimpresys.github.io/Navigate-Flasher/), repository [Navigate-Flasher](https://github.com/digitalimpresys/Navigate-Flasher)): Chrome o Edge, un cavo USB, un tasto.

## Dispositivi

| Cartella | Cosa fa | Scheda | Immagine per il flasher |
|---|---|---|---|
| `giroscopio-bno08x` | **Giroscopio Esp-Now**: trasmette prua magnetica, beccheggio, rollio (sbandamento) e velocità di accostata | ESP32-WROOM-32 ("ESP32 Dev Module") + BNO08x su I2C (SDA GPIO21, SCL GPIO22) | `giroscopio-espnow.bin` |
| `giroscopio-bno08x` (ambiente `esp32s3`) | lo stesso giroscopio su ESP32-S3-WROOM-1; si carica dalla porta USB nativa ("USB"), non da quella "UART/COM" | ESP32-S3-WROOM-1 + BNO08x su I2C (SDA GPIO8, SCL GPIO9) | `giroscopio-espnow-s3.bin` |
| `ponte-nmea2000` | **Ponte NMEA 2000**: ascolta la rete NMEA 2000 della barca **senza trasmettere nulla** e manda al nodo profondità, velocità sull'acqua, vento, temperature, pressione, batteria e le navi AIS | ESP32-WROOM-32 + transceiver CAN SN65HVD230 (CTX GPIO5, CRX GPIO4), come il simulatore N2K di Navigate Core | `ponte-n2k-espnow.bin` |

Il giroscopio prova da solo gli indirizzi 0x4A (Adafruit) e 0x4B (SparkFun); se non trova il BNO08x scrive sulla seriale cosa risponde sul bus I2C.

## Protocollo

Tutti i dispositivi usano le stesse regole, così i ricevitori (T-Deck Plus, nodi Heltec, ponte per il Raspberry) li sentono senza abbinamenti:

- **Canale WiFi 1**, invio **broadcast** (`FF:FF:FF:FF:FF:FF`), senza cifratura.
- Il contenuto di ogni pacchetto è testo: frasi **NMEA 0183** con checksum, separate da `\r\n`, così si possono passare tali e quali a OpenCPN, Signal K o Navplotter-Linux.

Il giroscopio manda, 10 volte al secondo:

```
$HCHDM,231.4,M*hh                      prua magnetica (gradi)
$IIXDR,A,2.3,D,PITCH,A,-12.1,D,ROLL*hh beccheggio e rollio (gradi)
$TIROT,35.2,A*hh                       accostata (gradi/minuto, + = a dritta)
$PNVIMU,1234,3*hh                      contatore pacchetti, calibrazione 0-3
```

Il ponte NMEA 2000 manda una volta al secondo i valori ricevuti negli ultimi 5 secondi, e le navi AIS appena arrivano dalla rete:

```
$IIDPT,12.3,0.4*hh                       profondità sotto il trasduttore, offset (m)
$IIVHW,,T,,M,5.2,N,9.6,K*hh              velocità sull'acqua
$IIMWV,42.0,R,14.2,N,A*hh                vento apparente (angolo dalla prua, nodi)
$IIMWV,61.0,T,10.1,N,A*hh                vento reale riferito alla prua (dagli strumenti o calcolato)
$IIMWD,301.0,T,,M,10.1,N,5.2,M*hh        direzione del vento reale (serve la prua, PGN 127250)
$IIMTW,17.5,C*hh                         temperatura dell'acqua
$IIXDR,C,21.0,C,AIRTEMP,P,1.0132,B,BARO,U,12.60,V,BATTERY*hh
$PNVN2K,123,45*hh                        contatore, messaggi NMEA 2000 al secondo
!AIVDM,1,1,,A,13cc>0070vPpPp0IwiO4lSht0000,0*54   navi AIS (tipi 1, 18, 5, 24)
```

Se sulla rete c'è la prua (PGN 127250), il ponte la manda anche **come bussola**, 10 volte al secondo, con le stesse frasi del giroscopio (`$HCHDM`, `$IIXDR` beccheggio/rollio dal PGN 127257, `$TIROT` dal 127251, `$PNVIMU` con calibrazione 3): il nodo la usa come il Giroscopio Esp-Now, senza impostazioni. Con un giroscopio acceso sulla stessa barca tenere acceso uno solo dei due, o mettere `BUSSOLA` a `false` nello sketch.

Le navi AIS sull'NMEA 2000 (PGN 129038, 129039, 129794, 129809, 129810) sono già decodificate: il ponte le rimette in frasi `!AIVDM` come le darebbe un ricevitore AIS. Sul nodo il ricevitore è `include/nav_n2k.h` e `include/nav_ais.h` di [Navigate-heltec-node](https://github.com/digitalimpresys/Navigate-heltec-node).

Il ponte è in **solo ascolto** (modo `ListenOnly` della libreria NMEA2000): non chiede un indirizzo, non risponde alle richieste e non manda dati, quindi non disturba strumenti e pilota automatico. Sulla rete della barca le resistenze da 120 Ω ci sono già: non aggiungerne. Ogni 5 secondi scrive sulla seriale (115200) quanti messaggi riceve e i valori letti.

**Simulatore al banco** (`ponte-n2k-sim-espnow.bin`, ambiente PlatformIO `simulatore`, solo nel ramo `firmware`, non nel flasher): lo stesso programma su un ESP32 qualsiasi, **senza modulo CAN**, inventa i dati di una barca in navigazione (fondale, velocità, vento, temperature, pressione, batteria, prua come bussola) e li manda al nodo come il ponte. Dal monitor seriale `ais <lat> <lon>` aggiunge due navi AIS finte attorno a quel punto (una in rotta di collisione), `ais off` le toglie; il punto resta in memoria.

Lato ricevitore la frase `$PNVIMU` resta con questo nome anche dopo il passaggio da NavPlotter a Navigate: cambiarla romperebbe la compatibilità con i firmware già installati. Il ricevitore sta in `include/nav_imu.h` del firmware T-Deck Plus e del nodo Heltec (repository [Navigate-lilygo-tdeck-plus](https://github.com/digitalimpresys/Navigate-lilygo-tdeck-plus)); sulla pagina bussola compare come "Giroscopio Esp-Now · Cal x/3".

## Compilazione

Il workflow **Firmware ESP-NOW** compila tutto a ogni modifica e mette le immagini uniche (da scrivere all'indirizzo 0) tra gli artifact della corsa e nel ramo `firmware`. In locale:

```
pio run -d giroscopio-bno08x
```
