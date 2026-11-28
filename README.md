# Esp-Now

Sorgenti dei trasmettitori e ricevitori ESP-NOW del sistema di navigazione **Navigate**.
Ogni dispositivo ha la sua cartella, che si apre con PlatformIO (`platformio.ini`) o con l'IDE Arduino (lo sketch `.ino`).

Chi non vuole compilare li installa dalla pagina flasher Navigate ([digitalimpresys.github.io/Navigate-Flasher](https://digitalimpresys.github.io/Navigate-Flasher/), repository [Navigate-Flasher](https://github.com/digitalimpresys/Navigate-Flasher)): Chrome o Edge, un cavo USB, un tasto.

## Dispositivi

| Cartella | Cosa fa | Scheda | Immagine per il flasher |
|---|---|---|---|
| `giroscopio-bno08x` | **Giroscopio Esp-Now**: trasmette prua magnetica, beccheggio, rollio (sbandamento) e velocità di accostata | ESP32-WROOM-32 ("ESP32 Dev Module") + BNO08x su I2C (SDA GPIO21, SCL GPIO22) | `giroscopio-espnow.bin` |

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

Lato ricevitore la frase `$PNVIMU` resta con questo nome anche dopo il passaggio da NavPlotter a Navigate: cambiarla romperebbe la compatibilità con i firmware già installati. Il ricevitore sta in `include/nav_imu.h` del firmware T-Deck Plus e del nodo Heltec (repository [Navigate-lilygo-tdeck-plus](https://github.com/digitalimpresys/Navigate-lilygo-tdeck-plus)); sulla pagina bussola compare come "Giroscopio Esp-Now · Cal x/3".

## Compilazione

Il workflow **Firmware ESP-NOW** compila tutto a ogni modifica e mette le immagini uniche (da scrivere all'indirizzo 0) tra gli artifact della corsa e nel ramo `firmware`. In locale:

```
pio run -d giroscopio-bno08x
```
