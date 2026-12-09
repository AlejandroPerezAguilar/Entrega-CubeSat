#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <Arduino_GFX_Library.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <string.h>
#include <stdio.h>


// CONEXIONES TFT 


#define TFT_CS    25
#define TFT_DC    26
#define TFT_RST   27
#define TFT_MOSI  23
#define TFT_SCK   18

// BOTONES
#define BUTTON_OPEN_PIN  32
#define BUTTON_CLOSE_PIN 33

// ESP-NOW
#define ESPNOW_CHANNEL 1
#define PACKET_MAGIC 0xC3
#define PACKET_TELEMETRY 1
#define PACKET_COMMAND 2

// COLORES RGB565
#define COLOR_BLACK  0x0000
#define COLOR_WHITE  0xFFFF
#define COLOR_GREEN  0x07E0
#define COLOR_RED    0xF800
#define COLOR_BLUE   0x001F
#define COLOR_YELLOW 0xFFE0
#define COLOR_CYAN   0x07FF
#define COLOR_NAVY   0x000F
#define COLOR_GREY   0x8410

static const uint8_t broadcastAddress[6] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

// CONFIGURACION TFT ILI9488

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC,
  TFT_CS,
  TFT_SCK,
  TFT_MOSI,
  GFX_NOT_DEFINED
);

Arduino_GFX *tft = new Arduino_ILI9488_18bit(
  bus,
  TFT_RST,
  1,
  false
);


// ESTRUCTURA DE TELEMETRIA DEBE COINCIDIR CON EL ESP32 DEL CUBESAT

typedef struct __attribute__((packed)) {

  uint8_t magic;
  uint8_t type;
  uint16_t sequence;

  int16_t temperatureCenti;
  uint32_t pressurePa;
  int32_t altitudeCm;

  uint16_t hallRaw;

  int16_t accelX;
  int16_t accelY;
  int16_t accelZ;

  int16_t gyroX;
  int16_t gyroY;
  int16_t gyroZ;

  uint16_t batteryMilliVolts;

  uint8_t servoState;
  uint8_t flags;

} TelemetryPacket;

typedef struct __attribute__((packed)) {

  uint8_t magic;
  uint8_t type;
  uint8_t command;
  uint16_t sequence;

} CommandPacket;

static_assert(
  sizeof(TelemetryPacket) == 32,
  "Tamano TelemetryPacket incorrecto"
);

static_assert(
  sizeof(CommandPacket) == 5,
  "Tamano CommandPacket incorrecto"
);


// VARIABLES


static TelemetryPacket latestPacket = {};

static bool packetAvailable = false;

static uint32_t lastPacketMillis = 0;

static portMUX_TYPE packetMux =
  portMUX_INITIALIZER_UNLOCKED;

static uint16_t commandSequence = 0;

static uint32_t lastButtonMillis = 0;

static uint32_t lastDisplayMillis = 0;

static bool previousOpenState = HIGH;

static bool previousCloseState = HIGH;

static char lastCommandText[28] = "SIN COMANDOS";

static uint16_t lastPrintedSequence = 0xFFFF;

// REFERENCIA INICIAL KY-024

static bool hallReferenceReady = false;

static uint16_t hallReference = 0;


// AGREGAR PEER BROADCAST

static bool addBroadcastPeer() {

  esp_now_peer_info_t peerInfo = {};

  memcpy(
    peerInfo.peer_addr,
    broadcastAddress,
    6
  );

  peerInfo.channel = ESPNOW_CHANNEL;

  peerInfo.encrypt = false;

  peerInfo.ifidx = WIFI_IF_STA;

  esp_err_t result =
    esp_now_add_peer(&peerInfo);

  if (
    result == ESP_OK ||
    result == ESP_ERR_ESPNOW_EXIST
  ) {
    return true;
  }

  Serial.printf(
    "Error agregando peer broadcast: %d\n",
    (int)result
  );

  return false;
}


// CALLBACK RECEPCION ESP-NOW

#if ESP_ARDUINO_VERSION_MAJOR >= 3

static void onEspNowReceive(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len
) {
  (void)info;

#else

static void onEspNowReceive(
  const uint8_t *mac,
  const uint8_t *data,
  int len
) {
  (void)mac;

#endif

  if (len != (int)sizeof(TelemetryPacket)) {
    return;
  }

  TelemetryPacket incoming;

  memcpy(
    &incoming,
    data,
    sizeof(incoming)
  );

  if (
    incoming.magic != PACKET_MAGIC ||
    incoming.type != PACKET_TELEMETRY
  ) {
    return;
  }

  portENTER_CRITICAL(&packetMux);

  latestPacket = incoming;

  packetAvailable = true;

  lastPacketMillis = millis();

  portEXIT_CRITICAL(&packetMux);
}


// DIBUJAR TARJETAS


static void drawCard(
  int16_t x,
  int16_t y,
  int16_t w,
  int16_t h,
  const char *title
) {

  tft->drawRoundRect(
    x, y, w, h, 6, COLOR_GREY
  );

  tft->setTextSize(1);

  tft->setTextColor(COLOR_CYAN);

  tft->setCursor(x + 9, y + 7);

  tft->print(title);
}


// PANTALLA PRINCIPAL


static void drawStaticScreen() {

  tft->fillScreen(COLOR_BLACK);

  tft->fillRect(
    0, 0, 480, 40, COLOR_NAVY
  );

  tft->setTextColor(COLOR_WHITE);

  tft->setTextSize(2);

  tft->setCursor(12, 12);

  tft->print("CUBESAT - ESTACION TERRENA");

  drawCard(8, 48, 224, 56, "TEMPERATURA");

  drawCard(244, 48, 228, 56, "PRESION ATMOSFERICA");

  drawCard(8, 110, 224, 56, "ALTITUD RELATIVA");

  drawCard(244, 110, 228, 56, "VOLTAJE DE ALIMENTACION");

  drawCard(8, 172, 224, 62, "ACELERACION (m/s2)");

  drawCard(244, 172, 228, 62, "GIROSCOPIO (grados/s)");

  drawCard(8, 240, 224, 55, "KY-024 - VARIACION ADC");

  drawCard(244, 240, 228, 55, "ORDEN DEL MECANISMO");

  tft->fillRect(
    8, 301, 464, 17, COLOR_NAVY
  );

  tft->setTextSize(1);

  tft->setTextColor(COLOR_YELLOW);

  tft->setCursor(14, 306);

  tft->print("OPEN: GPIO32 | CLOSE: GPIO33");
}

// MOSTRAR VALORES

static void printValue(
  int16_t x,
  int16_t y,
  int16_t w,
  int16_t h,
  const char *value,
  uint16_t color = COLOR_WHITE,
  uint8_t textSize = 2
) {

  tft->fillRect(
    x, y, w, h, COLOR_BLACK
  );

  tft->setTextColor(color);

  tft->setTextSize(textSize);

  tft->setCursor(x + 2, y + 3);

  tft->print(value);
}


// ACTUALIZAR PANTALLA

static void updateScreen() {

  TelemetryPacket packet;

  bool hasPacket;

  uint32_t receivedAt;

  portENTER_CRITICAL(&packetMux);

  packet = latestPacket;

  hasPacket = packetAvailable;

  receivedAt = lastPacketMillis;

  portEXIT_CRITICAL(&packetMux);

  bool linkOk =
    hasPacket &&
    ((millis() - receivedAt) < 1500UL);

  // CAPTURAR REFERENCIA INICIAL DEL KY-024

  if (hasPacket && !hallReferenceReady) {

    hallReference = packet.hallRaw;

    hallReferenceReady = true;

    Serial.printf(
      "Referencia KY-024: %u ADC\n",
      hallReference
    );
  }

  // ESTADO DEL ENLACE

  tft->fillRect(
    330, 5, 145, 28, COLOR_NAVY
  );

  tft->setTextSize(1);

  tft->setTextColor(
    linkOk ? COLOR_GREEN : COLOR_RED
  );

  tft->setCursor(338, 15);

  tft->print(
    linkOk ? "ENLACE ACTIVO" : "SIN TELEMETRIA"
  );

  if (!hasPacket) {

    printValue(
      18, 76, 204, 25,
      "Esperando...", COLOR_YELLOW
    );

    printValue(
      254, 76, 208, 25,
      "Esperando...", COLOR_YELLOW
    );

    printValue(
      18, 138, 204, 25,
      "--", COLOR_YELLOW
    );

    printValue(
      254, 138, 208, 25,
      "Pendiente", COLOR_YELLOW
    );

    printValue(
      18, 200, 204, 28,
      "--", COLOR_YELLOW, 1
    );

    printValue(
      254, 200, 208, 28,
      "--", COLOR_YELLOW, 1
    );

    printValue(
      18, 267, 204, 22,
      "--", COLOR_YELLOW
    );

    printValue(
      254, 267, 208, 22,
      "Sin orden", COLOR_YELLOW, 1
    );

  } else {

    char value[64];

    // TEMPERATURA Y PRESION

    if (packet.flags & 0x01) {

      snprintf(
        value,
        sizeof(value),
        "%.1f C",
        packet.temperatureCenti / 100.0f
      );

      printValue(
        18, 76, 204, 25, value
      );

      snprintf(
        value,
        sizeof(value),
        "%lu Pa",
        (unsigned long)packet.pressurePa
      );

      printValue(
        254, 76, 208, 25, value
      );

    } else {

      printValue(
        18, 76, 204, 25,
        "BME: ERROR", COLOR_RED
      );

      printValue(
        254, 76, 208, 25,
        "BME: ERROR", COLOR_RED
      );
    }

    // ALTITUD

    if (packet.flags & 0x04) {

      snprintf(
        value,
        sizeof(value),
        "%.1f m",
        packet.altitudeCm / 100.0f
      );

      printValue(
        18, 138, 204, 25, value
      );

    } else {

      printValue(
        18, 138, 204, 25,
        "Calibrando...", COLOR_YELLOW
      );
    }

    // VOLTAJE

    if (packet.flags & 0x08) {

      snprintf(
        value,
        sizeof(value),
        "%.2f V",
        packet.batteryMilliVolts / 1000.0f
      );

      printValue(
        254, 138, 208, 25, value
      );

    } else {

      printValue(
        254, 138, 208, 25,
        "No disponible", COLOR_YELLOW
      );
    }

    // ACELEROMETRO Y GIROSCOPIO

    if (packet.flags & 0x02) {

      float ax =
        packet.accelX * (9.80665f / 16384.0f);

      float ay =
        packet.accelY * (9.80665f / 16384.0f);

      float az =
        packet.accelZ * (9.80665f / 16384.0f);

      float gx =
        packet.gyroX / 131.0f;

      float gy =
        packet.gyroY / 131.0f;

      float gz =
        packet.gyroZ / 131.0f;

      snprintf(
        value,
        sizeof(value),
        "X%.3f Y%.3f Z%.3f",
        ax, ay, az
      );

      printValue(
        18, 200, 204, 28,
        value, COLOR_WHITE, 1
      );

      snprintf(
        value,
        sizeof(value),
        "X%.1f Y%.1f Z%.1f",
        gx, gy, gz
      );

      printValue(
        254, 200, 208, 28,
        value, COLOR_WHITE, 1
      );

    } else {

      printValue(
        18, 200, 204, 28,
        "MPU: ERROR", COLOR_RED, 1
      );

      printValue(
        254, 200, 208, 28,
        "MPU: ERROR", COLOR_RED, 1
      );
    }

    // KY-024: VARIACION RESPECTO A REFERENCIA

    if (hallReferenceReady) {

      int16_t hallDelta =
        (int16_t)packet.hallRaw -
        (int16_t)hallReference;

      snprintf(
        value,
        sizeof(value),
        "%+d ADC",
        (int)hallDelta
      );

      printValue(
        18, 267, 204, 22,
        value, COLOR_GREEN
      );

    } else {

      printValue(
        18, 267, 204, 22,
        "Calibrando...", COLOR_YELLOW, 1
      );
    }

    // ESTADO DEL SERVO

    printValue(
      254, 267, 208, 22,
      packet.servoState
        ? "OPEN / DESPLEGADO"
        : "CLOSE / REPLEGADO",
      packet.servoState
        ? COLOR_GREEN
        : COLOR_CYAN,
      1
    );
  }

  // ESTADO DEL ULTIMO COMANDO

  tft->fillRect(
    8, 301, 464, 17, COLOR_NAVY
  );

  tft->setTextSize(1);

  tft->setTextColor(COLOR_YELLOW);

  tft->setCursor(14, 306);

  tft->print(lastCommandText);
}


// ENVIAR COMANDOS ESP-NOW

static void sendCommand(uint8_t command) {

  CommandPacket packet = {};

  packet.magic = PACKET_MAGIC;

  packet.type = PACKET_COMMAND;

  packet.command = command;

  packet.sequence = commandSequence++;

  esp_err_t result = esp_now_send(
    broadcastAddress,
    (const uint8_t *)&packet,
    sizeof(packet)
  );

  if (result == ESP_OK) {

    strncpy(
      lastCommandText,
      command == 1
        ? "OPEN ENVIADO POR ESP-NOW"
        : "CLOSE ENVIADO POR ESP-NOW",
      sizeof(lastCommandText) - 1
    );

    lastCommandText[
      sizeof(lastCommandText) - 1
    ] = '\0';

    Serial.println(lastCommandText);

  } else {

    strncpy(
      lastCommandText,
      "ERROR AL ENVIAR COMANDO",
      sizeof(lastCommandText) - 1
    );

    lastCommandText[
      sizeof(lastCommandText) - 1
    ] = '\0';

    Serial.printf(
      "Error ESP-NOW: %d\n",
      (int)result
    );
  }

  updateScreen();
}

// LEER BOTONES FISICOS

static void readButtons() {

  bool openState =
    digitalRead(BUTTON_OPEN_PIN);

  bool closeState =
    digitalRead(BUTTON_CLOSE_PIN);

  uint32_t now = millis();

  if ((now - lastButtonMillis) >= 220UL) {

    if (
      openState == LOW &&
      previousOpenState == HIGH &&
      closeState == HIGH
    ) {

      lastButtonMillis = now;

      sendCommand(1);

    }

    else if (
      closeState == LOW &&
      previousCloseState == HIGH &&
      openState == HIGH
    ) {

      lastButtonMillis = now;

      sendCommand(2);
    }
  }

  previousOpenState = openState;

  previousCloseState = closeState;
}

// SETUP

void setup() {

  Serial.begin(115200);

  pinMode(
    BUTTON_OPEN_PIN,
    INPUT_PULLUP
  );

  pinMode(
    BUTTON_CLOSE_PIN,
    INPUT_PULLUP
  );

  Serial.println();

  Serial.println(
    "INICIANDO ESTACION TERRENA CUBESAT"
  );

  if (!tft->begin(20000000)) {

    Serial.println(
      "ERROR: No se pudo iniciar la TFT ILI9488"
    );

    while (true) {
      delay(1000);
    }
  }

  drawStaticScreen();

  updateScreen();

  Serial.println(
    "Pantalla TFT iniciada"
  );

  WiFi.mode(WIFI_STA);

  WiFi.disconnect();

  delay(100);

  esp_err_t channelResult =
    esp_wifi_set_channel(
      ESPNOW_CHANNEL,
      WIFI_SECOND_CHAN_NONE
    );

  if (channelResult != ESP_OK) {

    Serial.printf(
      "Error configurando canal WiFi: %d\n",
      (int)channelResult
    );
  }

  if (esp_now_init() != ESP_OK) {

    Serial.println(
      "ERROR: No se pudo iniciar ESP-NOW"
    );

    tft->fillScreen(COLOR_BLACK);

    tft->setTextColor(COLOR_RED);

    tft->setTextSize(2);

    tft->setCursor(20, 30);

    tft->print("ERROR ESP-NOW");

    while (true) {
      delay(1000);
    }
  }

  if (!addBroadcastPeer()) {

    Serial.println(
      "Advertencia: error agregando peer"
    );
  }

  esp_now_register_recv_cb(
    onEspNowReceive
  );

  Serial.println(
    "ESP-NOW iniciado en canal 1"
  );

  Serial.println(
    "Boton OPEN: GPIO32"
  );

  Serial.println(
    "Boton CLOSE: GPIO33"
  );

  Serial.println(
    "ESTACION TERRENA LISTA - esperando telemetria"
  );
}

// LOOP

void loop() {

  readButtons();

  if (
    (millis() - lastDisplayMillis) >= 250UL
  ) {

    lastDisplayMillis = millis();

    updateScreen();
  }

  // MOSTRAR NUEVOS PAQUETES EN MONITOR SERIE

  TelemetryPacket packet;

  bool hasPacket;

  portENTER_CRITICAL(&packetMux);

  packet = latestPacket;

  hasPacket = packetAvailable;

  portEXIT_CRITICAL(&packetMux);

  if (
    hasPacket &&
    packet.sequence != lastPrintedSequence
  ) {

    lastPrintedSequence = packet.sequence;

    Serial.printf(
      "RX ESP-NOW seq=%u | P=%lu Pa | T=%.2f C | flags=0x%02X\n",
      packet.sequence,
      (unsigned long)packet.pressurePa,
      packet.temperatureCenti / 100.0f,
      packet.flags
    );
  }
}