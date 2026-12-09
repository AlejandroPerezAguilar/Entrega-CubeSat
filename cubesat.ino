#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define UART_PIC_RX 16
#define UART_PIC_TX 17

#define ESPNOW_CHANNEL 1

#define BATTERY_MONITOR_PIN 34
#define BATTERY_DIVIDER_RATIO 2.0f
#define BATTERY_DIVIDER_INSTALLED 1

#define PACKET_MAGIC 0xC3
#define PACKET_TELEMETRY 1
#define PACKET_COMMAND 2

static const uint8_t broadcastAddress[6] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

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

typedef struct {
  uint16_t t1;
  int16_t t2;
  int16_t t3;

  uint16_t p1;
  int16_t p2;
  int16_t p3;
  int16_t p4;
  int16_t p5;
  int16_t p6;
  int16_t p7;
  int16_t p8;
  int16_t p9;

} BMECalibration;


static BMECalibration bmeCal;

static bool calibrationReady = false;

static char picLine[180];
static size_t picLineIndex = 0;

static uint16_t telemetrySequence = 0;
static uint16_t commandSequence = 0;

static uint32_t lastCalibrationRequest = 0;

static volatile uint8_t pendingCommand = 0;

static uint8_t servoState = 0;

static uint32_t referencePressureSum = 0;
static uint8_t referenceSamples = 0;

static float pressureReference = 0.0f;

static bool altitudeReferenceReady = false;

// LECTURA DE VOLTAJE

static uint16_t readBatteryMilliVolts() {

  uint32_t sum = 0;

  for (uint8_t i = 0; i < 16; i++) {

    sum += analogReadMilliVolts(BATTERY_MONITOR_PIN);

    delayMicroseconds(150);
  }

  float pinMilliVolts = (float)sum / 16.0f;

  return (uint16_t)(
    pinMilliVolts * BATTERY_DIVIDER_RATIO + 0.5f
  );
}

// CONFIGURAR DISPOSITIVO ESP-NOW

static void addBroadcastPeer() {

  esp_now_peer_info_t peerInfo = {};

  memcpy(peerInfo.peer_addr, broadcastAddress, 6);

  peerInfo.channel = ESPNOW_CHANNEL;

  peerInfo.encrypt = false;

  peerInfo.ifidx = WIFI_IF_STA;

  esp_err_t result = esp_now_add_peer(&peerInfo);

  if (result != ESP_OK &&
      result != ESP_ERR_ESPNOW_EXIST) {

    Serial.printf(
      "Error agregando peer: %d\n",
      (int)result
    );
  }
}

// RECIBIR COMANDOS ESP-NOW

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

  if (len != (int)sizeof(CommandPacket)) return;

  CommandPacket command;

  memcpy(&command, data, sizeof(command));

  if (
    command.magic == PACKET_MAGIC &&
    command.type == PACKET_COMMAND &&
    (command.command == 1 || command.command == 2)
  ) {

    pendingCommand = command.command;
  }
}

// RECIBIR CALIBRACION DEL BME280

static bool parseCalibration(char *line) {

  long values[12];

  char *token = strtok(line + 4, ",");

  for (uint8_t i = 0; i < 12; i++) {

    if (token == nullptr) return false;

    values[i] = strtol(token, nullptr, 10);

    token = strtok(nullptr, ",");
  }

  bmeCal.t1 = (uint16_t)values[0];
  bmeCal.t2 = (int16_t)values[1];
  bmeCal.t3 = (int16_t)values[2];

  bmeCal.p1 = (uint16_t)values[3];
  bmeCal.p2 = (int16_t)values[4];
  bmeCal.p3 = (int16_t)values[5];
  bmeCal.p4 = (int16_t)values[6];
  bmeCal.p5 = (int16_t)values[7];
  bmeCal.p6 = (int16_t)values[8];
  bmeCal.p7 = (int16_t)values[9];
  bmeCal.p8 = (int16_t)values[10];
  bmeCal.p9 = (int16_t)values[11];

  calibrationReady =
    (bmeCal.t1 != 0 && bmeCal.p1 != 0);

  Serial.println(
    calibrationReady
    ? "Calibracion BME280 recibida"
    : "Calibracion BME280 invalida"
  );

  return calibrationReady;
}

// COMPENSACION DE TEMPERATURA

static float compensateTemperature(
  uint32_t adcT,
  int32_t &tFine
) {

  float var1 =
    (((float)adcT / 16384.0f) -
    ((float)bmeCal.t1 / 1024.0f)) *
    (float)bmeCal.t2;

  float delta =
    ((float)adcT / 131072.0f) -
    ((float)bmeCal.t1 / 8192.0f);

  float var2 =
    (delta * delta) * (float)bmeCal.t3;

  float fine = var1 + var2;

  tFine = (int32_t)fine;

  return fine / 5120.0f;
}

// COMPENSACION DE PRESION

static float compensatePressure(
  uint32_t adcP,
  int32_t tFine
) {

  float var1 = ((float)tFine / 2.0f) - 64000.0f;

  float var2 =
    var1 * var1 * (float)bmeCal.p6 / 32768.0f;

  var2 += var1 * (float)bmeCal.p5 * 2.0f;

  var2 =
    (var2 / 4.0f) +
    ((float)bmeCal.p4 * 65536.0f);

  var1 =
    (
      ((float)bmeCal.p3 * var1 * var1 / 524288.0f) +
      ((float)bmeCal.p2 * var1)
    ) / 524288.0f;

  var1 =
    (1.0f + var1 / 32768.0f) *
    (float)bmeCal.p1;

  if (var1 == 0.0f) return 0.0f;

  float pressure = 1048576.0f - (float)adcP;

  pressure =
    (pressure - (var2 / 4096.0f)) *
    6250.0f / var1;

  var1 =
    (float)bmeCal.p9 *
    pressure * pressure / 2147483648.0f;

  var2 =
    pressure * (float)bmeCal.p8 / 32768.0f;

  pressure +=
    (var1 + var2 + (float)bmeCal.p7) / 16.0f;

  return pressure;
}

// CALCULAR PRESION DE REFERENCIA


static void updateAltitudeReference(
  uint32_t pressurePa
) {

  if (
    altitudeReferenceReady ||
    pressurePa < 30000UL ||
    pressurePa > 120000UL
  ) return;

  referencePressureSum += pressurePa;

  referenceSamples++;

  if (referenceSamples >= 8) {

    pressureReference =
      (float)referencePressureSum / 8.0f;

    altitudeReferenceReady = true;

    Serial.printf(
      "Presion de referencia: %.1f Pa\n",
      pressureReference
    );
  }
}

// LEER BATERIA

static uint16_t readBattery() {

#if BATTERY_DIVIDER_INSTALLED

  return readBatteryMilliVolts();

#else

  return 0;

#endif

}

// ENVIAR TELEMETRIA

static void sendTelemetry(
  uint32_t rawP,
  uint32_t rawT,
  uint16_t hall,
  int16_t ax,
  int16_t ay,
  int16_t az,
  int16_t gx,
  int16_t gy,
  int16_t gz,
  bool bmeOk,
  bool mpuOk
) {

  TelemetryPacket packet = {};

  packet.magic = PACKET_MAGIC;

  packet.type = PACKET_TELEMETRY;

  packet.sequence = telemetrySequence++;

  packet.hallRaw = hall;

  packet.accelX = ax;
  packet.accelY = ay;
  packet.accelZ = az;

  packet.gyroX = gx;
  packet.gyroY = gy;
  packet.gyroZ = gz;

  packet.batteryMilliVolts = readBattery();

  packet.servoState = servoState;


  // Compensacion BME280

  if (
    bmeOk &&
    calibrationReady &&
    rawP > 0 &&
    rawT > 0
  ) {

    int32_t tFine = 0;

    float temperature =
      compensateTemperature(rawT, tFine);

    float pressure =
      compensatePressure(rawP, tFine);

    if (
      pressure >= 30000.0f &&
      pressure <= 120000.0f &&
      isfinite(temperature)
    ) {

      packet.temperatureCenti =
        (int16_t)(
          temperature * 100.0f +
          (temperature >= 0 ? 0.5f : -0.5f)
        );

      packet.pressurePa =
        (uint32_t)(pressure + 0.5f);

      packet.flags |= 0x01;

      updateAltitudeReference(packet.pressurePa);

      if (altitudeReferenceReady) {

        float altitude =
          44330.0f *
          (
            1.0f -
            powf(
              (float)packet.pressurePa / pressureReference,
              0.19029495f
            )
          );

        packet.altitudeCm =
          (int32_t)(altitude * 100.0f);

        packet.flags |= 0x04;
      }
    }
  }

  if (mpuOk) {

    packet.flags |= 0x02;
  }

#if BATTERY_DIVIDER_INSTALLED

  packet.flags |= 0x08;

#endif

  esp_err_t result = esp_now_send(
    broadcastAddress,
    (const uint8_t *)&packet,
    sizeof(packet)
  );

  if (result != ESP_OK) {

    Serial.printf(
      "Error ESP-NOW: %d\n",
      (int)result
    );
  }
}

// PROCESAR DATOS DEL PIC

static void processPicLine(char *line) {

  if (strncmp(line, "CAL=", 4) == 0) {

    parseCalibration(line);

    return;
  }

  if (strncmp(line, "RAW=", 4) == 0) {

    unsigned long rawP = 0;
    unsigned long rawT = 0;

    unsigned int hall = 0;
    unsigned int bmeOk = 0;
    unsigned int mpuOk = 0;

    int ax = 0;
    int ay = 0;
    int az = 0;

    int gx = 0;
    int gy = 0;
    int gz = 0;

    int fields = sscanf(
      line + 4,
      "%lu,%lu,%u,%d,%d,%d,%d,%d,%d,%u,%u",
      &rawP,
      &rawT,
      &hall,
      &ax,
      &ay,
      &az,
      &gx,
      &gy,
      &gz,
      &bmeOk,
      &mpuOk
    );

    if (fields == 11) {

      sendTelemetry(
        (uint32_t)rawP,
        (uint32_t)rawT,
        (uint16_t)hall,
        (int16_t)ax,
        (int16_t)ay,
        (int16_t)az,
        (int16_t)gx,
        (int16_t)gy,
        (int16_t)gz,
        (bmeOk != 0),
        (mpuOk != 0)
      );

    } else {

      Serial.println(
        "Trama RAW incompleta del PIC"
      );
    }
  }

  else if (strncmp(line, "ERR=", 4) == 0) {

    Serial.println(line);
  }
}

// LEER UART DEL PIC

static void readPicUart() {

  while (Serial2.available()) {

    char c = (char)Serial2.read();

    if (c == '\r') continue;

    if (c == '\n') {

      picLine[picLineIndex] = '\0';

      if (picLineIndex > 0) {

        processPicLine(picLine);
      }

      picLineIndex = 0;
    }

    else if (picLineIndex < sizeof(picLine) - 1) {

      picLine[picLineIndex++] = c;
    }

    else {

      picLineIndex = 0;
    }
  }
}

// PROCESAR COMANDOS OPEN Y CLOSE

static void processPendingCommand() {

  uint8_t command = pendingCommand;

  if (command == 0) return;

  pendingCommand = 0;

  if (command == 1) {

    Serial2.print("OPEN\n");

    servoState = 1;

    Serial.println(
      "Comando OPEN enviado al PIC"
    );
  }

  else if (command == 2) {

    Serial2.print("CLOSE\n");

    servoState = 0;

    Serial.println(
      "Comando CLOSE enviado al PIC"
    );
  }
}

// CONFIGURACION INICIAL

void setup() {

  Serial.begin(115200);

  Serial2.begin(
    9600,
    SERIAL_8N1,
    UART_PIC_RX,
    UART_PIC_TX
  );

  analogReadResolution(12);

  analogSetPinAttenuation(
    BATTERY_MONITOR_PIN,
    ADC_11db
  );

  WiFi.mode(WIFI_STA);

  WiFi.disconnect();

  esp_wifi_set_channel(
    ESPNOW_CHANNEL,
    WIFI_SECOND_CHAN_NONE
  );

  if (esp_now_init() != ESP_OK) {

    Serial.println(
      "Error inicializando ESP-NOW"
    );

    while (true) {

      delay(1000);
    }
  }

  addBroadcastPeer();

  esp_now_register_recv_cb(
    onEspNowReceive
  );

  Serial.println();
  Serial.println("==============================");
  Serial.println("ESP32 CUBESAT LISTO");
  Serial.println("==============================");

  Serial.println(
    "UART PIC: RX GPIO16, TX GPIO17"
  );

  Serial.println(
    "Velocidad UART: 115200 baudios"
  );

  Serial.println(
    "Comunicacion ESP-NOW: canal 1"
  );

  Serial.println(
    "Esperando CAL y RAW del PIC..."
  );

#if BATTERY_DIVIDER_INSTALLED

  Serial.println(
    "Medicion de voltaje habilitada"
  );

#else

  Serial.println(
    "Medicion de voltaje pendiente de divisor"
  );

#endif
}

// BUCLE PRINCIPAL

void loop() {

  readPicUart();

  processPendingCommand();

  if (
    !calibrationReady &&
    (millis() - lastCalibrationRequest) >= 1000UL
  ) {

    Serial2.print("CAL?\n");

    lastCalibrationRequest = millis();
  }
}