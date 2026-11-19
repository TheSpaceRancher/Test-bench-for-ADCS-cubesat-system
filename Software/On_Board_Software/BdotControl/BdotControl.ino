#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>

constexpr int PIN_SPI_SCK  = 18;
constexpr int PIN_SPI_MISO = 19;
constexpr int PIN_SPI_MOSI = 23;
constexpr int PIN_RM_CS    = 5;

constexpr uint32_t SPI_FREQ = 1000000;

// Calibracion fisica: el eje logico X usa el cableado anterior de Y,
// y el eje logico Y usa el cableado anterior de X.
constexpr int PIN_X_EN = 25;
constexpr int PIN_X_IN1 = 26;
constexpr int PIN_X_IN2 = 27;

constexpr int PIN_Y_EN = 33;
constexpr int PIN_Y_IN1 = 32;
constexpr int PIN_Y_IN2 = 13;

constexpr uint16_t CYCLE_COUNT = 200;
constexpr float LSB_PER_UT = 75.0f * CYCLE_COUNT / 200.0f;

constexpr uint32_t TS_MS = 100;
constexpr uint32_t SETTLE_MS = 10;
constexpr uint32_t PWM_FREQ = 2000;
constexpr uint8_t PWM_BITS = 8;
constexpr uint32_t PWM_MAX = (1u << PWM_BITS) - 1u;

constexpr float K_GAIN = 0.10f;
constexpr float LPF_ALPHA = 0.5f;
constexpr float DEADBAND_UT_S = 0.5f;
constexpr bool BANG_BANG = false;

// La polaridad fisica del magnetotorque X quedo invertida durante la calibracion.
constexpr float COIL_SIGN_X = -1.0f;
constexpr float COIL_SIGN_Y = +1.0f;
constexpr float MAGNETOMETER_SIGN_X = -1.0f;

// Parametros de magcal en uT y en ejes del RM3100. Sustituir estos valores
// por los obtenidos al ajustar una esfera/elipsoide con mediciones reales.
// El offset corrige hard iron y la matriz corrige soft iron y desalineacion.
float magCalOffsetUt[3] = {0.0f, 0.0f, 0.0f};
float magCalMatrix[3][3] = {
  {1.0f, 0.0f, 0.0f},
  {0.0f, 1.0f, 0.0f},
  {0.0f, 0.0f, 1.0f}
};
constexpr uint16_t MAG_CAL_MIN_SAMPLES = 300;
constexpr uint32_t MAG_CAL_PROMPT_INTERVAL_MS = 5000;
constexpr char MAG_CAL_NVS_NAMESPACE[] = "magcal";
constexpr uint32_t MAG_CAL_NVS_VERSION = 1;

constexpr float COIL_VOLTAGE = 11.2f;
constexpr float L298N_MAX_CURRENT_A = 2.0f;
constexpr float COIL_RESISTANCE_OHM = 0.435903f;
constexpr uint8_t ESPNOW_WIFI_CHANNEL = 6;
constexpr uint8_t ESPNOW_BROADCAST_ADDRESS[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

float maximumSafeDuty = 0.0f;
float coilCurrentOn = 0.0f;
bool magneticCalibrationActive = false;
bool resetBdotAfterCalibration = false;
uint32_t magneticCalibrationSamples = 0;
uint32_t nextCalibrationPrompt = 0;
float calibrationMinimum[3] = {0.0f, 0.0f, 0.0f};
float calibrationMaximum[3] = {0.0f, 0.0f, 0.0f};
char serialCommand[32] = {};
uint8_t serialCommandLength = 0;
Preferences magCalPreferences;

struct TelemetryPacket {
  uint32_t sequence;
  uint32_t timeMs;
  float field[3];
  float fieldDerivative[3];
  float currentAverage[2];
  float duty[2];
};

constexpr uint8_t REG_POLL = 0x00;
constexpr uint8_t REG_CCX = 0x04;
constexpr uint8_t REG_MX2 = 0x24;
constexpr uint8_t REG_STATUS = 0x34;
constexpr uint8_t REG_REVID = 0x36;

uint8_t rmReadRegister(uint8_t reg) {
  SPI.beginTransaction(SPISettings(SPI_FREQ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_RM_CS, LOW);
  SPI.transfer(reg | 0x80);
  uint8_t value = SPI.transfer(0x00);
  digitalWrite(PIN_RM_CS, HIGH);
  SPI.endTransaction();
  return value;
}

void rmReadRegisters(uint8_t reg, uint8_t *data, size_t length) {
  SPI.beginTransaction(SPISettings(SPI_FREQ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_RM_CS, LOW);
  SPI.transfer(reg | 0x80);
  for (size_t i = 0; i < length; ++i) {
    data[i] = SPI.transfer(0x00);
  }
  digitalWrite(PIN_RM_CS, HIGH);
  SPI.endTransaction();
}

void rmWriteRegister(uint8_t reg, uint8_t value) {
  SPI.beginTransaction(SPISettings(SPI_FREQ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_RM_CS, LOW);
  SPI.transfer(reg & 0x7F);
  SPI.transfer(value);
  digitalWrite(PIN_RM_CS, HIGH);
  SPI.endTransaction();
}

void rmWriteRegisters(uint8_t reg, const uint8_t *data, size_t length) {
  SPI.beginTransaction(SPISettings(SPI_FREQ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_RM_CS, LOW);
  SPI.transfer(reg & 0x7F);
  for (size_t i = 0; i < length; ++i) {
    SPI.transfer(data[i]);
  }
  digitalWrite(PIN_RM_CS, HIGH);
  SPI.endTransaction();
}

bool rmInit() {
  const uint8_t rev = rmReadRegister(REG_REVID);
  Serial.printf("RM3100 REVID = 0x%02X\n", rev);
  if (rev != 0x22) {
    return false;
  }

  const uint8_t cc[] = {
    static_cast<uint8_t>(CYCLE_COUNT >> 8), static_cast<uint8_t>(CYCLE_COUNT),
    static_cast<uint8_t>(CYCLE_COUNT >> 8), static_cast<uint8_t>(CYCLE_COUNT),
    static_cast<uint8_t>(CYCLE_COUNT >> 8), static_cast<uint8_t>(CYCLE_COUNT)
  };
  rmWriteRegisters(REG_CCX, cc, sizeof(cc));
  return true;
}

int32_t decode24(const uint8_t *data) {
  int32_t value = (static_cast<int32_t>(data[0]) << 16) |
                  (static_cast<int32_t>(data[1]) << 8) |
                  static_cast<int32_t>(data[2]);
  if (value & 0x00800000) {
    value |= 0xFF000000;
  }
  return value;
}

bool rmRead(float &bx, float &by, float &bz) {
  rmWriteRegister(REG_POLL, 0x70);

  const uint32_t start = millis();
  while ((rmReadRegister(REG_STATUS) & 0x80) == 0) {
    if (millis() - start > 50) {
      return false;
    }
    delayMicroseconds(200);
  }

  uint8_t raw[9];
  rmReadRegisters(REG_MX2, raw, sizeof(raw));

  bx = decode24(&raw[0]) / LSB_PER_UT;
  by = decode24(&raw[3]) / LSB_PER_UT;
  bz = decode24(&raw[6]) / LSB_PER_UT;
  return true;
}

void applyMagCalibration(float &bx, float &by, float &bz) {
  const float raw[3] = {bx, by, bz};
  float calibrated[3] = {0.0f, 0.0f, 0.0f};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      calibrated[row] += magCalMatrix[row][column] *
                         (raw[column] - magCalOffsetUt[column]);
    }
  }
  bx = calibrated[0];
  by = calibrated[1];
  bz = calibrated[2];
}

bool loadMagCalibration() {
  if (!magCalPreferences.begin(MAG_CAL_NVS_NAMESPACE, false)) {
    Serial.println("ADVERTENCIA: no se pudo abrir la calibracion en flash.");
    return false;
  }

  if (magCalPreferences.getUInt("version", 0) != MAG_CAL_NVS_VERSION) {
    magCalPreferences.end();
    Serial.println("No hay una calibracion guardada; se usara calibracion identidad.");
    return false;
  }

  const size_t offsetBytes = sizeof(magCalOffsetUt);
  const size_t matrixBytes = sizeof(magCalMatrix);
  const size_t offsetRead = magCalPreferences.getBytes(
    "offset", magCalOffsetUt, offsetBytes);
  const size_t matrixRead = magCalPreferences.getBytes(
    "matrix", magCalMatrix, matrixBytes);
  magCalPreferences.end();

  if (offsetRead != offsetBytes || matrixRead != matrixBytes) {
    Serial.println("ADVERTENCIA: calibracion en flash incompleta; se usara identidad.");
    for (int axis = 0; axis < 3; ++axis) {
      magCalOffsetUt[axis] = 0.0f;
      for (int column = 0; column < 3; ++column) {
        magCalMatrix[axis][column] = (axis == column) ? 1.0f : 0.0f;
      }
    }
    return false;
  }

  Serial.println("Calibracion magnetica cargada desde flash.");
  Serial.printf("OFFSET uT: X=%.3f Y=%.3f Z=%.3f\n",
                magCalOffsetUt[0], magCalOffsetUt[1], magCalOffsetUt[2]);
  Serial.printf("ESCALA: X=%.6f Y=%.6f Z=%.6f\n",
                magCalMatrix[0][0], magCalMatrix[1][1],
                magCalMatrix[2][2]);
  return true;
}

bool saveMagCalibration() {
  if (!magCalPreferences.begin(MAG_CAL_NVS_NAMESPACE, false)) {
    Serial.println("ERROR: no se pudo abrir la flash para guardar la calibracion.");
    return false;
  }

  const bool versionSaved =
    magCalPreferences.putUInt("version", MAG_CAL_NVS_VERSION) == sizeof(uint32_t);
  const bool offsetSaved =
    magCalPreferences.putBytes("offset", magCalOffsetUt,
                                sizeof(magCalOffsetUt)) == sizeof(magCalOffsetUt);
  const bool matrixSaved =
    magCalPreferences.putBytes("matrix", magCalMatrix,
                                sizeof(magCalMatrix)) == sizeof(magCalMatrix);
  magCalPreferences.end();

  if (!versionSaved || !offsetSaved || !matrixSaved) {
    Serial.println("ERROR: no se pudo guardar completamente la calibracion en flash.");
    return false;
  }
  Serial.println("Calibracion guardada en flash.");
  return true;
}

void resetMagCalibrationCollection() {
  magneticCalibrationSamples = 0;
  for (int axis = 0; axis < 3; ++axis) {
    calibrationMinimum[axis] = 0.0f;
    calibrationMaximum[axis] = 0.0f;
  }
}

void startMagCalibration() {
  resetMagCalibrationCollection();
  magneticCalibrationActive = true;
  nextCalibrationPrompt = millis();
  coilsOff();
  Serial.println();
  Serial.println("CALIBRACION MAGNETICA INICIADA.");
  Serial.println("Las bobinas estan apagadas. Gire lentamente el CubeSat en");
  Serial.println("muchas orientaciones, cubriendo todos los ejes y angulos.");
  Serial.println("Mantenga alejados metales, cables de corriente y herramientas.");
  Serial.println("Escriba FIN cuando haya realizado suficientes orientaciones.");
  Serial.println("Se necesitan al menos 300 muestras; el muestreo es automatico.");
}

void finishMagCalibration() {
  if (magneticCalibrationSamples < MAG_CAL_MIN_SAMPLES) {
    Serial.printf("ERROR: solo se obtuvieron %lu muestras; se requieren al menos %u.\n",
                  static_cast<unsigned long>(magneticCalibrationSamples),
                  MAG_CAL_MIN_SAMPLES);
    Serial.println("La calibracion anterior permanece activa.");
    return;
  }

  for (int axis = 0; axis < 3; ++axis) {
    const float span = calibrationMaximum[axis] - calibrationMinimum[axis];
    if (span <= 0.0f) {
      Serial.println("ERROR: rango invalido en una de las mediciones.");
      return;
    }
    magCalOffsetUt[axis] = (calibrationMaximum[axis] +
                            calibrationMinimum[axis]) * 0.5f;
  }

  const float averageRadius =
    ((calibrationMaximum[0] - calibrationMinimum[0]) +
     (calibrationMaximum[1] - calibrationMinimum[1]) +
     (calibrationMaximum[2] - calibrationMinimum[2])) / 6.0f;
  for (int axis = 0; axis < 3; ++axis) {
    const float radius = (calibrationMaximum[axis] -
                          calibrationMinimum[axis]) * 0.5f;
    for (int column = 0; column < 3; ++column) {
      magCalMatrix[axis][column] = (axis == column)
        ? averageRadius / radius
        : 0.0f;
    }
  }

  if (!saveMagCalibration()) {
    Serial.println("ADVERTENCIA: se reanudara B-dot con calibracion en RAM.");
  }
  magneticCalibrationActive = false;
  resetBdotAfterCalibration = true;
  Serial.printf("CALIBRACION TERMINADA con %lu muestras.\n",
                static_cast<unsigned long>(magneticCalibrationSamples));
  Serial.printf("OFFSET uT: X=%.3f Y=%.3f Z=%.3f\n",
                magCalOffsetUt[0], magCalOffsetUt[1], magCalOffsetUt[2]);
  Serial.printf("ESCALA: X=%.6f Y=%.6f Z=%.6f\n",
                magCalMatrix[0][0], magCalMatrix[1][1],
                magCalMatrix[2][2]);
  Serial.println("La calibracion queda activa en RAM y se reanuda el modo B-dot.");
}

void handleSerialCommand(const char *command) {
  if (strcmp(command, "CALIBRAR") == 0 || strcmp(command, "CAL") == 0) {
    if (magneticCalibrationActive) {
      Serial.println("La calibracion ya esta activa. Escriba FIN para terminar.");
    } else {
      startMagCalibration();
    }
  } else if (strcmp(command, "FIN") == 0 || strcmp(command, "STOP") == 0) {
    if (magneticCalibrationActive) {
      finishMagCalibration();
    } else {
      Serial.println("No hay una calibracion activa.");
    }
  } else if (strcmp(command, "AYUDA") == 0 || strcmp(command, "HELP") == 0) {
    Serial.println("Comandos: CALIBRAR (inicia), FIN (termina), AYUDA");
  } else if (command[0] != '\0') {
    Serial.println("Comando no reconocido. Escriba AYUDA.");
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\r' || character == '\n') {
      serialCommand[serialCommandLength] = '\0';
      handleSerialCommand(serialCommand);
      serialCommandLength = 0;
    } else if (serialCommandLength < sizeof(serialCommand) - 1) {
      if (character >= 'a' && character <= 'z') {
        serialCommand[serialCommandLength++] = character - ('a' - 'A');
      } else if (character != ' ') {
        serialCommand[serialCommandLength++] = character;
      }
    }
  }
}

bool collectMagCalibrationSample() {
  float field[3];
  if (!rmRead(field[0], field[1], field[2])) {
    Serial.println("ERROR: fallo de lectura durante la calibracion.");
    return false;
  }

  if (magneticCalibrationSamples == 0) {
    for (int axis = 0; axis < 3; ++axis) {
      calibrationMinimum[axis] = field[axis];
      calibrationMaximum[axis] = field[axis];
    }
  } else {
    for (int axis = 0; axis < 3; ++axis) {
      calibrationMinimum[axis] = min(calibrationMinimum[axis], field[axis]);
      calibrationMaximum[axis] = max(calibrationMaximum[axis], field[axis]);
    }
  }
  ++magneticCalibrationSamples;
  return true;
}

void driveCoil(int pinEn, int pinA, int pinB, float command) {
  command = constrain(command, -maximumSafeDuty, maximumSafeDuty);
  if (command > 0.0f) {
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
  } else if (command < 0.0f) {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
  } else {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
  }
  ledcWrite(pinEn, static_cast<uint32_t>(fabsf(command) * PWM_MAX));
}

void coilsOff() {
  driveCoil(PIN_X_EN, PIN_X_IN1, PIN_X_IN2, 0.0f);
  driveCoil(PIN_Y_EN, PIN_Y_IN1, PIN_Y_IN2, 0.0f);
}

float shape(float bdot, float sign) {
  if (fabsf(bdot) < DEADBAND_UT_S) {
    return 0.0f;
  }
  const float command = BANG_BANG
    ? ((bdot > 0.0f) ? -1.0f : 1.0f)
    : (-K_GAIN * bdot);
  return sign * constrain(command, -1.0f, 1.0f);
}

float estimateCurrentAverage(float duty) {
  return min(duty * coilCurrentOn, L298N_MAX_CURRENT_A);
}

float estimateSignedCurrent(float command, uint32_t pwm) {
  const float duty = static_cast<float>(pwm) / PWM_MAX;
  const float sign = (command < 0.0f) ? -1.0f : 1.0f;
  return constrain(sign * duty * coilCurrentOn,
                   -L298N_MAX_CURRENT_A, L298N_MAX_CURRENT_A);
}

bool initEspNow() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    return false;
  }
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, ESPNOW_BROADCAST_ADDRESS, 6);
  peerInfo.channel = ESPNOW_WIFI_CHANNEL;
  peerInfo.encrypt = false;
  return esp_now_add_peer(&peerInfo) == ESP_OK;
}

void sendTelemetry(const TelemetryPacket &packet) {
  const esp_err_t result = esp_now_send(
    ESPNOW_BROADCAST_ADDRESS,
    reinterpret_cast<const uint8_t *>(&packet),
    sizeof(packet));
  if (result != ESP_OK) {
    Serial.printf("ERROR: envio ESP-NOW fallo, codigo=%d\n", result);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_RM_CS, OUTPUT);
  digitalWrite(PIN_RM_CS, HIGH);
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_RM_CS);

  const int outputs[] = {
    PIN_X_EN, PIN_X_IN1, PIN_X_IN2,
    PIN_Y_EN, PIN_Y_IN1, PIN_Y_IN2
  };
  for (int pin : outputs) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  ledcAttach(PIN_X_EN, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_Y_EN, PWM_FREQ, PWM_BITS);
  coilsOff();

  if (!initEspNow()) {
    Serial.println("ERROR: no se pudo iniciar ESP-NOW.");
    while (true) {
      delay(1000);
    }
  }

  if (!rmInit()) {
    Serial.println("ERROR: RM3100 no responde por SPI. Revise CS, SCK, MISO, MOSI, 3V3 y GND.");
    while (true) {
      delay(1000);
    }
  }

  loadMagCalibration();

  coilCurrentOn = COIL_VOLTAGE / COIL_RESISTANCE_OHM;
  maximumSafeDuty = constrain(
    (L298N_MAX_CURRENT_A * COIL_RESISTANCE_OHM) / COIL_VOLTAGE,
    0.0f, 1.0f);

  Serial.println("DATOS: Bx_uT=campo_X,By_uT=campo_Y,Bz_uT=campo_Z");
  Serial.println("B-dot activo. Escriba CALIBRAR para iniciar magcal.");
}

void loop() {
  static uint32_t nextT = millis();
  static float previousB[3] = {0.0f, 0.0f, 0.0f};
  static float filteredBdot[3] = {0.0f, 0.0f, 0.0f};
  static uint32_t previousTime = 0;
  static bool firstSample = true;

  readSerialCommands();
  nextT += TS_MS;
  coilsOff();
  delay(SETTLE_MS);

  if (magneticCalibrationActive) {
    if (collectMagCalibrationSample() &&
        static_cast<int32_t>(millis() - nextCalibrationPrompt) >= 0) {
      Serial.printf("CAL: %lu muestras; siga girando en todas las orientaciones.\n",
                    static_cast<unsigned long>(magneticCalibrationSamples));
      nextCalibrationPrompt = millis() + MAG_CAL_PROMPT_INTERVAL_MS;
    }
    const int32_t calibrationRemaining =
      static_cast<int32_t>(nextT - millis());
    if (calibrationRemaining > 0) {
      delay(calibrationRemaining);
    }
    return;
  }

  if (resetBdotAfterCalibration) {
    firstSample = true;
    for (int axis = 0; axis < 3; ++axis) {
      filteredBdot[axis] = 0.0f;
    }
    resetBdotAfterCalibration = false;
  }

  float field[3];
  const uint32_t measurementTime = micros();
  if (!rmRead(field[0], field[1], field[2])) {
    Serial.println("ERROR: fallo de lectura del RM3100");
  } else {
    applyMagCalibration(field[0], field[1], field[2]);
    field[0] *= MAGNETOMETER_SIGN_X;
    if (firstSample) {
      for (int i = 0; i < 3; ++i) {
        previousB[i] = field[i];
      }
      previousTime = measurementTime;
      firstSample = false;
    } else {
      const float dt = (measurementTime - previousTime) * 1e-6f;
      previousTime = measurementTime;
      if (dt > 0.0f) {
        for (int i = 0; i < 3; ++i) {
          const float rawBdot = (field[i] - previousB[i]) / dt;
          filteredBdot[i] = LPF_ALPHA * rawBdot +
                            (1.0f - LPF_ALPHA) * filteredBdot[i];
          previousB[i] = field[i];
        }

        const float commandX = constrain(shape(filteredBdot[0], COIL_SIGN_X),
                                         -maximumSafeDuty, maximumSafeDuty);
        const float commandY = constrain(shape(filteredBdot[1], COIL_SIGN_Y),
                                         -maximumSafeDuty, maximumSafeDuty);
        driveCoil(PIN_X_EN, PIN_X_IN1, PIN_X_IN2, commandX);
        driveCoil(PIN_Y_EN, PIN_Y_IN1, PIN_Y_IN2, commandY);

        const uint32_t pwmX = static_cast<uint32_t>(fabsf(commandX) * PWM_MAX);
        const uint32_t pwmY = static_cast<uint32_t>(fabsf(commandY) * PWM_MAX);
        const float dutyX = static_cast<float>(pwmX) / PWM_MAX;
        const float dutyY = static_cast<float>(pwmY) / PWM_MAX;
        static uint32_t telemetrySequence = 0;
        TelemetryPacket packet = {};
        packet.sequence = telemetrySequence++;
        packet.timeMs = millis();
        packet.field[0] = field[0];
        packet.field[1] = field[1];
        packet.field[2] = field[2];
        packet.fieldDerivative[0] = filteredBdot[0];
        packet.fieldDerivative[1] = filteredBdot[1];
        packet.fieldDerivative[2] = filteredBdot[2];
        packet.currentAverage[0] = estimateSignedCurrent(commandX, pwmX);
        packet.currentAverage[1] = estimateSignedCurrent(commandY, pwmY);
        packet.duty[0] = dutyX;
        packet.duty[1] = dutyY;
        sendTelemetry(packet);
        const float currentX = estimateSignedCurrent(commandX, pwmX);
        const float currentY = estimateSignedCurrent(commandY, pwmY);
        Serial.printf("DATOS: Bx_uT=%.3f,By_uT=%.3f,Bz_uT=%.3f,"
                      "dBx_uT_s=%.3f,dBy_uT_s=%.3f,dBz_uT_s=%.3f,"
                      "I_X_A=%.3f,I_Y_A=%.3f\n",
                      field[0], field[1], field[2],
                      filteredBdot[0], filteredBdot[1], filteredBdot[2],
                      currentX, currentY);
      }
    }
  }

  const int32_t remaining = static_cast<int32_t>(nextT - millis());
  if (remaining > 0) {
    delay(remaining);
  }
}