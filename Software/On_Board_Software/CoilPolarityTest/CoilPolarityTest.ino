#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// Magnetorquer axes are intentionally crossed: logical X drives the Y wiring,
// and logical Y drives the X wiring.
constexpr int PIN_X_EN = 25;
constexpr int PIN_X_IN1 = 26;
constexpr int PIN_X_IN2 = 27;
constexpr int PIN_Y_EN = 33;
constexpr int PIN_Y_IN1 = 32;
constexpr int PIN_Y_IN2 = 13;

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t PWM_FREQ = 2000;
constexpr uint8_t PWM_BITS = 8;
constexpr uint32_t PWM_MAX = (1u << PWM_BITS) - 1u;
constexpr float MAX_CURRENT_A = 2.0f;
constexpr float COIL_VOLTAGE = 11.2f;
constexpr float COIL_RESISTANCE_OHM = 0.435903f;
constexpr float MAX_SAFE_DUTY =
  MAX_CURRENT_A * COIL_RESISTANCE_OHM / COIL_VOLTAGE;
constexpr float DEFAULT_DUTY = MAX_SAFE_DUTY * 0.5f;
constexpr uint8_t WIFI_CHANNEL = 6;
constexpr uint32_t COIL_COMMAND_MAGIC = 0x434F494CUL;
constexpr uint32_t COIL_ACK_MAGIC = 0x41434B43UL;
constexpr uint8_t COMMAND_STOP = 0;
constexpr uint8_t COMMAND_X_POSITIVE = 1;
constexpr uint8_t COMMAND_X_NEGATIVE = 2;
constexpr uint8_t COMMAND_Y_POSITIVE = 3;
constexpr uint8_t COMMAND_Y_NEGATIVE = 4;
constexpr uint8_t COMMAND_SET_DUTY = 5;
constexpr uint8_t BROADCAST_ADDRESS[] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

float requestedDuty = DEFAULT_DUTY;
int requestedDirection = 1;
char requestedAxis = 'X';
struct CoilCommand {
  uint32_t magic;
  uint8_t command;
  float duty;
};

struct CoilAck {
  uint32_t magic;
  uint8_t command;
  int8_t direction;
  char axis;
  float duty;
  float current;
};

volatile bool commandReady = false;
CoilCommand pendingCommand = {};
uint8_t pendingSenderMac[6] = {};
portMUX_TYPE commandMux = portMUX_INITIALIZER_UNLOCKED;

float estimateCurrent() {
  const float current = requestedDuty * COIL_VOLTAGE / COIL_RESISTANCE_OHM;
  return min(current, MAX_CURRENT_A);
}

void setAxis(char axis, int direction, float duty) {
  requestedAxis = axis;
  requestedDirection = direction < 0 ? -1 : 1;
  requestedDuty = constrain(duty, 0.0f, 1.0f);
  const int electricalDirection =
    axis == 'X' ? -requestedDirection : requestedDirection;

  const int pinEn = axis == 'X' ? PIN_X_EN : PIN_Y_EN;
  const int pinIn1 = axis == 'X' ? PIN_X_IN1 : PIN_Y_IN1;
  const int pinIn2 = axis == 'X' ? PIN_X_IN2 : PIN_Y_IN2;
  const int otherEn = axis == 'X' ? PIN_Y_EN : PIN_X_EN;
  const int otherIn1 = axis == 'X' ? PIN_Y_IN1 : PIN_X_IN1;
  const int otherIn2 = axis == 'X' ? PIN_Y_IN2 : PIN_X_IN2;
  digitalWrite(otherIn1, LOW);
  digitalWrite(otherIn2, LOW);
  ledcWrite(otherEn, 0);
  if (requestedDuty == 0.0f) {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);
  } else if (electricalDirection > 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
  } else {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
  }

  ledcWrite(pinEn, static_cast<uint32_t>(requestedDuty * PWM_MAX));
}

void stopAxes() {
  requestedDuty = 0.0f;
  digitalWrite(PIN_X_IN1, LOW);
  digitalWrite(PIN_X_IN2, LOW);
  digitalWrite(PIN_Y_IN1, LOW);
  digitalWrite(PIN_Y_IN2, LOW);
  ledcWrite(PIN_X_EN, 0);
  ledcWrite(PIN_Y_EN, 0);
  Serial.println("Bobinas detenidas");
}

void printStatus() {
  const float signedCurrent = requestedDirection * estimateCurrent();
  Serial.printf(
    "Eje %c | direccion=%c%s | duty=%.1f%% | corriente estimada=%.3f A\n",
    requestedAxis, requestedAxis, requestedDirection > 0 ? "+" : "-",
    requestedDuty * 100.0f,
    signedCurrent);
}

void printHelp() {
  Serial.println("Comandos:");
  Serial.println("  X+       Activa el eje X en sentido positivo");
  Serial.println("  X-       Activa el eje X en sentido negativo");
  Serial.println("  Y+       Activa el eje Y en sentido positivo");
  Serial.println("  Y-       Activa el eje Y en sentido negativo");
  Serial.println("  STOP     Desactiva las bobinas");
  Serial.println("  DUTY 25  Cambia el duty a 25 por ciento");
  Serial.println("  STATUS   Muestra el estado y la corriente estimada");
  Serial.println("  HELP     Muestra esta ayuda");
}

void sendConfirmation(uint8_t command, const uint8_t *destinationMac) {
  CoilAck ack = {
    COIL_ACK_MAGIC,
    command,
    static_cast<int8_t>(requestedDirection),
    requestedAxis,
    requestedDuty,
    requestedDirection * estimateCurrent(),
  };
  const esp_err_t result = esp_now_send(
    destinationMac,
    reinterpret_cast<const uint8_t *>(&ack),
    sizeof(ack));
  if (result != ESP_OK) {
    Serial.printf("ERROR: no se pudo enviar confirmacion, codigo=%d\n", result);
  }
}

void onCommandReceived(const esp_now_recv_info_t *info,
                       const uint8_t *data,
                       int length) {
  if (info == nullptr || data == nullptr || length != sizeof(CoilCommand)) {
    return;
  }
  CoilCommand command = {};
  memcpy(&command, data, sizeof(command));
  if (command.magic != COIL_COMMAND_MAGIC ||
      command.command > COMMAND_SET_DUTY) {
    return;
  }
  portENTER_CRITICAL_ISR(&commandMux);
  pendingCommand = command;
  memcpy(pendingSenderMac, info->src_addr, sizeof(pendingSenderMac));
  commandReady = true;
  portEXIT_CRITICAL_ISR(&commandMux);
}

void applyRemoteCommand() {
  CoilCommand command = {};
  uint8_t senderMac[6] = {};
  bool hasCommand = false;
  portENTER_CRITICAL(&commandMux);
  if (commandReady) {
    command = pendingCommand;
    memcpy(senderMac, pendingSenderMac, sizeof(senderMac));
    commandReady = false;
    hasCommand = true;
  }
  portEXIT_CRITICAL(&commandMux);
  if (!hasCommand) {
    return;
  }

  if (command.command == COMMAND_STOP) {
    stopAxes();
  } else if (command.command >= COMMAND_X_POSITIVE &&
             command.command <= COMMAND_Y_NEGATIVE) {
    requestedAxis = command.command >= COMMAND_Y_POSITIVE ? 'Y' : 'X';
    const int direction = (command.command == COMMAND_X_NEGATIVE ||
                           command.command == COMMAND_Y_NEGATIVE) ? -1 : 1;
    setAxis(requestedAxis, direction,
            requestedDuty > 0.0f ? requestedDuty : DEFAULT_DUTY);
    printStatus();
  } else {
    setAxis(requestedAxis, requestedDirection,
            constrain(command.duty, 0.0f, MAX_SAFE_DUTY));
    printStatus();
  }
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, senderMac, sizeof(peerInfo.peer_addr));
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.encrypt = false;
  if (!esp_now_is_peer_exist(senderMac)) {
    esp_now_add_peer(&peerInfo);
  }
  sendConfirmation(command.command, senderMac);
}

void handleCommand(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "X+") {
    setAxis('X', 1, requestedDuty > 0.0f ? requestedDuty : DEFAULT_DUTY);
    printStatus();
  } else if (command == "X-") {
    setAxis('X', -1, requestedDuty > 0.0f ? requestedDuty : DEFAULT_DUTY);
    printStatus();
  } else if (command == "Y+") {
    setAxis('Y', 1, requestedDuty > 0.0f ? requestedDuty : DEFAULT_DUTY);
    printStatus();
  } else if (command == "Y-") {
    setAxis('Y', -1, requestedDuty > 0.0f ? requestedDuty : DEFAULT_DUTY);
    printStatus();
  } else if (command == "STOP") {
    stopAxes();
  } else if (command == "STATUS") {
    printStatus();
  } else if (command == "HELP") {
    printHelp();
  } else if (command.startsWith("DUTY ")) {
    const float dutyPercent = command.substring(5).toFloat();
    const float duty = constrain(dutyPercent / 100.0f, 0.0f, 1.0f);
    if (duty > MAX_SAFE_DUTY) {
      Serial.println("DUTY rechazado: superaria el limite de 2 A");
      return;
    }
    setAxis(requestedAxis, requestedDirection, duty);
    printStatus();
  } else if (command.length() > 0) {
    Serial.println("Comando no reconocido. Escribe HELP.");
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  pinMode(PIN_X_EN, OUTPUT);
  pinMode(PIN_X_IN1, OUTPUT);
  pinMode(PIN_X_IN2, OUTPUT);
  pinMode(PIN_Y_EN, OUTPUT);
  pinMode(PIN_Y_IN1, OUTPUT);
  pinMode(PIN_Y_IN2, OUTPUT);

  ledcAttach(PIN_X_EN, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_Y_EN, PWM_FREQ, PWM_BITS);
  stopAxes();
  WiFi.mode(WIFI_STA);
  if (esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
      esp_now_init() != ESP_OK) {
    Serial.println("ERROR: no se pudo iniciar ESP-NOW.");
    while (true) {
      delay(1000);
    }
  }
  esp_now_register_recv_cb(onCommandReceived);
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, BROADCAST_ADDRESS, 6);
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("ERROR: no se pudo registrar el destino broadcast.");
    while (true) {
      delay(1000);
    }
  }

  Serial.println();
  Serial.println("Prueba remota de polaridad de bobinas X/Y");
  Serial.println("Las bobinas inician detenidas; use X+/X-/Y+/Y-.");
  printHelp();
  printStatus();
}

void loop() {
  applyRemoteCommand();
  if (Serial.available() > 0) {
    handleCommand(Serial.readStringUntil('\n'));
  }
}
