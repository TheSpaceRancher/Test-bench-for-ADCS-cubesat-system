#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint8_t WIFI_CHANNEL = 6;
constexpr uint32_t COIL_COMMAND_MAGIC = 0x434F494CUL;
constexpr uint32_t COIL_ACK_MAGIC = 0x41434B43UL;
constexpr uint8_t COMMAND_STOP = 0;
constexpr uint8_t COMMAND_X_POSITIVE = 1;
constexpr uint8_t COMMAND_X_NEGATIVE = 2;
constexpr uint8_t COMMAND_Y_POSITIVE = 3;
constexpr uint8_t COMMAND_Y_NEGATIVE = 4;
constexpr uint8_t COMMAND_SET_DUTY = 5;
constexpr float MAX_CURRENT_A = 2.0f;
constexpr float COIL_VOLTAGE = 11.2f;
constexpr float COIL_RESISTANCE_OHM = 0.435903f;
constexpr float MAX_SAFE_DUTY =
  MAX_CURRENT_A * COIL_RESISTANCE_OHM / COIL_VOLTAGE;
constexpr uint8_t BROADCAST_ADDRESS[] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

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

void onConfirmationReceived(const esp_now_recv_info_t *,
                            const uint8_t *data,
                            int length) {
  if (data == nullptr || length != sizeof(CoilAck)) {
    return;
  }
  CoilAck ack = {};
  memcpy(&ack, data, sizeof(ack));
  if (ack.magic != COIL_ACK_MAGIC) {
    return;
  }
  Serial.println("Confirmacion recibida del satelite.");
  if (ack.command == COMMAND_STOP) {
    Serial.println("Confirmacion del satelite: STOP");
    return;
  }
  Serial.printf(
    "Confirmacion del satelite: polaridad %c%s | duty=%.2f%% | corriente=%.3f A\n",
    ack.axis,
    ack.direction > 0 ? "+" : "-",
    ack.duty * 100.0f,
    ack.current);
}

void sendCommand(uint8_t command, float duty = 0.0f) {
  CoilCommand packet = {COIL_COMMAND_MAGIC, command, duty};
  const esp_err_t result = esp_now_send(
    BROADCAST_ADDRESS,
    reinterpret_cast<const uint8_t *>(&packet),
    sizeof(packet));
  if (result != ESP_OK) {
    Serial.printf("ERROR: no se pudo enviar el comando, codigo=%d\n", result);
  } else {
    Serial.println("Comando enviado por ESP-NOW; esperando confirmacion...");
  }
}

void printHelp() {
  Serial.println("Comandos remotos:");
  Serial.println("  Mapeo: X logico -> bobina Y; Y logico -> bobina X");
  Serial.println("  X+       Activa la bobina X en sentido positivo");
  Serial.println("  X-       Activa la bobina X en sentido negativo");
  Serial.println("  Y+       Activa la bobina Y en sentido positivo");
  Serial.println("  Y-       Activa la bobina Y en sentido negativo");
  Serial.println("  STOP     Detiene la prueba y las bobinas");
  Serial.println("  DUTY 3   Ajusta el duty a 3 por ciento");
  Serial.println("  HELP     Muestra esta ayuda");
}

void handleCommand(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "X+") {
    sendCommand(COMMAND_X_POSITIVE);
    Serial.println("Comando enviado: X+");
  } else if (command == "X-") {
    sendCommand(COMMAND_X_NEGATIVE);
    Serial.println("Comando enviado: X-");
  } else if (command == "Y+") {
    sendCommand(COMMAND_Y_POSITIVE);
    Serial.println("Comando enviado: Y+");
  } else if (command == "Y-") {
    sendCommand(COMMAND_Y_NEGATIVE);
    Serial.println("Comando enviado: Y-");
  } else if (command == "STOP") {
    sendCommand(COMMAND_STOP);
    Serial.println("Comando enviado: STOP");
  } else if (command == "HELP") {
    printHelp();
  } else if (command.startsWith("DUTY ")) {
    const float dutyPercent = command.substring(5).toFloat();
    const float duty = constrain(dutyPercent / 100.0f, 0.0f, MAX_SAFE_DUTY);
    if (dutyPercent < 0.0f || dutyPercent / 100.0f > MAX_SAFE_DUTY) {
      Serial.println("DUTY rechazado: supera el limite seguro de 2 A");
      return;
    }
    sendCommand(COMMAND_SET_DUTY, duty);
    Serial.printf("Comando enviado: DUTY %.2f%%\n", duty * 100.0f);
  } else if (command.length() > 0) {
    Serial.println("Comando no reconocido. Escribe HELP.");
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  WiFi.mode(WIFI_STA);
  if (esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
      esp_now_init() != ESP_OK) {
    Serial.println("ERROR: no se pudo iniciar ESP-NOW.");
    while (true) {
      delay(1000);
    }
  }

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
  esp_now_register_recv_cb(onConfirmationReceived);

  Serial.println("Control remoto de prueba de bobinas X/Y listo.");
  printHelp();
}

void loop() {
  if (Serial.available() > 0) {
    handleCommand(Serial.readStringUntil('\n'));
  }
}
