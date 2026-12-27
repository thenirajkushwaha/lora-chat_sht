/*
 * ISDC-2027 ESP32 + SX1278 LoRa Chat Messenger & Hardware Verifier
 * =================================================================
 * Literal wireless LoRa Messenger + 4-stage SX1278 hardware test + 5x 2s Blue Blink.
 * Works standalone (1 ESP32 per PC) OR dual-board on the same PC.
 * Zero external Arduino libraries required (uses built-in <SPI.h>).
 *
 * Exact Pin Configuration:
 *   SX1278 Power : VCC -> 3.3V (NEVER 5V!), GND -> GND
 *   SX1278 SPI   : SCK=GPIO18, MISO=GPIO19, MOSI=GPIO23, NSS/CS=GPIO5
 *   SX1278 Ctrl  : RESET=GPIO14, DIO0=GPIO26
 *   Blue LED     : GPIO2  (5 blinks @ 2.0s period = 1000ms ON / 1000ms OFF)
 *   Safety Sw    : GPIO27 <-> GND
 *   Pixhawk UART : TX2=GPIO17, RX2=GPIO16, HW_KILL=GPIO25
 *
 * Machine-readable & Human Chat Serial Protocol (115200 baud):
 *   @MSG <id>|<text> -> Transmit text message to peer over 433.92 MHz LoRa (retries up to 3x for ACK)
 *   @CHECK / C       -> Run 4-stage SX1278 SPI+RW+RX check, emit @HEALTH|OK/FAIL|..., blink 5x @ 2s
 *   @BLINK / B       -> Blink onboard Blue LED GPIO 2 five times with 2.0s period
 *   @PING  / P       -> Fast RF link probe -> @PONG|<rtt>|<rssi>|<snr>
 *   @DIAG  / D       -> Print SX1278 register & pin snapshot
 *   @PINS            -> Print exact hardware wiring table
 *   (Any raw line not starting with '@' is also sent literally as a LoRa chat message,
 *    except single-letter legacy diagnostics C/B/D/P if typed alone.)
 */

#include <SPI.h>

// ---------------- PIN CONFIGURATION ----------------
#define LORA_SCK_PIN     18
#define LORA_MISO_PIN    19
#define LORA_MOSI_PIN    23
#define LORA_SS_PIN      5
#define LORA_RST_PIN     14
#define LORA_DIO0_PIN    26

#define BLUE_LED_PIN     2
#define SWITCH_PIN       27
#define MAV_TX_PIN       17
#define MAV_RX_PIN       16
#define HW_KILL_PIN      25

// ---------------- LORA PARAMETERS ------------------
#define LORA_FREQ_HZ     433920000ULL
#define LORA_SYNC_WORD   0xA5
#define MSG_TOKEN        "ISDC27_MSG"
#define MSG_ACK_TOKEN    "ISDC27_MSG_ACK"
#define PING_TOKEN       "ISDC27_PING"
#define PONG_TOKEN       "ISDC27_PONG"

#define BLINK_COUNT      5
#define BLINK_PERIOD_MS  2000UL
#define BLINK_HALF_MS    (BLINK_PERIOD_MS / 2UL)

// SX1278 Registers
#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_OCP                  0x0B
#define REG_LNA                  0x0C
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_TX_BASE_ADDR    0x0E
#define REG_FIFO_RX_BASE_ADDR    0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS            0x12
#define REG_RX_NB_BYTES          0x13
#define REG_PKT_SNR_VALUE        0x19
#define REG_PKT_RSSI_VALUE       0x1A
#define REG_MODEM_CONFIG_1       0x1D
#define REG_MODEM_CONFIG_2       0x1E
#define REG_PREAMBLE_MSB         0x20
#define REG_PREAMBLE_LSB         0x21
#define REG_PAYLOAD_LENGTH       0x22
#define REG_MODEM_CONFIG_3       0x26
#define REG_SYNC_WORD            0x39
#define REG_DIO_MAPPING_1        0x40
#define REG_VERSION              0x42

#define MODE_LONG_RANGE          0x80
#define MODE_LOW_FREQ            0x08
#define MODE_SLEEP               0x00
#define MODE_STDBY               0x01
#define MODE_TX                  0x03
#define MODE_RX_CONTINUOUS       0x05

#define IRQ_TX_DONE              0x08
#define IRQ_PAYLOAD_CRC_ERR      0x20
#define IRQ_RX_DONE              0x40

static SPISettings loraSpi(2000000, MSBFIRST, SPI_MODE0);

bool loraConnected = false;
uint32_t localSeq = 0;
String lastRxMsgId = "";
String serialLineBuf;

bool blinkActive = false;
uint8_t blinkEdgesDone = 0;
unsigned long blinkLastEdgeMs = 0;

uint8_t sxReadReg(uint8_t reg) {
  SPI.beginTransaction(loraSpi);
  digitalWrite(LORA_SS_PIN, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(LORA_SS_PIN, HIGH);
  SPI.endTransaction();
  return val;
}

void sxWriteReg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(loraSpi);
  digitalWrite(LORA_SS_PIN, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(val);
  digitalWrite(LORA_SS_PIN, HIGH);
  SPI.endTransaction();
}

void startBlueBlink5x() {
  blinkActive = true;
  blinkEdgesDone = 0;
  blinkLastEdgeMs = millis();
  digitalWrite(BLUE_LED_PIN, HIGH);
  Serial.println("[LED] Blue GPIO2 blink started: 5 cycles @ 2.0s period (1000ms ON / 1000ms OFF)");
}

void serviceBlueBlink() {
  if (!blinkActive) return;
  unsigned long now = millis();
  if (now - blinkLastEdgeMs < BLINK_HALF_MS) return;

  blinkLastEdgeMs = now;
  blinkEdgesDone++;
  if (blinkEdgesDone >= BLINK_COUNT * 2) {
    digitalWrite(BLUE_LED_PIN, LOW);
    blinkActive = false;
    Serial.println("[LED] Blue GPIO2 5x blink complete.");
    return;
  }
  digitalWrite(BLUE_LED_PIN, (blinkEdgesDone % 2 == 0) ? HIGH : LOW);
}

void printPinConfig() {
  Serial.println("---------------- PIN CONFIGURATION ----------------");
  Serial.println("SX1278 VCC=3.3V (NEVER 5V) | GND=GND");
  Serial.print("SPI   : SCK=GPIO"); Serial.print(LORA_SCK_PIN);
  Serial.print(" MISO=GPIO"); Serial.print(LORA_MISO_PIN);
  Serial.print(" MOSI=GPIO"); Serial.print(LORA_MOSI_PIN);
  Serial.print(" NSS/CS=GPIO"); Serial.println(LORA_SS_PIN);
  Serial.print("Ctrl  : RST=GPIO"); Serial.print(LORA_RST_PIN);
  Serial.print(" DIO0=GPIO"); Serial.print(LORA_DIO0_PIN);
  Serial.print(" | BlueLED=GPIO"); Serial.println(BLUE_LED_PIN);
  Serial.print("Switch: GPIO"); Serial.print(SWITCH_PIN);
  Serial.print(" | MAVLink TX2=GPIO"); Serial.print(MAV_TX_PIN);
  Serial.print(" RX2=GPIO"); Serial.print(MAV_RX_PIN);
  Serial.print(" HW_KILL=GPIO"); Serial.println(HW_KILL_PIN);
  Serial.println("---------------------------------------------------");
}

void printDiag() {
  uint8_t ver = sxReadReg(REG_VERSION);
  uint8_t op  = sxReadReg(REG_OP_MODE);
  uint8_t pa  = sxReadReg(REG_PA_CONFIG);
  uint8_t irq = sxReadReg(REG_IRQ_FLAGS);
  uint8_t fMsb = sxReadReg(REG_FRF_MSB);
  uint8_t fMid = sxReadReg(REG_FRF_MID);
  uint8_t fLsb = sxReadReg(REG_FRF_LSB);

  Serial.print("[DIAG] VER=0x"); Serial.print(ver, HEX);
  Serial.print(" OP=0x"); Serial.print(op, HEX);
  Serial.print(" PA=0x"); Serial.print(pa, HEX);
  Serial.print(" IRQ=0x"); Serial.print(irq, HEX);
  Serial.print(" FRF=0x"); Serial.print(fMsb, HEX); Serial.print(fMid, HEX); Serial.print(fLsb, HEX);
  Serial.print(" DIO0="); Serial.print(digitalRead(LORA_DIO0_PIN));
  Serial.print(" SW27="); Serial.println(digitalRead(SWITCH_PIN));
}

bool verifyAndInitLoRa() {
  pinMode(LORA_SS_PIN, OUTPUT);
  digitalWrite(LORA_SS_PIN, HIGH);
  pinMode(LORA_RST_PIN, OUTPUT);
  pinMode(LORA_DIO0_PIN, INPUT);

  digitalWrite(LORA_RST_PIN, LOW);
  delay(10);
  digitalWrite(LORA_RST_PIN, HIGH);
  delay(25);

  SPI.begin(LORA_SCK_PIN, LORA_MISO_PIN, LORA_MOSI_PIN, LORA_SS_PIN);

  uint8_t verBoot = sxReadReg(REG_VERSION);
  if (verBoot != 0x12) {
    Serial.print("@HEALTH|FAIL|SPI ID mismatch REG_VERSION=0x");
    Serial.print(verBoot, HEX);
    Serial.println(" (check 3.3V/GND/SCK18/MISO19/MOSI23/CS5/RST14)");
    loraConnected = false;
    return false;
  }

  sxWriteReg(REG_OP_MODE, MODE_LOW_FREQ | MODE_SLEEP);
  delay(5);
  sxWriteReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_LOW_FREQ | MODE_SLEEP);
  delay(5);
  uint8_t opSleep = sxReadReg(REG_OP_MODE);
  if ((opSleep & MODE_LONG_RANGE) == 0) {
    Serial.print("@HEALTH|FAIL|Cannot enter LoRa mode OP=0x");
    Serial.println(opSleep, HEX);
    loraConnected = false;
    return false;
  }

  sxWriteReg(REG_SYNC_WORD, 0x34);
  uint8_t swProbe = sxReadReg(REG_SYNC_WORD);
  sxWriteReg(REG_SYNC_WORD, LORA_SYNC_WORD);
  uint8_t swFinal = sxReadReg(REG_SYNC_WORD);
  if (swProbe != 0x34 || swFinal != LORA_SYNC_WORD) {
    Serial.println("@HEALTH|FAIL|SPI R/W verification mismatch");
    loraConnected = false;
    return false;
  }

  uint64_t frf = (LORA_FREQ_HZ << 19) / 32000000ULL;
  sxWriteReg(REG_FRF_MSB, (uint8_t)((frf >> 16) & 0xFF));
  sxWriteReg(REG_FRF_MID, (uint8_t)((frf >> 8) & 0xFF));
  sxWriteReg(REG_FRF_LSB, (uint8_t)(frf & 0xFF));
  sxWriteReg(REG_FIFO_TX_BASE_ADDR, 0x00);
  sxWriteReg(REG_FIFO_RX_BASE_ADDR, 0x00);
  sxWriteReg(REG_OCP, 0x2B);
  sxWriteReg(REG_LNA, 0x23);
  sxWriteReg(REG_MODEM_CONFIG_1, 0x72);
  sxWriteReg(REG_MODEM_CONFIG_2, 0x84);
  sxWriteReg(REG_MODEM_CONFIG_3, 0x04);
  sxWriteReg(REG_PREAMBLE_MSB, 0x00);
  sxWriteReg(REG_PREAMBLE_LSB, 0x08);
  sxWriteReg(REG_PA_CONFIG, 0x88);
  sxWriteReg(REG_DIO_MAPPING_1, 0x00);
  sxWriteReg(REG_IRQ_FLAGS, 0xFF);

  sxWriteReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_LOW_FREQ | MODE_RX_CONTINUOUS);
  delay(15);
  uint8_t verRx = sxReadReg(REG_VERSION);
  uint8_t opRx  = sxReadReg(REG_OP_MODE);
  if (verRx != 0x12 || (opRx & 0x87) != (MODE_LONG_RANGE | MODE_RX_CONTINUOUS)) {
    Serial.print("@HEALTH|FAIL|RX brownout/power drop VER=0x");
    Serial.print(verRx, HEX); Serial.print(" OP=0x"); Serial.print(opRx, HEX);
    Serial.println(" (loose 3.3V/GND on SX1278)");
    loraConnected = false;
    return false;
  }

  loraConnected = true;
  Serial.println("@HEALTH|OK|SX1278 433.92 MHz LoRa Messenger Ready");
  printDiag();
  startBlueBlink5x();
  return true;
}

bool sxSendPacket(const String &payload) {
  if (!loraConnected) return false;
  sxWriteReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_LOW_FREQ | MODE_STDBY);
  sxWriteReg(REG_FIFO_ADDR_PTR, 0x00);
  size_t len = payload.length();
  if (len > 240) len = 240;
  for (size_t i = 0; i < len; i++) {
    sxWriteReg(REG_FIFO, (uint8_t)payload[i]);
  }
  sxWriteReg(REG_PAYLOAD_LENGTH, (uint8_t)len);
  sxWriteReg(REG_IRQ_FLAGS, 0xFF);
  sxWriteReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_LOW_FREQ | MODE_TX);

  bool done = false;
  unsigned long deadline = millis() + 600;
  while (millis() < deadline) {
    if (sxReadReg(REG_IRQ_FLAGS) & IRQ_TX_DONE) {
      done = true;
      break;
    }
    delay(2);
  }
  sxWriteReg(REG_IRQ_FLAGS, 0xFF);
  sxWriteReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_LOW_FREQ | MODE_RX_CONTINUOUS);

  if (!done || sxReadReg(REG_VERSION) != 0x12) {
    Serial.print("@HEALTH|FAIL|TX timeout or 3.3V brownout OP=0x");
    Serial.print(sxReadReg(REG_OP_MODE), HEX);
    Serial.print(" VER=0x");
    Serial.println(sxReadReg(REG_VERSION), HEX);
    loraConnected = false;
    return false;
  }
  return true;
}

bool sxPollPacket(String &outText, int &rssiOut, float &snrOut) {
  if (!loraConnected) return false;
  uint8_t irq = sxReadReg(REG_IRQ_FLAGS);
  if (!(irq & IRQ_RX_DONE)) return false;
  sxWriteReg(REG_IRQ_FLAGS, 0xFF);
  if (irq & IRQ_PAYLOAD_CRC_ERR) return false;

  uint8_t nbBytes = sxReadReg(REG_RX_NB_BYTES);
  uint8_t currAddr = sxReadReg(REG_FIFO_RX_CURRENT_ADDR);
  sxWriteReg(REG_FIFO_ADDR_PTR, currAddr);
  outText = "";
  outText.reserve(nbBytes);
  for (uint8_t i = 0; i < nbBytes; i++) {
    outText += (char)sxReadReg(REG_FIFO);
  }
  outText.trim();
  rssiOut = -164 + (int)sxReadReg(REG_PKT_RSSI_VALUE);
  snrOut = (float)((int8_t)sxReadReg(REG_PKT_SNR_VALUE)) * 0.25f;
  return true;
}

void processIncomingRadioPacket(const String &rx, int rssi, float snr) {
  int p1 = rx.indexOf('|');
  int p2 = rx.indexOf('|', p1 + 1);
  if (p1 <= 0 || p2 <= p1) {
    Serial.print("@RX|raw|"); Serial.print(rssi); Serial.print("|");
    Serial.print(snr, 2); Serial.print("|"); Serial.println(rx);
    return;
  }
  String tok  = rx.substring(0, p1);
  String id   = rx.substring(p1 + 1, p2);
  String body = rx.substring(p2 + 1);

  if (tok == MSG_TOKEN) {
    delay(10);
    sxSendPacket(String(MSG_ACK_TOKEN) + "|" + id + "|" + String(rssi));
    if (id != lastRxMsgId) {
      lastRxMsgId = id;
      Serial.print("@RX|"); Serial.print(id); Serial.print("|");
      Serial.print(rssi); Serial.print("|"); Serial.print(snr, 2);
      Serial.print("|"); Serial.println(body);
    }
  } else if (tok == PING_TOKEN) {
    delay(10);
    sxSendPacket(String(PONG_TOKEN) + "|" + id + "|" + String(rssi));
    Serial.print("[PING RX] id="); Serial.print(id);
    Serial.print(" RSSI="); Serial.print(rssi);
    Serial.print("dBm SNR="); Serial.println(snr, 2);
    startBlueBlink5x();
  }
}

void sendChatMessage(const String &msgId, String body) {
  body.replace("\r", " ");
  body.replace("\n", " ");
  if (body.length() == 0) return;
  if (!loraConnected && !verifyAndInitLoRa()) {
    Serial.print("@NACK|"); Serial.print(msgId); Serial.println("|LoRa not connected");
    return;
  }
  if (body.length() > 210) body = body.substring(0, 210);
  String wire = String(MSG_TOKEN) + "|" + msgId + "|" + body;
  String wantAckPrefix = String(MSG_ACK_TOKEN) + "|" + msgId;

  unsigned long tStart = millis();
  for (int attempt = 1; attempt <= 3; attempt++) {
    if (!sxSendPacket(wire)) {
      Serial.print("@NACK|"); Serial.print(msgId); Serial.println("|TX failed");
      return;
    }
    unsigned long waitEnd = millis() + 450;
    while (millis() < waitEnd) {
      serviceBlueBlink();
      String rx;
      int rssi = 0;
      float snr = 0.0f;
      if (sxPollPacket(rx, rssi, snr)) {
        if (rx.startsWith(wantAckPrefix)) {
          unsigned long rtt = millis() - tStart;
          Serial.print("@ACK|"); Serial.print(msgId); Serial.print("|");
          Serial.print(rtt); Serial.print("|");
          Serial.print(rssi); Serial.print("|");
          Serial.println(snr, 2);
          return;
        } else {
          processIncomingRadioPacket(rx, rssi, snr);
        }
      }
      delay(4);
    }
  }
  Serial.print("@SENT|"); Serial.print(msgId); Serial.println("|No ACK from peer");
}

void runPingProbe() {
  if (!loraConnected && !verifyAndInitLoRa()) return;
  localSeq++;
  String id = String(localSeq);
  String wire = String(PING_TOKEN) + "|" + id + "|PING";
  String wantPong = String(PONG_TOKEN) + "|" + id + "|";
  unsigned long tStart = millis();
  if (!sxSendPacket(wire)) return;

  unsigned long waitEnd = millis() + 800;
  while (millis() < waitEnd) {
    serviceBlueBlink();
    String rx;
    int rssi = 0;
    float snr = 0.0f;
    if (sxPollPacket(rx, rssi, snr)) {
      if (rx.startsWith(wantPong)) {
        unsigned long rtt = millis() - tStart;
        Serial.print("@PONG|"); Serial.print(rtt); Serial.print("|");
        Serial.print(rssi); Serial.print("|"); Serial.println(snr, 2);
        startBlueBlink5x();
        return;
      } else {
        processIncomingRadioPacket(rx, rssi, snr);
      }
    }
    delay(4);
  }
  Serial.println("@PING_TIMEOUT|No peer PONG heard");
}

void handleLine(String raw) {
  raw.trim();
  if (raw.length() == 0) return;

  if (raw.startsWith("@MSG ")) {
    String rest = raw.substring(5);
    int sep = rest.indexOf('|');
    if (sep > 0) {
      sendChatMessage(rest.substring(0, sep), rest.substring(sep + 1));
    } else {
      localSeq++;
      sendChatMessage(String(localSeq), rest);
    }
    return;
  }

  String upper = raw;
  upper.toUpperCase();
  if (upper == "@CHECK" || upper == "C" || upper == "CHECK") {
    verifyAndInitLoRa();
  } else if (upper == "@BLINK" || upper == "B" || upper == "BLINK") {
    startBlueBlink5x();
  } else if (upper == "@DIAG" || upper == "D" || upper == "DIAG") {
    printDiag();
  } else if (upper == "@PING" || upper == "P" || upper == "PING") {
    runPingProbe();
  } else if (upper == "@PINS" || upper == "PINS") {
    printPinConfig();
  } else {
    // Literal fallback: any other text line typed directly in a terminal sends as chat!
    localSeq++;
    sendChatMessage(String(localSeq), raw);
  }
}

void setup() {
  Serial.begin(115200);
  delay(250);

  pinMode(BLUE_LED_PIN, OUTPUT);
  digitalWrite(BLUE_LED_PIN, LOW);
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  pinMode(HW_KILL_PIN, OUTPUT);
  digitalWrite(HW_KILL_PIN, HIGH);

  Serial.println("===================================================");
  Serial.println("ISDC-2027 ESP32 + SX1278 LoRa MESSENGER READY");
  printPinConfig();
  Serial.println("===================================================");

  verifyAndInitLoRa();
}

void loop() {
  serviceBlueBlink();

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLineBuf.length() > 0) {
        handleLine(serialLineBuf);
        serialLineBuf = "";
      }
    } else if (serialLineBuf.length() < 230) {
      serialLineBuf += c;
    }
  }

  if (loraConnected) {
    String rx;
    int rssi = 0;
    float snr = 0.0f;
    if (sxPollPacket(rx, rssi, snr)) {
      processIncomingRadioPacket(rx, rssi, snr);
    }
  }
  delay(5);
}
