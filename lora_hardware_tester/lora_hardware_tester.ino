/*
 * ISDC-2027 ESP32 + SX1278 LoRa Hardware Tester, Blinker & Transceiver
 * =====================================================================
 * Operates standalone (1 ESP32 + LoRa connected) OR in pairs (2 ESP32s).
 * Zero third-party Arduino libraries required (uses built-in <SPI.h>).
 *
 * Exact Pin Configuration (Spotter TX & Onboard Drone RX ESP32):
 *   SX1278 Power : VCC -> 3.3V (NEVER 5V!), GND -> GND
 *   SX1278 SPI   : SCK  -> GPIO 18
 *                  MISO -> GPIO 19
 *                  MOSI -> GPIO 23
 *                  NSS  -> GPIO 5  (CS)
 *   SX1278 Ctrl  : RST  -> GPIO 14
 *                  DIO0 -> GPIO 26
 *   Onboard LED  : Blue LED -> GPIO 2 (5 blinks @ 2.0s period = 1000ms ON / 1000ms OFF)
 *   Spotter Sw   : Toggle Terminal 1 -> GPIO 27, Terminal 2 -> GND (0=Safe, 1=Trigger)
 *   Drone Pixhawk: UART2 TX2 -> GPIO 17 (to Pixhawk RX), RX2 -> GPIO 16 (from Pixhawk TX)
 *   HW Kill Pin  : GPIO 25
 *
 * Serial Monitor Commands (115200 baud, zero busy-loop spam):
 *   C / CHECK       -> Run 4-stage SPI + ID + R/W + RX power-stability LoRa check
 *   B / BLINK       -> Blink onboard Blue LED (GPIO 2) 5 times @ 2.0s period
 *   D / DIAG        -> Print SX1278 registers + pinout states
 *   P / PING        -> Send 433.92 MHz LoRa test packet and wait for PONG / ACK
 *   M <msg> / ><msg>-> Send free-text LoRa message to peer ESP32 (expects MSG_ACK)
 *   L / LAND        -> Send ISDC27_DRISHTI|<seq>|PING compatibility / LAND link check
 *   PINS            -> Print full hardware pin configuration table
 *   H / HELP        -> Show commands
 *
 * Auto-responder in RX Continuous:
 *   ISDC27_TEST|<seq>|PING     -> ISDC27_TEST|PONG|<seq>|<rssi>
 *   ISDC27_DRISHTI|<seq>|PING  -> ISDC27_DRISHTI|ACK|<seq>
 *   ISDC27_MSG|<seq>|<text>    -> Prints [CHAT RX] + replies ISDC27_MSG_ACK|<seq>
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
#define SWITCH_PIN       27   // Spotter toggle: 0/LOW=Safe (GND), 1/HIGH=Trigger
#define MAV_TX_PIN       17   // Drone ESP32 -> Pixhawk RX
#define MAV_RX_PIN       16   // Drone ESP32 <- Pixhawk TX
#define HW_KILL_PIN      25

// ---------------- LORA PARAMETERS ------------------
#define LORA_FREQ_HZ     433920000ULL
#define LORA_SYNC_WORD   0xA5
#define TEST_TOKEN       "ISDC27_TEST"
#define DRISHTI_TOKEN    "ISDC27_DRISHTI"
#define MSG_TOKEN        "ISDC27_MSG"
#define MSG_ACK_TOKEN    "ISDC27_MSG_ACK"

// Blue LED pattern: 5 blinks with 2.0s (2000ms) period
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
uint32_t txSeq = 0;
String rxCmdBuf;

// Non-blocking 5x blue LED blink state (time period = 2000ms)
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
  Serial.print("="); Serial.print(digitalRead(SWITCH_PIN) == LOW ? "0(SAFE/GND)" : "1(OPEN/TRIGGER)");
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

  // Stage 1: Silicon ID
  uint8_t verBoot = sxReadReg(REG_VERSION);
  if (verBoot != 0x12) {
    Serial.print("[FAIL] Stage 1 SPI ID mismatch: REG_VERSION=0x");
    Serial.print(verBoot, HEX);
    Serial.println(" (expected 0x12 -> check 3.3V/GND/SCK18/MISO19/MOSI23/CS5/RST14)");
    loraConnected = false;
    return false;
  }

  // Stage 2: Enter LoRa Sleep cleanly via FSK Sleep
  sxWriteReg(REG_OP_MODE, MODE_LOW_FREQ | MODE_SLEEP);
  delay(5);
  sxWriteReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_LOW_FREQ | MODE_SLEEP);
  delay(5);
  uint8_t opSleep = sxReadReg(REG_OP_MODE);
  if ((opSleep & MODE_LONG_RANGE) == 0) {
    Serial.print("[FAIL] Stage 2 Cannot enter LoRa mode, OP_MODE=0x");
    Serial.println(opSleep, HEX);
    loraConnected = false;
    return false;
  }

  // Stage 3: Bidirectional SPI Write/Readback check
  sxWriteReg(REG_SYNC_WORD, 0x34);
  uint8_t swProbe = sxReadReg(REG_SYNC_WORD);
  sxWriteReg(REG_SYNC_WORD, LORA_SYNC_WORD);
  uint8_t swFinal = sxReadReg(REG_SYNC_WORD);
  if (swProbe != 0x34 || swFinal != LORA_SYNC_WORD) {
    Serial.print("[FAIL] Stage 3 SPI R/W failed (wrote 0x34/0xA5, read 0x");
    Serial.print(swProbe, HEX); Serial.print("/0x"); Serial.print(swFinal, HEX); Serial.println(")");
    loraConnected = false;
    return false;
  }

  // Configure 433.92 MHz SF8 BW 125 kHz CR 4/5 Sync 0xA5 PA_BOOST +10 dBm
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

  // Stage 4: RX Continuous stability check (catches loose 3.3V wire)
  sxWriteReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_LOW_FREQ | MODE_RX_CONTINUOUS);
  delay(15);
  uint8_t verRx = sxReadReg(REG_VERSION);
  uint8_t opRx  = sxReadReg(REG_OP_MODE);
  if (verRx != 0x12 || (opRx & 0x87) != (MODE_LONG_RANGE | MODE_RX_CONTINUOUS)) {
    Serial.print("[FAIL] Stage 4 RX power/stability check failed (VER=0x");
    Serial.print(verRx, HEX);
    Serial.print(" OP=0x");
    Serial.print(opRx, HEX);
    Serial.println(") -> Loose/weak 3.3V or GND wire!");
    loraConnected = false;
    return false;
  }

  loraConnected = true;
  Serial.println("[PASS] SX1278 LoRa VERIFIED (SPI + R/W + 433.92 MHz RX_CONT stable)!");
  printDiag();
  startBlueBlink5x();
  return true;
}

bool sxSendPacket(const String &payload) {
  if (!loraConnected) {
    Serial.println("[ERR] LoRa not connected. Run CHECK first.");
    return false;
  }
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
    Serial.print("[FAIL] TX failed or 3.3V browned out during TX! OP=0x");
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

void runRfPing(const char *token) {
  if (!loraConnected && !verifyAndInitLoRa()) return;
  txSeq++;
  String pkt = String(token) + "|" + String(txSeq) + "|PING";
  String wantPong = String(TEST_TOKEN) + "|PONG|" + String(txSeq);
  String wantAck  = String(DRISHTI_TOKEN) + "|ACK|" + String(txSeq);

  unsigned long tStart = millis();
  if (!sxSendPacket(pkt)) return;
  Serial.print("[TX] "); Serial.println(pkt);

  unsigned long deadline = millis() + 800;
  while (millis() < deadline) {
    serviceBlueBlink();
    String rx;
    int rssi = 0;
    float snr = 0.0f;
    if (sxPollPacket(rx, rssi, snr)) {
      if (rx.startsWith(wantPong) || rx == wantAck) {
        unsigned long rtt = millis() - tStart;
        Serial.print("[RF PASS] Peer replied: ");
        Serial.print(rx);
        Serial.print(" | RTT="); Serial.print(rtt); Serial.print("ms");
        Serial.print(" | RSSI="); Serial.print(rssi); Serial.print("dBm");
        Serial.print(" | SNR="); Serial.println(snr, 2);
        startBlueBlink5x();
        return;
      }
    }
    delay(5);
  }
  Serial.println("[RF TIMEOUT] No PONG/ACK received (single-node mode or peer out of range).");
}

void sendCustomMessage(String body) {
  body.trim();
  body.replace("|", "/");
  if (body.length() == 0) {
    Serial.println("[ERR] Empty message. Usage: M <text> or >text");
    return;
  }
  if (!loraConnected && !verifyAndInitLoRa()) return;
  if (body.length() > 210) body = body.substring(0, 210);

  txSeq++;
  String pkt = String(MSG_TOKEN) + "|" + String(txSeq) + "|" + body;
  String wantAck = String(MSG_ACK_TOKEN) + "|" + String(txSeq);

  unsigned long tStart = millis();
  if (!sxSendPacket(pkt)) return;
  Serial.print("[CHAT TX #"); Serial.print(txSeq); Serial.print("] "); Serial.println(body);

  unsigned long deadline = millis() + 800;
  while (millis() < deadline) {
    serviceBlueBlink();
    String rx;
    int rssi = 0;
    float snr = 0.0f;
    if (sxPollPacket(rx, rssi, snr)) {
      if (rx == wantAck) {
        unsigned long rtt = millis() - tStart;
        Serial.print("[CHAT ACK] Delivered #"); Serial.print(txSeq);
        Serial.print(" | RTT="); Serial.print(rtt); Serial.print("ms");
        Serial.print(" | RSSI="); Serial.print(rssi); Serial.print("dBm");
        Serial.print(" | SNR="); Serial.println(snr, 2);
        return;
      }
    }
    delay(5);
  }
  Serial.println("[CHAT SENT] Transmitted over 433.92 MHz LoRa (no peer ACK heard).");
}

void printHelp() {
  Serial.println("Commands: C=CHECK | B=BLINK5x(2s) | P=PING | M <text> or ><text>=MSG | L=LAND_PING | D=DIAG | PINS | H=HELP");
}

void handleCommand(String raw) {
  raw.trim();
  if (raw.length() == 0) return;

  if (raw.startsWith(">")) {
    sendCustomMessage(raw.substring(1));
    return;
  }
  String upper = raw;
  upper.toUpperCase();

  if (upper == "C" || upper == "CHECK") {
    verifyAndInitLoRa();
  } else if (upper == "B" || upper == "BLINK") {
    startBlueBlink5x();
  } else if (upper == "D" || upper == "DIAG") {
    printDiag();
  } else if (upper == "P" || upper == "PING") {
    runRfPing(TEST_TOKEN);
  } else if (upper == "L" || upper == "LAND") {
    runRfPing(DRISHTI_TOKEN);
  } else if (upper.startsWith("MSG ")) {
    sendCustomMessage(raw.substring(4));
  } else if (upper.startsWith("SEND ")) {
    sendCustomMessage(raw.substring(5));
  } else if (upper.startsWith("M ")) {
    sendCustomMessage(raw.substring(2));
  } else if (upper == "PINS") {
    printPinConfig();
  } else if (upper == "H" || upper == "HELP" || upper == "?") {
    printHelp();
  } else {
    Serial.print("[UNKNOWN CMD] ");
    Serial.println(raw);
    printHelp();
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
  Serial.println("ISDC-2027 ESP32 + SX1278 LoRa TESTER & MESSENGER");
  printPinConfig();
  printHelp();
  Serial.println("===================================================");

  verifyAndInitLoRa();
}

void loop() {
  serviceBlueBlink();

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxCmdBuf.length() > 0) {
        handleCommand(rxCmdBuf);
        rxCmdBuf = "";
      }
    } else if (rxCmdBuf.length() < 220) {
      rxCmdBuf += c;
    }
  }

  if (loraConnected) {
    String rx;
    int rssi = 0;
    float snr = 0.0f;
    if (sxPollPacket(rx, rssi, snr)) {
      int p1 = rx.indexOf('|');
      int p2 = rx.indexOf('|', p1 + 1);
      if (p1 > 0 && p2 > p1) {
        String tok = rx.substring(0, p1);
        String seq = rx.substring(p1 + 1, p2);
        String body = rx.substring(p2 + 1);
        String act = body;
        act.toUpperCase();

        if (tok == MSG_TOKEN) {
          Serial.print("[CHAT RX #"); Serial.print(seq); Serial.print("] ");
          Serial.print(body);
          Serial.print(" | RSSI="); Serial.print(rssi);
          Serial.print("dBm | SNR="); Serial.println(snr, 2);
          delay(12);
          sxSendPacket(String(MSG_ACK_TOKEN) + "|" + seq);
          return;
        }

        Serial.print("[RX] "); Serial.print(rx);
        Serial.print(" | RSSI="); Serial.print(rssi);
        Serial.print("dBm | SNR="); Serial.println(snr, 2);

        if (tok == TEST_TOKEN && act == "PING") {
          delay(12);
          String pong = String(TEST_TOKEN) + "|PONG|" + seq + "|" + String(rssi);
          if (sxSendPacket(pong)) {
            Serial.print("[TX PONG] "); Serial.println(pong);
            startBlueBlink5x();
          }
        } else if (tok == DRISHTI_TOKEN && act == "PING") {
          delay(12);
          String ack = String(DRISHTI_TOKEN) + "|ACK|" + seq;
          if (sxSendPacket(ack)) {
            Serial.print("[TX ACK] "); Serial.println(ack);
            startBlueBlink5x();
          }
        }
      } else {
        Serial.print("[RX RAW] "); Serial.print(rx);
        Serial.print(" | RSSI="); Serial.print(rssi);
        Serial.print("dBm | SNR="); Serial.println(snr, 2);
      }
    }
  }
  delay(5);
}
