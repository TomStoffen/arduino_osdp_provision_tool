#include <Arduino.h>
#include <osdp.h>
#include <utils/logger.h>

#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <avr/io.h>

namespace {

constexpr uint8_t PD_INDEX = 0;
constexpr uint8_t DEFAULT_PD_ADDRESS = 0;
constexpr uint32_t DEFAULT_PD_BAUD = 9600;
constexpr uint32_t SERIAL_CONSOLE_BAUD = 115200;
constexpr size_t INPUT_BUFFER_SIZE = 64;
constexpr uint16_t ONLINE_WAIT_MS = 600;
constexpr uint16_t QUICK_ONLINE_WAIT_MS = 260;
constexpr unsigned long COMSET_TIMEOUT_MS = 3000UL;
constexpr uint16_t SCRIPT_ONLINE_WAIT_MS = 2500;
constexpr uint8_t BUTTON1_PIN = 8;
constexpr uint8_t BUTTON2_PIN = 7;
constexpr uint8_t LED1_PIN = 14;
constexpr uint8_t LED2_PIN = 15;
constexpr uint8_t LED3_PIN = 16;
constexpr uint8_t LED4_PIN = 17;
constexpr unsigned long BUTTON_HOLD_MS = 800UL;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 30UL;
constexpr unsigned long ACTION_RESET_MS = 5000UL;
constexpr unsigned long INITIAL_RECHECK_MS = 1200UL;
constexpr unsigned long LED_BLINK_MS = 250UL;

struct PendingComset {
  bool active;
  uint8_t address;
  uint32_t baud;
};

struct PendingReinit {
  bool active;
  uint8_t address;
  uint32_t baud;
};

int rs485Send(void *data, uint8_t *buffer, int length);
int rs485Receive(void *data, uint8_t *buffer, int maxLength);
void rs485Flush(void *data);
int osdpEventHandler(void *arg, int pd, struct osdp_event *event);
void printCardEvent(const osdp_event_cardread &card);
uint64_t decodeCardValue(const osdp_event_cardread &card);
void printUint64Decimal(uint64_t value);
bool configureLibOsdpLogger();
int serialLoggerWrite(const char *buf);
void applyBusSettings(uint32_t newBaud);
void clearPendingComset();
bool ensureControlPanel(uint8_t address, uint32_t baud, bool verbose);
bool waitForOnline(uint16_t timeoutMs);
void stopControlPanel();
bool runProvisioningScript(uint8_t desiredAddress);
bool verifyAddressOnBaud(uint8_t address, uint32_t baud);
bool hasReaderLedCapability();
void serviceControlPanelFor(uint16_t durationMs);
bool setReaderLed(uint8_t reader, uint8_t ledNumber, uint8_t color);
uint8_t parseLedColorToken(const char *token, bool *ok);
bool checkReaderAtAddress(uint8_t address, uint16_t timeoutMs, bool verbose);
void setLocalLed(uint8_t pin, bool on);
void setAllLocalLeds(bool led1, bool led2, bool led3, bool led4);
void flashLocalLed(uint8_t pin, uint8_t cycles, uint16_t onMs, uint16_t offMs);
void setPdGreenLeds012();
void runVerifyAction(uint8_t address, uint8_t localSuccessLedPin);
void runProvisionAction(uint8_t address, uint8_t localSuccessLedPin);
void runResetLastVerifiedToDefaultAction();
void updateInitialMonitorState();
void processButtons();
void finishActionAndStartCooldown();

osdp_t *g_cpCtx = nullptr;
bool g_loggerConfigured = false;
bool g_busConfigured = false;
uint32_t g_busBaud = 0;

PendingComset g_pendingComset{false, DEFAULT_PD_ADDRESS, DEFAULT_PD_BAUD};
PendingReinit g_reinitRequest{false, DEFAULT_PD_ADDRESS, DEFAULT_PD_BAUD};
unsigned long g_comsetQueuedAtMs = 0;

bool g_pdOnline = false;
unsigned long g_nextInitialCheckMs = 0;
unsigned long g_actionResetAtMs = 0;
bool g_lastInitReportValid = false;
bool g_lastInitAddress0Ok = false;

struct ButtonTracker {
  uint8_t pin;
  uint8_t targetAddress;
  uint8_t localLedPin;
  bool wasPressed;
  bool holdHandled;
  unsigned long pressedAtMs;
};

enum class RunMode : uint8_t {
  Initial,
  Cooldown,
};

RunMode g_runMode = RunMode::Initial;
ButtonTracker g_button1{BUTTON1_PIN, 1, LED2_PIN, false, false, 0};
ButtonTracker g_button2{BUTTON2_PIN, 2, LED3_PIN, false, false, 0};
bool g_buttonActionInProgress = false;
bool g_waitForAllButtonsRelease = false;
bool g_reportedBothPressed = false;
bool g_lastVerifiedValid = false;
uint8_t g_lastVerifiedAddress = DEFAULT_PD_ADDRESS;

uint8_t g_currentAddress = DEFAULT_PD_ADDRESS;
uint32_t g_currentBaud = DEFAULT_PD_BAUD;

uint8_t g_lastResetReason = 0;

enum class ComsetStatus : uint8_t {
  Idle,
  Pending,
  Success,
  Failure,
};

ComsetStatus g_comsetStatus = ComsetStatus::Idle;

char g_inputBuffer[INPUT_BUFFER_SIZE] = {};
size_t g_inputLength = 0;

osdp_pd_info_t g_pdInfo[] = {
  {
    .name = "reader-0",
    .baud_rate = static_cast<int>(DEFAULT_PD_BAUD),
    .address = DEFAULT_PD_ADDRESS,
    .flags = OSDP_FLAG_ENABLE_NOTIFICATION,
    .id = {},
    .cap = nullptr,
    .channel = {
      .data = nullptr,
      .id = 1,
      .recv = rs485Receive,
      .send = rs485Send,
      .flush = rs485Flush,
      .close = nullptr,
    },
    .scbk = nullptr,
  },
};

int serialLoggerWrite(const char *buf) {
  if (buf == nullptr) {
    return 0;
  }

  // Suppress libOSDP transport chatter on the user console.
  if (strncmp(buf, "GLOBAL:", 7) == 0 || strncmp(buf, "OSDP:", 5) == 0) {
    return static_cast<int>(strlen(buf));
  }

  Serial.print(buf);
  return static_cast<int>(strlen(buf));
}

bool configureLibOsdpLogger() {
  if (g_loggerConfigured) {
    return false;
  }

  logger_t config;
  logger_get_default(&config);
  // Default quiet: avoid spamming the serial console at boot.
  logger_set_log_level(&config, LOG_WARNING);
  logger_set_put_fn(&config, serialLoggerWrite);
  logger_set_default(&config);
  g_loggerConfigured = true;
  return true;
}

void stopControlPanel() {
  if (g_cpCtx == nullptr) {
    return;
  }

  if (g_pendingComset.active) {
    Serial.println(F("[OSDP] Pending COMSET discarded during CP stop."));
  }
  clearPendingComset();
  g_reinitRequest.active = false;
  g_comsetStatus = ComsetStatus::Idle;

  osdp_cp_teardown(g_cpCtx);
  g_cpCtx = nullptr;
  g_pdOnline = false;
}


bool isSupportedBaud(uint32_t baud) {
  return baud == DEFAULT_PD_BAUD;
}

bool isReaderOnline();

void applyBusSettings(uint32_t newBaud) {
  if (g_busConfigured && g_busBaud == newBaud) {
    return;
  }
  if (g_busConfigured) {
    Serial1.end();
    delay(5);
  }
  Serial1.begin(newBaud, SERIAL_8N1);
  g_busConfigured = true;
  g_busBaud = newBaud;
}

void setPendingComset(uint8_t address, uint32_t baud) {
  g_pendingComset.active = true;
  g_pendingComset.address = address;
  g_pendingComset.baud = baud;
  g_comsetQueuedAtMs = millis();
  g_comsetStatus = ComsetStatus::Pending;
}

void clearPendingComset() {
  g_pendingComset.active = false;
  g_comsetQueuedAtMs = 0;
}

void requestReinit(uint8_t address, uint32_t baud) {
  g_reinitRequest.active = true;
  g_reinitRequest.address = address;
  g_reinitRequest.baud = baud;
}

void printPrompt() {
  Serial.print(F("> "));
}

void printBanner() {
  Serial.println();
  Serial.println(F("Arduino OSDP Reader Configurator"));
  Serial.println(F("Baud: fixed at 9600"));
  Serial.print(F("Default reader address: "));
  Serial.println(DEFAULT_PD_ADDRESS);
  Serial.print(F("Default reader baud: "));
  Serial.println(DEFAULT_PD_BAUD);
  Serial.print(F("Reset reason flags: 0x"));
  Serial.println(g_lastResetReason, HEX);
}

bool canScheduleReinit() {
  if (g_pendingComset.active) {
    Serial.println(F("[OSDP] Busy with COMSET; wait until it completes."));
    return false;
  }
  if (g_reinitRequest.active) {
    Serial.println(F("[OSDP] Reinitialisation already queued."));
    return false;
  }
  return true;
}

void printStartupInfo() {
  printBanner();

  Serial.print(F("LibOSDP version: "));
  const char *version = osdp_get_version();
  Serial.println(version != nullptr ? version : "unknown");

  Serial.println(F("Type 'help' for a command list."));
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println(F("Commands:"));
  Serial.println(F("  help                 Show this message"));
  Serial.println(F("  status               Show reader link status"));
  Serial.println(F("  id                   Read and display PD identification"));
  Serial.println(F("  provision <1|2>       Set reader address (keeps 9600 baud)"));
  Serial.println(F("  verify <addr>         Reinitialise CP and confirm link @9600"));
  Serial.println(F("  led <n> <color>       Set LED n to color (red/green/amber/blue/magenta/cyan/white/off)"));
  Serial.println(F("  reset                Restart control panel session"));
  Serial.println();
}

void printStatus() {
  Serial.println();

  bool online = isReaderOnline();

  Serial.print(F("Reader: "));
  Serial.println(online ? F("online") : F("offline"));
  Serial.print(F("Address: "));
  Serial.println(g_currentAddress);
  Serial.print(F("Baud: "));
  Serial.println(g_currentBaud);
  Serial.println();
}

void printPdId() {
  if (g_cpCtx == nullptr) {
    Serial.println();
    Serial.println(F("Control panel not initialised."));
    Serial.println();
    return;
  }

  osdp_pd_id idData;
  memset(&idData, 0, sizeof(idData));
  int result = osdp_cp_get_pd_id(g_cpCtx, PD_INDEX, &idData);
  Serial.println();
  if (result != 0) {
    Serial.println(F("PD ID not available yet. Ensure reader is online."));
    Serial.println();
    return;
  }

  char buffer[32];
  snprintf(buffer, sizeof(buffer), "%06lX", static_cast<unsigned long>(idData.vendor_code & 0xFFFFFFUL));
  Serial.print(F("Vendor Code: 0x"));
  Serial.println(buffer);
  snprintf(buffer, sizeof(buffer), "%08lX", static_cast<unsigned long>(idData.serial_number));
  Serial.print(F("Serial: 0x"));
  Serial.println(buffer);
  Serial.print(F("Model: "));
  Serial.println(idData.model);
  Serial.print(F("Version: "));
  Serial.println(idData.version);
  Serial.print(F("Firmware: "));
  Serial.print((idData.firmware_version >> 16) & 0xFF);
  Serial.print('.');
  Serial.print((idData.firmware_version >> 8) & 0xFF);
  Serial.print('.');
  Serial.println(idData.firmware_version & 0xFF);
  Serial.println();
}

bool ensureControlPanel(uint8_t address, uint32_t baud, bool verbose) {
  if (verbose) {
    Serial.println(F("[Boot] CP init start"));
    Serial.flush();
  }
  clearPendingComset();
  g_comsetStatus = ComsetStatus::Idle;
  g_pdOnline = false;

  if (g_cpCtx != nullptr) {
    osdp_cp_teardown(g_cpCtx);
    g_cpCtx = nullptr;
  }

  applyBusSettings(baud);
  if (verbose) {
    Serial.println(F("[Boot] Bus configured"));
    Serial.flush();
  }

  g_pdInfo[0].address = address;
  g_pdInfo[0].baud_rate = static_cast<int>(baud);
  g_currentAddress = address;
  g_currentBaud = baud;

  if (configureLibOsdpLogger()) {
    if (verbose) {
      Serial.println(F("[Boot] Logger ready"));
      Serial.flush();
    }
  }

  if (verbose) {
    Serial.println(F("[Boot] Calling osdp_cp_setup"));
    Serial.flush();
  }
  g_cpCtx = osdp_cp_setup(1, g_pdInfo);
  if (g_cpCtx == nullptr) {
    if (verbose) {
      Serial.println(F("Failed to initialise OSDP control panel."));
    }
    return false;
  }

  osdp_cp_set_event_callback(g_cpCtx, osdpEventHandler, nullptr);
  if (verbose) {
    Serial.println(F("[Boot] After osdp_cp_setup"));
    Serial.flush();
  }
  return true;
}

bool isReaderOnline() {
  if (g_cpCtx == nullptr) {
    g_pdOnline = false;
    return false;
  }

  uint8_t statusMask = 0U;
  osdp_get_status_mask(g_cpCtx, &statusMask);
  g_pdOnline = (statusMask & 0x01U) != 0U;
  return g_pdOnline;
}

bool waitForOnline(uint16_t timeoutMs) {
  if (g_cpCtx == nullptr) {
    return false;
  }

  g_pdOnline = false;
  unsigned long start = millis();
  while ((millis() - start) < timeoutMs) {
    osdp_cp_refresh(g_cpCtx);
    uint8_t mask = 0U;
    osdp_get_status_mask(g_cpCtx, &mask);
    if ((mask & 0x01U) != 0U) {
      g_pdOnline = true;
      return true;
    }
    delay(5);
  }
  return false;
}

void handlePendingReinit() {
  if (!g_reinitRequest.active) {
    return;
  }

  PendingReinit request = g_reinitRequest;
  g_reinitRequest.active = false;

  Serial.println();
  Serial.print(F("[OSDP] Reinitialising with address "));
  Serial.print(request.address);
  Serial.print(F(" @ "));
  Serial.print(request.baud);
  Serial.println(F(" baud."));

  if (!ensureControlPanel(request.address, request.baud, true)) {
    Serial.println(F("[OSDP] Control panel reinitialisation failed."));
    printPrompt();
    return;
  }

  bool backOnline = waitForOnline(ONLINE_WAIT_MS);
  Serial.println(backOnline ? F("[OSDP] Reader back online with new settings.")
                           : F("[OSDP] Reader did not respond after applying new settings."));
  printPrompt();
}

bool queueComset(uint8_t address, uint32_t baud) {
  if (g_cpCtx == nullptr) {
    Serial.println(F("Control panel not initialised."));
    return false;
  }

  if (!isReaderOnline()) {
    Serial.println(F("Reader is offline. Reconnect before sending COMSET."));
    return false;
  }

  if (!isSupportedBaud(baud)) {
    Serial.println(F("Unsupported baud (this build only supports 9600)."));
    return false;
  }
  if (address > 126) {
    Serial.println(F("Address must be between 0 and 126."));
    return false;
  }
  if (g_pendingComset.active) {
    Serial.println(F("A COMSET request is already pending."));
    return false;
  }

  osdp_cmd command;
  memset(&command, 0, sizeof(command));
  command.id = OSDP_CMD_COMSET;
  command.comset.address = address;
  command.comset.baud_rate = baud;

  int rc = osdp_cp_submit_command(g_cpCtx, PD_INDEX, &command);
  if (rc != 0) {
    Serial.println(F("Failed to queue COMSET command."));
    return false;
  }

  setPendingComset(address, baud);
  Serial.println(F("COMSET command queued. Waiting for confirmation..."));
  return true;
}


void handleConsoleCommand(char *line) {
  if (line == nullptr || *line == '\0') {
    return;
  }

  char *token = strtok(line, " \t");
  if (token == nullptr) {
    return;
  }

  for (char *p = token; *p != '\0'; ++p) {
    *p = static_cast<char>(tolower(*p));
  }

  if (strcmp(token, "help") == 0) {
    printHelp();
  } else if (strcmp(token, "status") == 0) {
    printStatus();
  } else if (strcmp(token, "id") == 0) {
    printPdId();
  } else if (strcmp(token, "reset") == 0) {
    if (canScheduleReinit()) {
      requestReinit(g_currentAddress, g_currentBaud);
      Serial.println(F("[OSDP] Session reset queued; SQN will restart at 0."));
    }
  } else if (strcmp(token, "provision") == 0) {
    char *addressToken = strtok(nullptr, " \t");
    if (addressToken == nullptr) {
      Serial.println(F("Usage: provision <1|2>"));
    } else {
      int desiredAddress = atoi(addressToken);
      runProvisioningScript(static_cast<uint8_t>(desiredAddress));
    }
  } else if (strcmp(token, "verify") == 0) {
    char *addressToken = strtok(nullptr, " \t");
    if (addressToken == nullptr) {
      Serial.println(F("Usage: verify <address>"));
    } else {
      int address = atoi(addressToken);
      if (!verifyAddressOnBaud(static_cast<uint8_t>(address), DEFAULT_PD_BAUD)) {
        Serial.println(F("[Verify] Verification failed."));
      }
    }
  } else if (strcmp(token, "led") == 0) {
    char *ledToken = strtok(nullptr, " \t");
    char *colorToken = strtok(nullptr, " \t");
    if (ledToken == nullptr || colorToken == nullptr) {
      Serial.println(F("Usage: led <ledNumber> <color>"));
      Serial.println(F("Colors: red green amber blue magenta cyan white off"));
    } else {
      int ledNumberInt = atoi(ledToken);
      if (ledNumberInt < 0 || ledNumberInt > 255) {
        Serial.println(F("LED number must be 0-255."));
      } else {
        for (char *p = colorToken; *p != '\0'; ++p) {
          *p = static_cast<char>(tolower(*p));
        }
        bool ok = false;
        uint8_t color = parseLedColorToken(colorToken, &ok);
        if (!ok) {
          Serial.println(F("Unknown color."));
        } else if (!setReaderLed(0, static_cast<uint8_t>(ledNumberInt), color)) {
          Serial.println(F("[LED] Command failed."));
        }
      }
    }
  } else {
    Serial.println(F("Unknown command. Type 'help' for a list."));
  }
}

void processConsole() {
  while (Serial.available() > 0) {
    char incoming = static_cast<char>(Serial.read());
    if (incoming == '\r') {
      Serial.print('\r');
      continue;
    }
    if (incoming == '\b' || incoming == 0x7F) {
      if (g_inputLength > 0) {
        --g_inputLength;
        Serial.print("\b \b");
      }
      continue;
    }
    if (incoming == '\n') {
      Serial.print('\n');
      g_inputBuffer[g_inputLength] = '\0';
      handleConsoleCommand(g_inputBuffer);
      g_inputLength = 0;
      printPrompt();
      continue;
    }
    if (g_inputLength < INPUT_BUFFER_SIZE - 1) {
      g_inputBuffer[g_inputLength++] = incoming;
      Serial.print(incoming);
    }
  }
}

uint64_t decodeCardValue(const osdp_event_cardread &card) {
  if (card.length <= 0) {
    return 0ULL;
  }

  int byteCount = (card.length + 7) / 8;
  if (byteCount > 8) {
    byteCount = 8;
  }

  uint64_t value = 0ULL;
  if (card.direction == 1) {
    for (int i = byteCount - 1; i >= 0; --i) {
      value = (value << 8) | card.data[i];
    }
  } else {
    for (int i = 0; i < byteCount; ++i) {
      value = (value << 8) | card.data[i];
    }
  }

  int unusedBits = byteCount * 8 - card.length;
  if (unusedBits > 0) {
    value >>= unusedBits;
  }
  return value;
}

void printUint64Decimal(uint64_t value) {
  if (value == 0ULL) {
    Serial.print('0');
    return;
  }

  char digits[21];
  int index = 0;
  while (value > 0ULL && index < static_cast<int>(sizeof(digits))) {
    uint8_t digit = static_cast<uint8_t>(value % 10ULL);
    digits[index++] = static_cast<char>('0' + digit);
    value /= 10ULL;
  }

  while (index > 0) {
    Serial.print(digits[--index]);
  }
}

void printCardEvent(const osdp_event_cardread &card) {
  if (card.length <= 0) {
    return;
  }

  uint64_t value = decodeCardValue(card);
  Serial.println();
  Serial.print(F("[Card] R"));
  Serial.print(card.reader_no);
  Serial.print(F(" ID "));
  printUint64Decimal(value);
  Serial.print(F(" ("));
  Serial.print(card.length);
  Serial.println(F("b)"));
  printPrompt();
}

int osdpEventHandler(void *arg, int pd, struct osdp_event *event) {
  (void)arg;
  if (pd != PD_INDEX || event == nullptr) {
    return 0;
  }

  switch (event->type) {
    case OSDP_EVENT_CARDREAD:
      printCardEvent(event->cardread);
      break;
    case OSDP_EVENT_NOTIFICATION: {
      const osdp_event_notification &notification = event->notif;
      if (notification.type == OSDP_EVENT_NOTIFICATION_PD_STATUS) {
        bool online = notification.arg0 == 1;
        if (online != g_pdOnline) {
          g_pdOnline = online;
          Serial.println();
          Serial.println(online ? F("[OSDP] Reader is online.") : F("[OSDP] Reader is offline."));
          printPrompt();
        }
      } else if (notification.type == OSDP_EVENT_NOTIFICATION_COMMAND &&
                 notification.arg0 == OSDP_CMD_COMSET) {
        Serial.println();
        if (notification.arg1 == 0) {
          if (!g_pendingComset.active) {
            Serial.println(F("[OSDP] Late COMSET acknowledgement ignored."));
          } else {
            g_comsetStatus = ComsetStatus::Success;
            Serial.println(F("[OSDP] COMSET acknowledged by reader."));
            Serial.print(F("[OSDP] Pending bus update to address "));
            Serial.print(g_pendingComset.address);
            Serial.print(F(" @ "));
            Serial.print(g_pendingComset.baud);
            Serial.println(F(" baud."));
            requestReinit(g_pendingComset.address, g_pendingComset.baud);
          }
        } else {
          g_comsetStatus = ComsetStatus::Failure;
          Serial.println(F("[OSDP] COMSET failed."));
        }
        clearPendingComset();
        printPrompt();
      }
      break;
    }
    default:
      break;
  }

  return 0;
}

int rs485Send(void *data, uint8_t *buffer, int length) {
  (void)data;
  if (length <= 0) {
    return 0;
  }

  size_t written = Serial1.write(buffer, static_cast<size_t>(length));
  Serial1.flush();

  return (written == static_cast<size_t>(length)) ? length : -1;
}

int rs485Receive(void *data, uint8_t *buffer, int maxLength) {
  (void)data;
  if (maxLength <= 0) {
    return 0;
  }

  int readCount = 0;
  while (Serial1.available() > 0 && readCount < maxLength) {
    buffer[readCount] = static_cast<uint8_t>(Serial1.read());
    readCount++;
  }

  return readCount;
}

void rs485Flush(void *data) {
  (void)data;
  while (Serial1.available() > 0) {
    Serial1.read();
  }
}

void initializeSerialConsole() {
  Serial.begin(SERIAL_CONSOLE_BAUD);
  delay(50);
}

void initializeGpio() {
  pinMode(BUTTON1_PIN, INPUT_PULLUP);
  pinMode(BUTTON2_PIN, INPUT_PULLUP);

  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);
  pinMode(LED3_PIN, OUTPUT);
  pinMode(LED4_PIN, OUTPUT);
  setAllLocalLeds(false, false, false, false);
}

uint8_t readResetReason() {
  uint8_t reason = RSTCTRL.RSTFR;
  RSTCTRL.RSTFR = reason;
  return reason;
}

void waitForConsoleAttach() {
  unsigned long start = millis();
  while (!Serial && (millis() - start) < 2000UL) {
    delay(10);
  }
}

void handlePendingComsetTimeout() {
  if (!g_pendingComset.active) {
    return;
  }

  unsigned long now = millis();
  if ((now - g_comsetQueuedAtMs) < COMSET_TIMEOUT_MS) {
    return;
  }

  Serial.println();
  Serial.println(F("[OSDP] COMSET acknowledgement timeout."));
  Serial.println(F("[OSDP] Trying requested bus settings anyway."));
  g_comsetStatus = ComsetStatus::Failure;
  requestReinit(g_pendingComset.address, g_pendingComset.baud);
  clearPendingComset();
  printPrompt();
}

bool restartControlPanelBlocking(uint8_t address, uint32_t baud, const __FlashStringHelper *reason,
                                uint16_t timeoutMs = ONLINE_WAIT_MS) {
  (void)reason;

  g_reinitRequest.active = false;

  if (!ensureControlPanel(address, baud, true)) {
    Serial.println(F("[Prov] CP setup failed."));
    return false;
  }

  if (!waitForOnline(timeoutMs)) {
    Serial.println(F("[Prov] Reader offline."));
    stopControlPanel();
    return false;
  }
  return true;
}

void printProvisioningStatus(const __FlashStringHelper *context) {
  (void)context;
  printStatus();
}

bool waitForComsetResult(uint32_t timeoutMs) {
  unsigned long start = millis();
  while (g_comsetStatus == ComsetStatus::Pending) {
    if (g_cpCtx != nullptr) {
      osdp_cp_refresh(g_cpCtx);
    }
    handlePendingComsetTimeout();
    if ((millis() - start) >= timeoutMs) {
      Serial.println(F("[Prov] COMSET wait timed out."));
      g_comsetStatus = ComsetStatus::Failure;
      break;
    }
    delay(5);
  }

  bool success = (g_comsetStatus == ComsetStatus::Success);
  g_comsetStatus = ComsetStatus::Idle;
  return success;
}

bool runProvisioningScript(uint8_t desiredAddress) {
  if (desiredAddress < 1 || desiredAddress > 2) {
    Serial.println(F("Usage: provision <1|2>"));
    return false;
  }

  if (!canScheduleReinit()) {
    Serial.println(F("[Prov] Busy with COMSET or reinit; try again later."));
    return false;
  }

  if (g_cpCtx == nullptr) {
    if (!restartControlPanelBlocking(g_currentAddress, g_currentBaud, F("pre-provision"),
                                     QUICK_ONLINE_WAIT_MS)) {
      return false;
    }
  } else if (!isReaderOnline() && !waitForOnline(QUICK_ONLINE_WAIT_MS)) {
    Serial.println(F("[Prov] Reader offline."));
    stopControlPanel();
    return false;
  }

  if (!queueComset(desiredAddress, DEFAULT_PD_BAUD)) {
    Serial.println(F("[Prov] COMSET queue failed."));
    return false;
  }
  if (!waitForComsetResult(COMSET_TIMEOUT_MS + 1000UL)) {
    Serial.println(F("[Prov] COMSET failed."));
    return false;
  }

  g_reinitRequest.active = false;
  if (!restartControlPanelBlocking(desiredAddress, DEFAULT_PD_BAUD, F("post-COMSET"),
                                   SCRIPT_ONLINE_WAIT_MS)) {
    Serial.println(F("[Prov] Reconnect failed."));
    return false;
  }

  return true;
}

bool hasReaderLedCapability() {
  for (const auto *cap = g_pdInfo[PD_INDEX].cap; cap != nullptr && cap->function_code != -1;
       ++cap) {
    if (cap->function_code == OSDP_PD_CAP_READER_LED_CONTROL) {
      return cap->num_items > 0;
    }
  }
  return true;  // default to true when capability list is unavailable
}

void serviceControlPanelFor(uint16_t durationMs) {
  unsigned long start = millis();
  while ((millis() - start) < durationMs) {
    if (g_cpCtx != nullptr) {
      osdp_cp_refresh(g_cpCtx);
    }
    delay(5);
  }
}

uint8_t parseLedColorToken(const char *token, bool *ok) {
  if (ok != nullptr) {
    *ok = true;
  }
  if (token == nullptr || *token == '\0') {
    if (ok != nullptr) {
      *ok = false;
    }
    return OSDP_LED_COLOR_NONE;
  }

  // Keep parsing tiny: match on first letter with minimal disambiguation.
  switch (token[0]) {
    case 'o':
      if (strcmp(token, "off") == 0) {
        return OSDP_LED_COLOR_NONE;
      }
      break;
    case 'r':
      if (strcmp(token, "red") == 0) {
        return OSDP_LED_COLOR_RED;
      }
      break;
    case 'g':
      if (strcmp(token, "green") == 0) {
        return OSDP_LED_COLOR_GREEN;
      }
      break;
    case 'a':
      if (strcmp(token, "amber") == 0) {
        return OSDP_LED_COLOR_AMBER;
      }
      break;
    case 'b':
      if (strcmp(token, "blue") == 0) {
        return OSDP_LED_COLOR_BLUE;
      }
      break;
    case 'm':
      if (strcmp(token, "magenta") == 0) {
        return OSDP_LED_COLOR_MAGENTA;
      }
      break;
    case 'c':
      if (strcmp(token, "cyan") == 0) {
        return OSDP_LED_COLOR_CYAN;
      }
      break;
    case 'w':
      if (strcmp(token, "white") == 0) {
        return OSDP_LED_COLOR_WHITE;
      }
      break;
    default:
      break;
  }

  if (ok != nullptr) {
    *ok = false;
  }
  return OSDP_LED_COLOR_NONE;
}

bool setReaderLed(uint8_t reader, uint8_t ledNumber, uint8_t color) {
  if (g_cpCtx == nullptr) {
    Serial.println(F("[LED] Control panel not initialised."));
    return false;
  }
  if (!isReaderOnline() && !waitForOnline(SCRIPT_ONLINE_WAIT_MS)) {
    Serial.println(F("[LED] Reader is offline."));
    return false;
  }
  if (!hasReaderLedCapability()) {
    Serial.println(F("[LED] Reader reports no LED capability."));
    return false;
  }

  osdp_cmd cmd = {};
  cmd.id = OSDP_CMD_LED;
  cmd.led.reader = reader;
  cmd.led.led_number = ledNumber;
  cmd.led.temporary.control_code = 1;  // cancel any temporary op

  cmd.led.permanent.control_code = 1;
  cmd.led.permanent.on_count = 10;  // 1s on (implementation-specific for solid)
  cmd.led.permanent.off_count = 0;
  cmd.led.permanent.on_color = color;
  cmd.led.permanent.off_color = OSDP_LED_COLOR_NONE;
  cmd.led.permanent.timer_count = 0;

  int rc = osdp_cp_submit_command(g_cpCtx, PD_INDEX, &cmd);
  serviceControlPanelFor(250);
  return rc == 0;
}

void setLocalLed(uint8_t pin, bool on) {
  digitalWrite(pin, on ? HIGH : LOW);
}

void setAllLocalLeds(bool led1, bool led2, bool led3, bool led4) {
  setLocalLed(LED1_PIN, led1);
  setLocalLed(LED2_PIN, led2);
  setLocalLed(LED3_PIN, led3);
  setLocalLed(LED4_PIN, led4);
}

void flashLocalLed(uint8_t pin, uint8_t cycles, uint16_t onMs, uint16_t offMs) {
  for (uint8_t i = 0; i < cycles; ++i) {
    setLocalLed(pin, true);
    delay(onMs);
    setLocalLed(pin, false);
    delay(offMs);
  }
}

bool checkReaderAtAddress(uint8_t address, uint16_t timeoutMs, bool verbose) {
  if (!ensureControlPanel(address, DEFAULT_PD_BAUD, verbose)) {
    return false;
  }

  if (!waitForOnline(timeoutMs)) {
    stopControlPanel();
    return false;
  }

  return true;
}

void setPdGreenLeds012() {
  for (uint8_t ledNo = 0; ledNo < 3; ++ledNo) {
    (void)setReaderLed(0, ledNo, OSDP_LED_COLOR_GREEN);
  }
}

void finishActionAndStartCooldown() {
  g_runMode = RunMode::Cooldown;
  g_actionResetAtMs = millis() + ACTION_RESET_MS;
  g_nextInitialCheckMs = g_actionResetAtMs;
  Serial.println(F("[Mode] Cooldown 5s."));
}

void runVerifyAction(uint8_t address, uint8_t localSuccessLedPin) {
  g_buttonActionInProgress = true;
  Serial.print(F("[Action] Verify "));
  Serial.println(address);
  flashLocalLed(localSuccessLedPin, 4, 120, 120);

  bool ok = verifyAddressOnBaud(address, DEFAULT_PD_BAUD);
  if (ok) {
    setAllLocalLeds(false, false, false, false);
    setLocalLed(localSuccessLedPin, true);
    setPdGreenLeds012();
  } else {
    setAllLocalLeds(false, false, false, true);
  }

  Serial.println(ok ? F("[Action] Verify OK.") : F("[Action] Verify FAIL."));

  finishActionAndStartCooldown();
  g_buttonActionInProgress = false;
  g_waitForAllButtonsRelease = true;
}

void runProvisionAction(uint8_t address, uint8_t localSuccessLedPin) {
  g_buttonActionInProgress = true;
  Serial.print(F("[Action] Provision "));
  Serial.println(address);
  flashLocalLed(localSuccessLedPin, 6, 80, 80);

  bool ok = runProvisioningScript(address);
  if (ok) {
    bool verifyOk = verifyAddressOnBaud(address, DEFAULT_PD_BAUD);
    if (verifyOk) {
      setAllLocalLeds(false, false, false, false);
      setLocalLed(localSuccessLedPin, true);
      setPdGreenLeds012();
    } else {
      setAllLocalLeds(false, false, false, true);
    }
  } else {
    setAllLocalLeds(false, false, false, true);
  }

  Serial.println(F("[Action] Provision done."));

  finishActionAndStartCooldown();
  g_buttonActionInProgress = false;
  g_waitForAllButtonsRelease = true;
}

void runResetLastVerifiedToDefaultAction() {
  g_buttonActionInProgress = true;
  Serial.println(F("[Action] Reset->0"));

  bool ok = false;
  if (!g_lastVerifiedValid || g_lastVerifiedAddress == DEFAULT_PD_ADDRESS) {
    Serial.println(F("[Action] No source."));
  } else if (!restartControlPanelBlocking(g_lastVerifiedAddress, DEFAULT_PD_BAUD, nullptr,
                                          QUICK_ONLINE_WAIT_MS)) {
    Serial.println(F("[Action] Source offline."));
  } else if (!queueComset(DEFAULT_PD_ADDRESS, DEFAULT_PD_BAUD)) {
    Serial.println(F("[Action] COMSET queue fail."));
  } else if (!waitForComsetResult(COMSET_TIMEOUT_MS + 1000UL)) {
    Serial.println(F("[Action] COMSET fail."));
  } else {
    g_reinitRequest.active = false;
    ok = restartControlPanelBlocking(DEFAULT_PD_ADDRESS, DEFAULT_PD_BAUD, nullptr,
                                     QUICK_ONLINE_WAIT_MS);
  }

  if (ok) {
    Serial.println(F("[Action] Reset->0 OK."));
    g_lastVerifiedValid = false;
    g_lastVerifiedAddress = DEFAULT_PD_ADDRESS;
    setAllLocalLeds(true, false, false, false);
  } else {
    Serial.println(F("[Action] Reset->0 FAIL."));
    setAllLocalLeds(false, false, false, true);
  }

  finishActionAndStartCooldown();
  g_buttonActionInProgress = false;
  g_waitForAllButtonsRelease = true;
}

void processSingleButton(ButtonTracker &button) {
  if (g_buttonActionInProgress) {
    return;
  }

  bool pressed = (digitalRead(button.pin) == LOW);
  unsigned long now = millis();

  if (pressed && !button.wasPressed) {
    button.wasPressed = true;
    button.holdHandled = false;
    button.pressedAtMs = now;
    return;
  }

  if (pressed && button.wasPressed && !button.holdHandled) {
    if ((now - button.pressedAtMs) >= BUTTON_HOLD_MS) {
      button.holdHandled = true;
      runProvisionAction(button.targetAddress, button.localLedPin);
      return;
    }
  }

  if (!pressed && button.wasPressed) {
    unsigned long heldMs = now - button.pressedAtMs;
    button.wasPressed = false;

    if (heldMs < BUTTON_DEBOUNCE_MS) {
      return;
    }
    if (!button.holdHandled) {
      runVerifyAction(button.targetAddress, button.localLedPin);
    }
    button.holdHandled = false;
  }
}

void processButtons() {
  if (g_runMode != RunMode::Initial) {
    return;
  }

  bool b1Pressed = (digitalRead(BUTTON1_PIN) == LOW);
  bool b2Pressed = (digitalRead(BUTTON2_PIN) == LOW);

  if (g_waitForAllButtonsRelease) {
    if (!b1Pressed && !b2Pressed) {
      g_waitForAllButtonsRelease = false;
    }
    return;
  }

  if (b1Pressed && b2Pressed) {
    if (!g_reportedBothPressed) {
      Serial.println(F("[Btn] Both -> reset0"));
      g_reportedBothPressed = true;
      runResetLastVerifiedToDefaultAction();
    }
    g_button1.wasPressed = false;
    g_button1.holdHandled = false;
    g_button2.wasPressed = false;
    g_button2.holdHandled = false;
    return;
  }

  g_reportedBothPressed = false;

  processSingleButton(g_button1);
  processSingleButton(g_button2);
}

void updateInitialMonitorState() {
  if (g_runMode == RunMode::Cooldown) {
    if (millis() < g_actionResetAtMs) {
      return;
    }
    setAllLocalLeds(false, false, false, false);
    g_runMode = RunMode::Initial;
    g_nextInitialCheckMs = millis();
    g_lastInitReportValid = false;
    Serial.println(F("[Mode] Initial."));
  }

  unsigned long now = millis();
  if (now < g_nextInitialCheckMs) {
    return;
  }

  bool ok = checkReaderAtAddress(DEFAULT_PD_ADDRESS, QUICK_ONLINE_WAIT_MS, false);
  if (!g_lastInitReportValid || ok != g_lastInitAddress0Ok) {
    Serial.println(ok ? F("[Init] Addr0 OK.") : F("[Init] Addr0 missing."));
    g_lastInitAddress0Ok = ok;
    g_lastInitReportValid = true;
  }
  if (ok) {
    setLocalLed(LED1_PIN, true);
  } else {
    static bool blinkState = false;
    blinkState = !blinkState;
    setLocalLed(LED1_PIN, blinkState);
  }
  g_nextInitialCheckMs = now + (ok ? INITIAL_RECHECK_MS : LED_BLINK_MS);
}

bool verifyAddressOnBaud(uint8_t address, uint32_t baud) {
  if (address > 126) {
    Serial.println(F("[Verify] Address must be between 0 and 126."));
    return false;
  }
  (void)baud;
  if (!canScheduleReinit()) {
    Serial.println(F("[Verify] Busy with COMSET or reinit; try again."));
    return false;
  }

  if (!ensureControlPanel(address, DEFAULT_PD_BAUD, true)) {
    Serial.println(F("[Verify] CP setup failed."));
    return false;
  }

  if (!waitForOnline(QUICK_ONLINE_WAIT_MS)) {
    Serial.println(F("[Verify] Reader did not respond with requested settings."));
    stopControlPanel();
    return false;
  }

  Serial.println(F("[Verify] Link OK."));
  printStatus();
  g_lastVerifiedValid = true;
  g_lastVerifiedAddress = address;

  if (hasReaderLedCapability()) {
    setPdGreenLeds012();
  }
  return true;
}

}  // namespace

void setup() {
  initializeGpio();
  initializeSerialConsole();
  Serial.println(F("[Boot] Serial up"));
  Serial.flush();
  waitForConsoleAttach();
  Serial.println(F("[Boot] USB ready"));
  g_lastResetReason = readResetReason();

  printStartupInfo();

  g_runMode = RunMode::Initial;
  g_nextInitialCheckMs = 0;
  Serial.println(F("[Mode] Initial. Tap=verify, hold=provision."));
  printPrompt();
}

void loop() {
  updateInitialMonitorState();
  processButtons();
  processConsole();
  handlePendingReinit();
  handlePendingComsetTimeout();
  delay(5);
}
