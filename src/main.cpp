#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <hardware/gpio.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

static_assert(CFG_TUD_CDC >= 3, "CFG_TUD_CDC must be >= 3 in platformio.ini");

// -----------------------------------------------------------------------------
// Pin Assignments
// -----------------------------------------------------------------------------
static constexpr uint8_t UART0_TX_PIN = 0;  // GP0
static constexpr uint8_t UART0_RX_PIN = 1;  // GP1
static constexpr uint8_t UART1_TX_PIN = 4;  // GP4
static constexpr uint8_t UART1_RX_PIN = 5;  // GP5

static constexpr uint8_t NUM_GPIOS = 8;
static constexpr uint8_t GPIO_PINS[NUM_GPIOS] = {6, 7, 8, 9, 10, 11, 12, 13};

static constexpr size_t UART_RX_FIFO_SIZE = 2048;
static constexpr size_t BRIDGE_CHUNK_SIZE = 64;
static constexpr size_t CLI_BUF_SIZE = 128;

// -----------------------------------------------------------------------------
// USB CDC Virtual COM Ports
//   CDC 0 (Serial):  GPIO Control CLI (also keeps 1200-baud upload reset)
//   CDC 1 (USBSer1): UART0 Bridge (GP0 TX / GP1 RX)
//   CDC 2 (USBSer2): UART1 Bridge (GP4 TX / GP5 RX)
// -----------------------------------------------------------------------------
static Adafruit_USBD_CDC USBSer1;
static Adafruit_USBD_CDC USBSer2;

// -----------------------------------------------------------------------------
// UART Bridge State
// -----------------------------------------------------------------------------
struct UartBridge {
  const char *name;
  Adafruit_USBD_CDC &usb;
  SerialUART &uart;
  uint8_t txPin;
  uint8_t rxPin;

  uint32_t baud;
  uint8_t dataBits;
  uint8_t parity;
  uint8_t stopBits;
  uint32_t rxBytes;  // UART -> USB
  uint32_t txBytes;  // USB -> UART
};

static UartBridge bridges[2] = {
    {"UART0", USBSer1, Serial1, UART0_TX_PIN, UART0_RX_PIN, 0, 0, 0, 0, 0, 0},
    {"UART1", USBSer2, Serial2, UART1_TX_PIN, UART1_RX_PIN, 0, 0, 0, 0, 0, 0},
};

// -----------------------------------------------------------------------------
// GPIO State
// -----------------------------------------------------------------------------
enum class GpioMode : uint8_t {
  Input,
  InputPullup,
  InputPulldown,
  Output,
};

struct GpioChannel {
  uint8_t pin;
  GpioMode mode;
  bool outputLevel;
  bool pulseActive;
  bool pulseReturnLevel;
  uint32_t pulseEndMs;
};

static GpioChannel gpios[NUM_GPIOS];

// -----------------------------------------------------------------------------
// Status LED: non-blocking double-beat heartbeat + brief traffic blink
// -----------------------------------------------------------------------------
static constexpr uint32_t HEARTBEAT_PERIOD_MS = 1500;
static bool ledActivityActive = false;
static uint32_t ledActivityOffAtMs = 0;
static bool ledLastState = false;

static void triggerActivityLed() {
#ifdef LED_BUILTIN
  ledActivityActive = true;
  ledActivityOffAtMs = millis() + 20;
#endif
}

static void serviceStatusLed() {
#ifdef LED_BUILTIN
  const uint32_t now = millis();
  if (ledActivityActive && static_cast<int32_t>(now - ledActivityOffAtMs) >= 0) {
    ledActivityActive = false;
  }

  // Double-beat ("lub-dub") heartbeat: ON 80ms, OFF 120ms, ON 80ms, OFF 1220ms
  const uint32_t phase = now % HEARTBEAT_PERIOD_MS;
  const bool heartbeatOn = (phase < 80) || (phase >= 200 && phase < 280);
  const bool desiredState = heartbeatOn || ledActivityActive;

  if (desiredState != ledLastState) {
    ledLastState = desiredState;
    digitalWrite(LED_BUILTIN, desiredState ? HIGH : LOW);
  }
#endif
}

// -----------------------------------------------------------------------------
// UART Bridge Helpers
// -----------------------------------------------------------------------------
static uint16_t encodeSerialConfig(uint8_t dataBits, uint8_t parity, uint8_t stopBits) {
  uint16_t cfg = 0;

  switch (dataBits) {
    case 5: cfg |= SERIAL_DATA_5; break;
    case 6: cfg |= SERIAL_DATA_6; break;
    case 7: cfg |= SERIAL_DATA_7; break;
    default: cfg |= SERIAL_DATA_8; break;
  }

  // USB CDC parity: 0=None, 1=Odd, 2=Even
  switch (parity) {
    case 1: cfg |= SERIAL_PARITY_ODD; break;
    case 2: cfg |= SERIAL_PARITY_EVEN; break;
    default: cfg |= SERIAL_PARITY_NONE; break;
  }

  // USB CDC stop bits: 0=1 bit, 1=1.5 bits (fallback 2), 2=2 bits
  switch (stopBits) {
    case 1:
    case 2: cfg |= SERIAL_STOP_BIT_2; break;
    default: cfg |= SERIAL_STOP_BIT_1; break;
  }

  return cfg;
}

static char parityChar(uint8_t parity) {
  switch (parity) {
    case 1: return 'O';
    case 2: return 'E';
    default: return 'N';
  }
}

static const char *stopBitsStr(uint8_t stopBits) {
  switch (stopBits) {
    case 1: return "1.5";
    case 2: return "2";
    default: return "1";
  }
}

static void initBridge(UartBridge &b) {
  b.uart.setTX(b.txPin);
  b.uart.setRX(b.rxPin);
  b.uart.setFIFOSize(UART_RX_FIFO_SIZE);

  b.baud = 115200;
  b.dataBits = 8;
  b.parity = 0;
  b.stopBits = 0;
  b.uart.begin(b.baud, encodeSerialConfig(b.dataBits, b.parity, b.stopBits));
}

static void syncBridgeLineCoding(UartBridge &b) {
  const uint32_t hostBaud = b.usb.baud();
  if (hostBaud == 0) {
    return;
  }

  const uint8_t hostBits = b.usb.numbits();
  const uint8_t hostParity = b.usb.paritytype();
  const uint8_t hostStop = b.usb.stopbits();

  const uint8_t normBits = (hostBits >= 5 && hostBits <= 8) ? hostBits : 8;
  const uint8_t normParity = (hostParity <= 2) ? hostParity : 0;
  const uint8_t normStop = (hostStop <= 2) ? hostStop : 0;

  if (hostBaud != b.baud || normBits != b.dataBits ||
      normParity != b.parity || normStop != b.stopBits) {
    b.baud = hostBaud;
    b.dataBits = normBits;
    b.parity = normParity;
    b.stopBits = normStop;
    b.uart.begin(b.baud, encodeSerialConfig(b.dataBits, b.parity, b.stopBits));
  }
}

static void serviceBridge(UartBridge &b) {
  syncBridgeLineCoding(b);

  uint8_t buf[BRIDGE_CHUNK_SIZE];

  // USB -> UART (non-blocking)
  int usbAvail = b.usb.available();
  if (usbAvail > 0) {
    int uartSpace = b.uart.availableForWrite();
    if (uartSpace > 0) {
      size_t toRead = static_cast<size_t>(usbAvail);
      if (toRead > static_cast<size_t>(uartSpace)) {
        toRead = static_cast<size_t>(uartSpace);
      }
      if (toRead > sizeof(buf)) {
        toRead = sizeof(buf);
      }
      size_t n = b.usb.read(buf, toRead);
      if (n > 0) {
        b.uart.write(buf, n);
        b.txBytes += n;
        triggerActivityLed();
      }
    }
  }

  // UART -> USB (non-blocking)
  int uartAvail = b.uart.available();
  if (uartAvail > 0) {
    if (b.usb.dtr()) {
      int usbSpace = b.usb.availableForWrite();
      if (usbSpace > 0) {
        size_t toCopy = static_cast<size_t>(uartAvail);
        if (toCopy > static_cast<size_t>(usbSpace)) {
          toCopy = static_cast<size_t>(usbSpace);
        }
        if (toCopy > sizeof(buf)) {
          toCopy = sizeof(buf);
        }
        for (size_t i = 0; i < toCopy; ++i) {
          buf[i] = static_cast<uint8_t>(b.uart.read());
        }
        size_t written = b.usb.write(buf, toCopy);
        if (written > 0) {
          b.usb.flush();
          b.rxBytes += written;
          triggerActivityLed();
        }
      }
    } else {
      // Drop stale RX bytes while no terminal is connected
      while (b.uart.available() > 0) {
        (void)b.uart.read();
      }
    }
  }
}

// -----------------------------------------------------------------------------
// GPIO Control Helpers
// -----------------------------------------------------------------------------
static const char *gpioModeStr(GpioMode mode) {
  switch (mode) {
    case GpioMode::Input: return "IN";
    case GpioMode::InputPullup: return "IN_UP";
    case GpioMode::InputPulldown: return "IN_DOWN";
    case GpioMode::Output: return "OUT";
  }
  return "?";
}

static void applyGpioMode(uint8_t ch, GpioMode mode) {
  GpioChannel &g = gpios[ch];
  g.pulseActive = false;
  g.mode = mode;

  switch (mode) {
    case GpioMode::Input:
      pinMode(g.pin, INPUT);
      break;
    case GpioMode::InputPullup:
      pinMode(g.pin, INPUT_PULLUP);
      break;
    case GpioMode::InputPulldown:
      pinMode(g.pin, INPUT_PULLDOWN);
      break;
    case GpioMode::Output:
      // Pre-load output latch before enabling output driver to avoid glitches
      gpio_put(g.pin, g.outputLevel);
      pinMode(g.pin, OUTPUT);
      break;
  }
}

static void setGpioLevel(uint8_t ch, bool level) {
  GpioChannel &g = gpios[ch];
  g.pulseActive = false;
  g.outputLevel = level;
  gpio_put(g.pin, level);
  if (g.mode != GpioMode::Output) {
    g.mode = GpioMode::Output;
    pinMode(g.pin, OUTPUT);
  }
}

static bool readGpioLevel(uint8_t ch) {
  return digitalRead(gpios[ch].pin) != 0;
}

static void initGpios() {
  for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
    gpios[i].pin = GPIO_PINS[i];
    gpios[i].mode = GpioMode::Input;
    gpios[i].outputLevel = false;
    gpios[i].pulseActive = false;
    gpios[i].pulseReturnLevel = false;
    gpios[i].pulseEndMs = 0;
    pinMode(gpios[i].pin, INPUT);
  }
}

static void serviceGpioPulses() {
  const uint32_t now = millis();
  for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
    GpioChannel &g = gpios[i];
    if (g.pulseActive && static_cast<int32_t>(now - g.pulseEndMs) >= 0) {
      g.pulseActive = false;
      g.outputLevel = g.pulseReturnLevel;
      gpio_put(g.pin, g.outputLevel);
    }
  }
}

// -----------------------------------------------------------------------------
// CLI Parser & Commands (on CDC 0 / Serial)
// -----------------------------------------------------------------------------
static char cliBuf[CLI_BUF_SIZE];
static size_t cliLen = 0;
static bool cliEcho = true;
static bool cliWasConnected = false;
static bool cliLastWasCR = false;
static bool cliBannerPending = false;
static uint32_t cliBannerAtMs = 0;

static bool strEqualsIgnoreCase(const char *a, const char *b) {
  while (*a && *b) {
    if (tolower(static_cast<unsigned char>(*a)) !=
        tolower(static_cast<unsigned char>(*b))) {
      return false;
    }
    ++a;
    ++b;
  }
  return *a == '\0' && *b == '\0';
}

// Accepts channel index "0".."7" or pin name "gp6".."gp13"
static bool parseChannel(const char *tok, uint8_t &chOut) {
  if (!tok || !*tok) {
    return false;
  }

  if ((tok[0] == 'g' || tok[0] == 'G') && (tok[1] == 'p' || tok[1] == 'P')) {
    char *end = nullptr;
    long pin = strtol(tok + 2, &end, 10);
    if (end == tok + 2 || *end != '\0') {
      return false;
    }
    for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
      if (GPIO_PINS[i] == pin) {
        chOut = i;
        return true;
      }
    }
    return false;
  }

  char *end = nullptr;
  long idx = strtol(tok, &end, 10);
  if (end == tok || *end != '\0' || idx < 0 || idx >= NUM_GPIOS) {
    return false;
  }
  chOut = static_cast<uint8_t>(idx);
  return true;
}

static bool parseLevel(const char *tok, bool &levelOut) {
  if (strEqualsIgnoreCase(tok, "1") || strEqualsIgnoreCase(tok, "high") ||
      strEqualsIgnoreCase(tok, "hi") || strEqualsIgnoreCase(tok, "on")) {
    levelOut = true;
    return true;
  }
  if (strEqualsIgnoreCase(tok, "0") || strEqualsIgnoreCase(tok, "low") ||
      strEqualsIgnoreCase(tok, "lo") || strEqualsIgnoreCase(tok, "off")) {
    levelOut = false;
    return true;
  }
  return false;
}

static bool parseMode(const char *tok, GpioMode &modeOut) {
  if (strEqualsIgnoreCase(tok, "in") || strEqualsIgnoreCase(tok, "input") ||
      strEqualsIgnoreCase(tok, "hiz")) {
    modeOut = GpioMode::Input;
    return true;
  }
  if (strEqualsIgnoreCase(tok, "pullup") || strEqualsIgnoreCase(tok, "in_up") ||
      strEqualsIgnoreCase(tok, "up")) {
    modeOut = GpioMode::InputPullup;
    return true;
  }
  if (strEqualsIgnoreCase(tok, "pulldown") || strEqualsIgnoreCase(tok, "in_down") ||
      strEqualsIgnoreCase(tok, "down")) {
    modeOut = GpioMode::InputPulldown;
    return true;
  }
  if (strEqualsIgnoreCase(tok, "out") || strEqualsIgnoreCase(tok, "output")) {
    modeOut = GpioMode::Output;
    return true;
  }
  return false;
}

static bool parseMask(const char *tok, uint8_t &maskOut) {
  if (!tok || !*tok) {
    return false;
  }
  char *end = nullptr;
  unsigned long val = 0;
  if (tok[0] == '0' && (tok[1] == 'b' || tok[1] == 'B')) {
    val = strtoul(tok + 2, &end, 2);
    if (end == tok + 2 || *end != '\0' || val > 0xFF) {
      return false;
    }
  } else {
    val = strtoul(tok, &end, 0);
    if (end == tok || *end != '\0' || val > 0xFF) {
      return false;
    }
  }
  maskOut = static_cast<uint8_t>(val);
  return true;
}

static void printPrompt() {
  Serial.print("> ");
  Serial.flush();
}

static void printHelp() {
  Serial.println("\r\nPi Pico Multi-VCOM Debugger");
  Serial.println("  VCOM 0 (this port): GPIO CLI");
  Serial.println("  VCOM 1: UART0 Bridge (GP0=TX, GP1=RX)");
  Serial.println("  VCOM 2: UART1 Bridge (GP4=TX, GP5=RX)");
  Serial.println("  GPIOs:  ch 0..7 -> GP6..GP13 (accepts 0..7 or gp6..gp13)");
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  help                          Show this help");
  Serial.println("  status                        Show GPIO and UART bridge status");
  Serial.println("  mode <ch|all> <mode>          mode: in | pullup | pulldown | out");
  Serial.println("  set  <ch|all> <0|1|low|high>  Drive pin(s) LOW/HIGH (sets mode=out)");
  Serial.println("  get  [ch]                     Read channel level (or all + bitmask)");
  Serial.println("  toggle <ch|all>               Invert output level (sets mode=out)");
  Serial.println("  pulse <ch> <ms> [high|low]    Non-blocking pulse (1..60000 ms)");
  Serial.println("  mask <val>                    Set all 8 outputs (e.g. 0x55, 0b10101010)");
  Serial.println("  reset                         Return all 8 GPIOs to safe INPUT (high-Z)");
  Serial.println("  echo <on|off>                 Toggle terminal local echo");
  Serial.println("  bootsel                       Reboot into USB UF2 bootloader");
}

static void printStatus() {
  Serial.println("GPIOs:");
  uint8_t mask = 0;
  for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
    bool lvl = readGpioLevel(i);
    if (lvl) {
      mask |= static_cast<uint8_t>(1u << i);
    }
    Serial.printf("  ch%u (GP%-2u): mode=%-7s level=%u%s\r\n",
                  i,
                  gpios[i].pin,
                  gpioModeStr(gpios[i].mode),
                  lvl ? 1u : 0u,
                  gpios[i].pulseActive ? " [PULSING]" : "");
  }
  Serial.printf("  mask: 0x%02X (0b", mask);
  for (int b = NUM_GPIOS - 1; b >= 0; --b) {
    Serial.print((mask & (1u << b)) ? '1' : '0');
  }
  Serial.println(")");

  Serial.println("UART Bridges:");
  for (const UartBridge &b : bridges) {
    Serial.printf("  %s (TX=GP%u, RX=GP%u): %lu %u%c%s | host=%s | tx=%luB rx=%luB\r\n",
                  b.name,
                  b.txPin,
                  b.rxPin,
                  static_cast<unsigned long>(b.baud),
                  b.dataBits,
                  parityChar(b.parity),
                  stopBitsStr(b.stopBits),
                  b.usb.dtr() ? "connected" : "disconnected",
                  static_cast<unsigned long>(b.txBytes),
                  static_cast<unsigned long>(b.rxBytes));
  }
}

static void executeCliCommand(char *line) {
  char *argv[6];
  int argc = 0;

  char *p = line;
  while (*p && argc < 6) {
    while (*p && isspace(static_cast<unsigned char>(*p))) {
      ++p;
    }
    if (!*p) {
      break;
    }
    argv[argc++] = p;
    while (*p && !isspace(static_cast<unsigned char>(*p))) {
      ++p;
    }
    if (*p) {
      *p++ = '\0';
    }
  }

  if (argc == 0) {
    return;
  }

  const char *cmd = argv[0];

  if (strEqualsIgnoreCase(cmd, "help") || strcmp(cmd, "?") == 0) {
    printHelp();
    return;
  }

  if (strEqualsIgnoreCase(cmd, "status") || strEqualsIgnoreCase(cmd, "info")) {
    printStatus();
    return;
  }

  if (strEqualsIgnoreCase(cmd, "mode")) {
    if (argc != 3) {
      Serial.println("ERR: usage: mode <ch|all> <in|pullup|pulldown|out>");
      return;
    }
    GpioMode mode;
    if (!parseMode(argv[2], mode)) {
      Serial.println("ERR: invalid mode (use in, pullup, pulldown, out)");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "all")) {
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
        applyGpioMode(i, mode);
      }
      Serial.printf("OK: all GPIOs -> %s\r\n", gpioModeStr(mode));
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      Serial.println("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    applyGpioMode(ch, mode);
    Serial.printf("OK: ch%u (GP%u) -> %s\r\n", ch, gpios[ch].pin, gpioModeStr(mode));
    return;
  }

  if (strEqualsIgnoreCase(cmd, "set")) {
    if (argc != 3) {
      Serial.println("ERR: usage: set <ch|all> <0|1|low|high>");
      return;
    }
    bool level = false;
    if (!parseLevel(argv[2], level)) {
      Serial.println("ERR: invalid level (use 0, 1, low, high)");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "all")) {
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
        setGpioLevel(i, level);
      }
      Serial.printf("OK: all GPIOs = %u\r\n", level ? 1u : 0u);
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      Serial.println("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    setGpioLevel(ch, level);
    Serial.printf("OK: ch%u (GP%u) = %u\r\n", ch, gpios[ch].pin, level ? 1u : 0u);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "get")) {
    if (argc == 1) {
      uint8_t mask = 0;
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
        bool lvl = readGpioLevel(i);
        if (lvl) {
          mask |= static_cast<uint8_t>(1u << i);
        }
        Serial.printf("ch%u(GP%u)=%u ", i, gpios[i].pin, lvl ? 1u : 0u);
      }
      Serial.printf("| mask=0x%02X\r\n", mask);
      return;
    }
    if (argc == 2) {
      uint8_t ch = 0;
      if (!parseChannel(argv[1], ch)) {
        Serial.println("ERR: invalid channel (use 0..7 or gp6..gp13)");
        return;
      }
      bool lvl = readGpioLevel(ch);
      Serial.printf("ch%u (GP%u) = %u (%s)\r\n",
                    ch, gpios[ch].pin, lvl ? 1u : 0u, gpioModeStr(gpios[ch].mode));
      return;
    }
    Serial.println("ERR: usage: get [ch]");
    return;
  }

  if (strEqualsIgnoreCase(cmd, "toggle")) {
    if (argc != 2) {
      Serial.println("ERR: usage: toggle <ch|all>");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "all")) {
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
        bool next = (gpios[i].mode == GpioMode::Output) ? !gpios[i].outputLevel : !readGpioLevel(i);
        setGpioLevel(i, next);
      }
      Serial.println("OK: toggled all GPIOs");
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      Serial.println("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    bool next = (gpios[ch].mode == GpioMode::Output) ? !gpios[ch].outputLevel : !readGpioLevel(ch);
    setGpioLevel(ch, next);
    Serial.printf("OK: ch%u (GP%u) = %u\r\n", ch, gpios[ch].pin, next ? 1u : 0u);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "pulse")) {
    if (argc < 3 || argc > 4) {
      Serial.println("ERR: usage: pulse <ch> <ms> [high|low]");
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      Serial.println("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    char *end = nullptr;
    unsigned long ms = strtoul(argv[2], &end, 10);
    if (end == argv[2] || *end != '\0' || ms == 0 || ms > 60000) {
      Serial.println("ERR: duration must be 1..60000 ms");
      return;
    }

    bool activeLevel = false;
    bool returnLevel = false;
    if (argc == 4) {
      if (!parseLevel(argv[3], activeLevel)) {
        Serial.println("ERR: invalid polarity (use high/low or 1/0)");
        return;
      }
      returnLevel = !activeLevel;
    } else {
      returnLevel = (gpios[ch].mode == GpioMode::Output) ? gpios[ch].outputLevel : readGpioLevel(ch);
      activeLevel = !returnLevel;
    }

    setGpioLevel(ch, activeLevel);
    gpios[ch].pulseActive = true;
    gpios[ch].pulseReturnLevel = returnLevel;
    gpios[ch].pulseEndMs = millis() + static_cast<uint32_t>(ms);

    Serial.printf("OK: pulsing ch%u (GP%u) %s for %lu ms\r\n",
                  ch, gpios[ch].pin, activeLevel ? "HIGH" : "LOW", ms);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "mask")) {
    if (argc != 2) {
      Serial.println("ERR: usage: mask <0x00..0xFF | 0b00000000..0b11111111>");
      return;
    }
    uint8_t mask = 0;
    if (!parseMask(argv[1], mask)) {
      Serial.println("ERR: invalid 8-bit mask");
      return;
    }
    for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
      setGpioLevel(i, (mask & (1u << i)) != 0);
    }
    Serial.printf("OK: mask = 0x%02X\r\n", mask);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "reset")) {
    for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
      applyGpioMode(i, GpioMode::Input);
    }
    Serial.println("OK: all GPIOs reset to INPUT (high-Z)");
    return;
  }

  if (strEqualsIgnoreCase(cmd, "echo")) {
    if (argc != 2) {
      Serial.printf("echo is %s\r\n", cliEcho ? "on" : "off");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "on") || strcmp(argv[1], "1") == 0) {
      cliEcho = true;
      Serial.println("OK: echo on");
    } else if (strEqualsIgnoreCase(argv[1], "off") || strcmp(argv[1], "0") == 0) {
      cliEcho = false;
      Serial.println("OK: echo off");
    } else {
      Serial.println("ERR: usage: echo <on|off>");
    }
    return;
  }

  if (strEqualsIgnoreCase(cmd, "bootsel")) {
    Serial.println("Rebooting into USB UF2 bootloader...");
    Serial.flush();
    delay(50);
    rp2040.rebootToBootloader();
    return;
  }

  Serial.printf("ERR: unknown command '%s' (type 'help')\r\n", cmd);
}

static void serviceCli() {
  const bool connected = Serial.dtr() != 0;
  if (connected && !cliWasConnected) {
    cliWasConnected = true;
    cliLen = 0;
    cliLastWasCR = false;
    cliBannerPending = true;
    cliBannerAtMs = millis() + 50;
  } else if (!connected) {
    cliWasConnected = false;
    cliBannerPending = false;
  }

  if (cliBannerPending && static_cast<int32_t>(millis() - cliBannerAtMs) >= 0) {
    cliBannerPending = false;
    printHelp();
    printPrompt();
  }

  while (Serial.available() > 0) {
    int raw = Serial.read();
    if (raw < 0) {
      break;
    }
    char c = static_cast<char>(raw);
    triggerActivityLed();

    if (c == '\r') {
      cliLastWasCR = true;
      if (cliEcho) {
        Serial.print("\r\n");
      }
      cliBuf[cliLen] = '\0';
      executeCliCommand(cliBuf);
      cliLen = 0;
      printPrompt();
      continue;
    }

    if (c == '\n') {
      if (cliLastWasCR) {
        cliLastWasCR = false;
        continue;
      }
      if (cliEcho) {
        Serial.print("\r\n");
      }
      cliBuf[cliLen] = '\0';
      executeCliCommand(cliBuf);
      cliLen = 0;
      printPrompt();
      continue;
    }

    cliLastWasCR = false;

    if (c == '\b' || c == 0x7F) {
      if (cliLen > 0) {
        --cliLen;
        if (cliEcho) {
          Serial.print("\b \b");
          Serial.flush();
        }
      }
      continue;
    }

    if (c == 0x03) {  // Ctrl+C cancels current input line
      cliLen = 0;
      if (cliEcho) {
        Serial.print("^C\r\n");
      }
      printPrompt();
      continue;
    }

    if (isprint(static_cast<unsigned char>(c)) && cliLen < (CLI_BUF_SIZE - 1)) {
      cliBuf[cliLen++] = c;
      if (cliEcho) {
        Serial.write(static_cast<uint8_t>(c));
        Serial.flush();
      }
    }
  }
}

// -----------------------------------------------------------------------------
// Arduino Entry Points
// -----------------------------------------------------------------------------
void setup() {
#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
#endif

  initGpios();

  // Configure USB product name and register all 3 CDC ports.
  // CDC 0 (Serial) is already registered by TinyUSB_Device_Init() before setup().
  TinyUSBDevice.setProductDescriptor("Pi Pico Debugger");
  Serial.begin(115200);   // VCOM 0: GPIO CLI
  USBSer1.begin(115200);  // VCOM 1: UART0 Bridge
  USBSer2.begin(115200);  // VCOM 2: UART1 Bridge

  // Force clean re-enumeration so host sees all 3 CDC interfaces immediately
  TinyUSBDevice.detach();
  delay(50);
  TinyUSBDevice.attach();

  initBridge(bridges[0]);
  initBridge(bridges[1]);

#ifdef LED_BUILTIN
  digitalWrite(LED_BUILTIN, LOW);
#endif
}

void loop() {
  serviceBridge(bridges[0]);
  serviceBridge(bridges[1]);
  serviceCli();
  serviceGpioPulses();
  serviceStatusLed();
}
