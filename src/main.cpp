#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <hardware/gpio.h>
#include <hardware/uart.h>
#include <hardware/watchdog.h>
#include <pico/mutex.h>
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static_assert(CFG_TUD_CDC >= 3, "CFG_TUD_CDC must be >= 3 in platformio.ini");

// Shared mutex defined in Adafruit_TinyUSB_rp2040.cpp guarding tud_task() in USB_TASK_IRQ.
// Holding this mutex around all tud_cdc_n_* calls prevents concurrent TinyUSB state
// corruption between loop() and the RP2040 USB task soft-IRQ.
extern mutex_t __usb_mutex;

struct UsbLock {
  UsbLock() { mutex_enter_blocking(&__usb_mutex); }
  ~UsbLock() { mutex_exit(&__usb_mutex); }
};

// -----------------------------------------------------------------------------
// Pin Assignments
// -----------------------------------------------------------------------------
static constexpr uint8_t UART0_TX_PIN = 0;  // GP0
static constexpr uint8_t UART0_RX_PIN = 1;  // GP1
static constexpr uint8_t UART1_TX_PIN = 4;  // GP4
static constexpr uint8_t UART1_RX_PIN = 5;  // GP5

static constexpr uint8_t NUM_GPIOS = 8;
static constexpr uint8_t GPIO_PINS[NUM_GPIOS] = {6, 7, 8, 9, 10, 11, 12, 13};

static constexpr size_t UART_RX_FIFO_SIZE = 4096;
static constexpr size_t TX_RING_SIZE      = 2048;  // Power of two
static constexpr size_t TX_RING_MASK      = TX_RING_SIZE - 1;
static constexpr size_t BRIDGE_CHUNK_SIZE = 128;
static constexpr size_t CLI_BUF_SIZE      = 128;
static constexpr size_t CLI_TX_RING_SIZE  = 2048;  // Power of two
static constexpr size_t CLI_TX_RING_MASK  = CLI_TX_RING_SIZE - 1;
static constexpr uint32_t WATCHDOG_MS     = 3000;

// -----------------------------------------------------------------------------
// USB CDC Virtual COM Ports
//   CDC 0 (Serial):  GPIO Control CLI (also keeps 1200-baud upload reset)
//   CDC 1 (USBSer1): UART0 Bridge (GP0 TX / GP1 RX)
//   CDC 2 (USBSer2): UART1 Bridge (GP4 TX / GP5 RX)
// -----------------------------------------------------------------------------
static Adafruit_USBD_CDC USBSer1;
static Adafruit_USBD_CDC USBSer2;

// -----------------------------------------------------------------------------
// Simple Byte Ring Buffer (Single-Core, Non-Blocking)
// -----------------------------------------------------------------------------
template <size_t N>
struct ByteRing {
  static_assert((N & (N - 1)) == 0, "ByteRing size must be a power of two");
  uint8_t data[N];
  size_t head = 0;
  size_t tail = 0;

  void clear() { head = tail = 0; }
  size_t count() const { return head - tail; }
  size_t freeSpace() const { return N - (head - tail); }
  bool empty() const { return head == tail; }

  size_t push(const uint8_t *src, size_t len) {
    size_t avail = freeSpace();
    if (len > avail) len = avail;
    if (len == 0) return 0;
    size_t h = head & (N - 1);
    size_t first = N - h;
    if (first > len) first = len;
    memcpy(data + h, src, first);
    if (len > first) {
      memcpy(data, src + first, len - first);
    }
    head += len;
    return len;
  }

  size_t peekChunk(const uint8_t *&ptrOut, size_t maxLen) const {
    size_t avail = count();
    if (avail == 0) {
      ptrOut = nullptr;
      return 0;
    }
    size_t t = tail & (N - 1);
    size_t contiguous = N - t;
    if (contiguous > avail) contiguous = avail;
    if (contiguous > maxLen) contiguous = maxLen;
    ptrOut = data + t;
    return contiguous;
  }

  void consume(size_t n) {
    size_t avail = count();
    if (n > avail) n = avail;
    tail += n;
  }
};

// -----------------------------------------------------------------------------
// UART Bridge State
// -----------------------------------------------------------------------------
struct UartBridge {
  const char *name;
  uint8_t cdcItf;
  SerialUART &uart;
  uart_inst_t *hw;
  uint8_t txPin;
  uint8_t rxPin;

  uint32_t baud;
  uint8_t dataBits;
  uint8_t parity;
  uint8_t stopBits;
  bool wasConnected;
  uint32_t rxBytes;  // UART -> USB
  uint32_t txBytes;  // USB -> UART
  ByteRing<TX_RING_SIZE> txRing;
};

static UartBridge bridges[2] = {
    {"UART0", 1, Serial1, uart0, UART0_TX_PIN, UART0_RX_PIN, 0, 0, 0, 0, false, 0, 0, {}},
    {"UART1", 2, Serial2, uart1, UART1_TX_PIN, UART1_RX_PIN, 0, 0, 0, 0, false, 0, 0, {}},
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
// Non-Blocking CLI Output Buffer (CDC 0)
// -----------------------------------------------------------------------------
static ByteRing<CLI_TX_RING_SIZE> cliTxRing;

static void cliWriteBytes(const uint8_t *data, size_t len) {
  if (len == 0) return;
  cliTxRing.push(data, len);
}

static void cliPrint(const char *s) {
  if (!s) return;
  cliWriteBytes(reinterpret_cast<const uint8_t *>(s), strlen(s));
}

static void cliPrintln(const char *s = "") {
  cliPrint(s);
  cliPrint("\r\n");
}

static void cliPrintf(const char *fmt, ...) {
  char tmp[192];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  if (n > 0) {
    size_t len = static_cast<size_t>(n);
    if (len >= sizeof(tmp)) len = sizeof(tmp) - 1;
    cliWriteBytes(reinterpret_cast<const uint8_t *>(tmp), len);
  }
}

static void pumpCliTx() {
  UsbLock lock;
  if (!tud_cdc_n_connected(0)) {
    if (!cliTxRing.empty()) {
      cliTxRing.clear();
    }
    tud_cdc_n_write_clear(0);
    return;
  }

  bool wroteAny = false;
  while (!cliTxRing.empty()) {
    uint32_t space = tud_cdc_n_write_available(0);
    if (space == 0) break;

    const uint8_t *ptr = nullptr;
    size_t chunk = cliTxRing.peekChunk(ptr, space);
    if (chunk == 0) break;

    uint32_t written = tud_cdc_n_write(0, ptr, static_cast<uint32_t>(chunk));
    if (written == 0) break;

    cliTxRing.consume(written);
    wroteAny = true;
  }

  if (wroteAny) {
    tud_cdc_n_write_flush(0);
  }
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

  switch (parity) {
    case 1: cfg |= SERIAL_PARITY_ODD; break;
    case 2: cfg |= SERIAL_PARITY_EVEN; break;
    default: cfg |= SERIAL_PARITY_NONE; break;
  }

  switch (stopBits) {
    case 1:
    case 2: cfg |= SERIAL_STOP_BIT_2; break;
    default: cfg |= SERIAL_STOP_BIT_1; break;
  }

  return cfg;
}

static uart_parity_t toSdkParity(uint8_t parity) {
  switch (parity) {
    case 1: return UART_PARITY_ODD;
    case 2: return UART_PARITY_EVEN;
    default: return UART_PARITY_NONE;
  }
}

static uint toSdkStopBits(uint8_t stopBits) {
  return (stopBits == 1 || stopBits == 2) ? 2u : 1u;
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
  b.wasConnected = false;
  b.txRing.clear();
  b.uart.begin(b.baud, encodeSerialConfig(b.dataBits, b.parity, b.stopBits));
}

// Reconfigure UART baud/format in-place without tearing down IRQs or reallocating FIFOs
static void applyBridgeLineCoding(UartBridge &b, const cdc_line_coding_t &coding) {
  const uint32_t hostBaud = coding.bit_rate;
  if (hostBaud < 300 || hostBaud > 3000000) {
    return;
  }

  const uint8_t normBits = (coding.data_bits >= 5 && coding.data_bits <= 8) ? coding.data_bits : 8;
  const uint8_t normParity = (coding.parity <= 2) ? coding.parity : 0;
  const uint8_t normStop = (coding.stop_bits <= 2) ? coding.stop_bits : 0;

  if (hostBaud != b.baud) {
    b.baud = hostBaud;
    uart_set_baudrate(b.hw, b.baud);
  }
  if (normBits != b.dataBits || normParity != b.parity || normStop != b.stopBits) {
    b.dataBits = normBits;
    b.parity = normParity;
    b.stopBits = normStop;
    uart_set_format(b.hw, b.dataBits, toSdkStopBits(b.stopBits), toSdkParity(b.parity));
  }
}

// Push buffered USB->UART bytes directly into the 32-byte PL011 TX FIFO without blocking
static void drainTxRingToUart(UartBridge &b) {
  size_t pushed = 0;
  while (!b.txRing.empty() && uart_is_writable(b.hw) && pushed < 64) {
    const uint8_t *ptr = nullptr;
    size_t chunk = b.txRing.peekChunk(ptr, 32);
    size_t sent = 0;
    while (sent < chunk && uart_is_writable(b.hw)) {
      uart_get_hw(b.hw)->dr = ptr[sent++];
    }
    if (sent == 0) break;
    b.txRing.consume(sent);
    b.txBytes += sent;
    pushed += sent;
  }
  if (pushed > 0) {
    triggerActivityLed();
  }
}

static void serviceBridge(UartBridge &b) {
  uint8_t buf[BRIDGE_CHUNK_SIZE];
  bool connected = false;
  cdc_line_coding_t coding = {};

  // 1. Snapshot CDC line state/coding and pull USB RX bytes into txRing under UsbLock
  {
    UsbLock lock;
    connected = tud_cdc_n_connected(b.cdcItf);
    tud_cdc_n_get_line_coding(b.cdcItf, &coding);

    // On disconnect, drop any stale USB TX bytes so next open starts clean
    if (!connected && b.wasConnected) {
      tud_cdc_n_write_clear(b.cdcItf);
    }

    uint32_t usbAvail = tud_cdc_n_available(b.cdcItf);
    if (usbAvail > 0) {
      size_t space = b.txRing.freeSpace();
      if (space > 0) {
        size_t toRead = usbAvail;
        if (toRead > space) toRead = space;
        if (toRead > sizeof(buf)) toRead = sizeof(buf);
        uint32_t got = tud_cdc_n_read(b.cdcItf, buf, static_cast<uint32_t>(toRead));
        if (got > 0) {
          b.txRing.push(buf, got);
        }
      }
    }
  }

  b.wasConnected = connected;
  applyBridgeLineCoding(b, coding);

  // 2. Drain USB->UART ring into hardware PL011 TX FIFO (non-blocking)
  drainTxRingToUart(b);

  // 3. UART -> USB (bounded, strictly non-blocking)
  int uartAvail = b.uart.available();
  if (uartAvail > 0) {
    if (connected) {
      uint32_t usbSpace = 0;
      {
        UsbLock lock;
        usbSpace = tud_cdc_n_write_available(b.cdcItf);
      }
      if (usbSpace > 0) {
        size_t toCopy = static_cast<size_t>(uartAvail);
        if (toCopy > usbSpace) toCopy = usbSpace;
        if (toCopy > sizeof(buf)) toCopy = sizeof(buf);

        for (size_t i = 0; i < toCopy; ++i) {
          buf[i] = static_cast<uint8_t>(b.uart.read());
        }

        uint32_t written = 0;
        {
          UsbLock lock;
          if (tud_cdc_n_connected(b.cdcItf)) {
            written = tud_cdc_n_write(b.cdcItf, buf, static_cast<uint32_t>(toCopy));
            if (written > 0) {
              tud_cdc_n_write_flush(b.cdcItf);
            }
          }
        }
        if (written > 0) {
          b.rxBytes += written;
          triggerActivityLed();
        }
      }
    } else {
      // Bounded drain of stale RX bytes while no terminal is connected so a noisy
      // target UART can never starve the other VCOM ports or USB stack.
      size_t toDrop = static_cast<size_t>(uartAvail);
      if (toDrop > 256) toDrop = 256;
      for (size_t i = 0; i < toDrop; ++i) {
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

static bool parseChannel(const char *tok, uint8_t &chOut) {
  if (!tok || !*tok) return false;

  if ((tok[0] == 'g' || tok[0] == 'G') && (tok[1] == 'p' || tok[1] == 'P')) {
    char *end = nullptr;
    long pin = strtol(tok + 2, &end, 10);
    if (end == tok + 2 || *end != '\0') return false;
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
  if (end == tok || *end != '\0' || idx < 0 || idx >= NUM_GPIOS) return false;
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
  if (!tok || !*tok) return false;
  char *end = nullptr;
  unsigned long val = 0;
  if (tok[0] == '0' && (tok[1] == 'b' || tok[1] == 'B')) {
    val = strtoul(tok + 2, &end, 2);
    if (end == tok + 2 || *end != '\0' || val > 0xFF) return false;
  } else {
    val = strtoul(tok, &end, 0);
    if (end == tok || *end != '\0' || val > 0xFF) return false;
  }
  maskOut = static_cast<uint8_t>(val);
  return true;
}

static void printPrompt() {
  cliPrint("> ");
}

static void printHelp() {
  cliPrintln("\r\nPi Pico Multi-VCOM Debugger");
  cliPrintln("  VCOM 0 (this port): GPIO CLI");
  cliPrintln("  VCOM 1: UART0 Bridge (GP0=TX, GP1=RX)");
  cliPrintln("  VCOM 2: UART1 Bridge (GP4=TX, GP5=RX)");
  cliPrintln("  GPIOs:  ch 0..7 -> GP6..GP13 (accepts 0..7 or gp6..gp13)");
  cliPrintln();
  cliPrintln("Commands:");
  cliPrintln("  help                          Show this help");
  cliPrintln("  status                        Show GPIO and UART bridge status");
  cliPrintln("  mode <ch|all> <mode>          mode: in | pullup | pulldown | out");
  cliPrintln("  set  <ch|all> <0|1|low|high>  Drive pin(s) LOW/HIGH (sets mode=out)");
  cliPrintln("  get  [ch]                     Read channel level (or all + bitmask)");
  cliPrintln("  toggle <ch|all>               Invert output level (sets mode=out)");
  cliPrintln("  pulse <ch> <ms> [high|low]    Non-blocking pulse (1..60000 ms)");
  cliPrintln("  mask <val>                    Set all 8 outputs (e.g. 0x55, 0b10101010)");
  cliPrintln("  reset                         Return all 8 GPIOs to safe INPUT (high-Z)");
  cliPrintln("  echo <on|off>                 Toggle terminal local echo");
  cliPrintln("  bootsel                       Reboot into USB UF2 bootloader");
}

static void printStatus() {
  cliPrintln("GPIOs:");
  uint8_t mask = 0;
  for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
    bool lvl = readGpioLevel(i);
    if (lvl) {
      mask |= static_cast<uint8_t>(1u << i);
    }
    cliPrintf("  ch%u (GP%-2u): mode=%-7s level=%u%s\r\n",
              i,
              gpios[i].pin,
              gpioModeStr(gpios[i].mode),
              lvl ? 1u : 0u,
              gpios[i].pulseActive ? " [PULSING]" : "");
  }
  char bits[9];
  for (int b = 0; b < NUM_GPIOS; ++b) {
    bits[b] = (mask & (1u << (NUM_GPIOS - 1 - b))) ? '1' : '0';
  }
  bits[8] = '\0';
  cliPrintf("  mask: 0x%02X (0b%s)\r\n", mask, bits);

  cliPrintln("UART Bridges:");
  for (const UartBridge &b : bridges) {
    cliPrintf("  %s (TX=GP%u, RX=GP%u): %lu %u%c%s | host=%s | tx=%luB rx=%luB\r\n",
              b.name,
              b.txPin,
              b.rxPin,
              static_cast<unsigned long>(b.baud),
              b.dataBits,
              parityChar(b.parity),
              stopBitsStr(b.stopBits),
              b.wasConnected ? "connected" : "disconnected",
              static_cast<unsigned long>(b.txBytes),
              static_cast<unsigned long>(b.rxBytes));
  }
}

static void executeCliCommand(char *line) {
  char *argv[6];
  int argc = 0;

  char *p = line;
  while (*p && argc < 6) {
    while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
    if (!*p) break;
    argv[argc++] = p;
    while (*p && !isspace(static_cast<unsigned char>(*p))) ++p;
    if (*p) *p++ = '\0';
  }

  if (argc == 0) return;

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
      cliPrintln("ERR: usage: mode <ch|all> <in|pullup|pulldown|out>");
      return;
    }
    GpioMode mode;
    if (!parseMode(argv[2], mode)) {
      cliPrintln("ERR: invalid mode (use in, pullup, pulldown, out)");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "all")) {
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) applyGpioMode(i, mode);
      cliPrintf("OK: all GPIOs -> %s\r\n", gpioModeStr(mode));
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      cliPrintln("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    applyGpioMode(ch, mode);
    cliPrintf("OK: ch%u (GP%u) -> %s\r\n", ch, gpios[ch].pin, gpioModeStr(mode));
    return;
  }

  if (strEqualsIgnoreCase(cmd, "set")) {
    if (argc != 3) {
      cliPrintln("ERR: usage: set <ch|all> <0|1|low|high>");
      return;
    }
    bool level = false;
    if (!parseLevel(argv[2], level)) {
      cliPrintln("ERR: invalid level (use 0, 1, low, high)");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "all")) {
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) setGpioLevel(i, level);
      cliPrintf("OK: all GPIOs = %u\r\n", level ? 1u : 0u);
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      cliPrintln("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    setGpioLevel(ch, level);
    cliPrintf("OK: ch%u (GP%u) = %u\r\n", ch, gpios[ch].pin, level ? 1u : 0u);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "get")) {
    if (argc == 1) {
      uint8_t mask = 0;
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
        bool lvl = readGpioLevel(i);
        if (lvl) mask |= static_cast<uint8_t>(1u << i);
        cliPrintf("ch%u(GP%u)=%u ", i, gpios[i].pin, lvl ? 1u : 0u);
      }
      cliPrintf("| mask=0x%02X\r\n", mask);
      return;
    }
    if (argc == 2) {
      uint8_t ch = 0;
      if (!parseChannel(argv[1], ch)) {
        cliPrintln("ERR: invalid channel (use 0..7 or gp6..gp13)");
        return;
      }
      bool lvl = readGpioLevel(ch);
      cliPrintf("ch%u (GP%u) = %u (%s)\r\n",
                ch, gpios[ch].pin, lvl ? 1u : 0u, gpioModeStr(gpios[ch].mode));
      return;
    }
    cliPrintln("ERR: usage: get [ch]");
    return;
  }

  if (strEqualsIgnoreCase(cmd, "toggle")) {
    if (argc != 2) {
      cliPrintln("ERR: usage: toggle <ch|all>");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "all")) {
      for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
        bool next = (gpios[i].mode == GpioMode::Output) ? !gpios[i].outputLevel : !readGpioLevel(i);
        setGpioLevel(i, next);
      }
      cliPrintln("OK: toggled all GPIOs");
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      cliPrintln("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    bool next = (gpios[ch].mode == GpioMode::Output) ? !gpios[ch].outputLevel : !readGpioLevel(ch);
    setGpioLevel(ch, next);
    cliPrintf("OK: ch%u (GP%u) = %u\r\n", ch, gpios[ch].pin, next ? 1u : 0u);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "pulse")) {
    if (argc < 3 || argc > 4) {
      cliPrintln("ERR: usage: pulse <ch> <ms> [high|low]");
      return;
    }
    uint8_t ch = 0;
    if (!parseChannel(argv[1], ch)) {
      cliPrintln("ERR: invalid channel (use 0..7 or gp6..gp13)");
      return;
    }
    char *end = nullptr;
    unsigned long ms = strtoul(argv[2], &end, 10);
    if (end == argv[2] || *end != '\0' || ms == 0 || ms > 60000) {
      cliPrintln("ERR: duration must be 1..60000 ms");
      return;
    }

    bool activeLevel = false;
    bool returnLevel = false;
    if (argc == 4) {
      if (!parseLevel(argv[3], activeLevel)) {
        cliPrintln("ERR: invalid polarity (use high/low or 1/0)");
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

    cliPrintf("OK: pulsing ch%u (GP%u) %s for %lu ms\r\n",
              ch, gpios[ch].pin, activeLevel ? "HIGH" : "LOW", ms);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "mask")) {
    if (argc != 2) {
      cliPrintln("ERR: usage: mask <0x00..0xFF | 0b00000000..0b11111111>");
      return;
    }
    uint8_t mask = 0;
    if (!parseMask(argv[1], mask)) {
      cliPrintln("ERR: invalid 8-bit mask");
      return;
    }
    for (uint8_t i = 0; i < NUM_GPIOS; ++i) {
      setGpioLevel(i, (mask & (1u << i)) != 0);
    }
    cliPrintf("OK: mask = 0x%02X\r\n", mask);
    return;
  }

  if (strEqualsIgnoreCase(cmd, "reset")) {
    for (uint8_t i = 0; i < NUM_GPIOS; ++i) applyGpioMode(i, GpioMode::Input);
    cliPrintln("OK: all GPIOs reset to INPUT (high-Z)");
    return;
  }

  if (strEqualsIgnoreCase(cmd, "echo")) {
    if (argc != 2) {
      cliPrintf("echo is %s\r\n", cliEcho ? "on" : "off");
      return;
    }
    if (strEqualsIgnoreCase(argv[1], "on") || strcmp(argv[1], "1") == 0) {
      cliEcho = true;
      cliPrintln("OK: echo on");
    } else if (strEqualsIgnoreCase(argv[1], "off") || strcmp(argv[1], "0") == 0) {
      cliEcho = false;
      cliPrintln("OK: echo off");
    } else {
      cliPrintln("ERR: usage: echo <on|off>");
    }
    return;
  }

  if (strEqualsIgnoreCase(cmd, "bootsel")) {
    cliPrintln("Rebooting into USB UF2 bootloader...");
    pumpCliTx();
    for (int i = 0; i < 10; ++i) {
      {
        UsbLock lock;
        tud_task();
      }
      delay(5);
    }
    rp2040.rebootToBootloader();
    return;
  }

  cliPrintf("ERR: unknown command '%s' (type 'help')\r\n", cmd);
}

static void serviceCli() {
  bool connected = false;
  uint8_t rxTmp[64];
  uint32_t rxCount = 0;

  {
    UsbLock lock;
    connected = tud_cdc_n_connected(0);
    if (connected) {
      uint32_t avail = tud_cdc_n_available(0);
      if (avail > 0) {
        if (avail > sizeof(rxTmp)) avail = sizeof(rxTmp);
        rxCount = tud_cdc_n_read(0, rxTmp, avail);
      }
    } else {
      if (tud_cdc_n_available(0) > 0) {
        tud_cdc_n_read_flush(0);
      }
    }
  }

  if (connected && !cliWasConnected) {
    cliWasConnected = true;
    cliLen = 0;
    cliLastWasCR = false;
    cliTxRing.clear();
    cliBannerPending = true;
    cliBannerAtMs = millis() + 50;
  } else if (!connected) {
    cliWasConnected = false;
    cliBannerPending = false;
    cliTxRing.clear();
    return;
  }

  if (cliBannerPending && static_cast<int32_t>(millis() - cliBannerAtMs) >= 0) {
    cliBannerPending = false;
    cliPrintln("Pi Pico Multi-VCOM Debugger (type 'help')");
    printPrompt();
  }

  for (uint32_t i = 0; i < rxCount; ++i) {
    char c = static_cast<char>(rxTmp[i]);
    triggerActivityLed();

    if (c == '\r') {
      cliLastWasCR = true;
      if (cliEcho) cliPrint("\r\n");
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
      if (cliEcho) cliPrint("\r\n");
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
        if (cliEcho) cliPrint("\b \b");
      }
      continue;
    }

    if (c == 0x03) {
      cliLen = 0;
      if (cliEcho) cliPrint("^C\r\n");
      printPrompt();
      continue;
    }

    if (isprint(static_cast<unsigned char>(c)) && cliLen < (CLI_BUF_SIZE - 1)) {
      cliBuf[cliLen++] = c;
      if (cliEcho) {
        cliWriteBytes(reinterpret_cast<const uint8_t *>(&c), 1);
      }
    }
  }

  pumpCliTx();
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

  // Enable RP2040 hardware watchdog so any unforeseen USB/driver stall self-recovers
  watchdog_enable(WATCHDOG_MS, true);

#ifdef LED_BUILTIN
  digitalWrite(LED_BUILTIN, LOW);
#endif
}

void loop() {
  watchdog_update();
  serviceBridge(bridges[0]);
  serviceBridge(bridges[1]);
  serviceCli();
  serviceGpioPulses();
  serviceStatusLed();

  // Pump TinyUSB under __usb_mutex so any packet skipped by USB_TASK_IRQ while
  // loop() held the mutex is serviced immediately.
  {
    UsbLock lock;
    tud_task();
  }
}
