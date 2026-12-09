# Pi Pico Multi-VCOM Debugger

Raspberry Pi Pico (RP2040) firmware exposing **3 USB CDC Virtual COM ports** over a single USB connection using Earle Philhower's `arduino-pico` core and Adafruit TinyUSB:

- **2× USB-to-UART bridges** (`UART0` and `UART1`) with automatic host line-coding sync (baud rate, data bits, parity, stop bits)
- **1× GPIO Control CLI** for controlling and reading **8 GPIOs** (`GP6`–`GP13`) with non-blocking pulse generation

---

## USB Virtual COM Ports

When connected to a host PC, the Pico enumerates as **Pi Pico Debugger** with three sequential COM/TTY ports:

| VCOM Index | Firmware Instance | Function | Notes |
|---|---|---|---|
| **VCOM 0** (1st port) | `Serial` | **GPIO Control CLI** | Also handles PlatformIO 1200-baud auto-reset into bootloader |
| **VCOM 1** (2nd port) | `USBSer1` | **UART0 Bridge** (`Serial1`) | Non-blocking bridge; auto-syncs host baud/format; 2 KB RX FIFO |
| **VCOM 2** (3rd port) | `USBSer2` | **UART1 Bridge** (`Serial2`) | Non-blocking bridge; auto-syncs host baud/format; 2 KB RX FIFO |

> **Note:** Opening VCOM 1 or VCOM 2 at 1200 baud will **not** trigger a bootloader reset—only VCOM 0 does.

---

## Pinout

All signals use **3.3 V CMOS logic** (not 5 V tolerant) and sit on the left side of the Pico header (pins 1–18).

### UART Bridges

| Interface | Signal | Pico GPIO | Physical Pin | Notes |
|---|---|---|---|---|
| **UART0** (VCOM 1) | TX (Pico out → target RX) | `GP0` | Pin 1 | Default 115200 8N1; follows host settings |
| **UART0** (VCOM 1) | RX (Pico in ← target TX) | `GP1` | Pin 2 | 2048-byte IRQ RX FIFO |
| — | GND | `GND` | Pin 3 | Common ground reference |
| **UART1** (VCOM 2) | TX (Pico out → target RX) | `GP4` | Pin 6 | Default 115200 8N1; follows host settings |
| **UART1** (VCOM 2) | RX (Pico in ← target TX) | `GP5` | Pin 7 | 2048-byte IRQ RX FIFO |
| — | GND | `GND` | Pin 8 | Common ground reference |

### 8-Channel GPIO Bank (Controlled via VCOM 0)

| Channel | Bit Mask | Pico GPIO | Physical Pin | Boot State |
|---|---|---|---|---|
| `0` | `0x01` (bit 0) | `GP6` | Pin 9 | `INPUT` (high-Z) |
| `1` | `0x02` (bit 1) | `GP7` | Pin 10 | `INPUT` (high-Z) |
| `2` | `0x04` (bit 2) | `GP8` | Pin 11 | `INPUT` (high-Z) |
| `3` | `0x08` (bit 3) | `GP9` | Pin 12 | `INPUT` (high-Z) |
| — | — | `GND` | Pin 13 | Ground |
| `4` | `0x10` (bit 4) | `GP10` | Pin 14 | `INPUT` (high-Z) |
| `5` | `0x20` (bit 5) | `GP11` | Pin 15 | `INPUT` (high-Z) |
| `6` | `0x40` (bit 6) | `GP12` | Pin 16 | `INPUT` (high-Z) |
| `7` | `0x80` (bit 7) | `GP13` | Pin 17 | `INPUT` (high-Z) |
| — | — | `GND` | Pin 18 | Ground |

### Status LED

- **Onboard LED (`GP25` / `LED_BUILTIN`)**: Runs a non-blocking double-beat ("lub-dub") heartbeat every 1.5 s (80 ms ON, 120 ms OFF, 80 ms ON, 1220 ms OFF) and flashes briefly on UART or CLI traffic.

### GPIO Safety & Behavior

- All 8 GPIOs boot in `INPUT` (high-Z) mode so attached targets are not driven unexpectedly on power-up.
- Switching a pin to output pre-loads the output latch (`gpio_put`) before enabling the output driver (`OUTPUT`) to prevent output glitches.
- `pulse` commands use non-blocking timers so both UART bridges continue streaming at full speed during pulses, and multiple channels can pulse simultaneously.

---

## CLI Interface (VCOM 0)

Connect to **VCOM 0** with any serial terminal (PuTTY, Tera Term, `pio device monitor`, `minicom`, Python `pyserial`, etc.) at any baud rate (e.g. `115200 8N1`, DTR asserted). A help banner and `> ` prompt appear automatically on connect.

- **Line endings:** `\r`, `\n`, and `\r\n` are all accepted.
- **Case sensitivity:** Commands and arguments are case-insensitive.
- **Channel addressing:** Every `<ch>` argument accepts either a channel index (`0`–`7`) or a Pico GPIO name (`gp6`–`gp13`).
- **Editing keys:** `Backspace`/`Del` erases characters; `Ctrl+C` cancels the current input line.

### Command Reference

| Command | Arguments | Description |
|---|---|---|
| `help` / `?` | — | Print pinout summary and command list |
| `status` / `info` | — | Show all 8 GPIO modes, levels, bitmask, active pulses, plus UART0/UART1 settings, host connection state, and RX/TX byte counters |
| `mode` | `<ch\|all> <in\|pullup\|pulldown\|out>` | Configure pin direction/pull resistor (`in`/`input`/`hiz`, `pullup`/`in_up`/`up`, `pulldown`/`in_down`/`down`, `out`/`output`) |
| `set` | `<ch\|all> <0\|1\|low\|high>` | Drive pin(s) LOW or HIGH (`0`/`low`/`lo`/`off`, `1`/`high`/`hi`/`on`); automatically sets mode to `OUT` |
| `get` | `[ch]` | Read logic level of a single channel, or all 8 channels with an 8-bit hex bitmask if omitted |
| `toggle` | `<ch\|all>` | Invert pin output state; automatically sets mode to `OUT` |
| `pulse` | `<ch> <ms> [high\|low]` | Non-blocking pulse for `1`–`60000` ms. If `[high\|low]` is specified, drives that level then returns to its inverse; if omitted, inverts the current level for `<ms>` then returns |
| `mask` | `<val>` | Set all 8 channels to `OUT` and write an 8-bit mask (supports decimal, hex `0x..`, or binary `0b..`; bit 0 = `ch0`/`GP6`, bit 7 = `ch7`/`GP13`) |
| `reset` | — | Cancel any active pulses and return all 8 GPIOs to safe `INPUT` (high-Z) |
| `echo` | `[on\|off]` | Query or toggle local character echo (default `on`; turn `off` for automated scripts) |
| `bootsel` | — | Reboot the Pico into the USB UF2 bootloader (`RPI-RP2`) |

### Examples

```text
> status
> mode 0 pullup
> get 0
> set gp6 high
> pulse 0 100 low        # Active-low 100 ms reset pulse on ch0 (GP6)
> mask 0b00001111        # Drive ch0..ch3 HIGH, ch4..ch7 LOW
> mask 0x55              # Alternating outputs across GP6..GP13
> toggle all
> reset                  # Return all 8 pins to safe high-Z input
```

---

## UART Bridge Details

- Both UART bridges dynamically track the host's USB CDC line coding (`SET_LINE_CODING`):
  - **Baud rate:** Any baud rate supported by the RP2040 UART peripheral
  - **Data bits:** `5`, `6`, `7`, or `8`
  - **Parity:** None (`N`), Odd (`O`), or Even (`E`)
  - **Stop bits:** `1` or `2` (`1.5` maps to `2` on RP2040 hardware)
- Data forwarding is fully non-blocking on both ports; a stalled terminal on one port will not block the other UART or the GPIO CLI.
- While no host terminal is connected (`DTR = 0`), incoming UART RX bytes are drained so stale buffered data does not spill out when a terminal later connects.

---

## Building & Flashing

This project uses PlatformIO with `maxgerhardt/platform-raspberrypi` (`board_build.core = earlephilhower`) and TinyUSB (`-DUSE_TINYUSB`, `-DCFG_TUD_CDC=3`).

```powershell
# Build firmware (.elf and .uf2)
pio run

# Upload firmware
pio run -t upload
```

- **First flash:** Hold the **BOOTSEL** button while plugging in the Pico and copy `.pio/build/pico/firmware.uf2` onto the `RPI-RP2` drive (or run `pio run -t upload`).
- **Subsequent flashes:** Use `pio run -t upload` (triggers 1200-baud reset on VCOM 0) or run `bootsel` from the CLI.
