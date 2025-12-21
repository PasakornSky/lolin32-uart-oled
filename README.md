# Lolin32 UART to OLED (ESP-IDF)

Read text from UART and render it on the on-board SSD1306 OLED using I2C.

## Wiring

- OLED SDA: GPIO5
- OLED SCL: GPIO4
- OLED I2C address: 0x3C (default)

UART input uses UART0 (USB serial). The console log also uses UART0, so consider lowering log output or switching the console in menuconfig if you want a clean input stream.

## Build and Run (Step by Step)

1) Install ESP-IDF and export the environment:

```bash
. $HOME/esp/esp-idf/export.sh
```

2) Set the target once:

```bash
idf.py set-target esp32
```

3) Build:

```bash
./scripts/build.sh
```

4) Flash (replace the port if needed):

```bash
./scripts/flash.sh /dev/ttyUSB0
```

5) Monitor the serial output:

```bash
./scripts/monitor.sh /dev/ttyUSB0
```

6) Send text over UART (same USB serial). Each line you send is rendered to the OLED:

```bash
screen /dev/ttyUSB0 115200
```

## UART Commands

Commands start with `:` and are not rendered to the OLED.

- Connect to Wi-Fi and start HTTP server on port 80:

```text
:wifi ssid=YOUR_SSID password=YOUR_PASSWORD
```

When connected, `GET /` responds with `ok`.

## Debug

This uses the ESP-IDF GDB helper (requires a JTAG adapter):

```bash
./scripts/debug.sh /dev/ttyUSB0
```

## Notes

- The display is initialized for a 128x64 SSD1306.
- If your module uses a different I2C address (0x3D), update `OLED_ADDR` in `main/main.c`.
- To avoid UART0 log interference, use `idf.py menuconfig` and set `Component config -> ESP System Settings -> Channel for console output` to `None` or move to another UART.
