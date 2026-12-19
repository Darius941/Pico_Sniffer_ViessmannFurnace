# Pico Sniffer for Viessmann Vitotronic 100

## Block diagram and architecture

![Pico Sniffer hardware overview](assets/PicoSniffer.png)

The aim is to add local, real-time monitoring to a Viessmann Vitotronic 100 without changing its original electronics or firmware. A Pico W listens to the existing display signals, decodes the digits and status LEDs, and makes them available on a local web page. The plan includes a 24-hour history and push alerts for warnings or faults.

The capture path is hardware-driven: RP2040 PIO reads the clock and data lines at 62.5 MHz, RX FIFO stores each 8-bit burst with its active select line, and MicroPython on the Pico W handles filtering, decoding and the web interface. This keeps the original boiler controller untouched while avoiding timing loss from software GPIO interrupts.

### Decoded data

The bus carries two multiplexed 7-segment digits and six status LEDs:

- `units` and `tens` are decoded into the displayed temperature or fault glyph.
- `pump`, `fan`, `flame`, `intervention`, `temperature`, and `temp_prot` represent the status LEDs.
- Raw bytes and bus health are exposed by the `/data` endpoint.
- Blink detection identifies the flame LED pattern, while consecutive frame checks reject glitches and multiplexing noise.
- Valid temperature readings are kept for the 24-hour circular history.

Bit mappings, active-low LED values and the full character tables are documented in [`protocol.md`](protocol.md).

## Hardware & Reverse Engineering

![Debug setup](assets/DebugSetup.jpeg)

![PCB top](assets/PCBTOP.jpeg)

![PCB bottom](assets/PCBBottom.jpeg)

The interface uses a level-matched, non-invasive connection to the existing 74HC164N bus. The real PCB and oscilloscope setup make it possible to validate signal timing, strobe behaviour and decoded display frames against the original controller.

## Setup

1. Open [`main.py`](main.py) in Thonny with MicroPython for Raspberry Pi Pico.
2. Set `WIFI_SSID`, `WIFI_PASS`, and optionally `NTFY_TOPIC` near the top of the file.
3. Save `main.py` to the root of the Pico W so it starts on boot.

Use 3.3 V logic on the Pico W. The original control board uses 5 V levels, so a resistive divider or level shifter is required for each input. The power supply connects to mains voltage, so use proper isolation and take care when working with the circuit.

## Web interface previews

### UI 1

![Pico Sniffer web interface 1](assets/UI1.jpeg)

### UI 2

![Pico Sniffer web interface 2](assets/UI2.jpeg)
