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

## Implementation notes & reliability fixes

The firmware is kept as a single-file MicroPython script (`main.py`) for direct deployment via Thonny. Several issues found during multi-day testing on the boiler required specific workarounds:

- **PIO-only capture (no Python GPIO IRQs):** Short `SEL1` pulses caused soft GPIO interrupts to drop frames and leave stale digits on screen. Moving both the 8-bit shift capture and the active-low `SEL` strobe check into a single 62.5 MHz RP2040 PIO state machine eliminated frame loss (0 dropped frames across millions of cycles).
- **Zero-fragmentation history & HTTPS alerts:** Periodic heap allocations from fast polling and cached JSON strings fragmented MicroPython's heap until mbedTLS failed with `ENOMEM` (`Errno 12`) on `ntfy.sh` alerts after a few hours. Separating 6 ms FIFO draining from 30 ms decoding, pre-allocating the 288-point history in fixed `array` ring buffers, streaming `/history` in small batches, and adding a GC + retry path resolved this.
- **24/7 Wi-Fi & HTTP recovery:** On Pico W (CYW43439), the radio can stop passing traffic after several hours while `isconnected()` still reports `True`, and stalled mobile clients can wedge `writer.drain()`. The watchdog task actively probes the router gateway, power-cycles the radio on silent failures, automatically rebinds the HTTP server after reconnects, enforces drain timeouts with a 3-client concurrency cap, and arms an 8 s hardware watchdog after a 15 s boot grace window (for easy Thonny recovery).

## Hardware & debug setup

| Control board (top) | Control board (bottom) | Bench debug setup |
| --- | --- | --- |
| ![PCB top](assets/PCBTOP.jpeg) | ![PCB bottom](assets/PCBBottom.jpeg) | ![Debug setup](assets/DebugSetup.jpeg) |

## Setup

1. Open [`main.py`](main.py) in Thonny with MicroPython for Raspberry Pi Pico.
2. Set `WIFI_SSID`, `WIFI_PASS`, and optionally `NTFY_TOPIC` near the top of the file.
3. Save `main.py` to the root of the Pico W so it starts on boot.

Use 3.3 V logic on the Pico W. The original control board uses 5 V levels, so a resistive divider or level shifter is required for each input. The power supply connects to mains voltage, so use proper isolation and take care when working with the circuit.

## Web interface

| Live readout & status LEDs | 24-hour chart & bus debug |
| --- | --- |
| ![Live readout and status LEDs](assets/UI1.jpeg) | ![24-hour temperature chart and debug panel](assets/UI2.jpeg) |
