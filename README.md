# Pico Sniffer for Viessmann Vitotronic 100

## Block diagram and architecture

![Pico Sniffer hardware overview](assets/PicoSniffer.png)

The aim is to add local, real-time monitoring to a Viessmann Vitotronic 100 without changing its original electronics or firmware. A Pico W listens to the existing display signals, decodes the digits and status LEDs, and makes them available on a local web page. The plan includes a 24-hour history and push alerts for warnings or faults.

The power supply connects to mains voltage, so use proper isolation and take care when working with the circuit.

## Web interface previews

### UI 1

![Pico Sniffer web interface 1](assets/UI1.jpeg)

### UI 2

![Pico Sniffer web interface 2](assets/UI2.jpeg)
