# Pico Sniffer for Viessmann Vitotronic 100

![Pico Sniffer hardware overview](assets/PicoSniffer.png)

A small project to capture and decode the display signals from a Viessmann Vitotronic 100. The Pico W listens to the clock and data lines, while a voltage divider adapts the 5 V signals to 3.3 V. The diagram also shows the controller's shift register and display drivers.

The power supply connects to mains voltage, so use proper isolation and take care when working with the circuit.
