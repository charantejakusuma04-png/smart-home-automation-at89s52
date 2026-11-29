# Smart Home Automation System using AT89S52

A bare-metal Embedded C project on an 8051 (AT89S52) that automates a model
home's door, light and fan, with Bluetooth control from a phone.

![Prototype](prototype-front.jpg)

## Features
- **Automatic door:** an HC-SR04 ultrasonic sensor detects a person within 10 cm and an SG90 servo opens the door (0 to 90 degrees). It closes about 2 seconds after the person leaves.
- **Automatic light:** an LDR read through the ADC0809 switches the light ON in the dark.
- **Automatic fan:** an LM35 read through the ADC0809 switches the fan ON at 30 C and OFF at 28 C (hysteresis).
- **Bluetooth control:** HC-05 at 9600 baud with the commands AUTO, MANUAL, LIGHT ON, LIGHT OFF, FAN ON, FAN OFF and STATUS.
- **LCD:** a 16x2 display in 4-bit mode shows temperature, fan, light, door and mode.

## Hardware
AT89S52 (11.0592 MHz), ADC0809, LDR, LM35, HC-SR04, SG90 servo, HC-05,
2-channel relay module, 16x2 LCD, and a separate 5 V supply for the servo and relay.

## Circuit diagram
![Circuit diagram](circuit-diagram.png)

## Pin map
![Pin table](pin-table.jpg)

## How it works
- **Timer 0** (Mode 2, interrupt): generates the ADC0809 clock on P3.7
- **Timer 1** (Mode 1): ultrasonic echo timing and servo pulses
- **Timer 2**: baud rate generator for UART
- A serial interrupt receives Bluetooth commands into a buffer
- In AUTO mode the sensors control the light and fan. In MANUAL mode the phone does. The door is automatic in both modes.

## Bluetooth commands
| Command | Action |
|---|---|
| AUTO | Light and fan work automatically |
| MANUAL | Phone controls light and fan |
| LIGHT ON / LIGHT OFF | Switch the light (Manual mode only) |
| FAN ON / FAN OFF | Switch the fan (Manual mode only) |
| STATUS | Reply with temperature, light, fan, door and mode |

## Photos
| Door open | Fan on |
|---|---|
| ![Door open](door-open.jpg) | ![Fan on](fan-on.jpg) |

| Inside wiring | Bluetooth STATUS reply |
|---|---|
| ![Wiring](wiring-inside.jpg) | ![Bluetooth](bluetooth-status.jpg) |

## Problems solved
- The servo vibrated on the board supply: used a separate 5 V supply with a common GND.
- The LCD got garbled when the relay switched: periodic LCD re-initialisation, a short delay after relay changes, capacitors and a separate relay supply.
- Too few pins: used the LCD in 4-bit mode.
- No clock for the ADC0809: generated one with a Timer 0 interrupt.

## Limitations and future work
- Temperature resolution is about 2 C because of the 8-bit ADC; an op-amp stage would improve it.
- Roof control, Wi-Fi or app control, and gas or smoke sensing are future scope.
- Tested with low-voltage DC loads only.

## Tools
Keil uVision (C51), AVRDUDESS with a USBasp programmer.

## Files
- Source code: [smart_home_main.c](smart_home_main.c)
- Compiled hex: [smart_home.hex](smart_home.hex)

## Author
Kusuma Charan Teja, B.Tech ECIE
