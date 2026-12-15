# E30-Idle-Controller
Replacement for stock BMW E30 idle computer using a custom interface PCB and an ESP32 development board. This system has been designed to work with the L-Jetronic M10B18 engine in the early model BMW E30. To adapt this to work with an M20B27 325e E30, the pinout of the main connector will need to be updated if not changed in some areas entirely due to differences between the Motronic and L-Jetronic systems. LIkewise, the PID coefficients will also very likely be entirely different for an M20 engine. 


---
---
## Materials
This project is designed to work with an ESP32 Devkit V1 which can be purchased [here](https://www.amazon.com/ELEGOO-ESP-WROOM-32-Development-Bluetooth-Microcontroller/dp/B0D8T53CQ5/ref=sr_1_3). The devkit can be soldered or socketed directly to the PCB contained in the KiCad files in this project. The BOM for the PCB can be found in the KiCad file. 

This project was made using the arduino IDE to program the ESP32. It makes use of the [Arduino-PID-Library](https://github.com/br3ttb/Arduino-PID-Library). 

## Operation
If the ESP32 board is connected to a computer via USB, the built in regulator will power the ESP32 rather than the regulator on the interface PCB. This is the purpose for SW1 on the interface board. In this case, a jumper can be placed on pins 1 and 3 (does not connect power from the built in regulator to the ESP32). If the unit is being run as a standalone without being connected to a computer via USB, connect pins 2 and 3 to power the ESP32. 

<img width="141" height="233" alt="image" src="https://github.com/user-attachments/assets/8e819d9c-0cdd-460d-be55-477d2d4b4782" />

### Rotary Encoder
There are also provisions for a button and a rotary encoder both on the interface board and in the code. This allows for on the fly PID loop tuning while the car is running to make it easier to find the correct values for your engine.

Rotary encoder: [ECW1J](https://www.bourns.com/docs/product-datasheets/ecw.pdf)


## Example
The board will fit inside the original enclosure and solder to the original connector. Since the connector is a BMW specific part, it must be repurposed from an existing idle control module. 

Interface board fully assembled:
![Alt text](https://github.com/Ansel84/E30-Idle-Controller/blob/094f066bdd652b14ba7dbc2abe706b00d11a579e/Images/20250107_222422.jpg)

Idle controller plugged into the car while being monitored over serial USB:
![Alt text](https://github.com/Ansel84/E30-Idle-Controller/blob/3a7a535c6f47585ca2e94dd1d3b1b6084c873969/Images/20250111_153217.jpg)
