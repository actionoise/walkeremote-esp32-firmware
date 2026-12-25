# walkeremote-esp32-firmware
ESP32 firmware for controlling robots and other hardware through Walkeremote over Wi-Fi and MQTT. 
Supports ESCs, a stepper motor, relays, web configuration, and Sensors.

# WalkeremoteBoard ESP32

WalkeremoteBoard ESP32 is firmware for connecting a DIY robot or other
hardware to Walkeremote. It receives commands over Wi-Fi and MQTT and
turns them into signals for motor controllers, a stepper driver, or relays.

## How it works

The operator sends a command from a Walkeremote Control Widget in the
browser. The ESP32 subscribes to the configured MQTT topic and translates
incoming messages into actions such as moving forward, turning, stopping,
or switching a relay. The same board can report an estimated battery
level over MQTT.

## Features

- Two ESC outputs for left and right drive motors.
- Four outputs for a stepper motor through a ULN2003 driver.
- Two relay outputs for auxiliary functions.
- A priority STOP command and a 500 ms command timeout for drive and
  stepper motion.
- A local web interface for configuring Wi-Fi, MQTT, and motion settings.
- JSON configuration import and export, with settings stored in LittleFS.
- Battery voltage sensing through a voltage divider and MQTT telemetry.
- Over-the-air firmware updates.

## Main connections

| Function | ESP32 pin |
| --- | --- |
| Right ESC signal | GPIO26 |
| Left ESC signal | GPIO27 |
| ULN2003 IN1–IN4 | GPIO25, GPIO33, GPIO32, GPIO14 |
| Relay 1 driver input | GPIO15 |
| Relay 2 driver input | GPIO18 |
| Battery sense via voltage divider | GPIO34 |
| Wi-Fi reset button to GND | GPIO23 |

Use a suitable driver for each relay. Connect the battery sense input
through a voltage divider sized for the battery's maximum voltage.

## Getting started

1. Install ESP32 board support in the Arduino IDE, along with PubSubClient,
   ArduinoJson, and ESP32Servo.
2. Upload the sketch and open the Serial Monitor at 115200 baud.
3. Open the board's setup portal and enter your Wi-Fi and MQTT settings.
4. Configure the Walkeremote widget to use the same MQTT topic and the
   command values expected by the firmware.
5. With the wheels off the ground, test Forward, Backward, Left, Right,
   and STOP. Check that the drive returns to neutral when commands stop.

   ## Download and edit the configuration

1. Connect to the `WalkeremoteBoard-ESP32` Wi-Fi network. By default,
   it has no password.
2. Open the [board configuration page](http://192.168.4.1/).
3. Click **Download Current Config** to save `walkeremoteboard.conf`.
4. Edit the file in a text editor, then return to the configuration
   page and use **Import Config File** to upload it.

[Visit Walkeremote](https://www.walkeremote.com/)
