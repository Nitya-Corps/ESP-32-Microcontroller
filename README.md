# Nitya | ESP32 + TFT

Open Nitya.ino in Arduino IDE. Select ESP32 Dev Module (Espressif core 2.0.14). Install TFT_eSPI 2.5.43, TJpg_Decoder 1.1.0, ArduinoJson 6.21.5 and PubSubClient 2.8.0 in your Arduino sketchbook. The local test uses isolated copies.

## Display wiring

Keep build_opt.h beside Nitya.ino. Arduino ESP32 2.0.14 passes these flags to both the sketch and TFT_eSPI. No global library edits are needed. The ILI9486 driver, 8-bit parallel interface and all 13 LCD pins match the Nitya library configuration in Downloads/arduinoLibs/libraries/TFT_eSPI/User_Setup.h. This verifies the software configuration only. No hardware ID was read. The screen uses rotation 1 for 480 x 320 landscape.

| LCD | ESP32 GPIO |
| --- | --- |
| CS, DC, RST | 33, 15, 32 |
| WR, RD | 4, 2 |
| D0, D1, D2, D3 | 12, 13, 26, 25 |
| D4, D5, D6, D7 | 5, 21, 27, 14 |

With power off, disconnect the RGB LED and button for the LCD test. Disabling their software cannot isolate a physical connection. Red, green and blue use GPIO 25, 26 and 27, shared with LCD D3, D2 and D6. The button on GPIO 14 can short D7 to a supply rail when pressed. Rewire before use.

Leave the SD/touch header and MAX98357A disconnected for the first test. SD_SS, SD_SCK, SD_DI and SD_DO are listed on GPIO 22, 18, 23 and 19. Confirm whether this header actually connects to a touch controller or only a card slot. The amplifier LRC, BCLK and DIN overlap on 22, 18 and 19. Use separate pins before operating both interfaces. The amplifier SD is its shutdown control.

Verify the reported 3.5V label against the module documentation before connecting power. The LCD supply voltage is unconfirmed. Use a common ground.

## Network and testing

Secrets.h contains the local Wi-Fi and MQTT settings. For a new checkout copy Secrets.example.h to Secrets.h and fill in the values. Keep this file and firmware binaries private. The inherited MQTT connection uses setInsecure(), so it skips broker certificate verification. Configure a trusted CA before deployment.

The device waits for Wi-Fi and MQTT before showing the ready screen. Send the following JSON to robot/cmd/draw/<device-id> using the lowercase Wi-Fi MAC without separators.

    {"cmds":[{"type":"clear","color":0},{"type":"text","x":20,"y":60,"text":"Hello Nitya","size":2,"color":65535}]}

The original image, pixel art, health and on-screen speech text handlers remain. Audio and GPIO14 button polling are disabled by default. Review the pin assignments and install the matching Audio.h library before enabling audio. This prototype does not enforce screen time or run offline schedules.
