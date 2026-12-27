FADERWING 5 - Global Construction


Stuff : 1 Teensy 4.1 + Kit RJ45
5 Faders Alps RSA0N11M9
3 Motors Controler TB6612
6 Oled Screen I2C SSD1306
1 Multiplexer I2C TCA9548A
17 keyboard switch (copie cherry switch)
1 12v Power supply
3 DC-DC converter LM2596



You have the pin patch in the GitHub project for soldering everything to the teensy

For the motors controlers, the first motor fader is connecting to the first controller ont A1 and A2 and the second to B1 and B2, the third motor fader is connected to the the second controller at A1 and A2 and like this for the 2 last motor


For the screen I2C Multiplexer, you need to connect the first screen (First fader) in sd0 and sc0, the second in sd1 and sc2 .... The last screen (Page selector) is connected to sd5 and sc5



1. In Arduino IDE : 	Add the teensy Board Manager
			Add the library : Adafruit BusIO + Adafruit GFX Library + Adafruit SSD1306

2. Patch the NativeEthernet.cpp file in the app data  NativeEthernet folder.
3. Open the .IDE file dans Arduino IDE.
4. Compile et televerse on Teensy 4.1 (USB Type: Serial).
5. If you use it in USB you'll seen the handshake USB in the tab and you'll have your fader, if you want to use it in rj45, you'll have the ip and the mask on the screen avec configure your OSC TX and RX port, and you'll have your fader.
  
