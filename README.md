# flexyModbusRTU
Flexible & lightweight Modbus RTU slave library for Arduino supporting any Stream

# Example use with ESP32
```
#include <Arduino.h>
#include "flexyModbusRTU.h"

#define RX_PIN 16
#define TX_PIN 17
#define BAUD_RATE 115200
#define SLAVE_ID 1

enum modbusHoldingRegisters {
  HOLDREG_1,
  HOLDREG_2,
  HOLDREG_LENGTH,
};

enum modbusDiscreteRegisters {
  DISCREG_1,
  DISCREG_2,
  DISCREG_LENGTH,
};

// Create an instance of the flexyModbusRTU library referenced to Serial2
flexyModbusRTU modbus(Serial2, SLAVE_ID);    // Stream, Slave ID

void setup() {
  Serial.begin(115200);
  Serial2.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);

  // Initialize the Modbus library with discrete and holding registers
  modbus.begin(0, DISCREG_LENGTH, HOLDREG_LENGTH, 0);

  // Optionally set test values in the holding registers
  modbus.writeHoldingRegister(HOLDREG_1, 1234);
  modbus.writeHoldingRegister(HOLDREG_2, 5678);
  
  // Optionally set test values in the discrete registers
  modbus.writeDiscreteInput(DISCREG_1, true);
  modbus.writeDiscreteInput(DISCREG_2, false);

  Serial.println("flexyModbusRTU Example Started on Serial2");
}

void loop() {
  // Continuously check and process incoming Modbus requests
  modbus.process();
}

```
