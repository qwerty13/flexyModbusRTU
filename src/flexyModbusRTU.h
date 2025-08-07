/*
** flexyModbusRTU - Flexible / lightweight Modbus slave library for Arduino supporting any Stream
** By Morteza Rastegar
*/

#ifndef FLEXYMODBUSRTU_H
#define FLEXYMODBUSRTU_H

#include <Arduino.h>
#include <Stream.h>

class flexyModbusRTU {
public:
  // Supported Modbus function codes
  enum FunctionCode {
    READ_COILS = 0x01,
    READ_DISCRETE_INPUTS = 0x02,
    READ_HOLDING_REGISTERS = 0x03,
    READ_INPUT_REGISTERS = 0x04,
    WRITE_SINGLE_COIL = 0x05,
    WRITE_SINGLE_REGISTER = 0x06,
    WRITE_MULTIPLE_COILS = 0x0F,
    WRITE_MULTIPLE_REGISTERS = 0x10
  };

  // Modbus exception codes
  enum ExceptionCode {
    EX_ILLEGAL_FUNCTION = 0x01,
    EX_ILLEGAL_ADDRESS = 0x02,
    EX_ILLEGAL_VALUE = 0x03,
    EX_SERVER_FAILURE = 0x04
  };

  flexyModbusRTU(Stream &serial, uint8_t slaveId = 1);
  ~flexyModbusRTU();

  void begin(uint16_t numCoils = 0, uint16_t numDiscreteInputs = 0, 
             uint16_t numHoldingRegisters = 0, uint16_t numInputRegisters = 0);
  void process();

  // Data access methods
  bool readCoil(uint16_t address);
  bool readDiscreteInput(uint16_t address);
  uint16_t readHoldingRegister(uint16_t address);
  uint16_t readInputRegister(uint16_t address);

  void writeCoil(uint16_t address, bool value);
  void writeDiscreteInput(uint16_t address, bool value);
  void writeHoldingRegister(uint16_t address, uint16_t value);
  void writeInputRegister(uint16_t address, uint16_t value);

private:
  Stream *_serial;
  uint8_t _slaveId;
  
  // Data storage
  bool *_coils;
  bool *_discreteInputs;
  uint16_t *_holdingRegisters;
  uint16_t *_inputRegisters;
  
  // Data array sizes
  uint16_t _numCoils;
  uint16_t _numDiscreteInputs;
  uint16_t _numHoldingRegisters;
  uint16_t _numInputRegisters;

  // Frame processing
  uint8_t _frameBuffer[256];
  uint16_t _frameIndex;
  unsigned long _lastCharTime;
  uint32_t _t35us;

  uint16_t calculateCRC(uint8_t *buffer, uint8_t len);
  void processFrame(uint8_t *frame, uint8_t frameLength);
  void sendException(uint8_t function, uint8_t exception);
  
  // Function handlers
  void handleReadCoils(uint8_t *frame, uint8_t frameLength);
  void handleReadDiscreteInputs(uint8_t *frame, uint8_t frameLength);
  void handleReadHoldingRegisters(uint8_t *frame, uint8_t frameLength);
  void handleReadInputRegisters(uint8_t *frame, uint8_t frameLength);
  void handleWriteSingleCoil(uint8_t *frame, uint8_t frameLength);
  void handleWriteSingleRegister(uint8_t *frame, uint8_t frameLength);
  void handleWriteMultipleCoils(uint8_t *frame, uint8_t frameLength);
  void handleWriteMultipleRegisters(uint8_t *frame, uint8_t frameLength);
};

#endif // FLEXYMODBUSRTU_H