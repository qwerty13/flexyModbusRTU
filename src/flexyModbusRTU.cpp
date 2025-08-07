/*
** flexyModbusRTU - Flexible / lightweight Modbus slave library for Arduino supporting any Stream
** By Morteza Rastegar
*/

#include "flexyModbusRTU.h"
#include <cstring>  // For memcpy

flexyModbusRTU::flexyModbusRTU(Stream &serial, uint8_t slaveId)
    : _serial(&serial), _slaveId(slaveId),
      _coils(nullptr), _discreteInputs(nullptr),
      _holdingRegisters(nullptr), _inputRegisters(nullptr),
      _numCoils(0), _numDiscreteInputs(0),
      _numHoldingRegisters(0), _numInputRegisters(0),
      _frameIndex(0), _lastCharTime(0), _t35us(3500000 / 115200) {}  // for 115200 baud

flexyModbusRTU::~flexyModbusRTU() {
  delete[] _coils;
  delete[] _discreteInputs;
  delete[] _holdingRegisters;
  delete[] _inputRegisters;
}

void flexyModbusRTU::begin(uint16_t numCoils, uint16_t numDiscreteInputs,
                        uint16_t numHoldingRegisters, uint16_t numInputRegisters) {
  delete[] _coils;
  delete[] _discreteInputs;
  delete[] _holdingRegisters;
  delete[] _inputRegisters;

  _numCoils = numCoils;
  _numDiscreteInputs = numDiscreteInputs;
  _numHoldingRegisters = numHoldingRegisters;
  _numInputRegisters = numInputRegisters;

  _coils = new bool[_numCoils]();
  _discreteInputs = new bool[_numDiscreteInputs]();
  _holdingRegisters = new uint16_t[_numHoldingRegisters]();
  _inputRegisters = new uint16_t[_numInputRegisters]();
}

void flexyModbusRTU::process() {
  while (_serial->available()) {
    uint8_t c = _serial->read();
    unsigned long currentTime = micros();
    
    // Handle frame timeout
    if (currentTime - _lastCharTime > _t35us && _frameIndex > 0) {
      processFrame(_frameBuffer, _frameIndex);
      _frameIndex = 0;
    }
    
    _lastCharTime = currentTime;
    
    // Add byte to buffer if space available
    if (_frameIndex < sizeof(_frameBuffer)) {
      _frameBuffer[_frameIndex++] = c;
    } else {
      // Buffer overflow - reset
      _frameIndex = 0;
    }
  }
  
  // Handle frame timeout if no new data
  if (_frameIndex > 0 && (micros() - _lastCharTime > _t35us)) {
    processFrame(_frameBuffer, _frameIndex);
    _frameIndex = 0;
  }
}

// Data access methods
bool flexyModbusRTU::readCoil(uint16_t address) {
  return (address < _numCoils) ? _coils[address] : false;
}

bool flexyModbusRTU::readDiscreteInput(uint16_t address) {
  return (address < _numDiscreteInputs) ? _discreteInputs[address] : false;
}

uint16_t flexyModbusRTU::readHoldingRegister(uint16_t address) {
  return (address < _numHoldingRegisters) ? _holdingRegisters[address] : 0;
}

uint16_t flexyModbusRTU::readInputRegister(uint16_t address) {
  return (address < _numInputRegisters) ? _inputRegisters[address] : 0;
}

void flexyModbusRTU::writeCoil(uint16_t address, bool value) {
  if (address < _numCoils) _coils[address] = value;
}

void flexyModbusRTU::writeDiscreteInput(uint16_t address, bool value) {
  if (address < _numDiscreteInputs) _discreteInputs[address] = value;
}

void flexyModbusRTU::writeHoldingRegister(uint16_t address, uint16_t value) {
  if (address < _numHoldingRegisters) _holdingRegisters[address] = value;
}

void flexyModbusRTU::writeInputRegister(uint16_t address, uint16_t value) {
  if (address < _numInputRegisters) _inputRegisters[address] = value;
}

uint16_t flexyModbusRTU::calculateCRC(uint8_t *buffer, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t pos = 0; pos < len; pos++) {
    crc ^= buffer[pos];
    for (uint8_t i = 8; i; i--) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void flexyModbusRTU::processFrame(uint8_t *frame, uint8_t frameLength) {
  // Minimum frame: Slave (1) + Func (1) + CRC (2)
  if (frameLength < 4) return;

  // Verify CRC
  uint16_t crc = calculateCRC(frame, frameLength - 2);
  if (crc != ((frame[frameLength - 1] << 8) | frame[frameLength - 2])) return;

  // Ignore broadcast and other slaves
  if (frame[0] != _slaveId && frame[0] != 0) return;

  // Process by function code
  switch (frame[1]) {
    case READ_COILS:
      handleReadCoils(frame, frameLength);
      break;
    case READ_DISCRETE_INPUTS:
      handleReadDiscreteInputs(frame, frameLength);
      break;
    case READ_HOLDING_REGISTERS:
      handleReadHoldingRegisters(frame, frameLength);
      break;
    case READ_INPUT_REGISTERS:
      handleReadInputRegisters(frame, frameLength);
      break;
    case WRITE_SINGLE_COIL:
      handleWriteSingleCoil(frame, frameLength);
      break;
    case WRITE_SINGLE_REGISTER:
      handleWriteSingleRegister(frame, frameLength);
      break;
    case WRITE_MULTIPLE_COILS:
      handleWriteMultipleCoils(frame, frameLength);
      break;
    case WRITE_MULTIPLE_REGISTERS:
      handleWriteMultipleRegisters(frame, frameLength);
      break;
    default:
      sendException(frame[1], EX_ILLEGAL_FUNCTION);
      break;
  }
}

void flexyModbusRTU::sendException(uint8_t function, uint8_t exception) {
  uint8_t response[5] = {
    _slaveId,
    static_cast<uint8_t>(function | 0x80),
    exception,
    0, 0  // CRC placeholder
  };
  uint16_t crc = calculateCRC(response, 3);
  response[3] = crc & 0xFF;
  response[4] = crc >> 8;
  _serial->write(response, sizeof(response));
}

// Function Handlers =======================================================

void flexyModbusRTU::handleReadCoils(uint8_t *frame, uint8_t frameLength) {
  if (frameLength != 6) {
    sendException(READ_COILS, EX_ILLEGAL_VALUE);
    return;
  }

  uint16_t startAddr = (frame[2] << 8) | frame[3];
  uint16_t quantity = (frame[4] << 8) | frame[5];

  // Validate address and quantity
  if (quantity == 0 || quantity > 2000 || 
      startAddr + quantity > _numCoils) {
    sendException(READ_COILS, 
      (startAddr + quantity > _numCoils) ? EX_ILLEGAL_ADDRESS : EX_ILLEGAL_VALUE);
    return;
  }

  // Prepare response
  uint8_t byteCount = (quantity + 7) / 8;
  uint8_t response[5 + byteCount];
  response[0] = _slaveId;
  response[1] = READ_COILS;
  response[2] = byteCount;

  // Clear data bytes
  memset(response + 3, 0, byteCount);

  // Pack coils into bytes (LSB first)
  for (uint16_t i = 0; i < quantity; i++) {
    if (_coils[startAddr + i]) {
      response[3 + (i / 8)] |= (1 << (i % 8));
    }
  }

  // Add CRC
  uint16_t crc = calculateCRC(response, 3 + byteCount);
  response[3 + byteCount] = crc & 0xFF;
  response[4 + byteCount] = crc >> 8;
  _serial->write(response, sizeof(response));
}

void flexyModbusRTU::handleReadDiscreteInputs(uint8_t *frame, uint8_t frameLength) {
  uint16_t startAddr = (frame[2] << 8) | frame[3];
  uint16_t quantity = (frame[4] << 8) | frame[5];

  // Validate address and quantity
  if (quantity == 0 || quantity > 2000 || 
      startAddr + quantity > _numDiscreteInputs) {
    sendException(READ_DISCRETE_INPUTS, 
      (startAddr + quantity > _numDiscreteInputs) ? EX_ILLEGAL_ADDRESS : EX_ILLEGAL_VALUE);
    return;
  }

  // Prepare response
  uint8_t byteCount = (quantity + 7) / 8;
  uint8_t response[5 + byteCount];
  response[0] = _slaveId;
  response[1] = READ_DISCRETE_INPUTS;
  response[2] = byteCount;

  // Clear data bytes
  memset(response + 3, 0, byteCount);

  // Pack inputs into bytes (LSB first)
  for (uint16_t i = 0; i < quantity; i++) {
    if (_discreteInputs[startAddr + i]) {
      response[3 + (i / 8)] |= (1 << (i % 8));
    }
  }

  // Add CRC
  uint16_t crc = calculateCRC(response, 3 + byteCount);
  response[3 + byteCount] = crc & 0xFF;
  response[4 + byteCount] = crc >> 8;
  _serial->write(response, sizeof(response));
}

void flexyModbusRTU::handleReadHoldingRegisters(uint8_t *frame, uint8_t frameLength) {
  uint16_t startAddr = (frame[2] << 8) | frame[3];
  uint16_t quantity = (frame[4] << 8) | frame[5];

  // Validate address and quantity
  if (quantity == 0 || quantity > 125 || 
      startAddr + quantity > _numHoldingRegisters) {
    sendException(READ_HOLDING_REGISTERS, 
      (startAddr + quantity > _numHoldingRegisters) ? EX_ILLEGAL_ADDRESS : EX_ILLEGAL_VALUE);
    return;
  }

  // Prepare response
  uint8_t byteCount = quantity * 2;
  uint8_t response[5 + byteCount];
  response[0] = _slaveId;
  response[1] = READ_HOLDING_REGISTERS;
  response[2] = byteCount;

  // Pack registers into response (big-endian)
  for (uint16_t i = 0; i < quantity; i++) {
    uint16_t regValue = _holdingRegisters[startAddr + i];
    response[3 + (i * 2)] = regValue >> 8;
    response[4 + (i * 2)] = regValue & 0xFF;
  }

  // Add CRC
  uint16_t crc = calculateCRC(response, 3 + byteCount);
  response[3 + byteCount] = crc & 0xFF;
  response[4 + byteCount] = crc >> 8;
  _serial->write(response, sizeof(response));
}

void flexyModbusRTU::handleReadInputRegisters(uint8_t *frame, uint8_t frameLength) {
  uint16_t startAddr = (frame[2] << 8) | frame[3];
  uint16_t quantity = (frame[4] << 8) | frame[5];

  // Validate address and quantity
  if (quantity == 0 || quantity > 125 || 
      startAddr + quantity > _numInputRegisters) {
    sendException(READ_INPUT_REGISTERS, 
      (startAddr + quantity > _numInputRegisters) ? EX_ILLEGAL_ADDRESS : EX_ILLEGAL_VALUE);
    return;
  }

  // Prepare response
  uint8_t byteCount = quantity * 2;
  uint8_t response[5 + byteCount];
  response[0] = _slaveId;
  response[1] = READ_INPUT_REGISTERS;
  response[2] = byteCount;

  // Pack registers into response (big-endian)
  for (uint16_t i = 0; i < quantity; i++) {
    uint16_t regValue = _inputRegisters[startAddr + i];
    response[3 + (i * 2)] = regValue >> 8;
    response[4 + (i * 2)] = regValue & 0xFF;
  }

  // Add CRC
  uint16_t crc = calculateCRC(response, 3 + byteCount);
  response[3 + byteCount] = crc & 0xFF;
  response[4 + byteCount] = crc >> 8;
  _serial->write(response, sizeof(response));
}

void flexyModbusRTU::handleWriteSingleCoil(uint8_t *frame, uint8_t frameLength) {
  uint16_t address = (frame[2] << 8) | frame[3];
  uint16_t value = (frame[4] << 8) | frame[5];

  // Validate value and address
  if (value != 0x0000 && value != 0xFF00) {
    sendException(WRITE_SINGLE_COIL, EX_ILLEGAL_VALUE);
    return;
  }

  if (address >= _numCoils) {
    sendException(WRITE_SINGLE_COIL, EX_ILLEGAL_ADDRESS);
    return;
  }

  // Write value
  _coils[address] = (value == 0xFF00);

  // Echo response (same as request)
  uint8_t response[8];
  memcpy(response, frame, 6);
  uint16_t crc = calculateCRC(response, 6);
  response[6] = crc & 0xFF;
  response[7] = crc >> 8;
  _serial->write(response, sizeof(response));
}

void flexyModbusRTU::handleWriteSingleRegister(uint8_t *frame, uint8_t frameLength) {
  uint16_t address = (frame[2] << 8) | frame[3];
  uint16_t value = (frame[4] << 8) | frame[5];

  if (address >= _numHoldingRegisters) {
    sendException(WRITE_SINGLE_REGISTER, EX_ILLEGAL_ADDRESS);
    return;
  }

  // Write value
  _holdingRegisters[address] = value;

  // Echo response (same as request)
  uint8_t response[8];
  memcpy(response, frame, 6);
  uint16_t crc = calculateCRC(response, 6);
  response[6] = crc & 0xFF;
  response[7] = crc >> 8;
  _serial->write(response, sizeof(response));
}

void flexyModbusRTU::handleWriteMultipleCoils(uint8_t *frame, uint8_t frameLength) {
  uint16_t startAddr = (frame[2] << 8) | frame[3];
  uint16_t quantity = (frame[4] << 8) | frame[5];
  uint8_t byteCount = frame[6];
  uint8_t expectedLength = 9 + byteCount;

  // Validate frame length
  if (frameLength != expectedLength) {
    sendException(WRITE_MULTIPLE_COILS, EX_ILLEGAL_VALUE);
    return;
  }

  // Validate address and quantity
  if (quantity == 0 || quantity > 1968 || 
      startAddr + quantity > _numCoils ||
      byteCount != (quantity + 7) / 8) {
    sendException(WRITE_MULTIPLE_COILS,
      (startAddr + quantity > _numCoils) ? EX_ILLEGAL_ADDRESS : EX_ILLEGAL_VALUE);
    return;
  }

  // Update coils from packed bytes
  for (uint16_t i = 0; i < quantity; i++) {
    uint8_t byteIndex = 7 + (i / 8);
    uint8_t bitMask = 1 << (i % 8);
    _coils[startAddr + i] = (frame[byteIndex] & bitMask) != 0;
  }

  // Success response
  uint8_t response[8] = {
    _slaveId,
    WRITE_MULTIPLE_COILS,
    frame[2], frame[3],  // Start address
    frame[4], frame[5],  // Quantity
    0, 0  // CRC placeholder
  };
  uint16_t crc = calculateCRC(response, 6);
  response[6] = crc & 0xFF;
  response[7] = crc >> 8;
  _serial->write(response, sizeof(response));
}

void flexyModbusRTU::handleWriteMultipleRegisters(uint8_t *frame, uint8_t frameLength) {
  uint16_t startAddr = (frame[2] << 8) | frame[3];
  uint16_t quantity = (frame[4] << 8) | frame[5];
  uint8_t byteCount = frame[6];
  uint8_t expectedLength = 9 + byteCount;

  // Validate frame length
  if (frameLength != expectedLength || byteCount != quantity * 2) {
    sendException(WRITE_MULTIPLE_REGISTERS, EX_ILLEGAL_VALUE);
    return;
  }

  // Validate address and quantity
  if (quantity == 0 || quantity > 123 || 
      startAddr + quantity > _numHoldingRegisters) {
    sendException(WRITE_MULTIPLE_REGISTERS,
      (startAddr + quantity > _numHoldingRegisters) ? EX_ILLEGAL_ADDRESS : EX_ILLEGAL_VALUE);
    return;
  }

  // Update registers from bytes
  for (uint16_t i = 0; i < quantity; i++) {
    uint8_t msb = frame[7 + (i * 2)];
    uint8_t lsb = frame[8 + (i * 2)];
    _holdingRegisters[startAddr + i] = (msb << 8) | lsb;
  }

  // Success response
  uint8_t response[8] = {
    _slaveId,
    WRITE_MULTIPLE_REGISTERS,
    frame[2], frame[3],  // Start address
    frame[4], frame[5],  // Quantity
    0, 0  // CRC placeholder
  };
  uint16_t crc = calculateCRC(response, 6);
  response[6] = crc & 0xFF;
  response[7] = crc >> 8;
  _serial->write(response, sizeof(response));
}