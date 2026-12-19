#include "Arduino.h"
#include <RadioLib.h>
#ifndef RADIOHAL_HPP
#define RADIOHAL_HPP


class IRadioHal {
public:
  virtual int16_t begin(float freq, float bw, uint8_t sf, uint8_t cr, uint8_t syncWord, int8_t power, uint16_t preambleLength, uint8_t gain, float tcxoVoltage) = 0;
  virtual int16_t begin() = 0;
  virtual int16_t beginFSK(float freq = 434.0, float br = 48.0, float freqDev = 50.0, float rxBw = 125.0, int8_t power = 10, uint16_t preambleLength = 16, bool enableOOK = false, float tcxoVoltage = 1.6, bool useRegulatorLDO = false) = 0;
  virtual int16_t autoLDRO() = 0;
  virtual int16_t forceLDRO(bool enable) = 0;
  virtual int16_t setCRC(uint8_t len,	uint16_t initial = 0x1D0F, uint16_t polynomial = 0x1021, bool inverted = true ) = 0;
  virtual int16_t setDataShaping(uint8_t sh) = 0;
  virtual void setDio0Action(void (*func)(void)) = 0;
  virtual int16_t startReceive(uint8_t len = 0, uint8_t mode = RADIOLIB_SX127X_RXCONTINUOUS) = 0;
  virtual int16_t transmit(uint8_t* data, size_t len, uint8_t addr = 0) = 0;
  virtual int16_t startTransmit(uint8_t* data, size_t len, uint8_t addr = 0) = 0;
  virtual int16_t finishTransmit() = 0;
  virtual int16_t sleep() = 0;
  virtual size_t getPacketLength(bool update = true) = 0;
  virtual int16_t readData(uint8_t* data, size_t len) = 0;
  virtual float getRSSI(bool packet = true, bool skipReceive = false) = 0;
  virtual float getSNR() = 0;
  virtual float getFrequencyError(bool autoCorrect = false) = 0;
  virtual int16_t fixedPacketLengthMode(uint8_t len) = 0;
  virtual int16_t setSyncWord(uint8_t* syncWord, uint8_t len) = 0;
  virtual int16_t setFrequency(float freq) = 0;
  virtual int16_t setEncoding(uint8_t encoding) = 0;
  virtual void setRfSwitchPins(int8_t rxEnPin, int8_t txEnPin) = 0;
  virtual bool fifoAdd(uint8_t* data, int totalLen, int* remLen) = 0;
  virtual bool fifoGet(volatile uint8_t* data, int totalLen, volatile int* rcvLen);
  virtual void setFifoEmptyAction(void (*func)(void)) = 0;
  virtual void setFifoFullAction(void (*func)(void)) = 0;
  virtual int16_t setCurrentLimit(float currentLimit) = 0;
  virtual int16_t setOutputPower(int8_t power) = 0;
  virtual int16_t setRxBoostedGainMode(bool rxbgm) = 0;
  virtual int16_t scanChannel() = 0;
};


template <typename T>
class RadioHal : public IRadioHal {
public:
  RadioHal(SPIClass &spi, int8_t cs, int8_t irq, int8_t reset, int8_t gpio)
    : hal(spi, SPISettings(2000000, MSBFIRST, SPI_MODE0)),
      module(&hal, cs, irq, reset, gpio), chip(&module), radio(&chip) {}

  RadioHal(const RadioHal &) = delete;
  RadioHal &operator=(const RadioHal &) = delete;

  int16_t begin(float freq, float bw, uint8_t sf, uint8_t cr, uint8_t syncWord, int8_t power, uint16_t preambleLength, uint8_t gain, float tcxoVoltage);
  int16_t begin();
  int16_t beginFSK(float freq = 434.0, float br = 48.0, float freqDev = 50.0, float rxBw = 125.0, int8_t power = 10, uint16_t preambleLength = 16, bool enableOOK = false, float tcxoVoltage = 1.6, bool useRegulatorLDO = false);

  int16_t autoLDRO();

  int16_t forceLDRO(bool enable);

  int16_t setCRC(uint8_t len,	uint16_t initial = 0x1D0F, uint16_t polynomial = 0x1021, bool inverted = true );
  
  int16_t setDataShaping(uint8_t sh)
  {
    return radio->setDataShaping(sh);
  }

  void setDio0Action(void (*func)(void));

  int16_t startReceive(uint8_t len = 0, uint8_t mode = RADIOLIB_SX127X_RXCONTINUOUS);

  int16_t transmit(uint8_t* data, size_t len, uint8_t addr = 0)
  {    
    return radio->transmit(data, len, addr);
  }

  int16_t startTransmit(uint8_t* data, size_t len, uint8_t addr = 0)
  {
    return radio->startTransmit(data, len, addr);
  }

  int16_t finishTransmit()
  {
    return radio->finishTransmit();
  }

  bool fifoAdd(uint8_t* data, int totalLen, int* remLen);
  bool fifoGet(volatile uint8_t* data, int totalLen, volatile int* rcvLen);
  
  int16_t setCurrentLimit(float currentLimit);

  int16_t setOutputPower(int8_t power);

  void setFifoEmptyAction(void (*func)(void));

  void setFifoFullAction(void (*func)(void));

  int16_t setRxBoostedGainMode(bool rxbgm);
  // {
  //   radio->setFifoEmptyAction(func);
  // }

  int16_t scanChannel()
  {
    return radio->scanChannel();
  }

  int16_t sleep()
  {
    return radio->sleep();
  }

  size_t getPacketLength(bool update = true)
  {
    return radio->getPacketLength(update);
  }

  int16_t readData(uint8_t* data, size_t len)
  {
    return radio->readData(data, len);
  }

  float getRSSI(bool packet = true, bool skipReceive = false);


  float getSNR()
  {
    return radio->getSNR();
  }

  float getFrequencyError(bool autoCorrect = false);

  int16_t fixedPacketLengthMode(uint8_t len);

  int16_t setSyncWord(uint8_t* syncWord, uint8_t len)
  {
    return radio->setSyncWord(syncWord, len);
  }
  
  int16_t setFrequency(float freq) 
  {
    return radio->setFrequency(freq);
  }

  int16_t setEncoding(uint8_t encoding);

  void setRfSwitchPins(int8_t rxEnPin, int8_t txEnPin)
  {
    // A single-pin RF switch (e.g. an LNA enable) is valid; a negative pin
    // means "not fitted" and has to be passed as RADIOLIB_NC.
    const uint32_t rx = (rxEnPin < 0) ? (uint32_t)RADIOLIB_NC : (uint32_t)rxEnPin;
    const uint32_t tx = (txEnPin < 0) ? (uint32_t)RADIOLIB_NC : (uint32_t)txEnPin;
    radio->setRfSwitchPins(rx, tx);
  }


private:
  // Each object borrows the preceding member. The SPI overload of Module
  // would allocate a separate ArduinoHal with no matching release.
  ArduinoHal hal;
  Module module;
  T chip;
  T *const radio;
};


#endif
