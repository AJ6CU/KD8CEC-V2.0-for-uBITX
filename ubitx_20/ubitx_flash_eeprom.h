/*************************************************************************
  2.0: EEPROM emulation in the Pico's flash (step 7), so the 24C256 (U4)
  can come off the Raduino.

  The Pico core's EEPROM library keeps the image in RAM; commit() erases and
  programs one 4 KB flash sector. That stalls the CPU for tens of ms with
  interrupts off, and the sector is rated for about 100,000 erases, so:

  - write()/put() change the RAM image only when a byte really differs, and
    then mark it changed;
  - service(), called from loop(), commits FLASH_EEPROM_QUIET_MS after the
    LAST change -- a Settings Editor restore of hundreds of single-byte
    writes is one commit -- and never while transmitting;
  - putQuiet() changes the RAM image without asking for a commit: the
    operating state (VFOs, band spots, tuning step) when SAVE_OPERATING_STATE
    is off. It still works for the rest of the session, and goes to flash
    only along with a commit made for something else;
  - commitNow() before a reboot, so nothing asked for is lost.

  The same names as the other EEPROM classes (read, write, get, put, length),
  so the code that uses EEPROMTYPE doesn't change.
*************************************************************************/
#ifndef UBITX_FLASH_EEPROM_H
#define UBITX_FLASH_EEPROM_H

#include <EEPROM.h>

#define FLASH_EEPROM_QUIET_MS 2000UL   //commit this long after the last change

class FlashEEPROMClass
{
public:
  void begin(size_t size)
  {
    _size = size;
    EEPROM.begin(size);
  }

  uint32_t length(void) { return _size; }

  uint8_t read(int address) { return EEPROM.read(address); }

  void write(int address, uint8_t value)
  {
    if (EEPROM.read(address) != value)
    {
      EEPROM.write(address, value);
      changed();
    }
  }

  template <typename T> T &get(int address, T &value) { return EEPROM.get(address, value); }

  template <typename T> const T &put(int address, const T &value)
  {
    if (differs(address, value))
    {
      EEPROM.put(address, value);
      changed();
    }
    return value;
  }

  template <typename T> const T &putQuiet(int address, const T &value)
  {
    if (differs(address, value))
      EEPROM.put(address, value);
    return value;
  }

  //From loop(): commit once nothing has changed for FLASH_EEPROM_QUIET_MS, and not while busy (transmitting)
  void service(bool busy)
  {
    if (_dirty && !busy && (millis() - _lastChange) >= FLASH_EEPROM_QUIET_MS)
      commitNow();
  }

  void commitNow(void)
  {
    if (_dirty)
    {
      EEPROM.commit();
      _dirty = false;
    }
  }

  bool pending(void) { return _dirty; }

private:
  template <typename T> bool differs(int address, const T &value)
  {
    const uint8_t *bytes = (const uint8_t *)&value;
    for (size_t i = 0; i < sizeof(T); i++)
      if (EEPROM.read(address + i) != bytes[i])
        return true;
    return false;
  }

  void changed(void)
  {
    _dirty = true;
    _lastChange = millis();
  }

  bool _dirty = false;
  uint32_t _lastChange = 0;
  uint32_t _size = 0;
};

extern FlashEEPROMClass FLASH_EEPROM;

#endif
