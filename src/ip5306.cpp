/*
  Minimal IP5306 power management IC driver using the Arduino Wire library.
*/

#include "ip5306.h"

#ifdef IP5306

extern SemaphoreHandle_t i2c0_mutex;

static TwoWire *pmuWire = &Wire;

// The IP5306 shares I2C0 with the OLED and the sensors, so serialize access
static bool busLock()
{
    if (i2c0_mutex == NULL)
        return true;
    return xSemaphoreTake(i2c0_mutex, pdMS_TO_TICKS(200)) == pdTRUE;
}

static void busUnlock()
{
    if (i2c0_mutex != NULL)
        xSemaphoreGive(i2c0_mutex);
}

bool ip5306ReadRegister(uint8_t reg, uint8_t &value)
{
    bool ok = false;
    if (!busLock())
        return false;

    pmuWire->beginTransmission(IP5306_I2C_ADDRESS);
    pmuWire->write(reg);
    if (pmuWire->endTransmission(false) == 0 &&
        pmuWire->requestFrom((uint8_t)IP5306_I2C_ADDRESS, (uint8_t)1) == 1)
    {
        value = pmuWire->read();
        ok = true;
    }

    busUnlock();
    return ok;
}

bool ip5306WriteRegister(uint8_t reg, uint8_t value)
{
    if (!busLock())
        return false;

    pmuWire->beginTransmission(IP5306_I2C_ADDRESS);
    pmuWire->write(reg);
    pmuWire->write(value);
    bool ok = pmuWire->endTransmission() == 0;

    busUnlock();
    return ok;
}

bool ip5306IsPresent()
{
    uint8_t value = 0;
    return ip5306ReadRegister(IP5306_REG_SYS_CTL0, value);
}

bool ip5306SetBoostOutputEnable(bool en)
{
    uint8_t value = 0;
    if (!ip5306ReadRegister(IP5306_REG_SYS_CTL0, value))
        return false;

    uint8_t out = en ? (value | IP5306_SYS_CTL0_BOOST_OUTPUT_EN)
                     : (value & ~IP5306_SYS_CTL0_BOOST_OUTPUT_EN);
    if (out == value)
        return true;
    return ip5306WriteRegister(IP5306_REG_SYS_CTL0, out);
}

bool ip5306Begin(TwoWire &wire)
{
    pmuWire = &wire;

    if (!ip5306IsPresent())
    {
        log_e("IP5306 not found on I2C bus");
        return false;
    }

    // SYS_CTL0 bit1 disables the light-load auto shutdown
    if (!ip5306SetBoostOutputEnable(true))
    {
        log_e("IP5306 boost output enable failed");
        return false;
    }

    log_d("IP5306 ready, low-load shutdown disabled");
    return true;
}

#endif // IP5306
