/**********************************************************************/
/**
 * @brief  Serial Command
 * @author naoa
 */
/**********************************************************************/
#pragma once
/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Include files
 *----------------------------------------------------------------------
 */
#if !defined(ARDUINO)
#error "Not supported without arduino ide."
#endif
#include <Arduino.h>

#include <cstdint>

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions
 *----------------------------------------------------------------------
 */

#define MYCMD_MAX_COMMAND_LEN   (128)
#define MYCMD_MAX_PARAMS_NUM    (10)

#define MYCMD_ONE_PARAM_LEN     (MYCMD_MAX_COMMAND_LEN / (MYCMD_MAX_PARAMS_NUM + 1 /* Command */) )

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Forword Definitions
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Namespace
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Class Definitions
 *----------------------------------------------------------------------
 */

class SerialCmd
{
public:
    SerialCmd(HardwareSerial & serial);
    ~SerialCmd();

    int loop(void);
    char * getCmd(void);
    char * getParam(int index);
    bool checkCmd(const char * cmd);
    bool checkParam(int index, const char * param);

    static int stringToInt(const char * str);
    static float stringToFloat(const char * str);
    static uint32_t stringHexToUInt(const char * str);

private:
    void clearBuffer(void);
    void getArg(uint8_t *dst, int size, int index);

private:
    HardwareSerial & serial_;

    uint8_t buffer_[MYCMD_MAX_COMMAND_LEN];
    uint32_t buffer_i_ = 0;

    char cmd_[MYCMD_ONE_PARAM_LEN];
    char param_[MYCMD_MAX_PARAMS_NUM][MYCMD_ONE_PARAM_LEN];
    int param1int_ = 0;
};
