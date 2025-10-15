/******************************************************************************/
/**
 * @brief  Inverted Pendulum Balancer
 * 
 *      reference: https://github.com/byDagor/Furuta-pendulum
 * 
 * @author naoa
 */
/******************************************************************************/
#pragma once
/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Include files
 *----------------------------------------------------------------------
 */
#include <cstdint>
#include <ArduPID.h>
#include "lowpass_filter.h"

namespace IPB {

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions - Configurations
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Class definitions
 *----------------------------------------------------------------------
 */

class Core
{
public:
    Core();
    ~Core();

    void init(void);
    void initPidMotorAngleControl(void);

    int loop(
        float rodAngle,
        float rodVel,
        float motAngle,
        float motVel
    );

    float getOutput(void);

private:
    float internalLoop(
        float rodAngle,
        float rodVel,
        float motAngle,
        float motVel
    );

    float controllerLQR(float rodAngle, float rodVel, float armVel, float armAngle, float c1, float c2, float c3, float c4);
    float energyShaping(float rodAngle, float rodVel, float c6);

    static float constrainAngle(float x);

public:
    int state_;
    bool stabilized_;
    unsigned long swingUpTimeMs_;
    unsigned long swingDownTimeMs_;
    float targetVoltage_;

    float rodAngleLow_;
    float rodAngle_;
    float rodVel_;
    float armVel_;
    float armAngle_;
    float armAngleLimited_;

    ArduPID pidMotAngle_;
    double  pidMotAngleInput_;
    double  pidMotAngleOutput_;

public:
    int sampleTimeMs_ = 10;

    float outputLimit_ = 30.0; // Output Limit
    
    // Swing-Up
    float kSwingUp_ = 0.12;    // Energy Shaping for Swing-Up
    float balanceAngle_ = 0.3; // enough angle for detect stabilize

    // Transition LQR
    bool enableTransitionLQR_ = true; // enable swing-up to up-right transition LQR controll
    float upRightAngle_ = 0.2; // enough angle for detect balancing
    int   upRightTimeMs_ = 200; // enough time (ms) for detect balancing
    float kTrans1_ = 10.0;    // Rod Angle
    float kTrans2_ = 10.3;   // Rod Velocity
    float kTrans3_ = 0.0;  // Motor Velocity
    float kTrans4_ = 0.0;    // Motor Angle

    // Balancing LRQ
    float kBala1_ =   0.0;   // Rod Angle
    float kBala2_ =   0.0;   // Rod Velocity
    float kBala3_ =   0.0;  // Motor Velocity
    float kBala4_ =   0.0;  // Motor Angle
    
    // PID for Motor Angle Control
    bool  enablePidMotAngleControl_ = false;
    float pidMotAngleP_ = 0.0;
    float pidMotAngleI_ = 0.0;
    float pidMotAngleD_ = 0.0;
    float pidMotAngleLimitMax_ =  0.2;
    float pidMotAngleLimitMin_ = -0.2;
    bool  pidMotAngleReverse_ = false;
    double pidMotAngleSetPoint_ = 0.0;

    // Swing-Down
    bool enableSwingDownLQR_ = true;
    float kDown1_ =   0.0;   // Rod Angle
    float kDown2_ =   0.0;   // Rod Velocity
    float kDown3_ =   0.0;  // Motor Velocity
    float kDown4_ =   0.0;  // Motor Angle
    float kSwingDown_ = 0.09;    // Energy Shaping for Swing-Down
    int swingDownStabilizeTimeMs_ = 1000;

    // Low pass filter
    LowPassFilter lpfRodVel_{0.09};
    LowPassFilter lpfArmVel_{0.09};
    LowPassFilter lpfVoltage_{0.02};
};

}; // namespace PENBALA {
