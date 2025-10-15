/******************************************************************************/
/**
 * @brief  Inverted Pendulum Balancer
 * @author naoa
 */
/******************************************************************************/
/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Include files
 *----------------------------------------------------------------------
 */
#include <cmath>

#include "ipb.hpp"

using namespace IPB;

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions - Debug
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions
 *----------------------------------------------------------------------
 */

#ifndef ABS
#define ABS(x)              (((x) > 0)? (x) : -(x))
#endif

#define DP_    Serial.printf
//#define DP_    printf
//#define DP_(...)

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Predefine local functions
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Local variables
 *----------------------------------------------------------------------
 */

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Functions - Public
 *----------------------------------------------------------------------
 */

Core::Core()
{
    // Do Nothing
}

Core::~Core()
{
    // Do Nothing
}

void
Core::init(void)
{
    state_ = 0;
    stabilized_ = false;
    swingUpTimeMs_ = 0;
    swingDownTimeMs_ = 0;
    targetVoltage_ = 0.0;

    rodAngleLow_ = 0.0;
    rodAngle_ = 0.0;
    rodVel_ = 0.0;
    armVel_ = 0.0;
    armAngle_ = 0.0;
    armAngleLimited_ = 0.0;

    initPidMotorAngleControl();
}

void
Core::initPidMotorAngleControl(void)
{
    pidMotAngle_.begin(
        &pidMotAngleInput_, 
        &pidMotAngleOutput_, 
        &pidMotAngleSetPoint_, 
        pidMotAngleP_, 
        pidMotAngleI_, 
        pidMotAngleD_
    );
    pidMotAngle_.setSampleTime(sampleTimeMs_);
    pidMotAngle_.setOutputLimits(pidMotAngleLimitMin_, pidMotAngleLimitMax_);
    pidMotAngle_.setWindUpLimits(pidMotAngleLimitMin_, pidMotAngleLimitMax_);
    if (pidMotAngleReverse_) { pidMotAngle_.reverse(); }
    pidMotAngle_.start();
}

// call each 10 ms
int
Core::loop(
    float rodAngle,
    float rodVel,
    float motAngle,
    float motVel
) {
    return internalLoop(rodAngle, rodVel, motAngle, motVel);
}

float
Core::getOutput(void)
{
    return targetVoltage_;
}

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Functions
 *----------------------------------------------------------------------
 */

// call each 10 ms
float
Core::internalLoop(
    float rodAngle,
    float rodVel,
    float motAngle,
    float motVel
) {
    if (enablePidMotAngleControl_) {
        // Tilt the rod to move the motor angle to the set point.
        pidMotAngleInput_ = motAngle;
        pidMotAngle_.compute();
        rodAngle += pidMotAngleOutput_;
    }

    rodAngleLow_ = constrainAngle(rodAngle);
    rodAngle_ = constrainAngle(rodAngle + M_PI);
    rodVel_ = lpfRodVel_(rodVel);
    armVel_ = lpfArmVel_(motVel);
    armAngle_ = motAngle;
    armAngleLimited_ = (abs(armAngle_) > M_PI)? _sign(armAngle_) * M_PI : armAngle_; 

    float targetVoltage = 0.0;

    switch (state_)
    {
    case 0: // Swing-Up
    {
        //DP_("Swing-Up\n");
        targetVoltage = energyShaping( rodAngle_, rodVel_, kSwingUp_ );
        if ( abs(rodAngle_) < balanceAngle_ ) {
            DP_("GOTO Transition\n");
            state_ = 1;
            swingUpTimeMs_ = 0;
        }
    } break;
    case 1: // Swing-Up to Up-Right Transition
    {
        //DP_("Transition\n");

        if(!enableTransitionLQR_) {
            DP_("GOTO Balancing (skip transition)\n");
            state_ = 2;
        }
        if ( abs(rodAngle_) > balanceAngle_ ) {
            DP_("GOTO Swing-Up\n");
            state_ = 0;
        }

       targetVoltage = controllerLQR(
            rodAngle_, rodVel_, armVel_, armAngleLimited_,
            kTrans1_, kTrans2_, kTrans3_, kTrans4_);
        if (abs(rodAngle_) < upRightAngle_) {
            swingUpTimeMs_ += sampleTimeMs_;
        } else {
            swingUpTimeMs_ = 0;
        }
        if (swingUpTimeMs_ >= upRightTimeMs_) {
            DP_("GOTO Balancing\n");
            state_ = 2;
        }
    } break;
    case 2: // Balancing
    {
        //DP_("Balancing\n");

        if ( abs(rodAngle_) > balanceAngle_ ) {
            DP_("GOTO Swing-Down\n");
            state_ = 3;
            swingDownTimeMs_ = 0;
        }

        // LQR controller for balance
        targetVoltage = controllerLQR(
            rodAngle_, rodVel_, armVel_, armAngleLimited_,
            kBala1_, kBala2_, kBala3_, kBala4_);
    } break;
    case 3: // Swing-Down
    {
        //DP_("Swing-Down\n");

        // Swing-down controller
        if (enableSwingDownLQR_) {
            targetVoltage = -controllerLQR(
                rodAngleLow_, rodVel_, armVel_, armAngleLimited_,
                kDown1_, kDown2_, kDown3_, kDown4_);
        } else {
            targetVoltage = -energyShaping( rodAngle_, rodVel_, kSwingDown_ );
        }
        
        if (abs(rodAngleLow_) <= 0.1) {
            swingDownTimeMs_ += sampleTimeMs_;
            if (swingDownTimeMs_ >= swingDownStabilizeTimeMs_) {
                DP_("GOTO Swing-Up\n");
                state_ = 0;
            }
        } else {
            swingDownTimeMs_ = 0;
        }
    } break;
    default:
    {
        DP_("Unknown state %d\n", state_);
        state_ = 0;
        targetVoltage = 0;
    } break;
    }

    // Output limitation
    if(abs(targetVoltage) > outputLimit_) targetVoltage = _sign(targetVoltage) * outputLimit_;

    // set the target voltage to the motor
    targetVoltage_ = -targetVoltage;

    //targetVoltage_ = lpfVoltage_(targetVoltage_);
  
    //DP_("%f, %f, %f, %f, %f\n", rodAngle_, rodVel_, armAngle_, armVel_, targetVoltage_);

    return 0;
}

float
Core::controllerLQR(float rodAngle, float rodVel, float armVel, float armAngle, float c1, float c2, float c3, float c4)
{
    return c1 * rodAngle + c2 * rodVel + c3 * armVel + c4 * armAngle;
}

float
Core::energyShaping(float rodAngle, float rodVel, float c6)
{
    // No control at up-right position.
    if (-M_PI/2 < rodAngle && rodAngle < M_PI/2) return 0;

    // Energy shaping
    float cosOne = cos( rodAngle );
    float cosFourth = pow(cosOne, 4);
    //float sinOne = sin( rodAngle );
    //float sinFourth = pow(sinOne, 4);
    float u = c6*cosFourth*(rodVel)*(9.81*(1-cos(rodAngle)-(0.0075*(rodVel)*(rodVel))));

    return u;
}

float
Core::constrainAngle(float x)
{
    x = fmod(x + M_PI, _2PI);
    if (x < 0) x += _2PI;
    return x - M_PI;
}
