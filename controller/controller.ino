/**********************************************************************/
/**
 * @brief  Inverted Pendulum Balancer Controller on Raspberry Pi Pico
 * @author naoa
 */
/**********************************************************************/
/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Includes
 *----------------------------------------------------------------------
 */

#define CONFIG_SENSOR_ENCODER         (0)
#define CONFIG_SENSOR_MAGNETIC_PWM    (1)
#define CONFIG_SENSOR_MAGNETIC_I2C    (2)
#define CONFIG_SENSOR (CONFIG_SENSOR_MAGNETIC_I2C)

#if CONFIG_SENSOR == CONFIG_SENSOR_ENCODER
#include "Encoder.h"
#elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_PWM
#include "MagneticSensorPWM.h"
#elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_I2C
#include "MagneticSensorI2C.h"
#endif

#include "led.hpp"
#include "interval_timer.hpp"
#include "serialcmd.hpp"
#include "ipb.hpp"

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions
 *----------------------------------------------------------------------
 */

#define ENABLE_SETUP_SERIAL_HOST_WAIT   (0)
#define SETUP_SERIAL_HOST_WAIT_MS       (1000) // startup wait after serial begin for host pc connection

#define PIN_BLDC_CTRL_UART_TX     (0)
#define PIN_BLDC_CTRL_UART_RX     (1)
#if CONFIG_SENSOR == CONFIG_SENSOR_ENCODER
#define PIN_ROD_ENC_A             (2)
#define PIN_ROD_ENC_B             (3)
#elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_PWM
#define PIN_ROD_ENC_PWM           (3)
#elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_I2C
#define PIN_ROD_ENC_I2C_SDA       (2)
#define PIN_ROD_ENC_I2C_SCK       (3)
#endif

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Definitions
 *----------------------------------------------------------------------
 */

static void commandParser(SerialCmd & cmd);
static void commandParserMotor(SerialCmd & cmd);

static void wait_rod_stable(void);
static void wait_motor_startup(void);
static void force_stop(void);

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Variables
 *----------------------------------------------------------------------
 */

static LED onBoardLed_(25 /* pin : on board led*/, 500);
static SerialCmd cmd_(Serial);
static SerialCmd cmdMotor_(Serial1);
static IntervalTimer debugTimer_;

static IntervalTimer processTimer_;
static IPB::Core ipb_;

#if CONFIG_SENSOR == CONFIG_SENSOR_ENCODER
//static Encoder rodenc_ = Encoder(PIN_ROD_ENC_A, PIN_ROD_ENC_B, 1200);
static Encoder rodenc_ = Encoder(PIN_ROD_ENC_A, PIN_ROD_ENC_B, 600);
static void doA2(){rodenc_.handleA();}
static void doB2(){rodenc_.handleB();}
#elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_PWM
static MagneticSensorPWM rodenc_ = MagneticSensorPWM(PIN_ROD_ENC_B, 0, 1000);
static void doPWM(){rodenc_.handlePWM();}
#elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_I2C
static MagneticSensorI2C rodenc_ = MagneticSensorI2C(AS5600_I2C);
#endif

static bool enableMotor_ = true;
static float rodAngle_ = 0.0;
static float rodVelocity_ = 0.0;
static float motorAngle_ = 0.0;
static float motorVelocity_ = 0.0;
static float motorVelocityLimit_ = 28.0;
static float motorOutputLimit_ = 1000.0;
static float outputAmplifier_ = 1.0;
static float encoffset_ = 0.0;
static bool encmon_ = false;
static bool activeMotorEvent_ = false;

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Functions - Core0
 *----------------------------------------------------------------------
 */

void setup()
{
  //////////////////////////
  // Setup SysClock

  //set_sys_clock_khz(144000, true);

  //////////////////////////
  // Setup debug serial
  Serial.begin(115200);
  #if ENABLE_SETUP_SERIAL_HOST_WAIT
  delay(SETUP_SERIAL_HOST_WAIT_MS);
  #endif
  //Serial.printf("START SETUP\n");
  Serial.print("START SETUP");
  Serial.print("\n");

  //////////////////////////
  // Setup modules
  
  debugTimer_.setIntervalMs(1000);
  processTimer_.setIntervalMs(10);

  // Setup serial for motor controll
  Serial1.setTX(PIN_BLDC_CTRL_UART_TX);
  Serial1.setRX(PIN_BLDC_CTRL_UART_RX);
  Serial1.begin(115200);

  // Init rod encoder
  #if CONFIG_SENSOR == CONFIG_SENSOR_ENCODER
  rodenc_.pullup =  Pullup::USE_INTERN;
  rodenc_.quadrature =  Quadrature::Q_OFF;
  rodenc_.init();
  rodenc_.enableInterrupts(doA2, doB2);
  #elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_PWM
  rodenc_.init();
  rodenc_.enableInterrupt(doPWM);
  #elif CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_I2C
  Wire1.setSDA(PIN_ROD_ENC_I2C_SDA);
  Wire1.setSCL(PIN_ROD_ENC_I2C_SCK);
  rodenc_.init(&Wire1);
  #endif

  // Wait rod stable and set rod offset
  wait_rod_stable();

  // Enable motor encoder monitor (interval = 10ms) and wait motor event
  wait_motor_startup();

  // Setup Parameters
  {
    motorVelocityLimit_            = 28.0;
    motorOutputLimit_              = 1000.0;
    outputAmplifier_               = 1.0;
    ipb_.outputLimit_              = 5.000000;
    ipb_.kSwingUp_                 = 0.04000;
    ipb_.balanceAngle_             = 0.500000;
    ipb_.enableTransitionLQR_      = 0;
    ipb_.upRightAngle_             = 0.200000;
    ipb_.upRightTimeMs_            = 200;
    ipb_.kTrans1_                  = 6.000000;
    ipb_.kTrans2_                  = 0.000000;
    ipb_.kTrans3_                  = 0.000000;
    ipb_.kTrans4_                  = 0.000000;
    ipb_.kBala1_                   = 25.000000;
    ipb_.kBala2_                   = 0.700000;
    ipb_.kBala3_                   = -0.700000;
    ipb_.kBala4_                   = -0.001000;
    ipb_.pidMotAngleP_             = 0.000000;
    ipb_.pidMotAngleI_             = 0.000000;
    ipb_.pidMotAngleD_             = 0.000000;
    ipb_.pidMotAngleLimitMax_      = 0.200000;
    ipb_.pidMotAngleLimitMin_      = -0.200000;
    ipb_.pidMotAngleReverse_       = 0;
    ipb_.pidMotAngleSetPoint_      = 0.000000;
    ipb_.enableSwingDownLQR_       = 0;
    ipb_.kDown1_                   = 0.000000;
    ipb_.kDown2_                   = 0.000000;
    ipb_.kDown3_                   = 0.000000;
    ipb_.kDown4_                   = 0.000000;
    ipb_.kSwingDown_               = 0.010000;
    ipb_.swingDownStabilizeTimeMs_ = 1000;
    //ipb_.lpfRodVel_                = 0.000000;
    //ipb_.lpfArmVel_                = 0.000000;
    //ipb_.lpfVoltage_               = 0.000000;
  }
  ipb_.init();
}

void loop()
{
  //////////////////////////
  // Main Process

#if 0
  if (abs(motorVelocity_) > motorVelocityLimit_) {
    Serial.printf("velocity limit\n");
    force_stop();
  }
#else
  bool detectVelLimit = false;
  if (abs(motorVelocity_) > motorVelocityLimit_) {
    detectVelLimit = true;
  }
#endif

  if (processTimer_.check()) {
    rodenc_.update();
    rodAngle_ = rodenc_.getAngle() + encoffset_;
    rodVelocity_ = rodenc_.getVelocity();

    if (encmon_) {
      #if CONFIG_SENSOR == CONFIG_SENSOR_MAGNETIC_PWM
      static unsigned long plu_min = 0xFFFF;
      static unsigned long plu_max = 0;
      if (plu_min > rodenc_.pulse_length_us) plu_min = rodenc_.pulse_length_us;
      if (plu_max < rodenc_.pulse_length_us) plu_max = rodenc_.pulse_length_us;
      Serial.printf("%d, %d, %d\n", rodenc_.pulse_length_us, plu_min, plu_max);
      Serial.printf("%f, %f, %f, %f, %f\n", rodAngle_, rodVelocity_, motorAngle_, motorVelocity_, rodenc_.pulse_length_us);
      #else
      Serial.printf("%f, %f, %f, %f\n", rodAngle_, rodVelocity_, motorAngle_, motorVelocity_);
      #endif
    }

    if (enableMotor_) {
      ipb_.loop(
        rodAngle_,
        rodVelocity_,
        motorAngle_,
        motorVelocity_
      );

      // Get output power and set limitation.
      float output = ipb_.getOutput();
      output *= outputAmplifier_;
      output = constrain(output, -motorOutputLimit_, motorOutputLimit_);

      // Debug log
      //Serial.printf("%d %f\n", diffMicroSec, output);
      //Serial.printf("%f %f %f %f %f\n",　output, rodAngle_, rodVelocity_, motorAngle_, motorVelocity_);

      if (detectVelLimit) {
        output = 0.0;
      }

      // Set power to the motor
      Serial1.printf("T%f\n", output);
    }
  }

  //////////////////////////
  // Serial Command

  if (cmd_.loop() != 0) {
    commandParser(cmd_);
  }

  if (cmdMotor_.loop() != 0) {
    commandParserMotor(cmdMotor_);
  }

  //////////////////////////
  // Debug

  #if 0
  if (debugTimer_.check()) {
    //Serial.printf("Core Temp = %2.1f C\n", analogReadTemp());
    //Serial.printf("Degree = %f\n", rodenc_.Degrees());
    Serial.printf("Degree = %f\n", rodenc_.getAngle());
  }
  #endif

  #if 1
  onBoardLed_.loop();
  #endif
}

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Functions - Core1
 *----------------------------------------------------------------------
 */

void setup1()
{
#if ENABLE_SETUP_SERIAL_HOST_WAIT
  delay(SETUP_SERIAL_HOST_WAIT_MS);
#endif
}

void loop1()
{

}

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Functions
 *----------------------------------------------------------------------
 */

#define CMDSTART                if (0) {;}
#define ISCMD(name)             else if (strcmp(cmd.getCmd(), name) == 0)
#define ISCMD2(cmdname)         else if (strcmp(cmd.getParam(0), cmdname) == 0)
#define GETPARAM(index, type)   SerialCmd::stringTo ## type(cmd.getParam(index))

static void commandParser(SerialCmd & cmd)
{
  Serial.printf("CMD = %s\n", cmd.getCmd());

  CMDSTART
  ISCMD("ENABLE")
  {
    // Enable motor output
    enableMotor_ = true;
  }
  ISCMD("DISABLE")
  {
    // Disable motor output (target = 0)
    enableMotor_ = false;
  }
  ISCMD("P")
  {
    // Set config parameter
    CMDSTART

    // Controller configurations
    ISCMD2("MOTVLIM")   { motorVelocityLimit_            = GETPARAM(1, Float); }
    ISCMD2("MOTOLIM")   { motorOutputLimit_              = GETPARAM(1, Float); }
    ISCMD2("MOTAMP")    { outputAmplifier_               = GETPARAM(1, Float); }
    
    // IPB configurations
    ISCMD2("DT")        { ipb_.sampleTimeMs_             = GETPARAM(1, Int);   }
    ISCMD2("OLIM")      { ipb_.outputLimit_              = GETPARAM(1, Float); }
    ISCMD2("KSWUP")     { ipb_.kSwingUp_                 = GETPARAM(1, Float); }
    ISCMD2("BALAANGLE") { ipb_.balanceAngle_             = GETPARAM(1, Float); }
    ISCMD2("ENATRANS")  { ipb_.enableTransitionLQR_      = GETPARAM(1, Int);   }
    ISCMD2("URANGLE")   { ipb_.upRightAngle_             = GETPARAM(1, Float); }
    ISCMD2("URTIME")    { ipb_.upRightTimeMs_            = GETPARAM(1, Int);   }
    ISCMD2("SK1")       { ipb_.kTrans1_                  = GETPARAM(1, Float); }
    ISCMD2("SK2")       { ipb_.kTrans2_                  = GETPARAM(1, Float); }
    ISCMD2("SK3")       { ipb_.kTrans3_                  = GETPARAM(1, Float); }
    ISCMD2("SK4")       { ipb_.kTrans4_                  = GETPARAM(1, Float); }
    ISCMD2("BK1")       { ipb_.kBala1_                   = GETPARAM(1, Float); }
    ISCMD2("BK2")       { ipb_.kBala2_                   = GETPARAM(1, Float); }
    ISCMD2("BK3")       { ipb_.kBala3_                   = GETPARAM(1, Float); }
    ISCMD2("BK4")       { ipb_.kBala4_                   = GETPARAM(1, Float); }
    ISCMD2("ENAMAPID")  { ipb_.enablePidMotAngleControl_ = GETPARAM(1, Int);   }
    ISCMD2("MAPIDP")    { ipb_.pidMotAngleP_             = GETPARAM(1, Float); ipb_.initPidMotorAngleControl(); }
    ISCMD2("MAPIDI")    { ipb_.pidMotAngleI_             = GETPARAM(1, Float); ipb_.initPidMotorAngleControl(); }
    ISCMD2("MAPIDD")    { ipb_.pidMotAngleD_             = GETPARAM(1, Float); ipb_.initPidMotorAngleControl(); }
    ISCMD2("MAPIDMAX")  { ipb_.pidMotAngleLimitMax_      = GETPARAM(1, Float); ipb_.initPidMotorAngleControl(); }
    ISCMD2("MAPIDMIN")  { ipb_.pidMotAngleLimitMin_      = GETPARAM(1, Float); ipb_.initPidMotorAngleControl(); }
    ISCMD2("MAPIDDIR")  { ipb_.pidMotAngleReverse_       = GETPARAM(1, Int);   ipb_.initPidMotorAngleControl(); }
    ISCMD2("MAPIDSETP") { ipb_.pidMotAngleSetPoint_      = GETPARAM(1, Float); }
    ISCMD2("ENADLQR")   { ipb_.enableSwingDownLQR_       = GETPARAM(1, Int);   }
    ISCMD2("DK1")       { ipb_.kDown1_                   = GETPARAM(1, Float); }
    ISCMD2("DK2")       { ipb_.kDown2_                   = GETPARAM(1, Float); }
    ISCMD2("DK3")       { ipb_.kDown3_                   = GETPARAM(1, Float); }
    ISCMD2("DK4")       { ipb_.kDown4_                   = GETPARAM(1, Float); }
    ISCMD2("KSWDWN")    { ipb_.kSwingDown_               = GETPARAM(1, Float); }
    ISCMD2("SWDWNTIME") { ipb_.swingDownStabilizeTimeMs_ = GETPARAM(1, Int);   }
    ISCMD2("LPFRODVEL") { ipb_.lpfRodVel_                = LowPassFilter(GETPARAM(1, Float)); }
    ISCMD2("LPFRODANG") { ipb_.lpfArmVel_                = LowPassFilter(GETPARAM(1, Float)); }
    ISCMD2("LPFVOL")    { ipb_.lpfVoltage_               = LowPassFilter(GETPARAM(1, Float)); }

  }
  ISCMD("PSHOW")
  {
    // Show config parameters

    Serial.printf("%s = %f\n", "motorVelocityLimit_           " , motorVelocityLimit_            );
    Serial.printf("%s = %f\n", "motorOutputLimit_             " , motorOutputLimit_              );
    Serial.printf("%s = %f\n", "outputAmplifier_              " , outputAmplifier_               );

    Serial.printf("%s = %d\n", "ipb_.sampleTimeMs_            " , ipb_.sampleTimeMs_             );
    Serial.printf("%s = %f\n", "ipb_.outputLimit_             " , ipb_.outputLimit_              );
    Serial.printf("%s = %f\n", "ipb_.kSwingUp_                " , ipb_.kSwingUp_                 );
    Serial.printf("%s = %f\n", "ipb_.balanceAngle_            " , ipb_.balanceAngle_             );
    Serial.printf("%s = %d\n", "ipb_.enableTransitionLQR_     " , ipb_.enableTransitionLQR_      );
    Serial.printf("%s = %f\n", "ipb_.upRightAngle_            " , ipb_.upRightAngle_             );
    Serial.printf("%s = %d\n", "ipb_.upRightTimeMs_           " , ipb_.upRightTimeMs_            );
    Serial.printf("%s = %f\n", "ipb_.kTrans1_                 " , ipb_.kTrans1_                  );
    Serial.printf("%s = %f\n", "ipb_.kTrans2_                 " , ipb_.kTrans2_                  );
    Serial.printf("%s = %f\n", "ipb_.kTrans3_                 " , ipb_.kTrans3_                  );
    Serial.printf("%s = %f\n", "ipb_.kTrans4_                 " , ipb_.kTrans4_                  );
    Serial.printf("%s = %f\n", "ipb_.kBala1_                  " , ipb_.kBala1_                   );
    Serial.printf("%s = %f\n", "ipb_.kBala2_                  " , ipb_.kBala2_                   );
    Serial.printf("%s = %f\n", "ipb_.kBala3_                  " , ipb_.kBala3_                   );
    Serial.printf("%s = %f\n", "ipb_.kBala4_                  " , ipb_.kBala4_                   );
    Serial.printf("%s = %d\n", "ipb_.enablePidMotAngleControl_" , ipb_.enablePidMotAngleControl_ );
    Serial.printf("%s = %f\n", "ipb_.pidMotAngleP_            " , ipb_.pidMotAngleP_             );
    Serial.printf("%s = %f\n", "ipb_.pidMotAngleI_            " , ipb_.pidMotAngleI_             );
    Serial.printf("%s = %f\n", "ipb_.pidMotAngleD_            " , ipb_.pidMotAngleD_             );
    Serial.printf("%s = %f\n", "ipb_.pidMotAngleLimitMax_     " , ipb_.pidMotAngleLimitMax_      );
    Serial.printf("%s = %f\n", "ipb_.pidMotAngleLimitMin_     " , ipb_.pidMotAngleLimitMin_      );
    Serial.printf("%s = %d\n", "ipb_.pidMotAngleReverse_      " , ipb_.pidMotAngleReverse_       );
    Serial.printf("%s = %f\n", "ipb_.pidMotAngleSetPoint_     " , ipb_.pidMotAngleSetPoint_      );
    Serial.printf("%s = %d\n", "ipb_.enableSwingDownLQR_      " , ipb_.enableSwingDownLQR_       );
    Serial.printf("%s = %f\n", "ipb_.kDown1_                  " , ipb_.kDown1_                   );
    Serial.printf("%s = %f\n", "ipb_.kDown2_                  " , ipb_.kDown2_                   );
    Serial.printf("%s = %f\n", "ipb_.kDown3_                  " , ipb_.kDown3_                   );
    Serial.printf("%s = %f\n", "ipb_.kDown4_                  " , ipb_.kDown4_                   );
    Serial.printf("%s = %f\n", "ipb_.kSwingDown_              " , ipb_.kSwingDown_               );
    Serial.printf("%s = %d\n", "ipb_.swingDownStabilizeTimeMs_" , ipb_.swingDownStabilizeTimeMs_ );
    //Serial.printf("%s = %f\n", "ipb_.lpfRodVel_               " , ipb_.lpfRodVel_                );
    //Serial.printf("%s = %f\n", "ipb_.lpfArmVel_               " , ipb_.lpfArmVel_                );
    //Serial.printf("%s = %f\n", "ipb_.lpfVoltage_              " , ipb_.lpfVoltage_               );

  }
  ISCMD("M")
  {
    // echo
    Serial.printf("%s\n", cmd.getParam(0));
    // send motor command
    Serial1.printf("%s\n", cmd.getParam(0));
  }
  ISCMD("T")
  {
    // directly set the motor target value
    Serial1.printf("T%f\n", GETPARAM(0, Float));
  }
  ISCMD("E")
  {
    // Show rod / motor encoder status
    //Serial.printf("%f %f %f %f %f\n",
    //  rodAngle_, rodVelocity_, motorAngle_, motorVelocity_, ipb_.pidMotAngleOutput_);
    Serial.printf("%f %f %f %f %f\n",
      ipb_.rodAngle_, ipb_.rodVel_, ipb_.armAngle_, ipb_.armVel_, ipb_.pidMotAngleOutput_);
  }
  ISCMD("ENCMON")
  {
    // Set motor encoder monitor setting
    Serial1.printf("E%d\n", GETPARAM(0, Int));
  }
  ISCMD("EM")
  {
    // Encoder Monitor Enable/Disable
    encmon_ = GETPARAM(0, Int);
  }
  ISCMD("ER")
  {
    // Reset rod encoder
    rodenc_.init();
  }
  ISCMD("ER2")
  {
    // Reset rod encoder
    wait_rod_stable();
  }
  ISCMD("R")
  {
    // Force stop
    force_stop();
  }
  ISCMD("RESET")
  {
    // Reset controller
    watchdog_reboot(0,0,0);
  }
}

static void commandParserMotor(SerialCmd & cmd)
{
  //Serial.printf("CMD = %s\n", cmd.getCmd());
  CMDSTART
  ISCMD("E")
  {
    // Motor Encoder Angle and Velocity
    motorAngle_    = GETPARAM(0, Float);
    motorVelocity_ = GETPARAM(1, Float);

    activeMotorEvent_ = true;
  }
  ISCMD("Target:")
  {
    // Discard
  }
  else
  {
    // Dump all received strings
    Serial.printf("%s %s %s %s\n",
      cmd.getCmd(), cmd.getParam(0), cmd.getParam(1), cmd.getParam(2));
  }
}

/*++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * Functions
 *----------------------------------------------------------------------
 */

static void wait_rod_stable(void)
{
  Serial.printf("wait rod stable\n");

  int stablecount = 0;
  float rodAngle;
  float rodVelocity;
  float rodOffset = 0.0;

  while (1) {
    // Update rod status
    rodenc_.update();
    rodAngle = rodenc_.getAngle();
    rodVelocity = rodenc_.getVelocity();

    if (rodVelocity == 0.0) {
      stablecount++;
      if (stablecount > 100) {
        // rod is stabilized
        rodOffset = -rodAngle;
        break;
      }
    }

    // wait interval
    delay(10);
  }

  encoffset_ = rodOffset;
  
  Serial.printf("wait rod stable done %f\n", encoffset_);
}

static void wait_motor_startup(void)
{
  Serial.printf("wait motor startup\n");

  activeMotorEvent_ = false;

  int i = 0;
  while (1) {
    if (processTimer_.check()) {
      i++;
      if (i > 100) {
        // Enable motor encoder monitor (interval = 10ms)
        Serial1.printf("E10\n");
        i = 0;
      }
    }

    // Wait motor event
    if (cmdMotor_.loop() != 0) {
      commandParserMotor(cmdMotor_);
    }
    if (activeMotorEvent_) {
      break;
    }
  }

  Serial.printf("wait motor startup done\n");
}

static void force_stop(void)
{
  enableMotor_ = false;
  
  Serial1.printf("T%f\n", 0);
  Serial1.printf("T%f\n", 0);
  Serial1.printf("T%f\n", 0);

#if 0
  Serial1.printf("R\n");
  Serial.printf("wait bldc reset\n");
  delay(8000);

  Serial.printf("wait rod stable\n");
  float preVelocity_ = rodVelocity_;
  while (1) {
    if (processTimer_.check()) {
      rodAngle_ = -rodenc_.getAngle();
      rodVelocity_ = -rodenc_.getVelocity();
      if (preVelocity_ == 0.0 && rodVelocity_ == 0.0) {
        break;
      }
      preVelocity_ = rodVelocity_;
    }
  }

  delay(500);
  Serial.printf("restart\n");

  motorAngle_ = 0;
  motorVelocity_ = 0;
  rodenc_.init();
  //ipb_.init(ipbconfig_);

  Serial1.printf("E10\n");
#else
  delay(5000);
  motorVelocity_ = 0.0;
#endif

  enableMotor_ = true;
}