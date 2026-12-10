#pragma once
using namespace vex;

// you can define multiple robots with different motor configs
#define teamA_competition_bot 

#define UNUSED_PORT -21

#ifdef teamA_competition_bot
const int LEFT_PORT1 = -10;
const int LEFT_PORT2 = 9;
const int LEFT_PORT3 = UNUSED_PORT;
const int RIGHT_PORT1 = 8;
const int RIGHT_PORT2 = -7;
const int RIGHT_PORT3 = UNUSED_PORT;
const float WHEEL_DIAMETER = 2.75;
const float GEAR_RATIO = 0.75;

const int DRIVE_MODE = 1; //1 = double arcade, 2 = tank, 0 = single arcade
const bool LEFT_RIGHT_STICK_SWAP = false;
const int TOP_SPEED = 100; // overall drive speed limit, set to 100 if no speed limit
const int SPEED_HEIGHT_LIMIT = 60; // drive speed limit when lift is at max height, set to 100 if no speed reduction is needed

const int INERTIAL_PORT = 4;
const int INERTIAL_SCALE = 357;

const int GRABBER_PORT = 13;
const int GRABBER_SENSOR_PORT = UNUSED_PORT;

const int LIFT_PORT1 = -6;
const int LIFT_PORT2 = 5;
const int LIFT_SENSOR_PORT = -2;  
const float LIFT_MAX_HEIGHT = 940; // the max lift position, Set to 0 if lift position can not be correctly measured.

const int ROLLER_PORT = 11;  
const int OPTICAL_PORT = UNUSED_PORT;  

const int NUMBER_OF_MOTORS = 8;

#endif
#ifdef onemotortest
const int LEFT_PORT1 = UNUSED_PORT;
const int LEFT_PORT2 = UNUSED_PORT;
const int LEFT_PORT3 = UNUSED_PORT;
const int RIGHT_PORT1 = UNUSED_PORT;
const int RIGHT_PORT2 = UNUSED_PORT;
const int RIGHT_PORT3 = UNUSED_PORT;
const float WHEEL_DIAMETER = 2.75;
const float GEAR_RATIO = 0.75;

const int DRIVE_MODE = 1; //1 = double arcade, 2 = tank, 0 = single arcade
const bool LEFT_RIGHT_STICK_SWAP = false;
const int TOP_SPEED = 100; // overall drive speed limit, set to 100 if no speed limit
const int SPEED_HEIGHT_LIMIT = 60; // drive speed limit when lift is at max height, set to 100 if no speed reduction is needed

const int INERTIAL_PORT = UNUSED_PORT;
const int INERTIAL_SCALE = 357;

const int GRABBER_PORT = UNUSED_PORT;
const int GRABBER_SENSOR_PORT =UNUSED_PORT;

const int LIFT_PORT1 = UNUSED_PORT;
const int LIFT_PORT2 = UNUSED_PORT;
const int LIFT_SENSOR_PORT = UNUSED_PORT;  
const float LIFT_MAX_HEIGHT = 940; // the max lift position, Set to 0 if lift position can not be correctly measured.

const int ROLLER_PORT = 11;  
const int OPTICAL_PORT = 12;  

const int NUMBER_OF_MOTORS = 1;

#endif

#ifdef teamA_practice_bot
const int LEFT_PORT1 = 16;
const int LEFT_PORT2 = -17;
const int LEFT_PORT3 = UNUSED_PORT;
const int RIGHT_PORT1 = -18;
const int RIGHT_PORT2 = 19;
const int RIGHT_PORT3 = UNUSED_PORT;
const float WHEEL_DIAMETER = 2.75;
const float GEAR_RATIO = 0.75;

const int DRIVE_MODE = 1; //1 = double arcade, 2 = tank, 0 = single arcade
const bool LEFT_RIGHT_STICK_SWAP = false;
const int TOP_SPEED = 100; // overall drive speed limit, set to 100 if no speed limit
const int SPEED_HEIGHT_LIMIT = 60; // drive speed limit when lift is at max height, set to 100 if no speed reduction is needed

const int INERTIAL_PORT = 20;
const int INERTIAL_SCALE = 360;

const int GRABBER_PORT = 5;
const int GRABBER_SENSOR_PORT = UNUSED_PORT;

const int LIFT_PORT1 = -10;
const int LIFT_PORT2 = UNUSED_PORT;
const int LIFT_SENSOR_PORT = 9;  
const float LIFT_MAX_HEIGHT = 900; // the max lift position, Set to 0 if lift position can not be correctly measured.

const int ROLLER_PORT = 8;  
const int OPTICAL_PORT = UNUSED_PORT;  

const int NUMBER_OF_MOTORS = 7;

#endif



#ifdef subsystem_test
const int LEFT_PORT1 = UNUSED_PORT;
const int LEFT_PORT2 = UNUSED_PORT;
const int LEFT_PORT3 = UNUSED_PORT;  // use unused port for the third left motor
const int RIGHT_PORT1 = UNUSED_PORT;
const int RIGHT_PORT2 = UNUSED_PORT;
const int RIGHT_PORT3 = UNUSED_PORT; // use unused port for the third right motor
const float WHEEL_DIAMETER = 4.0;
const float GEAR_RATIO = 1/3.0;  // default cartiridge is 600rpm

const int DRIVE_MODE = 1;  //1 = double arcade, 2 = tank
const bool LEFT_RIGHT_STICK_SWAP = false;
const int SPEED_HEIGHT_LIMIT = 100; // drive speed limit when lift is at max height, set to 100 if no speed reduction is needed

const int INERTIAL_PORT = UNUSED_PORT;  //use unused negative port number to skip inertial sensor setup
const int INERTIAL_SCALE = 360;

const int GRABBER_PORT = -1;  // use unused port for the grabber motor

const int LIFT_PORT1 = 3;
const int LIFT_PORT2 = -4;  // use unused port for the second lift motor
const int LIFT_SENSOR_PORT = UNUSED_PORT;  // use unused port for the lift rotation sensor
const float LIFT_MAX_HEIGHT = 0;  // the max lift position is not set

const int ROLLER_PORT = -2;  
const int OPTICAL_PORT = UNUSED_PORT;  // use unused port for the optical sensor

const int NUMBER_OF_MOTORS = 2;

#endif

// external variables
extern motor_group liftMotor;
extern motor grabberMotor;
extern motor rollerMotor;
extern distance grabberSensor;

float speedLimitWithHeight();
float getLiftPosition(bool printPosition = false);

// ------------------------------------------------------------------------
//              System setup
// ------------------------------------------------------------------------

// A global instance of the brain used for printing to the V5 Brain screen.
extern brain Brain;
extern controller controller1;
// Forward declaration of the Drive class.
class Drivetrain;
// A global instance of the Drive class.
extern Drivetrain chassis;
extern int drive_mode;

void additionalSetupDriver();
void additionalSetupAuton();
void setChassisDefaults();
void quickTestCode();
void changeDriveMode();
void usercontrol();
void setupButtonMapping();

