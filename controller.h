#ifndef CONTROLLER_H
#define CONTROLLER_H
#include "main.h"
#include "math.h"

/****************************************************************************************************************
* 2022 Game field coodinate system setting:
*****************************************************************************************************************/
using namespace pros;

# define ROBOT_TURN_KP 7
# define ROBOT_TURN_KD_1 50
# define ROBOT_TURN_KD_2 20
# define ROBOT_LINER_KP 0.4
# define ROBOT_LINER_KD 5

// port assignments //aa
#define RIGHT_FRONT_DRIVE_MOTOR_PORT 15
#define RIGHT_BACK_DRIVE_MOTOR_PORT 7
#define LEFT_FRONT_DRIVE_MOTOR_PORT 19
#define LEFT_BACK_DRIVE_MOTOR_PORT 4
#define INTAKE_MOTOR_PORT 5
#define INTAKE2_MOTOR_PORT 8
#define LEFT_FLYWHEEL_MOTOR_PORT 9
#define SHOOTER_ARM_MOTOR_PORT 3

#define INERTIAL_SENSOR_PORT 20
#define OPTICAL_SENSOR_PORT 10
#define OPTICAL_SENSOR_PORT_LEFT 2

#define X_ENCODER_TOP_PORT 'H'
#define X_ENCODER_BOTTOM_PORT 'H'
#define Y1_ENCODER_TOP_PORT 'A'
#define Y1_ENCODER_BOTTOM_PORT 'B'
#define Y2_ENCODER_TOP_PORT 'C'
#define Y2_ENCODER_BOTTOM_PORT 'D'
#define LOADER_PNEUMATIC_PORT 'E'
#define TOUCH_SENSOR_PORT 'F'
#define ENDGAME_PNEUMATIC_PORT 'G'

//--------------------------------------------
//auto program type

#define LEFT_6 1
#define LEFT_5 2
#define SOLO_SIX 4  //3 tile start, no preload
#define RIGHT_5 5 //2 tile start with payload
#define AUTON_SKILL 6

//drive train move type
#define MOVE_FORWARD 1
#define MOVE_BACKWARD -1
#define MOVE_RIGHT 1
#define MOVE_LEFT -1

#define ONE_WHEEL_TURN_FORWARD 2
#define ONE_WHEEL_TURN_BACKWARD 3
#define TWO_WHEEL_TURN_FORWARD 2
#define TWO_WHEEL_TURN_BACKWARD 3
#define ON_SPOT_TURN 1

#define COUNTER_CLOCKWISE -1
#define CLOCKWISE 1
#define TURN_SMALLEST_ANGLE 0

#define POSITION_UPDATE_X 1
#define POSITION_UPDATE_Y 2
#define POSITION_UPDATE_XY 3
#define POSITION_UPDATE_INCREMENT 4
#define BY_PASS_VALUE 999999


extern Point robotPosition;
extern Point HOME_RED_1 ;
extern Point HOME_RED_1_I ;
extern Point HOME_BLUE_1 ;
extern Point HOME_BLUE_1_I ;
extern Point GOAL_RED ;
extern Point GOAL_BLUE ;
extern Point SHOOT_RED_LEFT ;
extern Point SHOOT_RED_CENTER ;
extern Point SHOOT_RED_RIGHT ;
extern Point RED_LEFT ;
extern Point RED_RIGHT ;
extern Point FIELD_CENTER ;
extern Point robotPosition;
extern bool xyUpdatePermitted;

//roller coller
#define TURN_TO_RED 1
#define TURN_TO_BLUE -1
#define RED 1
#define BLUE -1
#define NONE_RED_BLUE 0

//action global variable
extern double flyWheelSpeed ; // 0 = stopped, 1 =forward
extern double intakeSpeed ;
extern int shooter_level ;
extern bool indexerState  ;
extern bool endgameState  ;
extern double vision_head ;

typedef struct
{
    pros::Motor leftFrontMotorLib;
    pros::Motor leftBackMotorLib;
    pros::Motor rightFrontMotorLib;
    pros::Motor rightBackMotorLib;
    pros::Imu inertialSensorLib;
    pros::Motor intakeMotorLib;
    pros::Motor intake2MotorLib;
    pros::Motor armMotorLib;
    pros::Motor leftFlyWheelLib;
    pros::ADIEncoder x_encoderLib;
    pros::ADIEncoder y_left_encoderLib;
    pros::ADIEncoder y_right_encoderLib;
    pros::ADIPort touch_sensorLib;
    pros::Optical optical_sensor_rightLib; //detect rollor color
    pros::Optical optical_sensor_leftLib;
    pros::Controller masterLib;
    pros::ADIDigitalOut loader_piston;
}  Hardware;
extern Hardware robot;
//

// This variable defines the drifting angle during the period
// after Inertial sensor reset in Initialization() and before the starting of auton.
extern double sys_initial_to_auton_drifting;
extern double sys_initial_robot_heading;

void waitForTouch();
void set_drive_motor_speed(DriveSpeedConfig config);
void set_drive_motor_speed_zero();

//autonoumous function
void auto_fn(int auton_type);
void position_trace_fn(void* param);

// extern void goStraightCmPID_lib(double cmDistance, double robotHeadingLib, int maxSpeed, int robotDirection, double headingKP, double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD, long timeoutMili, int exitConditionExpectedPasses);
void goStraightCmPID_lib(double cmDistance, double robotHeadingLib, int maxSpeed, int robotDirection, long timeoutMili, int exitConditionExpectedPasses);
void turnDegreesPID_lib(double targetHeadingLib, double turnType, long maxPower, int turnDirection, long timeoutMili, int exitConditionExpectedPasses);


//odometry function
void goStraightPointPID_lib(Point target, int maxPower, int robotDirection, double headingKP,
                         double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
                         long timeoutMili, int exitConditionExpectedPasses);
void turnToPointPID_lib(Point target, long maxPower, double headingKP, double headingKI,
                        double headingKD, long timeoutMili, int exitConditionExpectedPasses);
void turnToPointPID_lib(Point target);

void moveToPoint_lib(Point target);
void backToPoint_lib(Point target);

void displayPosition();
void displayMessage(std::string msg);
void updatePosition(int updateType, double xPos, double yPos);
void updatePosition(int updateType, double pos);
void updatePosition(Point p1);
void testKp(double kp, double offset);
void testKd(double kd, double offset, double power);
void testDistanceKd(double kd, double offset, double power);

#endif
