#pragma once

#include "main.h"
#include "Library.hpp"
#include "Math_v3.hpp"
#include "Async.hpp"
#include <cmath>
#include <ostream>
#include <iostream>
#include "Odometry.hpp"
#include <vector>

using namespace std;
using namespace pros;

// MOTOR PORT //
#define L_INTAKE_PORT 6
#define R_INTAKE_PORT 16

//600 rpm cartrige
#define LF_MOTOR_PORT 20
//600 rpm cartrige
#define LB_MOTOR_PORT 10 
//600 rpm cartrige
#define LH_MOTOR_PORT 18
//600 rpm cartrige
#define RF_MOTOR_PORT 11
//600 rpm cartrige
#define RB_MOTOR_PORT 1 
//600 rpm cartrige
#define RH_MOTOR_PORT 12

#define RIGHT_SLAPPER_MOTOR_PORT 2
#define LEFT_SLAPPER_MOTOR_PORT 8

// SENSOR PORTS // 
#define INERTIAL_SENSOR_PORT 3
#define LEFT_DISTANCE_PORT 9
#define RIGHT_DISTANCE_PORT 15
#define BACK_DISTANCE_PORT 19
#define X_ENCODER_PORT 4
#define Y_ENCODER_PORT 5

// PISTON PORTS //

#define INTAKE_RAISE_PISTON_PORT 'D'
#define RIGHT_WING_PISTON_PORT 'F'
#define LEFT_WING_PISTON_PORT 'G'
#define PTO_PISTON_PORT 'E'
#define SCOOPER_PISTON_PORT 'A'
#define LATCH_PISTON_PORT 'B'
//potentiometer is used to select program to run 
#define POTENTIOMETER_PORT 'H' 

//DEFINES

#define ENCODER_DIAMETER_IN 3.25
#define X_ENCODER_DIAMETER_IN 2.00
#define Y_ENCODER_DIAMETER_IN 2.00
//48/72
#define ENCODER_GEAR_RATIO 0.75
#define X_ENCODER_GEAR_RATIO 1.00
#define Y_ENCODER_GEAR_RATIO 1.00
//48/72
#define ENCODER_TO_WHEEL_GEAR_RATIO 0.75
#define DRIVE_WHEEL_DIAMETER_INCH 3.25

#define MOVE_FORWARD 1
#define MOVE_BACKWARD -1

#define ON_SPOT_TURN 1
#define ONE_WHEEL_TURN_FORWARD 2
#define ONE_WHEEL_TURN_BACKWARD 3
#define TWO_WHEEL_TURN_FORWARD 4
#define TWO_WHEEL_TURN_BACKWARD 5

#define PRIORITY_SHARP 1
#define PRIORITY_GRADUAL 2
#define PRIORITY_SMOOTH 3

#define RUN_CLOSE_SIDE_WP   1
#define RUN_FAR_SIDE_WP     2
#define RUN_CLOSE_SIDE_COMP 3
#define RUN_FAR_SIDE_COMP   4
#define CLOSE_5BALL         5
#define FAR_6BALL           6
#define NOT_USED_7          7
#define NOT_USED_8          8
#define SKILLS_FAST         9
#define RUN_SKILL           10

#define INTAKE_ASYNC 0
#define SLAPPER_ASYNC 1
#define LEFT_WING_ASYNC 2
#define RIGHT_WING_ASYNC 3
#define SCOOPER_ASYNC 4
#define PTO_ASYNC 5
#define LATCH_ASYNC 6


// EXTERNAL DEFINITIONS //
extern pros::Controller master;

extern pros::Motor l_f_motor;
extern pros::Motor l_b_motor;
extern pros::Motor l_h_motor;
extern pros::Motor r_f_motor;
extern pros::Motor r_b_motor;
extern pros::Motor r_h_motor;
extern pros::Motor l_intake_motor;
extern pros::Motor r_intake_motor;
extern pros::Motor r_slapper_motor;
extern pros::Motor l_slapper_motor;

extern pros::IMU inertial_sensor;

extern pros::ADIDigitalOut left_wing_piston;
extern pros::ADIDigitalOut right_wing_piston;
extern pros::ADIDigitalOut intake_raise_piston;
extern pros::ADIDigitalOut pto_piston;
extern pros::ADIDigitalOut latch_piston;
extern pros::ADIDigitalOut scooper_piston;

extern pros::ADIPotentiometer program_select_potentiometer;
extern int selected_program_num;

extern pros::Distance back_distance_sensor;
extern pros::Distance right_distance_sensor;
extern pros::Distance left_distance_sensor;

extern pros::Rotation X_encoder;
extern pros::Rotation Y_encoder;

extern double sys_initial_robot_heading;
extern double sys_initial_to_auton_drifting;
extern RobotCoordinate sys_coordinates;
extern bool competitionBool;
extern double errorFlag; // to coordinate async movements (instead of piston and intake action) (every movement will use this to indicate error and the flags will be specified in the route code)

struct Hardware
{
    pros::Motor leftFrontMotorLib;
    pros::Motor leftHighMotorLib;
    pros::Motor leftBackMotorLib;
    pros::Motor rightFrontMotorLib;
    pros::Motor rightHighMotorLib;
    pros::Motor rightBackMotorLib;
    pros::Motor intakeMotorLib;
    pros::Imu inertialSensorLib;
};

typedef struct
{
    int motorPower;
    long startingDelay_ms;
    long lastingTime_ms;
    int endPower;
    int runTimes;
} IntakeAction;

typedef struct
{
    pros::ADIDigitalOut piston;
    bool first;
    bool second;
    long delay;
    bool run;
} PistonAction;

class AsyncFunc {       
    public:             
        int function;
        double state;        
        double condition;
        int conditionType;
        AsyncFunc(int function, int state, int condition);
};


extern Hardware my_robot;
//auton tasks for multitasking
extern IntakeAction intakeAction_1;
extern IntakeAction intakeAction_2;
extern IntakeAction intakeAction_3;
extern bool intakeBreak;
extern void intake_set_fn(void* param);
extern void breakAll();
extern pros::Task intake_auton_task;
extern PistonAction piston_set;
extern void piston_set_fn(void* param);

extern pros::Task program_select_task;
extern void program_select_fn(void* param);

extern double puncherTarget;

//ASYNC STUFF

extern double asyncDistError;
extern double asyncAngleError;
extern int asyncBool; // 0 is dist 1 is angle
extern int asyncFlag; //1 means moveFunc ended, 0 means moveFunc in progress

extern std::vector<AsyncFunc> asyncQueue;

// ROUTES

void test();
void test_async();
void test_PID();
void far_safe_WP();
void kaitlyn_close_safe_WP();
void kaitlyn_far_safe_WP();
void skills_cross_back_pass(); //use this one
void skills_cross_front_pass();
void skills_JAR();
void CANOPEN_skills();
void CANOPEN_skillsv1();
void kala_close_awp();
void op_control_skills();
void far_6ball_COMP();

void allen_close_side_COMP();
void allen_far_side_AWP();
void allen_far_side_COMP();

void canopen_close_comp();
void canopen_far_comp();  // slot 4

void worldSkillsv1(double shotTime); 
void worldSkillsv2(double shotTime); 
void w_close_awp();
void w_far_awp();
void w_close_rush();
void w_far_rush();
void w_close_8ball();
void w_far_8ball();
void w_close_5ball();
void w_far_6ball();
void w_far_6ball_v2();
void w_far_6ball_rush();



//vision sig for green tri-ball.
//vision::signature SIG_1 (1, -6241, -5443, -5842, -5749, -4921, -5335, 8.100, 0);