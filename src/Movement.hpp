#pragma once
#include "main.h"
#include "Math_v3.hpp"
#include "Configuration.hpp"

extern bool background_action_finished;

int micro_string_to_value(char* str);

void set_drive_motor_speed_zero(Hardware robot);

void set_drive_motor_speed(DriveSpeedConfig speedCon, Hardware robot);

void shootXTimes_lib(int shots, int power, pros::Motor left_shooter, pros::Motor right_shooter);

void turnDegreesPID_lib(double targetHeadingLib, double turnType, long maxPower, int turnDirection,
    double headingKP, double headingKI, double headingKD, long timeoutMili,
    int exitConditionExpectedPasses, Hardware config);

void goStraightCmPID_lib(double cmDistance, double robotHeadingLib, int maxPower, int robotDirection, double headingKP,
    double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
    long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

void goStraightCmPID_lib(Point target_position, int maxPower, int robotDirection, double headingKP,
    double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
    long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

// void goStraight_XY_PID_lib(Point end_xy, double maxPower, double distance_accuracy_cm,
//     int heading_lock_threshold, double distance_lock_cm, int robotDirection,
//     double headingKP, double headingKI, double headingKD,
//     double distanceKP, double distanceKI, double distanceKD,
//     long timeoutMili, Hardware robot);

// void go_arc_XY_PID_lib(Point end_xy, double end_heading_degree, double maxPower,
//     double distance_accuracy_cm, int robotDirection,
//     double headingKP, double headingKI, double headingKD,
//     double distanceKP, double distanceKI, double distanceKD,
//     long timeoutMili, Hardware robot);

// void turn_lib(double targetHeadingLib, double turnType, long maxPower, long minPower, int turnDirection,
//     double headingKP, double headingKI, double headingKD, long timeoutMili,
//     bool is_odometry_update_allowed, Hardware config);

// void turn_lib(Point target_position, double turnType, long maxPower, long minPower, int turnDirection,
//     double headingKP, double headingKI, double headingKD, long timeoutMili,
//     bool is_odometry_update_allowed, Hardware robot);

// void goStraight_lib(double cmDistance, double robotHeadingLib, int maxPower, int robotDirection, double headingKP,
//     double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
//     long timeoutMili, int exitConditionExpectedPasses, Hardware robot);
    
// void goStraight_lib(Point target_position, int maxPower, int robotDirection, double headingKP,
//     double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
//     long timeoutMili, int exitConditionExpectedPasses, Hardware robot);

// void turnMP_lib(double targetHeadingLib, double turnType, long maxPower, long minPower, int turnDirection, long timeoutMili,
//                 bool is_odometry_update_allowed, Hardware config);

// void moveToPoint (Point target, int power, int direction, double kP_h, double kI_h, double kD_h, double kP_d, double kI_d, 
//                 double kD_d, int timeout);

void moveUntilContact (int left_power, int right_power, int timeout);

void run_background_action(std::string action);

int replace_variable_name_by_value(std::string &cmd, std::string distance_var_name, double distance,
                                    std::string heading_var_name, double heading);

void moveToPoint(Point targetP, int direction, double maxSpeed, double exitSpeed, double exitRadius, long exitMillis, 
                 PIDGains headingPID, PIDGains distancePID, int distanceScaleFactor, Hardware robot);
