#pragma once
#include "main.h"


void waitForTouch();
double cm_to_inches(double cm);
double inches_to_cm(double inch);
double degrees_to_radians(double deg);
double radians_to_degrees(double deg);
int get_sign(double x);
double get_terminal_angle(double theta);
double encoder_degrees_to_cm(double degrees, double diameter_inches, double gear_ratio);
double get_right_encoder_deg(bool get_from_rotation_sensor); //true = rotation sensor, false = motor encoder 
double get_left_encoder_deg(bool get_from_rotation_sensor); //true = rotation sensor, false = motor encoder 
double get_X_encoder_deg();
double get_Y_encoder_deg();
double truncate(float x, float cap);
double get_robot_heading_lib(pros::IMU inertial);
double get_robot_heading_radians_lib(pros::IMU inertial);
double get_average_Y_encoder();
void set_motor_move(int left, int right);
void set_arm_move(double power);
void set_intake_move(int pow);
void set_kicker_move(int pow);

