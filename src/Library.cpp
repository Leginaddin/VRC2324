#include "main.h"
#include "Configuration.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <ostream>

void waitForTouch() {
    while (true) {
        // if (touch_sensor.get_value() <= 7)
        // {
        //     break;
        // }
        pros::delay(100);
    }
}


double cm_to_inches(double cm) {
    return cm / 2.54;
}

double inches_to_cm(double inch) {
    return inch * 2.54;
}

double degrees_to_radians(double deg) {
    return deg * M_PI / 180;
}

double radians_to_degrees(double rad) {
    return rad * 180 / M_PI;
}

int get_sign(double x)
{
    if (x > 0) return 1;
    else if (x < 0) return -1;
    return 0;
}

double get_terminal_angle(double theta)
{
    if (std::abs(theta) > 360)
    {
        int n = (int)theta / 360;
        theta = theta - n * 360;
    }
    if (theta < 0) theta += 360;
    return theta;
}

double encoder_degrees_to_cm(double degrees, double diameter_inches, double gear_ratio)
{
    double diameter_cm = inches_to_cm(diameter_inches);
    return diameter_cm * M_PI * (degrees / 360) * gear_ratio;
}

double get_right_encoder_deg(bool get_from_rotation_sensor)
{ //true = rotation sensor, false = motor encoder 
    if (get_from_rotation_sensor == true)
    {
        return 0; //Y_right_encoder.get_position() / 100.0;
    }

    // return (r_f_motor.get_position() + r_b_motor.get_position() + r_h_motor.get_position()) / 3.0;

    double RF_position, RB_position, RH_position;
    bool RF_read_success, RB_read_success, RH_read_success;
    RF_position = r_f_motor.get_position();
    RB_position = r_b_motor.get_position();
    RH_position = r_h_motor.get_position();
    if(RF_position != INFINITY && RF_position != -INFINITY){   //read front motor success
        RF_read_success = true;
    } else {
        RF_read_success = false;
    }

    if(RB_position != INFINITY && RB_position != -INFINITY){   //read front motor success
        RB_read_success = true;
    } else {
        RB_read_success = false;
    }

    if(RH_position != INFINITY && RH_position != -INFINITY){   //read front motor success
        RH_read_success = true;
    } else {
        RH_read_success = false;
    }

    if(RF_read_success && RB_read_success && RH_read_success){
        return (RF_position + RB_position + RH_position) / 3.0;
    } else if(RF_read_success && RB_read_success){
        return (RF_position + RB_position) / 2.0;
    } else if(RB_read_success && RH_read_success){
        return (RB_position + RH_position) / 2.0;
    } else if(RF_read_success && RH_read_success){
        return (RF_position + RH_position) / 2.0;
    } else if(RF_read_success){
        return RF_position;
    } else if(RB_read_success){
        return RB_position;
    }  else if(RH_read_success){
        return RH_position;
    } 
    
    // std::cout<< "All right motors failed" << std::endl;
    return INFINITY;
}


/**
 * The function returns the average position of the left motor encoders in degrees.
 * 
 * @param get_from_rotation_sensor A boolean variable that indicates whether to get the left encoder
 * value from a rotation sensor or from the lf_motor and lb_motor positions.
 * 
 * @return a double value.
 */
double get_left_encoder_deg(bool get_from_rotation_sensor)
{  
    if (get_from_rotation_sensor == true)
    {
        return 0; //Y_left_encoder.get_position() / 100.0;
    }

    // return (l_f_motor.get_position() + l_b_motor.get_position() + l_h_motor.get_position()) / 3.0;

    double LF_position, LB_position, LH_position;
    bool LF_read_success, LB_read_success, LH_read_success;
    LF_position = l_f_motor.get_position();
    LB_position = l_b_motor.get_position();
    LH_position = l_h_motor.get_position();
    if(LF_position != INFINITY && LF_position != -INFINITY){   //read front motor success
        LF_read_success = true;
    } else {
        LF_read_success = false;
    }

    if(LB_position != INFINITY && LB_position != -INFINITY){   //read front motor success
        LB_read_success = true;
    } else {
        LB_read_success = false;
    }

    if(LH_position != INFINITY && LH_position != -INFINITY){   //read front motor success
        LH_read_success = true;
    } else {
        LH_read_success = false;
    }

    if(LF_read_success && LB_read_success && LH_read_success){
        return (LF_position + LB_position + LH_position) / 3.0;
    } else if(LF_read_success && LB_read_success){
        return (LF_position + LB_position) / 2.0;
    } else if(LB_read_success && LH_read_success){
        return (LB_position + LH_position) / 2.0;
    } else if(LF_read_success && LH_read_success){
        return (LF_position + LH_position) / 2.0;
    } else if(LF_read_success){
        return LF_position;
    } else if(LB_read_success){
        return LB_position;
    }  else if(LH_read_success){
        return LH_position;
    } 
    
    // std::cout<< "All left motors failed" << std::endl;
    return INFINITY;
}

/**
 * The function returns the value of the X encoder in degrees.
 * 
 * @return a double value, which is currently set to 0.
 */
double get_X_encoder_deg(){
    return X_encoder.get_position() / 100;
}

double get_Y_encoder_deg(){
    return Y_encoder.get_position() / 100;
}

double truncate(float x, float cap)
{
    if (std::fabs(x) > std::fabs(cap))
    {
        x = cap * getSign(x);
    }
    return x;
}

double get_robot_heading_lib(pros::IMU inertial)
{
    long t = pros::millis();
    bool display = true;
    double driftRate = 360/356.2; //360/355.45;
    double theta;
    double reading;

    //if you want to continue the operation even inertial failed, reduce 500 to small number or 2.
    int count = 500;
    int display_interval = 200;
    int pre_time = pros::millis();
    for(int i = 0; i < count; i++) {   
        reading = inertial.get_rotation();
        if(reading != -INFINITY && reading != INFINITY){
            break;
        } else {
            if(display == true){
                // std::cout<< "Inertial reading INF... " << std::endl; 
                display = false;
                pre_time = pros::millis();
            } else {
                if(pros::millis() - pre_time > display_interval){
                    // std::cout<< "Inertial reading INF... " << std::endl;
                    pre_time  = pros::millis();
                }
            }
        }
        pros::delay(10);
    }
    theta = -reading * driftRate;
    return theta + sys_initial_robot_heading - sys_initial_to_auton_drifting;
}

double get_robot_heading_radians_lib(pros::IMU inertial)
{
    return get_robot_heading_lib(inertial) / (180/3.1415926);
    // return ((0 - inertial.get_rotation() + sys_initial_robot_heading - sys_initial_to_auton_drifting) 
    //          / (180 / 3.1415926));
}

double get_average_Y_encoder()
{
// double left_Y = (lb_motor.get_position() + lm_motor.get_position() + lf_motor.get_position()) / 3.0;
// double right_Y = (rb_motor.get_position() + rm_motor.get_position() + rf_motor.get_position()) / 3.0;
// return 0.5* (left_Y + right_Y);
    return 0.5 * (get_left_encoder_deg(false) + get_right_encoder_deg(false));
}

void set_motor_move(int left, int right){
    l_f_motor.move(left);
    l_h_motor.move(left);
    l_b_motor.move(left);
    r_f_motor.move(right);
    r_h_motor.move(right);
    r_b_motor.move(right);
}

void set_intake_move(int pow){
    l_intake_motor.move(pow);
    r_intake_motor.move(pow);
}

void set_kicker_move(int pow){
    l_slapper_motor.move(pow);
    r_slapper_motor.move(pow);
}

