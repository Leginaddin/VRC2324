#include "main.h"
#include "Configuration.hpp"
#include "Movement.hpp"
#include "pros/rtos.hpp"
#include <ostream>

void w_close_awp(){

}

void w_far_awp(){

}

void w_close_rush(){

}

void w_far_rush(){

}

void w_close_8ball(){

}

void w_far_8ball(){

}

void w_close_5ball(){
    sys_initial_robot_heading = 180;
    sys_coordinates = {319.5,  90.0};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    piston_set = { right_wing_piston, 1, 0, 300, 1};
    set_intake_move(127);
    moveToPoint({200,120}, MOVE_FORWARD, 127, 0, 5, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    left_wing_piston.set_value(true);
    moveToPoint({210,165}, MOVE_FORWARD, 127, 0, 5, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    piston_set = {left_wing_piston, 1, 0, 500, 1};
    moveToPoint({300,60}, MOVE_BACKWARD, 127, 0, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    turnDegreesPID_lib(70, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    set_intake_move(-127);
    scooper_piston.set_value(false);
    delay(500);
    intake_raise_piston.set_value(false);
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    turnDegreesPID_lib(340, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    scooper_piston.set_value(true);
    moveToPoint({345,120}, MOVE_FORWARD, 127, 0, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    left_wing_piston.set_value(true);
    moveToPoint({345,160}, MOVE_FORWARD, 127, 10, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    left_wing_piston.set_value(false);

    set_motor_move(0,0);  
    waitForTouch();

}

void w_far_6ball(){
    sys_initial_robot_heading = 90;
    sys_coordinates = {30.0,  150.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    set_intake_move(127);
    delay(500);
    moveToPoint({30,90}, MOVE_BACKWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_intake_move(0);
    moveToPoint({52,68}, MOVE_BACKWARD, 80, 0, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    turnDegreesPID_lib(315, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    set_intake_move(-127);
    delay(300);
    turnDegreesPID_lib(225, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    intake_raise_piston.set_value(false);
    scooper_piston.set_value(true);
    goStraightCmPID_lib(5, 225, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 200, 1, my_robot); 
    turnDegreesPID_lib(300, ON_SPOT_TURN, 80, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    scooper_piston.set_value(false);
    intake_raise_piston.set_value(true);
    // left_wing_piston.set_value(true);  
    goStraightCmPID_lib(40, 320, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 
    goStraightCmPID_lib(20, 355, 127, MOVE_FORWARD, 7, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 
    set_motor_move(127,127);
    delay(600);
    // left_wing_piston.set_value(false);  
    goStraightCmPID_lib(10, 0, 127, MOVE_BACKWARD, 7, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 80, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 800, 2, my_robot);
    set_intake_move(127);
    moveToPoint({120,175}, MOVE_FORWARD, 127, 0, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    turnDegreesPID_lib(300, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 800, 2, my_robot);
    set_intake_move(-80);
    goStraightCmPID_lib(20, 300, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 1, my_robot); 
    turnDegreesPID_lib(40, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 800, 1, my_robot);
    set_intake_move(127);
    moveToPoint({180,165}, MOVE_FORWARD, 127, 0, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    left_wing_piston.set_value(true);  
    moveToPoint({170,60}, MOVE_FORWARD, 127, 0, 5, 1000, {13,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_motor_move(127,127);  
    delay(500);

    set_motor_move(0,0);  
    waitForTouch();

}



void w_far_6ball_v2(){ // RUSH and 2775V spin
    sys_initial_robot_heading = 180;
    sys_coordinates = {38.0,  90.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    set_intake_move(127);
    left_wing_piston.set_value(true);
    piston_set = {left_wing_piston, 1, 0, 400, 1};
    moveToPoint({155,140}, MOVE_BACKWARD, 127, 50, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // right_wing_piston.set_value(true);
    turnDegreesPID_lib(110, ON_SPOT_TURN, 127, CLOCKWISE, 8, 0, 0.3, 1000, 1, my_robot);
    // right_wing_piston.set_value(false);
    // turnDegreesPID_lib(90, ON_SPOT_TURN, 80, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    moveToPoint({170,160}, MOVE_FORWARD, 127, 0, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // right_wing_piston.set_value(false);
    moveToPoint({60,60}, MOVE_BACKWARD, 127, 0, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    




    set_motor_move(0,0);  
    waitForTouch();

}


void w_far_6ball_rush(){ // RUSH 
    sys_initial_robot_heading = 00;
    sys_coordinates = {38.0,  90.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    set_intake_move(127);
    right_wing_piston.set_value(true);
    piston_set = {right_wing_piston, 1, 0, 400, 1};
    moveToPoint({160,120}, MOVE_FORWARD, 127, 50, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({60,60}, MOVE_BACKWARD, 127, 0, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    turnDegreesPID_lib(315, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 600, 1, my_robot);
    set_intake_move(-127);
    delay(300);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 500, 1, my_robot);
    moveToPoint({35,100}, MOVE_FORWARD, 127, 70, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_intake_move(127);
    moveToPoint({30,168}, MOVE_FORWARD, 127, 0, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({30,90}, MOVE_BACKWARD, 127, 50, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot); 
    turnDegreesPID_lib(295, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 1000, 2, my_robot);
    set_intake_move(-127);   
    moveToPoint({50,45}, MOVE_FORWARD, 127, 0, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    intake_raise_piston.set_value(false);
    scooper_piston.set_value(false);
    turnDegreesPID_lib(300, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 2, my_robot);
    scooper_piston.set_value(true);
    intake_raise_piston.set_value(true);

    set_motor_move(0,0);  
    waitForTouch();
    



    turnDegreesPID_lib(330, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 2, my_robot);
    set_intake_move(-127);
    delay(500);
    intake_raise_piston.set_value(false);
    scooper_piston.set_value(false);
    turnDegreesPID_lib(300, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 2, my_robot);
    scooper_piston.set_value(true);
    intake_raise_piston.set_value(true);
    set_motor_move(50,127);
    delay(500);
    // moveToPoint({45,45}, MOVE_FORWARD, 127, 50, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    




    set_motor_move(0,0);  
    waitForTouch();

}



void worldSkillsv2(double shotTime){ //assume 41 seconds remain
    long start_time = pros::millis();
    int shotSpeed = 100;

    sys_initial_robot_heading = 225;
    sys_coordinates = {330.0,  68.5};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    // intake_raise_piston.set_value(0);
    addAsyncFunc (RIGHT_WING_ASYNC, 1, 100);
    moveToPoint({280,45}, MOVE_FORWARD, 127, 127, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // addAsyncFunc (INTAKE_ASYNC, -127, 100);
    // turnDegreesPID_lib(180, ONE_WHEEL_TURN_FORWARD, 127, CLOCKWISE, 40, 0, 0.3, 600, 1, my_robot);
    // moveToPoint({255,22}, MOVE_FORWARD, 127, 80, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_motor_move(127,50);
    delay(600);
    right_wing_piston.set_value(false);
    moveToPoint({300,30}, MOVE_BACKWARD, 127, 20, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot); 
    // goStraightCmPID_lib(35, 205, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    // set_intake_move(-127);
    pros::lcd::print(7, "AHHHHHHHHHHHHH");   
    turnDegreesPID_lib(110, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 800, 3, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    set_intake_move(127);
    l_slapper_motor.move(shotSpeed);
    r_slapper_motor.move(shotSpeed);
    delay(shotTime);
    l_slapper_motor.move(0);
    r_slapper_motor.move(0);
    set_intake_move(-127);

    // intake_raise_piston.set_value(true);


    // scooper_piston.set_value(false);
    addAsyncFunc (INTAKE_ASYNC, 127, 100);
    moveToPoint({285,90}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_intake_move(-127);
    moveToPoint({285,180}, MOVE_FORWARD, 127, 127, 10, 1000, {10,0,1}, {37,0,1}, PRIORITY_SHARP, my_robot);
    set_motor_move(-30,-30);
    delay(200);
    intake_raise_piston.set_value(false);
    left_wing_piston.set_value(true);
    // right_wing_piston.set_value(true);

    //clear push

    moveToPoint({80,168}, MOVE_FORWARD, 127, 127, 10, 2500, {10,0,1}, {37,0,1}, PRIORITY_SHARP, my_robot);  
    // set_motor_move(127,110);
    // delay(700);
    // set_intake_move(127);


    left_wing_piston.set_value(false);
    // right_wing_piston.set_value(true);
    // scooper_piston.set_value(true);
    intake_raise_piston.set_value(true);
    moveToPoint({70,40}, MOVE_FORWARD, 127, 0, 5, 1800, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);   
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_wing_piston.set_value(true);
    goStraightCmPID_lib(30, 170, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 
    goStraightCmPID_lib(25, 135, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 

    //first corner descore

    turnDegreesPID_lib(80, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 300, 1, my_robot);   
    turnDegreesPID_lib(140, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 300, 1, my_robot);   
    piston_set = {left_wing_piston, 1, 0, 200, 1};
    set_intake_move(-127);
    right_wing_piston.set_value(true);
    distance_sensor_update();
    goStraightCmPID_lib(100, 110, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1200, 1, my_robot); 
    distance_sensor_update();
    moveToPoint({20,270}, MOVE_FORWARD, 127, 0, 8, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    piston_set = {left_wing_piston, 0, 1, 500, 1};
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(65, 80, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 40, 0, 0.3, 300, 1, my_robot);   
    piston_set = {left_wing_piston, 1, 0, 300, 1};
    turnDegreesPID_lib(45, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 400, 1, my_robot);   

    //side push

    goStraightCmPID_lib(55, 45, 127, MOVE_FORWARD, 15, 0, 0.1, 15, 0, 0.15, 600, 1, my_robot); 
    set_motor_move(127,50);
    delay(600);
    goStraightCmPID_lib(35, 0, 127, MOVE_BACKWARD, 15, 0, 0.1, 15, 0, 0.15, 600, 1, my_robot); 
    turnDegreesPID_lib(25, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 500, 1, my_robot);   
    right_wing_piston.set_value(false);
    set_motor_move(127,80);
    delay(800);
    moveToPoint({70,280}, MOVE_BACKWARD, 127, 0, 8, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_wing_piston.set_value(true);
    moveToPoint({105,265}, MOVE_FORWARD, 127, 0, 5, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    set_motor_move(0,0);
    delay(200);

    // ONE WHEEL FRONT CORNER PUSH

    turnDegreesPID_lib(80, ONE_WHEEL_TURN_FORWARD, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 1000, 1, my_robot);   
    // set_motor_move(127,127);
    // delay(500);
    goStraightCmPID_lib(1000, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 15, 0, 0.15, 500, 1, my_robot); 
    left_wing_piston.set_value(false);
    moveToPoint({95,270}, MOVE_BACKWARD, 127, 0, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    intake_raise_piston.set_value(false);
    scooper_piston.set_value(false);
    moveToPoint({100,230}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    moveToPoint({160,210}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    intake_raise_piston.set_value(true);
    scooper_piston.set_value(true);
    left_wing_piston.set_value(true);
    moveToPoint({175,270}, MOVE_FORWARD, 127, 80, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    // set_motor_move(80,127);
    // delay(700);
    goStraightCmPID_lib(1000, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 15, 0, 0.15, 700, 1, my_robot); 
    moveToPoint({160,200}, MOVE_BACKWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    moveToPoint({215,200}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    right_wing_piston.set_value(true);
    moveToPoint({220,270}, MOVE_FORWARD, 127, 80, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    // set_motor_move(127,127);
    // delay(700);
    goStraightCmPID_lib(1000, 90, 127, MOVE_FORWARD, 1, 0, 0, 15, 0, 0.15, 1100, 1, my_robot); 
    left_wing_piston.set_value(false);

    //corner scoop

    right_wing_piston.set_value(false);
    moveToPoint({210,210}, MOVE_BACKWARD, 127, 80, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    intake_raise_piston.set_value(false);
    scooper_piston.set_value(false);
    moveToPoint({250,210}, MOVE_BACKWARD, 127, 80, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    left_wing_piston.set_value(true);
    moveToPoint({270,250}, MOVE_BACKWARD, 127, 80, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    left_wing_piston.set_value(false);

    // back cross

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    error_threshold = 50;
    distance_sensor_update();
    goStraightCmPID_lib(180, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 
    set_motor_move(127,127);
    delay(1000);
    distance_sensor_update();
    error_threshold = 20;
    moveToPoint({320,65}, MOVE_FORWARD, 127, 80, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    turnDegreesPID_lib(80, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1100, 1, my_robot);   
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    moveToPoint({338,150}, MOVE_FORWARD, 127, 80, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    intake_raise_piston.set_value(true);
    scooper_piston.set_value(true);
    left_wing_piston.set_value(true);
    moveToPoint({333,270}, MOVE_FORWARD, 127, 0, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);


    goStraightCmPID_lib(65, 100, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 40, 0, 0.3, 300, 1, my_robot);   
    piston_set = {left_wing_piston, 1, 0, 300, 1};
    turnDegreesPID_lib(135, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 400, 1, my_robot);   

    //side push

    goStraightCmPID_lib(55, 135, 127, MOVE_FORWARD, 15, 0, 0.1, 15, 0, 0.15, 600, 1, my_robot); 
    set_motor_move(50,127);
    delay(600);
    goStraightCmPID_lib(35, 180, 127, MOVE_BACKWARD, 15, 0, 0.1, 15, 0, 0.15, 600, 1, my_robot); 
    turnDegreesPID_lib(155, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 500, 1, my_robot);   
    set_motor_move(80,127);
    delay(800);


    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    moveToPoint({280,300}, MOVE_BACKWARD, 127, 0, 8, 1000, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    right_wing_piston.set_value(true);
    moveToPoint({260,240}, MOVE_FORWARD, 127, 0, 8, 1200, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    moveToPoint({200,240}, MOVE_FORWARD, 127, 0, 8, 1200, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);

    turnDegreesPID_lib(95, ONE_WHEEL_TURN_FORWARD, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 1000, 1, my_robot);   
    set_motor_move(127,127);
    delay(800);
    moveToPoint({120,240}, MOVE_BACKWARD, 127, 0, 8, 1500, {15,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);




    pros::lcd::print(6, "time: %d", pros::millis() - start_time);
    set_motor_move(0,0);
    waitForTouch();





}




void worldSkillsv1(double shotTime){ //assume 41 seconds remain
    long start_time = pros::millis();
    int shotSpeed = 100;

    sys_initial_robot_heading = 225;
    sys_coordinates = {330.0,  68.5};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    // intake_raise_piston.set_value(0);
    addAsyncFunc (RIGHT_WING_ASYNC, 1, 100);
    moveToPoint({280,40}, MOVE_FORWARD, 127, 80, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // addAsyncFunc (INTAKE_ASYNC, -127, 100);
    // turnDegreesPID_lib(180, ONE_WHEEL_TURN_FORWARD, 127, CLOCKWISE, 40, 0, 0.3, 600, 1, my_robot);
    // moveToPoint({255,22}, MOVE_FORWARD, 127, 80, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_motor_move(127,50);
    delay(600);
    right_wing_piston.set_value(false);
    // moveToPoint({300,25}, MOVE_BACKWARD, 127, 20, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot); 
    goStraightCmPID_lib(35, 205, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    set_intake_move(127);
    pros::lcd::print(7, "AHHHHHHHHHHHHH");   
    turnDegreesPID_lib(110, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 800, 3, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    l_slapper_motor.move(shotSpeed);
    r_slapper_motor.move(shotSpeed);
    delay(shotTime);
    l_slapper_motor.move(0);
    r_slapper_motor.move(0);

    set_intake_move(0);
    // intake_raise_piston.set_value(true);


    addAsyncFunc (INTAKE_ASYNC, 127, 100);
    moveToPoint({265,90}, MOVE_FORWARD, 127, 80, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({282,160}, MOVE_FORWARD, 127, 20, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    right_wing_piston.set_value(true);
    // left_wing_piston.set_value(true);
    // back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    moveToPoint({120,168}, MOVE_BACKWARD, 127, 80, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    // goStraightCmPID_lib(50, 0, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 1, my_robot); 
    // moveToPoint({75,168}, MOVE_BACKWARD, 127, 80, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    set_motor_move(-90,-110);
    delay(1000);
    // left_wing_piston.set_value(false);
    // back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_wing_piston.set_value(false);
    // moveToPoint({75,95}, MOVE_FORWARD, 127, 30, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    moveToPoint({70,40}, MOVE_FORWARD, 127, 0, 5, 1800, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);   
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_wing_piston.set_value(true);
    // moveToPoint({25,45}, MOVE_FORWARD, 127, 50, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    goStraightCmPID_lib(30, 170, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 
    goStraightCmPID_lib(30, 135, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 500, 1, my_robot); 
    turnDegreesPID_lib(80, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 300, 1, my_robot);   
    turnDegreesPID_lib(140, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 300, 1, my_robot);   
    // turnDegreesPID_lib(125, ONE_WHEEL_TURN_BACKWARD, 127, COUNTER_CLOCKWISE, 40, 0, 0.3, 300, 1, my_robot);   
    // left_wing_piston.set_value(false);
    // turnDegreesPID_lib(100, ON_SPOT_TURN, 80, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);   
    // moveToPoint({50,36}, MOVE_FORWARD, 127, 50, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    // addAsyncFunc(LEFT_WING_ASYNC, 0, 40);
    piston_set = {left_wing_piston, 1, 0, 200, 1};
    set_intake_move(-50);
    right_wing_piston.set_value(true);
    distance_sensor_update();
    // moveToPoint({8,80}, MOVE_FORWARD, 127, 50, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    goStraightCmPID_lib(100, 110, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1200, 1, my_robot); 
    // moveToPoint({8,120}, MOVE_FORWARD, 127, 80, 8, 500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    // Point curPos = sys_coordinates.getCoordinate();
    // Point tarPos = {8,260};
    // goStraightCmPID_lib(curPos.get_length(tarPos), 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1200, 1, my_robot); 
    // double tempDist = curPos.get_length()
    distance_sensor_update();
    moveToPoint({17,270}, MOVE_FORWARD, 127, 0, 8, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    piston_set = {left_wing_piston, 0, 1, 500, 1};
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(60, 80, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 40, 0, 0.3, 300, 1, my_robot);   
    piston_set = {left_wing_piston, 1, 0, 300, 1};
    turnDegreesPID_lib(45, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 400, 1, my_robot);   

    //side push

    goStraightCmPID_lib(55, 45, 127, MOVE_FORWARD, 15, 0, 0.1, 15, 0, 0.15, 600, 1, my_robot); 
    set_motor_move(127,50);
    delay(600);
    goStraightCmPID_lib(30, 0, 127, MOVE_BACKWARD, 15, 0, 0.1, 15, 0, 0.15, 600, 1, my_robot); 
    turnDegreesPID_lib(20, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 500, 1, my_robot);   
    set_motor_move(127,80);
    delay(600);
    right_wing_piston.set_value(false);
    moveToPoint({80,280}, MOVE_BACKWARD, 127, 0, 8, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_wing_piston.set_value(true);
    moveToPoint({105,270}, MOVE_FORWARD, 127, 0, 5, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  

    // ONE WHEEL FRONT CORNER PUSH

    turnDegreesPID_lib(80, ONE_WHEEL_TURN_FORWARD, 127, TURN_SMALLEST_ANGLE, 40, 0, 0.3, 1000, 1, my_robot);   
    set_motor_move(127,127);
    delay(500);
    left_wing_piston.set_value(false);
    moveToPoint({95,270}, MOVE_BACKWARD, 127, 0, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    intake_raise_piston.set_value(false);
    scooper_piston.set_value(false);
    moveToPoint({95,225}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    moveToPoint({172,210}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    intake_raise_piston.set_value(true);
    scooper_piston.set_value(true);
    left_wing_piston.set_value(true);
    moveToPoint({180,270}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    set_motor_move(127,127);
    delay(500);
    moveToPoint({165,200}, MOVE_BACKWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    moveToPoint({210,200}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    moveToPoint({215,270}, MOVE_FORWARD, 127, 80, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    set_motor_move(127,127);
    delay(500);
    left_wing_piston.set_value(false);


    set_motor_move(0,0);
    waitForTouch();

    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    intake_raise_piston.set_value(false);
    scooper_piston.set_value(false);
    moveToPoint({80,240}, MOVE_FORWARD, 127, 0, 8, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    moveToPoint({140,200}, MOVE_FORWARD, 127, 0, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    intake_raise_piston.set_value(true);
    scooper_piston.set_value(true);
    piston_set = {right_wing_piston, 1, 0, 500, 1};
    moveToPoint({150,280}, MOVE_FORWARD, 127, 80, 8, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);
    set_motor_move(127,127);
    delay(400);
    // moveToPoint({75,200}, MOVE_FORWARD, 127, 0, 8, 1500, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    set_intake_move(0);

    set_motor_move(0,0);  
    waitForTouch();





}
