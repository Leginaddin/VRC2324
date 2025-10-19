#include "main.h"
#include "Configuration.hpp"
#include "Movement.hpp"
#include "pros/rtos.hpp"
#include <ostream>

//***************************************************************************
// Don't delete this function. It contains test cases for moving and sensing
//****************************************************************************
void test() {
    std::string cmd;
    Point p, current_p;
    double heading;
    double distance;
    long start_time = pros::millis();
    inertial_sensor.tare();
    sys_initial_robot_heading = 180;
    sys_initial_to_auton_drifting = 0;
    sys_coordinates = {361-19,  78};

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed


    //sample code for the situation with a variable in the cmd string
    heading = 20;
    distance = 123;
    odometry_update_permission = ODOMETRY_UPDATE_DISABLE;
    // cmd = "goStraightCmPID_lib(distance, heading, 127, MOVE_BACKWARD, 4, 0, 0.1, 1, 0, 0.10, 2000, 2, my_robot);"; 
    // replace_variable_name_by_value(cmd, "distance", distance, "heading", heading);

    // cmd = "goStraightCmPID_lib(distance, 270, 127, MOVE_BACKWARD, 4, 0, 0.1, 1, 0, 0.10, 2000, 2, my_robot);"; 
    // replace_variable_name_by_value(cmd, "distance", distance, "", 0.0);

    cmd = "goStraightCmPID_lib(123, heading, 127, MOVE_BACKWARD, 4, 0, 0.1, 1, 0, 0.10, 2000, 2, my_robot);"; 
    replace_variable_name_by_value(cmd, "", 0.0, "heading", heading);

    // std::cout<< cmd << std::endl; 
    //run_background_action(cmd);
    while(background_action_finished == false){
        pros::delay(100);
    }
    while(true){
        pros::delay(100);
    }


    //***********************************************
    // test case for turn with variable
    //***********************************************
    heading = 20;
    cmd = "turnDegreesPID_lib(heading, ON_SPOT_TURN, 100, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 2, my_robot)";
    //the first pair |"", 0.0| is used for go straight, here only the second pair |"heading", heading| is used 
    replace_variable_name_by_value(cmd, "", 0.0, "heading", heading);
    // std::cout<< cmd << std::endl; 
    run_background_action(cmd);
    while(background_action_finished == false){
        pros::delay(100);
    }



    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    current_p = sys_coordinates.getCoordinate();
    // std::cout<< "ini x = " << current_p.x << " ini y = " << current_p.y << std::endl;

    //sample code for no variable in cmd string
    cmd = "turnDegreesPID_lib(0, ON_SPOT_TURN, 100, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 2, my_robot)";
    run_background_action(cmd);
    while(background_action_finished == false){
        current_p = sys_coordinates.getCoordinate();
        // std::cout<< "(" << current_p.x << ", " << current_p.y << ")" << std::endl; 
        pros::delay(100);
    }

    



    pros::delay(1000);

    current_p = sys_coordinates.getCoordinate();
    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  Time = " << pros::millis() - start_time 
    //           << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    // pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    current_p = sys_coordinates.getCoordinate();
    // std::cout<< "final x = " << current_p.x << "   final y = " << current_p.y << std::endl;


    while(true){
        pros::delay(100);
    }


    //*****************************************************************************************
    // When a distance sensor failed to read, it returns INT_MAX (+2147483647)
    // for both get() and get_confidence() 
    //******************************************************************************************
    // long back_dis_cm;
    // long back_confidence;
    // while(true){
    //     back_dis_cm = back_distance_sensor.get()/10.0;
    //     back_confidence = back_distance_sensor.get_confidence();
    //     // std::cout<< "d = " << back_dis_cm << " confidence = " << back_confidence << std::endl; 
    //     // std::cout<< INT_MAX;
    //     pros::delay(500);
    // }


    //*****************************************************************************************
    // This is an example to excute a turn function in backgroud
    //******************************************************************************************
    cmd = "turnDegreesPID_lib(0, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 1, my_robot)";
    run_background_action(cmd);


    // goStraightCmPID_lib(10, 270, 127, MOVE_BACKWARD, 4, 0, 0.1, 1, 0, 0.10, 2000, 2, my_robot); //general use case
    // // std::cout<< sys_coordinates.getCoordinate().to_string(4) << std::endl;
    // pros::delay(2000);
    // left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;

    //******************************************************
    // this part is used to test inertial sensor
    //********************************************************
    // current_p = sys_coordinates.getCoordinate();
    // if(get_robot_heading_lib(inertial_sensor) == -INFINITY){
    //     // std::cout<< "aaa";
    // } else if(get_robot_heading_lib(inertial_sensor) == INFINITY){
    //     // std::cout<< "bbb";
    // } else {
    //     // std::cout<< "ccc";
    // }

    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  Time = " << pros::millis() - start_time 
    //           << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114
    while(true){
        pros::delay(100);
    }


    // turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 2000, 1, my_robot);
    // turnDegreesPID_lib(45, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.25, 2000, 1, my_robot);
    //targetPOS = 400;
    // slapper_motor.move(127);
    // long curtime = pros::millis();
    // while (true){
    //     // std::cout<< pros::millis() - curtime << "," << slapper_motor.get_current_draw() << "," << slapper_motor.get_torque() << "," << slapper_motor.get_actual_velocity() << "," << std::endl;
    //     pros::delay(10);
    // }


    
    // shootXTimes_lib(5, 115, slapper_motor);
    // pros:;delay(300);
    // slapper_motor.move_relative(200,127);

    master.print(0,0,"2");
    // turnDegreesPID_lib(45, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.25, 2000, 1, my_robot);
    set_drive_motor_speed_zero(my_robot);
    pros::delay(800);
    // std::cout<< get_robot_heading_lib(inertial_sensor) << std::endl;
    master.print(0,0,"4");

    // std::cout<< pros::millis() - start_time << std::endl;
    waitForTouch();
}

void test_async(){
    long start_time = pros::millis();
    sys_initial_robot_heading = 0;
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    sys_coordinates = {30,  90};

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed
 
    addAsyncFunc (LEFT_WING_ASYNC, 1, 150);
    addAsyncFunc (RIGHT_WING_ASYNC, 1, 150);
    addAsyncFunc (LEFT_WING_ASYNC, 0, 40);
    addAsyncFunc (RIGHT_WING_ASYNC, 0, -5);
    addAsyncFunc (INTAKE_ASYNC, 127, 50);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4.5, 0, 0.5, 1100, 3, my_robot);
    // moveToPoint({150,90}, MOVE_FORWARD, 127, 40, 10, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);  
    set_motor_move(0,0);
    delay(100000);
}

void test_PID(){
    long start_time = pros::millis();
    sys_initial_robot_heading = 0;
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    sys_coordinates = {30,  90};

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    // moveToPoint({60,40}, MOVE_BACKWARD, 127, 80, 7, 10000, {11,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // moveToPoint({170,40}, MOVE_BACKWARD, 127, 80, 7, 10000, {11,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // moveToPoint({180,-40}, MOVE_BACKWARD, 127, 80, 7, 10000, {11,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // set_motor_move(0,0);
    // waitForTouch();
    // moveToPoint({60,40}, MOVE_FORWARD, 127, 80, 5, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // moveToPoint({170,40}, MOVE_FORWARD, 127, 80, 5, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // moveToPoint({180,-40}, MOVE_FORWARD, 127, 80, 5, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({90,90}, MOVE_FORWARD, 127, 40, 10, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({120,150}, MOVE_FORWARD, 127, 20, 10, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({210,150}, MOVE_FORWARD, 127, 80, 10, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({270,90}, MOVE_FORWARD, 127, 80, 10, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({270,30}, MOVE_FORWARD, 127, 0, 10, 10000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_motor_move(0,0);
    pros::delay(2000);
    // std::cout<< sys_coordinates.getCoordinate().to_string(4) << std::endl;
    pros::delay(2000);
    while(true){
        pros::delay(500);
    }

}

void op_control_skills(){
    Point target_p, current_p;
    double target_angle, distance;
    double x, y;
    long start_time = pros::millis();

    sys_initial_robot_heading = 225;
    sys_coordinates = {326.0,  59.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    intakeAction_1 = {127,500,800,0};
    moveToPoint({280,26}, MOVE_FORWARD, 127, 80, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_motor_move(127,127);
    delay(500);
    goStraightCmPID_lib(35, 205, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 2, my_robot); 
    turnDegreesPID_lib(107.5, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 1100, 3, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // back_wing_piston.set_value(true);

    l_slapper_motor.move(127); 
    r_slapper_motor.move(127); 
    // delay(23500); //
    // slapper_motor.move(0);
    
    // back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // // // back_wing_piston.set_value(false);

    // moveToPoint({262,105}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // right_wing_piston.set_value(true);
    // moveToPoint({60,120}, MOVE_FORWARD, 127, 40, 5, 2000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // goStraightCmPID_lib(5, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 300, 1, my_robot); //PUSH OVER
    // turnDegreesPID_lib(115, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
}


void skills_cross_back_pass(){
    Point target_p, current_p;
    double target_angle, distance;
    double x, y;
    long start_time = pros::millis();

    sys_initial_robot_heading = 225;
    sys_coordinates = {326.0,  59.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed
    
    intakeAction_1 = {127, 500, 500, 0, 1};
    goStraightCmPID_lib(30, 225, 127, MOVE_FORWARD, 5, 0, 0.1, 2, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 500, 1, my_robot);
    set_motor_move(127,127);
    pros::delay(600);
    set_motor_move(0,0);
    pros::delay(100);
    intakeAction_1 = {-127, 0, 0, -127, 1};
    goStraightCmPID_lib(30, 200, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(102, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.5, 900, 2, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // back_wing_piston.set_value(true);
    // waitForTouch();
    // arm_raise_piston.set_value(true);
    shootXTimes_lib(1, 115, l_slapper_motor, r_slapper_motor); //set to 46
    // pros::delay(3000); // match load
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);
    // arm_raise_piston.set_value(false);
    //targetPOS = 0;

    target_p = {265,120};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1200, 2, my_robot); 
    // arm_lower_piston.set_value(false);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 750, 2, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    intakeAction_1 = {127, 0, 0, 127, 1};
    target_p = {145 ,120};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1500, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 1, my_robot);
    left_wing_piston.set_value(true);
    right_wing_piston.set_value(true);
    intakeAction_1 = {-127, 100, 0, -127, 1};

    current_p = sys_coordinates.getCoordinate();
    distance = 180.5 - 15 - current_p.get_Y();
    goStraightCmPID_lib(distance, 90, 90, MOVE_FORWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 1, my_robot); 
    left_wing_piston.set_value(false);
    right_wing_piston.set_value(false);
    pros::delay(200);
    goStraightCmPID_lib(distance - 40, 65, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 900, 1, my_robot); 
    delay(100);
    // goStraightCmPID_lib(distance, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 1, my_robot); 
    // goStraightCmPID_lib(distance, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 900, 1, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1200, 2, my_robot);

    //first time pass the middle bar
    double lastRoll = 0;
    double roll = 0;
    l_f_motor.move(-127);
    l_b_motor.move(-127);
    l_h_motor.move(-127);
    r_f_motor.move(-127); 
    r_b_motor.move(-127);
    r_h_motor.move(-127);
    while (true){
        roll = inertial_sensor.get_roll();
        if (roll > 5){
            // // back_wing_piston.set_value(true);
            break;
        }
        delay(10);
    }

    while (true){
        roll = inertial_sensor.get_roll();
        if (lastRoll > 5 && roll < 5){
            break;
        }
        lastRoll = roll;
        pros::delay(10);
    }
    //PUSH 1
    goStraightCmPID_lib(150, 255, 100, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1300, 1, my_robot); 
    y = 361-76;
    sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, y);

    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // goStraightCmPID_lib(10, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    // goStraightCmPID_lib(30, 270, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 800, 1, my_robot); 
    delay(50);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    goStraightCmPID_lib(90, 260, 90, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot); 
    goStraightCmPID_lib(7, 260, 90, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 400, 1, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    goStraightCmPID_lib(45, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 900, 1, my_robot); //horizontal
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    // right_wing_piston.set_value(true);
    left_wing_piston.set_value(true);
    goStraightCmPID_lib(100, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1500, 1, my_robot); 
    right_wing_piston.set_value(false);
    left_wing_piston.set_value(false);
    goStraightCmPID_lib(75, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(35, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 700, 1, my_robot);  //horizontal
    turnDegreesPID_lib(100, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    right_wing_piston.set_value(true);
    left_wing_piston.set_value(true);
    goStraightCmPID_lib(100, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1500, 1, my_robot); 
    goStraightCmPID_lib(20, 90, 90, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 1500, 1, my_robot);
    right_wing_piston.set_value(false);
    set_motor_move(127,127);
    delay(600);
    goStraightCmPID_lib(40, 90, 90, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 900, 1, my_robot);

    // SIDE CORRAL START
    right_wing_piston.set_value(false);
    left_wing_piston.set_value(false);
    turnDegreesPID_lib(30, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 600, 1, my_robot);
    goStraightCmPID_lib(130, 25, 80, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot); 
    turnDegreesPID_lib(120, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 5, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(40, 135, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(170, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    set_motor_move(100,127);
    delay(800);
    goStraightCmPID_lib(40, 170, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    left_wing_piston.set_value(true);
    set_motor_move(127,127);
    delay(800);
    goStraightCmPID_lib(60, 170, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(130, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    goStraightCmPID_lib(40, 130, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(175, ONE_WHEEL_TURN_FORWARD, 127, COUNTER_CLOCKWISE, 14, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(10, 175, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 400, 1, my_robot); 
    set_motor_move(127,127);
    delay(1000);
    set_motor_move(0,0);
    left_wing_piston.set_value(false);
    // turnDegreesPID_lib(315, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    // goStraightCmPID_lib(100, 315, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    

    waitForTouch();

    right_wing_piston.set_value(false);
    left_wing_piston.set_value(false);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    goStraightCmPID_lib(200, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 2500, 1, my_robot); 
    goStraightCmPID_lib(10, 180, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    // turnDegreesPID_lib(95, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    // set_motor_move(127,127);


    
    // turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    // goStraightCmPID_lib(200, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 2500, 1, my_robot); 
    turnDegreesPID_lib(115, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    goStraightCmPID_lib(40, 115, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot); 
    goStraightCmPID_lib(40, 135, 127, MOVE_FORWARD, 5, 0, 0.1, 5, 0, 0, 800, 1, my_robot); 
    goStraightCmPID_lib(80, 165, 127, MOVE_FORWARD, 5, 0, 0.1, 5, 0, 0, 800, 1, my_robot); 
    goStraightCmPID_lib(30, 175, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot); 
    set_motor_move(127,127);
    pros::delay(800);
    goStraightCmPID_lib(30, 175, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot); 
    set_motor_move(127,127);
    pros::delay(800);
    goStraightCmPID_lib(30, 175, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot); 







    // PUSH 2
    waitForTouch(); //AHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHH

    goStraightCmPID_lib(70, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 1, my_robot); 

    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 900, 1, my_robot);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    target_p = {150, current_p.y - 10};
    intakeAction_1 = {-127, 100, 0, -127, 1};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1500, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(280, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 2, my_robot);
    // back_wing_piston.set_value(true);

    goStraightCmPID_lib(150, 270, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1200, 1, my_robot); 
    y = 361-76;
    sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, y);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(10, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    // PUSH 3

    goStraightCmPID_lib(70, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 1, my_robot); 

    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 900, 1, my_robot);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    target_p = {210, current_p.y - 10};
    intakeAction_1 = {-127, 100, 0, -127, 1};
    goStraightCmPID_lib(40, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1500, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(280, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 2, my_robot);
    // back_wing_piston.set_value(true);

    goStraightCmPID_lib(150, 280, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1200, 1, my_robot); 
    y = 361-76;
    sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, y);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(10, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    //PUSH 4

    goStraightCmPID_lib(70, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 1, my_robot); 

    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 900, 1, my_robot);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    target_p = {240, current_p.y - 10};
    intakeAction_1 = {-127, 100, 0, -127, 1};
    goStraightCmPID_lib(40, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1500, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(300, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 2, my_robot);
    // back_wing_piston.set_value(true);

    goStraightCmPID_lib(150, 300, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1200, 1, my_robot); 
    y = 361-76;
    sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, y);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(30, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    waitForTouch(); //AHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHH


    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  T = " << pros::millis() - start_time 
            //   << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114
    while(true){
        pros::delay(100);
    }


    roll = 0;
    lastRoll = 0;
    while (true){
        roll = inertial_sensor.get_roll();
        if (roll > 5){
            break;
        }
        delay(10);
    }

    while (true){
        roll = inertial_sensor.get_roll();
        if (lastRoll > 5 && roll < 5){
            break;
        }
        lastRoll = roll;
        pros::delay(10);
    }
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    target_p = {240, current_p.y};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 2, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);

    current_p = sys_coordinates.getCoordinate();
    distance = 180.5 - 15 - current_p.get_Y();
    intakeAction_1 = {-127, 100, 0, -127, 1};
    goStraightCmPID_lib(distance + 5, 90, 90, MOVE_FORWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 1, my_robot); 
    goStraightCmPID_lib(distance + 10, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 2, my_robot); 
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1500, 2, my_robot);

    //thrid time pass the middle bar
    lastRoll = 0;
    roll = 0;
    l_f_motor.move(-127);
    l_b_motor.move(-127);
    l_h_motor.move(-127);
    r_f_motor.move(-127); 
    r_b_motor.move(-127);
    r_h_motor.move(-127);
    while (true){
        roll = inertial_sensor.get_roll();
        if (roll < -5){
            // back_wing_piston.set_value(true);
            break;
        }
        delay(10);
    }

    while (true){
        roll = inertial_sensor.get_roll();
        if (lastRoll <= -5 && roll > -5){
            break;
        }
        lastRoll = roll;
        pros::delay(10);
    }

    turnDegreesPID_lib(280, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 500, 2, my_robot);

    //push tri ball
    l_f_motor.move(-127);
    l_b_motor.move(-127);
    l_h_motor.move(-127);
    r_f_motor.move(-127); 
    r_b_motor.move(-127);
    r_h_motor.move(-127);
    pros::delay(1000);
    intakeAction_1 = {0, 0, 0, 0, 1};
    goStraightCmPID_lib(20, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 700, 2, my_robot); 

}


//test ok
void kaitlyn_close_safe_WP(){
    long start_time = pros::millis();
    Point target_p, current_p;
    double target_angle, distance;

    sys_initial_robot_heading = 225;
    sys_coordinates = {322.0,  49.0};
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    // target_p  = {180.5 + 30, 125.3};  //middle tri ball, enlarge 30 if pass the middle line
    // intakeAction_1 = {127, 300, 0, 127, 1};
    // piston_set = {left_wing_piston, true, false, 200, 1};
    // goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1600, 2, my_robot); 
    // turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    // intakeAction_1 = {-127, 300, 0, -127, 1};
    // left_wing_piston.set_value(true);
    // goStraightCmPID_lib(50, 90, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot); 
    // left_wing_piston.set_value(false);
    // goStraightCmPID_lib(15, 90, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot); 
    // intakeAction_1 = {0, 300, 0, 0, 1};

    intakeAction_1 = {127, 0, 0, 127, 1};
    goStraightCmPID_lib(25, 225, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.30, 600, 2, my_robot);
    // back_wing_piston.set_value(true);
    delay(500);

    goStraightCmPID_lib(10, 250, 70, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.20, 500, 1, my_robot); 
    goStraightCmPID_lib(10, 270, 70, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.20, 500, 1, my_robot); 

    goStraightCmPID_lib(5, 250, 60, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 600, 1, my_robot); 
    // back_wing_piston.set_value(false);
    pros::delay(300);
    goStraightCmPID_lib(20, 210, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 900, 1, my_robot); 

    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 2, my_robot);
    delay(100);
    intakeAction_1 = {-127, 0, 0, -127, 1};

    pros::delay(500);

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    turnDegreesPID_lib(10, ON_SPOT_TURN, 50, CLOCKWISE, 4, 0, 0.3, 1200, 3, my_robot);
    goStraightCmPID_lib(60, 0, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.20, 1500, 1, my_robot);
    goStraightCmPID_lib(20, 0, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot);
    turnDegreesPID_lib(45, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);

    intakeAction_1 = {127, 0, 0, 127, 1};
    goStraightCmPID_lib(50, 45, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1200, 1, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    distance = 180 - current_p.y - 30;
    goStraightCmPID_lib(distance, 90, 100, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.30, 1800, 2, my_robot); 
    intakeAction_1 = {-127, 0, 0, -127, 1};
    goStraightCmPID_lib(7, 90, 50, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.30, 1000, 2, my_robot); 

    current_p = sys_coordinates.getCoordinate();
    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  Time = " << pros::millis() - start_time 
            //   << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114
    while(true){
        pros::delay(100);
    }

    turnDegreesPID_lib(225, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1200, 1, my_robot);
    goStraightCmPID_lib(22, 225, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1200, 2, my_robot);

    delay(100);

    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    intakeAction_1 = {-127, 0, 0, -127, 1};

    delay(500);

    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1200, 3, my_robot);

    target_p = {270, 27};
    current_p = sys_coordinates.getCoordinate();
    target_angle = current_p.get_heading_to_point_degree(target_p);
    distance = current_p.get_length(target_p);
    goStraightCmPID_lib(distance, target_angle, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 2000, 2, my_robot);
    // goStraightCmPID_lib(40, 0, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);
    goStraightCmPID_lib(10, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot);
    turnDegreesPID_lib(45, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 1, my_robot);
    
    goStraightCmPID_lib(30, 45, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 1, my_robot);

    goStraightCmPID_lib(50, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);

    // std::cout<< sys_coordinates.getCoordinate().to_string(4) << std::endl;
    // goStraightCmPID_lib(45, 215, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 1, my_robot);
    // odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed
    // turnDegreesPID_lib(285, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
}


void skills_cross_front_pass()
{
    Point target_p, current_p;
    double target_angle, distance;
    long start_time = pros::millis();

    sys_initial_robot_heading = 225;
    sys_coordinates = {326.0,  59.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed
    
    goStraightCmPID_lib(30, 225, 127, MOVE_FORWARD, 5, 0, 0.1, 2, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 500, 1, my_robot);
    goStraightCmPID_lib(40, 180, 127, MOVE_FORWARD, 5, 0, 0.1, 2, 0, 0.10, 900, 1, my_robot); 
    goStraightCmPID_lib(35, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 2, my_robot); 
    turnDegreesPID_lib(105, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.5, 800, 2, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // back_wing_piston.set_value(true);
    pros::delay(3000); // match load
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    target_p = {271 ,120};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1200, 2, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    intakeAction_1 = {127, 0, 0, 127, 1};
    target_p = {150 ,120};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1500, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 1, my_robot);
    left_wing_piston.set_value(true);
    right_wing_piston.set_value(true);
    intakeAction_1 = {-127, 100, 0, -127, 1};

    current_p = sys_coordinates.getCoordinate();
    distance = 180.5 - 15 - current_p.get_Y();
    goStraightCmPID_lib(distance, 90, 90, MOVE_FORWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 1, my_robot); 
    goStraightCmPID_lib(distance, 90, 90, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 900, 1, my_robot); 
    goStraightCmPID_lib(distance, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 1, my_robot); 
    goStraightCmPID_lib(distance + 10, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot); 
    left_wing_piston.set_value(false);
    right_wing_piston.set_value(false);

    //first time pass the middle bar
    double lastRoll = 0;
    double roll = 0;
    l_f_motor.move(127);
    l_b_motor.move(127);
    //l_h_motor.move(127);
    r_f_motor.move(127); 
    r_b_motor.move(127);
    //r_h_motor.move(127);
    while (true){
        roll = inertial_sensor.get_roll();
        if (roll < -5){
            left_wing_piston.set_value(true);
            right_wing_piston.set_value(true);
            break;
        }
        delay(10);
    }

    while (true){
        roll = inertial_sensor.get_roll();
        if (lastRoll <= -5 && roll > -5){
            break;
        }
        lastRoll = roll;
        pros::delay(10);
    }

    //push tri ball
    l_f_motor.move(127);
    l_b_motor.move(127);
    l_h_motor.move(127);
    r_f_motor.move(127); //175 273
    r_b_motor.move(127);
    r_h_motor.move(127);
    pros::delay(1000);
    intakeAction_1 = {0, 0, 0, 0, 1};

    // l_f_motor.move(0);
    // l_b_motor.move(0);
    // l_h_motor.move(0);
    // r_f_motor.move(0);
    // r_b_motor.move(0);
    // r_h_motor.move(0);

    left_wing_piston.set_value(false);
    right_wing_piston.set_value(false);
    goStraightCmPID_lib(20, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 500, 1, my_robot);
    l_f_motor.move(-127);
    l_b_motor.move(-127);
    l_h_motor.move(-127);
    r_f_motor.move(-127); 
    r_b_motor.move(-127);
    r_h_motor.move(-127);
    roll = 0;
    lastRoll = 0;
    while (true){
        roll = inertial_sensor.get_roll();
        if (roll > 5){
            break;
        }
        delay(10);
    }

    while (true){
        roll = inertial_sensor.get_roll();
        if (lastRoll > 5 && roll < 5){
            break;
        }
        lastRoll = roll;
        pros::delay(10);
    }
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    target_p = {240, current_p.y};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 2, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);

    current_p = sys_coordinates.getCoordinate();
    distance = 180.5 - 15 - current_p.get_Y();
    intakeAction_1 = {-127, 100, 0, -127, 1};
    goStraightCmPID_lib(distance + 5, 90, 90, MOVE_FORWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 1, my_robot); 
    goStraightCmPID_lib(distance + 10, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 2, my_robot); 
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1500, 2, my_robot);

    //thrid time pass the middle bar
    lastRoll = 0;
    roll = 0;
    l_f_motor.move(-127);
    l_b_motor.move(-127);
    l_h_motor.move(-127);
    r_f_motor.move(-127); 
    r_b_motor.move(-127);
    r_h_motor.move(-127);
    while (true){
        roll = inertial_sensor.get_roll();
        if (roll < -5){
            // back_wing_piston.set_value(true);
            break;
        }
        delay(10);
    }

    while (true){
        roll = inertial_sensor.get_roll();
        if (lastRoll <= -5 && roll > -5){
            break;
        }
        lastRoll = roll;
        pros::delay(10);
    }

    turnDegreesPID_lib(280, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 500, 2, my_robot);

    //push tri ball
    l_f_motor.move(-127);
    l_b_motor.move(-127);
    l_h_motor.move(-127);
    r_f_motor.move(-127); 
    r_b_motor.move(-127);
    r_h_motor.move(-127);
    pros::delay(1000);
    intakeAction_1 = {0, 0, 0, 0, 1};
    goStraightCmPID_lib(20, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 700, 2, my_robot); 

    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  T = " << pros::millis() - start_time 
            //   << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114
    while(true){
        pros::delay(100);
    }

}



void close_COMP(){
    Point target_p, current_p;
    double target_angle, distance;
    long start_time = pros::millis();

    sys_initial_robot_heading = 180;
    sys_coordinates = {361.0 - 44,  92.8};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    //left_wing_piston.set_value(false);

    target_p  = {180.5 + 30, 120.3};  //middle tri ball, enlarge 30 if pass the middle line
    intakeAction_1 = {127, 300, 0, 127, 1};
    piston_set = {left_wing_piston, true, false, 200, 1};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1800, 2, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 500, 2, my_robot);
    left_wing_piston.set_value(true);
    intakeAction_1 = {-127, 300, 0, -127, 1};
    goStraightCmPID_lib(60, 90, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1800, 2, my_robot); 

}


//test ok
void allen_close_side_COMP(){     
    Point target_p, current_p;
    double target_angle, distance, current_angle;
    long start_time = pros::millis();

    sys_initial_robot_heading = 180;
    sys_coordinates = {317,  92.8};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    //left_wing_piston.set_value(false);

    target_p  = {206, 120};  //middle tri ball, enlarge 30 if pass the middle line
    intakeAction_1 = {127, 0, 0, 127, 1};
    piston_set = {left_wing_piston, true, false, 200, 1};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 
    goStraightCmPID_lib(12, 180, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 500, 1, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 600, 1, my_robot);
    left_wing_piston.set_value(true);
    goStraightCmPID_lib(59, 90, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot); 
    left_wing_piston.set_value(false);
    goStraightCmPID_lib(15, 90, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.20, 500, 1, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};

    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 1, my_robot);
    goStraightCmPID_lib(60, 0, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.30, 900, 1, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);


    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    target_p  = {280, 60};
    
    goStraightCmPID_lib(target_p, 127, MOVE_BACKWARD, 2, 0, 0.1, 2, 0, 0.20, 1100, 1, my_robot);
    turnDegreesPID_lib(20, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    set_motor_move(-127,-127);
    delay(600);

    goStraightCmPID_lib(15, 0, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot);
    turnDegreesPID_lib(50, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    // back_wing_piston.set_value(true);
    goStraightCmPID_lib(50, 50, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot);
    turnDegreesPID_lib(120, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    // back_wing_piston.set_value(false);
    goStraightCmPID_lib(20, 100, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.20, 800, 1, my_robot);
    turnDegreesPID_lib(75, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 500, 2, my_robot);
    intakeAction_1 = {-127, 0, 0, -127, 1};
    goStraightCmPID_lib(90, 80, 90, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot);
    goStraightCmPID_lib(100, 85, 90, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.20, 1000, 1, my_robot);

    waitForTouch();

    intakeAction_1 = {127, 0, 0, 127, 1};
    goStraightCmPID_lib(50, 45, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.20, 1200, 1, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    distance = 180 - current_p.y - 30;
    goStraightCmPID_lib(distance, 90, 100, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.30, 1800, 2, my_robot); 
    intakeAction_1 = {-127, 0, 0, -127, 1};
    goStraightCmPID_lib(7, 90, 50, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.30, 1000, 2, my_robot); 

    current_p = sys_coordinates.getCoordinate();
    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  Time = " << pros::millis() - start_time 
            //   << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114
    while(true){
        pros::delay(100);
    }

    // turnDegreesPID_lib(225, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1200, 1, my_robot);
    // goStraightCmPID_lib(22, 225, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);
    // turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1200, 2, my_robot);

    // delay(100);

    // left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // pros::delay(100);
    // left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    // intakeAction_1 = {-127, 0, 0, -127, 1};

    // delay(500);

    // turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1200, 3, my_robot);

    // target_p = {270, 27};
    // current_p = sys_coordinates.getCoordinate();
    // target_angle = current_p.get_heading_to_point_degree(target_p);
    // distance = current_p.get_length(target_p);
    // goStraightCmPID_lib(distance, target_angle, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 2000, 2, my_robot);
    // // goStraightCmPID_lib(40, 0, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);
    // goStraightCmPID_lib(10, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot);
    // turnDegreesPID_lib(45, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 1, my_robot);
    
    // goStraightCmPID_lib(30, 45, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);
    // turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 1, my_robot);

    // goStraightCmPID_lib(50, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot);

    // // std::cout<< sys_coordinates.getCoordinate().to_string(4) << std::endl;
    // goStraightCmPID_lib(45, 215, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 1, my_robot);
    // odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed
    // turnDegreesPID_lib(285, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
}

void canopen_close_comp(){
    Point target_p, current_p;
    double target_angle, distance, current_angle;
    long start_time = pros::millis();

    sys_initial_robot_heading = 180;
    sys_coordinates = {317,  92.8};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // pros::delay(50);
    //left_wing_piston.set_value(false);

    target_p  = {200, 125};  //middle tri ball, enlarge 30 if pass the middle line
    intakeAction_1 = {127, 0, 0, 127, 1};
    piston_set = {left_wing_piston, true, false, 200, 1};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    goStraightCmPID_lib(8, 180, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 700, 1, my_robot); 
    left_wing_piston.set_value(true);
    turnDegreesPID_lib(95, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 500, 1, my_robot);
    // moveToPoint({235,170}, MOVE_FORWARD, 127, 80, 5, 1100, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    goStraightCmPID_lib(60, 95, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 900, 1, my_robot); 
    left_wing_piston.set_value(false);
    goStraightCmPID_lib(15, 90, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 500, 1, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 500, 1, my_robot);
    moveToPoint({300,90}, MOVE_FORWARD, 127, 0, 10, 1800, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // set_motor_move(0,0);
    // waitForTouch();
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // turnDegreesPID_lib(180, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 500, 1, my_robot);
    moveToPoint({300,45}, MOVE_FORWARD, 127, 0, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    turnDegreesPID_lib(210, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 600, 1, my_robot);
    // back_wing_piston.set_value(true); 
    goStraightCmPID_lib(20, 210, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 700, 1, my_robot); 
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 600, 1, my_robot);
    // back_wing_piston.set_value(false); 
    moveToPoint({295,35}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    turnDegreesPID_lib(30, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 1, my_robot);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(15, 40, 127, MOVE_BACKWARD, 4, 0, 0.1, 100, 0, 0.3, 500, 1, my_robot); 
    goStraightCmPID_lib(25, 0, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 500, 1, my_robot); 
    moveToPoint({335,90}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    intakeAction_1 = {-127, 0, 0, -127, 1};
    moveToPoint({335,170}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    goStraightCmPID_lib(50, 95, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    goStraightCmPID_lib(55, 75, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    // turnDegreesPID_lib(75, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 1000, 1, my_robot);


}


/*
    Point target_p, current_p;
    double target_angle, distance, current_angle;
    long start_time = pros::millis();

    sys_initial_robot_heading = 180;
    sys_coordinates = {317,  92.8};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // pros::delay(50);
    //left_wing_piston.set_value(false);

    target_p  = {197, 125};  //middle tri ball, enlarge 30 if pass the middle line
    intakeAction_1 = {127, 0, 0, 127, 1};
    piston_set = {left_wing_piston, true, false, 200, 1};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    goStraightCmPID_lib(20, 180, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 700, 1, my_robot); 
    left_wing_piston.set_value(true);
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 500, 1, my_robot);
    // moveToPoint({235,170}, MOVE_FORWARD, 127, 80, 5, 1100, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    goStraightCmPID_lib(40, 90, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 500, 1, my_robot); 
    left_wing_piston.set_value(false);
    goStraightCmPID_lib(15, 90, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 500, 1, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    moveToPoint({300,90}, MOVE_FORWARD, 127, 40, 8, 1800, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 500, 1, my_robot);
    moveToPoint({300,45}, MOVE_FORWARD, 127, 0, 8, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    turnDegreesPID_lib(210, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 600, 1, my_robot);
    // back_wing_piston.set_value(true); 
    goStraightCmPID_lib(20, 210, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 700, 1, my_robot); 
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 600, 1, my_robot);
    // back_wing_piston.set_value(false); 
    moveToPoint({295,35}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    turnDegreesPID_lib(30, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 1, my_robot);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(40, 30, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    moveToPoint({335,90}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    intakeAction_1 = {-127, 0, 0, -127, 1};
    moveToPoint({335,175}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    goStraightCmPID_lib(50, 95, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    goStraightCmPID_lib(55, 75, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    // turnDegreesPID_lib(75, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 1000, 1, my_robot);


*/

//test ok
void allen_far_side_AWP(){
    Point target_p, current_p;
    double target_angle, distance;
    long start_time = pros::millis();

    sys_initial_robot_heading = 0;
    sys_coordinates = {44,  92};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    //left_wing_piston.set_value(false);

    target_p  = {135, 120};  
    intakeAction_1 = {127, 0, 0, 127, 1};
    delay(300);
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1800, 2, my_robot); 
    turnDegreesPID_lib(285, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    intakeAction_1 = {-127, 0, 0, -127, 1};
    delay(500);
    turnDegreesPID_lib(105, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    target_p  = {120, 150};  
    intakeAction_1 = {127, 0, 0, 127, 1};
    goStraightCmPID_lib(40, 105, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1100, 2, my_robot); 
    turnDegreesPID_lib(130, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 600, 1, my_robot);

    goStraightCmPID_lib(20, 130, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1100, 2, my_robot);

    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);

    intakeAction_1 = {-127, 0, 0, -127, 1};
    left_wing_piston.set_value(true);
    goStraightCmPID_lib(65, 270, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1200, 1, my_robot); 
    goStraightCmPID_lib(30, 270, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    left_wing_piston.set_value(false);
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    distance = current_p.x - 25 - 60;       //60 is the x coordinate of the vertical black bar
    // target_p  = {90, 100};  
    goStraightCmPID_lib(distance- 8, 350, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1300, 2, my_robot); 
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    target_p  = {60, 180};
    current_p = sys_coordinates.getCoordinate();
    distance = 180 - current_p.y - 22;
    turnDegreesPID_lib(280, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    goStraightCmPID_lib(distance, 280, 90, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1300, 1, my_robot); 
    // back_wing_piston.set_value(true);
    turnDegreesPID_lib(240, ON_SPOT_TURN, 80, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    // // back_wing_piston.set_value(false);

    current_p = sys_coordinates.getCoordinate();
    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  Time = " << pros::millis() - start_time 
            //   << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114
    while(true){
        pros::delay(100);
    }

}



//test ok
void allen_far_side_COMP(){
    Point target_p, current_p;
    double target_angle, distance;
    long start_time = pros::millis();

    sys_initial_robot_heading = 0;
    sys_coordinates = {44,  92};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    //left_wing_piston.set_value(false);

    target_p  = {155, 160};  
    intakeAction_1 = {127, 300, 0, 127, 1};
    piston_set = { right_wing_piston, 1, 0, 300, 1};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1700, 2, my_robot); 
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    intakeAction_1 = {0, 0, 0, 0, 1};
    left_wing_piston.set_value(true);
    //put the ball in
    goStraightCmPID_lib(80, 270, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1000, 1, my_robot);
    sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, 70);
    goStraightCmPID_lib(20, 270, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 500, 1, my_robot);
    left_wing_piston.set_value(false);
    
    //update y due to slip
    sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, 95);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    current_p = sys_coordinates.getCoordinate();
    target_p  = {120, 180};  

    turnDegreesPID_lib(120, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    intakeAction_1 = {127, 0, 0, 127, 1};
    target_angle = current_p.get_heading_to_point_degree(target_p); 
    distance = current_p.get_length(target_p) - 35;
    goStraightCmPID_lib(distance, target_angle, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 950, 2, my_robot);

    goStraightCmPID_lib(55, 90, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 850, 2, my_robot);
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 750, 2, my_robot);

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    current_p = sys_coordinates.getCoordinate();
    goStraightCmPID_lib(current_p.x - 82, 0, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 850, 2, my_robot);

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    target_p = {30, 65};
    distance = current_p.get_length(target_p);
    target_angle = get_normalized_angle_degree(current_p.get_heading_to_point_degree(target_p) + 180);

    turnDegreesPID_lib(target_angle, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 600, 2, my_robot);
    goStraightCmPID_lib(distance, target_angle, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 950, 1, my_robot);
    turnDegreesPID_lib(110, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    // back_wing_piston.set_value(true);

    goStraightCmPID_lib(30, 110, 70, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 700, 1, my_robot);
    turnDegreesPID_lib(165, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 500, 2, my_robot);
    // back_wing_piston.set_value(false);
    pros::delay(300);
    turnDegreesPID_lib(315, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1100, 2, my_robot);

    intakeAction_1 = {-127, 300, 0, -127, 1};
    goStraightCmPID_lib(65, 340, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1300, 1, my_robot);

    current_p = sys_coordinates.getCoordinate();
    // std::cout<< "x = " << current_p.x << " y = " << current_p.y << "  Time = " << pros::millis() - start_time 
            //   << " Heading = " << get_robot_heading_lib(inertial_sensor) << std::endl;
    pros::lcd::print(0, "Time: %d", pros::millis() - start_time); //173 114
    while(true){
        pros::delay(100);
    }

    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    goStraightCmPID_lib(target_p, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1000, 1, my_robot);


    waitForTouch();


    turnDegreesPID_lib(130, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 600, 1, my_robot);
    goStraightCmPID_lib(40, 130, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1800, 2, my_robot); 
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    left_wing_piston.set_value(true);
    goStraightCmPID_lib(70, 270, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 
    goStraightCmPID_lib(30, 270, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 
    left_wing_piston.set_value(false);
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    // target_p  = {90, 100};  
    goStraightCmPID_lib(60, 0, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    goStraightCmPID_lib(50, 270, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 


}



void far_6ball_COMP(){
    Point target_p, current_p;
    double target_angle, distance;
    long start_time = pros::millis();

    sys_initial_robot_heading = 90;
    sys_coordinates = {35,  150};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    //left_wing_piston.set_value(false);

    // target_p  = {155, 160};  
    intakeAction_1 = {127, 0, 0, 127, 1};
    // piston_set = { right_wing_piston, 1, 0, 300, 1};
    goStraightCmPID_lib(10, 90, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 500, 1, my_robot); 
    goStraightCmPID_lib(80, 90, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1200, 1, my_robot); 
    turnDegreesPID_lib(315, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 1, my_robot);
    // back_wing_piston.set_value(true);
    goStraightCmPID_lib(35, 315, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 900, 1, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(340, ONE_WHEEL_TURN_FORWARD, 127, COUNTER_CLOCKWISE, 20, 0, 0.3, 700, 1, my_robot);
    // back_wing_piston.set_value(false);
    set_motor_move(110,127);
    delay(500);
    set_motor_move(0,0);
    goStraightCmPID_lib(80, 0, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 900, 1, my_robot); 
    turnDegreesPID_lib(315, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 500, 1, my_robot);
    goStraightCmPID_lib(50, 320, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1300, 1, my_robot); 
    goStraightCmPID_lib(50, 355, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1300, 1, my_robot); 
    goStraightCmPID_lib(40, 0, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 900, 1, my_robot); 
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    waitForTouch();
    target_p  = {110, 130};  
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 1400, 1, my_robot); 
}



void skills_JAR(){
    Point target_p, current_p;
    double target_angle, distance;
    double x, y;
    long start_time = pros::millis();

    sys_initial_robot_heading = 225;
    sys_coordinates = {326.0,  59.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed
    
    intakeAction_1 = {127, 500, 500, 0, 1};
    goStraightCmPID_lib(30, 225, 127, MOVE_FORWARD, 5, 0, 0.1, 2, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 500, 1, my_robot);
    set_motor_move(127,127);
    pros::delay(600);
    set_motor_move(0,0);
    pros::delay(100);
    intakeAction_1 = {-127, 0, 0, -127, 1};
    goStraightCmPID_lib(35, 205, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    // arm_raise_piston.set_value(true);
    turnDegreesPID_lib(101, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 1100, 3, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // back_wing_piston.set_value(true);
    goStraightCmPID_lib(10, 101, 127, MOVE_FORWARD, 0, 0, 0, 1.5, 0, 0.15, 400, 1, my_robot); 
    // waitForTouch();
    // shootXTimes_lib(46, 115, slapper_motor); //set to 46
    l_slapper_motor.move(120); // was 115
    r_slapper_motor.move(120); // was 115
    delay(25500); //27500
    l_slapper_motor.move(0);
    r_slapper_motor.move(0); // was 115
    // pros::delay(3000); // match load
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);
    // arm_raise_piston.set_value(false);
    //targetPOS = 0;

    goStraightCmPID_lib(80, 115, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1200, 2, my_robot); 
    // arm_lower_piston.set_value(false);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 700, 2, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(100);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    intakeAction_1 = {127, 0, 0, 127, 1};
    target_p = {145 ,120};
    goStraightCmPID_lib(target_p, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.12, 1200, 2, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 900, 1, my_robot);
    left_wing_piston.set_value(true);
    right_wing_piston.set_value(true);
    intakeAction_1 = {-127, 100, 0, -127, 1};

    current_p = sys_coordinates.getCoordinate();
    distance = 180.5 - 15 - current_p.get_Y();
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    pros::delay(50);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    current_p = sys_coordinates.getCoordinate();
    distance = 180.5 - 15 - current_p.get_Y();
    set_motor_move(90,90);
    double roll = inertial_sensor.get_roll();
    long tempTime1 = pros::millis();
    while (roll < 5 && pros::millis() < tempTime1 + 1600){
        roll = inertial_sensor.get_roll();
    }
    set_motor_move(0,0);


    left_wing_piston.set_value(false);
    right_wing_piston.set_value(false);
    pros::delay(200);
    goStraightCmPID_lib(40, 140, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1200, 1, my_robot); 
    delay(100);
    // goStraightCmPID_lib(distance, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 3, 0, 0.10, 1000, 1, my_robot); 
    // goStraightCmPID_lib(distance, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 900, 1, my_robot); 
    intakeAction_1 = {0, 0, 0, 0, 1};
    turnDegreesPID_lib(270, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);

    //first time pass the middle bar
    double lastRoll = 0;
    l_f_motor.move(-127);
    l_b_motor.move(-127);
    l_h_motor.move(-127);
    r_f_motor.move(-127); 
    r_b_motor.move(-127);
    r_h_motor.move(-127);
    while (true){
        roll = inertial_sensor.get_roll();
        if (roll > 5){
            // // back_wing_piston.set_value(true);
            break;
        }
        delay(10);
    }

    while (true){
        roll = inertial_sensor.get_roll();
        if (lastRoll > 5 && roll < 5){
            break;
        }
        lastRoll = roll;
        pros::delay(10);
    }
    //PUSH 1
    goStraightCmPID_lib(150, 270, 100, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 1300, 1, my_robot); 
    y = 361-76;
    sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, y);

    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // goStraightCmPID_lib(10, 270, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    // goStraightCmPID_lib(30, 270, 127, MOVE_BACKWARD, 5, 0, 0.1, 3, 0, 0.10, 800, 1, my_robot); 
    delay(50);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    goStraightCmPID_lib(90, 270, 90, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot); 
    goStraightCmPID_lib(7, 270, 90, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 400, 1, my_robot); 
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    goStraightCmPID_lib(50, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 900, 1, my_robot); //horizontal
    turnDegreesPID_lib(110, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 650, 2, my_robot);
    // right_wing_piston.set_value(true);
    right_wing_piston.set_value(true);
    left_wing_piston.set_value(true);
    set_motor_move(127,127);
    delay(800);
    right_wing_piston.set_value(false);
    left_wing_piston.set_value(false);
    delay(200);
    //PUSH 3
    goStraightCmPID_lib(80, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot); 
    goStraightCmPID_lib(5, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 400, 1, my_robot); 
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(75, 0, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 700, 1, my_robot);  //horizontal
    turnDegreesPID_lib(65, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 2, my_robot);
    right_wing_piston.set_value(true);
    left_wing_piston.set_value(true);
    set_motor_move(127,127);
    delay(800);
    right_wing_piston.set_value(false);
    left_wing_piston.set_value(false);
    turnDegreesPID_lib(120, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(70, 120, 127, MOVE_BACKWARD, 4, 0, 0.1, 1, 0, 0.10, 1500, 1, my_robot);
    right_wing_piston.set_value(true);
    left_wing_piston.set_value(true);
    goStraightCmPID_lib(80, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1100, 1, my_robot); 
    right_wing_piston.set_value(false);
    left_wing_piston.set_value(false);
    goStraightCmPID_lib(45, 100, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot);

    // waitForTouch();

    // SIDE CORRAL START
    turnDegreesPID_lib(30, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 600, 1, my_robot);
    goStraightCmPID_lib(130, 25, 80, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1000, 1, my_robot); 
    turnDegreesPID_lib(120, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 5, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(50, 128, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(170, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    set_motor_move(-50,-50);
    delay(100);
    set_motor_move(100,127);
    delay(600);
    goStraightCmPID_lib(60, 170, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    // turnDegreesPID_lib(165, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 400, 2, my_robot);
    // left_wing_piston.set_value(true);
    set_motor_move(127,127);
    delay(800);
    goStraightCmPID_lib(60, 170, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(130, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 700, 1, my_robot);
    goStraightCmPID_lib(40, 130, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    turnDegreesPID_lib(175, ONE_WHEEL_TURN_FORWARD, 127, COUNTER_CLOCKWISE, 14, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(10, 175, 127, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 400, 1, my_robot); 
    set_motor_move(127,127);
    delay(1000);
    left_wing_piston.set_value(false);
    set_motor_move(-30,-30);
    delay(500);
    // turnDegreesPID_lib(315, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
    // goStraightCmPID_lib(100, 315, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 600, 1, my_robot); 
    

    waitForTouch();
}



void kala_close_awp(){
    long start_time = pros::millis();
    Point target_p, current_p;
    double target_angle, distance;

    sys_initial_robot_heading = 45;
    sys_coordinates = {330.0,  75.0};
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();

    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    intakeAction_1 = {127, 0, 0, 127, 1};
    // back_wing_piston.set_value(true);
    delay(300);
    turnDegreesPID_lib(75, ON_SPOT_TURN, 80, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    intakeAction_1 = {0, 0, 0, 0, 1};
    // back_wing_piston.set_value(false);
    turnDegreesPID_lib(45, ON_SPOT_TURN, 80, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(50, 45, 60, MOVE_BACKWARD, 5, 0, 0.1, 1, 0, 0.10, 900, 1, my_robot); 
    turnDegreesPID_lib(0, ONE_WHEEL_TURN_BACKWARD, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(10, 0, 60, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 500, 1, my_robot); 
    set_motor_move(-127, -127);
    delay(700);
    goStraightCmPID_lib(20, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot); 
    intakeAction_1 = {127, 0, 0, 127, 1};
    turnDegreesPID_lib(35, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(70, 35, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 800, 1, my_robot); 
    turnDegreesPID_lib(80, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    intakeAction_1 = {-127, 0, 0, -127, 1};
    goStraightCmPID_lib(78, 80, 90, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 2, my_robot); 

}


void CANOPEN_skillsv1(){
    Point target_p, current_p;
    double target_angle, distance;
    double x, y;
    long start_time = pros::millis();

    sys_initial_robot_heading = 225;
    sys_coordinates = {326.0,  59.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    intakeAction_1 = {127,500,800,0};
    moveToPoint({280,26}, MOVE_FORWARD, 127, 80, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    set_motor_move(127,100);
    delay(500);
    goStraightCmPID_lib(35, 205, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 2, my_robot); 
    turnDegreesPID_lib(106.5, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 1100, 3, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // back_wing_piston.set_value(true);

    l_slapper_motor.move(127); 
    r_slapper_motor.move(127); 
    delay(23500); //
    l_slapper_motor.move(0);
    r_slapper_motor.move(0);
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    moveToPoint({262,105}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    right_wing_piston.set_value(true);
    moveToPoint({60,120}, MOVE_FORWARD, 127, 40, 5, 2000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    goStraightCmPID_lib(5, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 300, 1, my_robot); //PUSH OVER
    turnDegreesPID_lib(115, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    intakeAction_1 = {-127,0,0,-127,1};
    goStraightCmPID_lib(48, 100, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 1, my_robot); //PUSH OVER
    right_wing_piston.set_value(false);
    intakeAction_1 = {0,0,0,0,1};
    goStraightCmPID_lib(30, 100, 127, MOVE_BACKWARD, 5, 0, 0.1, 2, 0, 0.15, 600, 1, my_robot); 
    goStraightCmPID_lib(80, 70, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 900, 1, my_robot); 
    moveToPoint({25,90}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    piston_set = {right_wing_piston, false, true, 200, 1};
    moveToPoint({25,270}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    //PASS THROUGH
    moveToPoint({50,315}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    intakeAction_1 = {-127,0,0,-127,1}; 
    right_wing_piston.set_value(false);
    //SIDE PUSH
    set_motor_move(127,50);
    delay(500);
    set_motor_move(127,127);
    delay(500);

    goStraightCmPID_lib(40, 20, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 600, 1, my_robot); 
    intakeAction_1 = {127,0,0,127,1}; 
    moveToPoint({95,230}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({120,200}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    intakeAction_1 = {-127,0,0,-127,1}; 
    turnDegreesPID_lib(70, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4.5, 0, 0.5, 700, 2, my_robot);
    intakeAction_1 = {0,0,0,0,1}; 
    goStraightCmPID_lib(100, 75, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 900, 1, my_robot); 
    // goStraightCmPID_lib(100, 70, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    goStraightCmPID_lib(80, 70, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 900, 1, my_robot); 
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 500, 1, my_robot);
    intakeAction_1 = {-127,0,0,-127,1}; 
    goStraightCmPID_lib(50, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 1, my_robot); 
    left_wing_piston.set_value(true);
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4.5, 0, 0.5, 500, 1, my_robot);
    intakeAction_1 = {0,0,0,0,1}; 
    goStraightCmPID_lib(90, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    left_wing_piston.set_value(false);

    goStraightCmPID_lib(80, 70, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 900, 1, my_robot); 
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    intakeAction_1 = {-127,0,0,-127,1}; 
    goStraightCmPID_lib(53, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 1, my_robot); 
    left_wing_piston.set_value(true);
    // piston_set = {back_wing_piston, false, true, 200, 1};
    turnDegreesPID_lib(105, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    intakeAction_1 = {0,0,0,0,1}; 
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // piston_set = {back_wing_piston, true, false, 200, 1};
    goStraightCmPID_lib(100, 105, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    left_wing_piston.set_value(false);


    goStraightCmPID_lib(65, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    turnDegreesPID_lib(40, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    piston_set = {left_wing_piston, true, false, 600, 1};
    goStraightCmPID_lib(100, 35, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1200, 1, my_robot); 
    right_wing_piston.set_value(true);
    turnDegreesPID_lib(180, ONE_WHEEL_TURN_FORWARD, 127, COUNTER_CLOCKWISE, 15, 0, 0.5, 600, 1, my_robot);
    right_wing_piston.set_value(false);
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4.5, 0, 0.5, 600, 1, my_robot);
    // turnDegreesPID_lib(125, ONE_WHEEL_TURN_FORWARD, 127, COUNTER_CLOCKWISE, 15, 0, 0.5, 600, 1, my_robot);
    goStraightCmPID_lib(40, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    turnDegreesPID_lib(160, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 15, 0, 0.5, 700, 1, my_robot);
    goStraightCmPID_lib(170, 160, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 600, 1, my_robot);  //FIRST PUSH

    goStraightCmPID_lib(60, 170, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    turnDegreesPID_lib(155, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 400, 1, my_robot);
    set_motor_move(127,127);
    delay(800);
    goStraightCmPID_lib(30, 165, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    // arm_raise_piston.set_value(true);
    turnDegreesPID_lib(290, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    moveToPoint({330,270}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    goStraightCmPID_lib(130, 265, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1600, 1, my_robot); 
    // arm_raise_piston.set_value(false);
    // arm_lower_piston.set_value(true);
    
    set_motor_move(0,0);
    waitForTouch();
}


void CANOPEN_skills(){
    Point target_p, current_p;
    double target_angle, distance;
    double x, y;
    long start_time = pros::millis();

    sys_initial_robot_heading = 225;
    sys_coordinates = {326.0,  59.0};   //361-35
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    intakeAction_1 = {127,0,500,0};
    moveToPoint({280,26}, MOVE_FORWARD, 127, 80, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    // intakeAction_1 = {-127,0,0,-127,1}; 
    set_motor_move(127,100);
    delay(400);
    goStraightCmPID_lib(35, 200, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 2, my_robot); 
    // piston_set = {back_wing_piston, false, true, 500, 1};
    intakeAction_1 = {0,0,0,0};
    turnDegreesPID_lib(108, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 1100, 3, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // // back_wing_piston.set_value(true);

    l_slapper_motor.move(127); 
    r_slapper_motor.move(127); 
    delay(22000); //
    l_slapper_motor.move(0);
    r_slapper_motor.move(0);
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // back_wing_piston.set_value(false);

    moveToPoint({262,120}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    right_wing_piston.set_value(true);
    moveToPoint({55,135}, MOVE_FORWARD, 127, 40, 5, 2000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    goStraightCmPID_lib(8, 180, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 300, 1, my_robot); //PUSH OVER
    turnDegreesPID_lib(115, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    intakeAction_1 = {-127,0,0,-127,1};
    goStraightCmPID_lib(48, 100, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 1, my_robot); //PUSH OVER
    right_wing_piston.set_value(false);
    intakeAction_1 = {0,0,0,0,1};
    // goStraightCmPID_lib(30, 100, 127, MOVE_BACKWARD, 5, 0, 0.1, 2, 0, 0.15, 600, 1, my_robot); 
    // goStraightCmPID_lib(80, 70, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 900, 1, my_robot); 
    moveToPoint({90,110}, MOVE_BACKWARD, 127, 60, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({60,50}, MOVE_BACKWARD, 127, 00, 10, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({24,90}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    piston_set = {right_wing_piston, false, true, 200, 1};
    moveToPoint({22,270}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    //PASS THROUGH
    moveToPoint({45,315}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    intakeAction_1 = {-127,0,0,-127,1}; 
    right_wing_piston.set_value(false);
    //SIDE PUSH
    set_motor_move(127,50);
    delay(500);
    set_motor_move(127,127);
    delay(500);
    // goStraightCmPID_lib(10, 0, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 400, 1, my_robot); //PUSH OVER
    // set_motor_move(127,127);
    // delay(400);

    goStraightCmPID_lib(40, 20, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 600, 1, my_robot); 
    // moveToPoint({80,320}, MOVE_BACKWARD, 127, 40, 7, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    intakeAction_1 = {127,0,0,127,1}; 
    moveToPoint({95,230}, MOVE_FORWARD, 127, 60, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    
    moveToPoint({125,205}, MOVE_FORWARD, 127, 60, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // moveToPoint({135,240}, MOVE_FORWARD, 127, 60, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);    /// RESTART FROM HERE, DO NEW PUSHES
    turnDegreesPID_lib(80, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 5, 0, 0.5, 700, 1, my_robot);
    intakeAction_1 = {-127,0,0,-127,1}; 
    goStraightCmPID_lib(100, 80, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 900, 1, my_robot); 
    // goStraightCmPID_lib(100, 70, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;

    // goStraightCmPID_lib(80, 70, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 900, 1, my_robot); 
    // turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 500, 1, my_robot);
    moveToPoint({130,210}, MOVE_BACKWARD, 127, 0, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    intakeAction_1 = {127,0,0,127,1}; 
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 5, 0, 0.5, 500, 1, my_robot);
    goStraightCmPID_lib({190,200}, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    // moveToPoint({190,200}, MOVE_FORWARD, 127, 10, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // intakeAction_1 = {-127,0,0,-127,1}; 
    // moveToPoint({190,240}, MOVE_FORWARD, 127, 0, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // goStraightCmPID_lib(50, 0, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 800, 1, my_robot); 
    left_wing_piston.set_value(true);
    turnDegreesPID_lib(85, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 5, 0, 0.5, 500, 1, my_robot);
    intakeAction_1 = {-127,0,0,-127,1}; 
    goStraightCmPID_lib(90, 85, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    left_wing_piston.set_value(false);


    moveToPoint({170,210}, MOVE_BACKWARD, 127, 0, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    turnDegreesPID_lib(0, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 5, 0, 0.5, 500, 1, my_robot);
    intakeAction_1 = {127,0,0,127,1}; 
    goStraightCmPID_lib({245,200}, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    // moveToPoint({245,200}, MOVE_FORWARD, 127, 10, 5, 2000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // piston_set = {back_wing_piston, false, true, 200, 1};
    turnDegreesPID_lib(105, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4.5, 0, 0.5, 600, 1, my_robot);
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    // piston_set = {back_wing_piston, true, false, 200, 1};
    left_wing_piston.set_value(true);
    intakeAction_1 = {-127,0,0,-127,1}; 
    goStraightCmPID_lib(100, 105, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    left_wing_piston.set_value(false);

    // waitForTouch();


    goStraightCmPID_lib(65, 90, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    turnDegreesPID_lib(35, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    piston_set = {left_wing_piston, true, false, 600, 1};
    goStraightCmPID_lib(100, 35, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1200, 1, my_robot); 
    right_wing_piston.set_value(true);
    turnDegreesPID_lib(180, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 15, 0, 0.5, 600, 1, my_robot);
    right_wing_piston.set_value(false);
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4.5, 0, 0.5, 600, 1, my_robot);
    // turnDegreesPID_lib(125, ONE_WHEEL_TURN_FORWARD, 127, COUNTER_CLOCKWISE, 15, 0, 0.5, 600, 1, my_robot);
    goStraightCmPID_lib(40, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    turnDegreesPID_lib(160, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 15, 0, 0.5, 700, 1, my_robot);
    goStraightCmPID_lib(170, 160, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 600, 1, my_robot);  //FIRST PUSH

    goStraightCmPID_lib(60, 170, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    turnDegreesPID_lib(155, ON_SPOT_TURN, 127, CLOCKWISE, 4.5, 0, 0.5, 400, 1, my_robot);
    set_motor_move(127,127);
    delay(800);
    goStraightCmPID_lib(30, 165, 127, MOVE_BACKWARD, 5, 0, 0.1, 1.5, 0, 0.15, 700, 1, my_robot); 
    // arm_raise_piston.set_value(true);
    turnDegreesPID_lib(290, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4.5, 0, 0.5, 600, 1, my_robot);
    moveToPoint({330,270}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    goStraightCmPID_lib(130, 265, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1600, 1, my_robot); 
    // arm_raise_piston.set_value(false);
    // arm_lower_piston.set_value(true);

    // left_wing_piston.set_value(false);
    // moveToPoint({270,270}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // moveToPoint({220,220}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // moveToPoint({190,250}, MOVE_FORWARD, 127, 40, 5, 1000, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    // left_wing_piston.set_value(true);
    // right_wing_piston.set_value(true);
    // goStraightCmPID_lib(100, 90, 127, MOVE_FORWARD, 5, 0, 0.1, 1.5, 0, 0.15, 1000, 1, my_robot); 
    // set_motor_move(-127,-127);
    // delay(200);

    
    set_motor_move(0,0);
    waitForTouch();
}


void canopen_far_comp(){
    Point target_p, current_p;
    double target_angle, distance;
    long start_time = pros::millis();

    sys_initial_robot_heading = 0;
    sys_coordinates = {44,  92};   
    sys_initial_to_auton_drifting = 0;
    inertial_sensor.tare();
    
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed

    //left_wing_piston.set_value(true);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    //left_wing_piston.set_value(false);

    intakeAction_1 = {127, 300, 0, 127, 1};
    piston_set = { right_wing_piston, 1, 0, 300, 1};
    moveToPoint({160,110}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    goStraightCmPID_lib(120, 20, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1300, 1, my_robot); 
    turnDegreesPID_lib(315, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 800, 1, my_robot);
    intakeAction_1 = {-127, 0, 0, -127, 1};
    delay(200);
    turnDegreesPID_lib(90, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 800, 1, my_robot);
    intakeAction_1 = {127, 0, 0, 127, 1};
    moveToPoint({35,120}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    moveToPoint({30,160}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   
    goStraightCmPID_lib(75, 95, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 1300, 1, my_robot); 
    // back_wing_piston.set_value(true);
    turnDegreesPID_lib(135, ON_SPOT_TURN, 127, TURN_SMALLEST_ANGLE, 4, 0, 0.3, 800, 1, my_robot);
    goStraightCmPID_lib(40, 135, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    turnDegreesPID_lib(180, ONE_WHEEL_TURN_BACKWARD, 127, COUNTER_CLOCKWISE, 14, 0, 0.3, 800, 1, my_robot);
    // back_wing_piston.set_value(false);
    turnDegreesPID_lib(350, ON_SPOT_TURN, 127, COUNTER_CLOCKWISE, 4, 0, 0.3, 1200, 1, my_robot);
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_ON;
    goStraightCmPID_lib(60, 350, 127, MOVE_FORWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    goStraightCmPID_lib(30, 340, 127, MOVE_BACKWARD, 4, 0, 0.1, 2, 0, 0.3, 800, 1, my_robot); 
    back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    moveToPoint({110,160}, MOVE_FORWARD, 127, 40, 5, 1200, {10,0,1}, {7,0,1}, PRIORITY_SHARP, my_robot);   

    // turnDegreesPID_lib(270, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 2, my_robot);
}




