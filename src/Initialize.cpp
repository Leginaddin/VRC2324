#include "Configuration.hpp"
#include <string>
#include "pros/colors.h"
#include "pros/llemu.hpp"
#include "pros/screen.h"

pros::Controller master(CONTROLLER_MASTER);

pros::Motor l_f_motor(LF_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, true, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor l_b_motor(LB_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, true, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor l_h_motor(LH_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, true, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor r_f_motor(RF_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor r_b_motor(RB_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor r_h_motor(RH_MOTOR_PORT, pros::E_MOTOR_GEARSET_06, false, pros::E_MOTOR_ENCODER_DEGREES);

pros::Motor r_intake_motor(R_INTAKE_PORT, pros::E_MOTOR_GEARSET_18, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor l_intake_motor(L_INTAKE_PORT, pros::E_MOTOR_GEARSET_18, true, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor r_slapper_motor(RIGHT_SLAPPER_MOTOR_PORT, pros::E_MOTOR_GEARSET_18, false, pros::E_MOTOR_ENCODER_DEGREES);
pros::Motor l_slapper_motor(LEFT_SLAPPER_MOTOR_PORT, pros::E_MOTOR_GEARSET_18, true, pros::E_MOTOR_ENCODER_DEGREES);

pros::Imu inertial_sensor(INERTIAL_SENSOR_PORT);

pros::ADIDigitalOut left_wing_piston(LEFT_WING_PISTON_PORT);
pros::ADIDigitalOut right_wing_piston(RIGHT_WING_PISTON_PORT);
pros::ADIDigitalOut pto_piston(PTO_PISTON_PORT);
pros::ADIDigitalOut latch_piston(LATCH_PISTON_PORT);
pros::ADIDigitalOut scooper_piston(SCOOPER_PISTON_PORT);
pros::ADIDigitalOut intake_raise_piston(INTAKE_RAISE_PISTON_PORT);

IntakeAction intakeAction_1 = { 0, 0, 0, 0, 0 };
IntakeAction intakeAction_2 = { 0, 0, 0, 0, 0 };
IntakeAction intakeAction_3 = { 0, 0, 0, 0, 0 };
bool intakeBreak = false;
PistonAction piston_set = {pto_piston, 0, 0, 0, 0 };

pros::Task intake_auton_task(intake_set_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "intake for auton");
pros::Task piston_auton_task(piston_set_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "piston for auton");

pros::Distance back_distance_sensor(BACK_DISTANCE_PORT);
pros::Distance right_distance_sensor(RIGHT_DISTANCE_PORT);
pros::Distance left_distance_sensor(LEFT_DISTANCE_PORT);

pros::Rotation X_encoder(X_ENCODER_PORT);
pros::Rotation Y_encoder(Y_ENCODER_PORT);

pros::ADIPotentiometer program_select_potentiometer(POTENTIOMETER_PORT);
int selected_program_num = RUN_CLOSE_SIDE_WP;   //select first program to run by default 


Hardware my_robot = { l_f_motor, l_h_motor, l_b_motor, r_f_motor, r_h_motor, r_b_motor, l_intake_motor, inertial_sensor };

double sys_initial_robot_heading = 0;
double sys_initial_to_auton_drifting = 0;
RobotCoordinate sys_coordinates = {30.0,  90.0};

bool back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
bool right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
bool left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
bool odometry_update_permission = ODOMETRY_UPDATE_ENABLE; //determine if the odometry update is allowed
bool odometry_X = true;
bool competitionBool = true;




void program_select_fn(void* param){
    int cur, curInt, preInt =-1; 

    program_select_potentiometer.calibrate();
    pros::delay(500);
    program_select_potentiometer.get_angle();
    pros::delay(20);
    program_select_potentiometer.get_angle();

    while(true) {
        //potentiometer reading range 0 -- 4095, it uses 12 bits to represent an angle
        cur = program_select_potentiometer.get_angle();
        // // std::cout<< "aaa = " << cur << "   " ;
        // // std::cout<< "cali = " << program_select_potentiometer.get_value_calibrated() << "   " << std::endl;
        curInt = cur/26 + 1;
        // pros::lcd::print(4, "%d", cur);
        // pros::lcd::print(6, "cur: %d, curInt: %d", cur, curInt);
        if( preInt != curInt){
            preInt = curInt;
            selected_program_num = curInt;
            // std::cout<< cur << std::endl;
            master.clear_line(0);
            pros::lcd::clear_line(0);
            pros::delay(50);
            if(selected_program_num == RUN_CLOSE_SIDE_WP){
                master.set_text(0, 0, "1: CLOSE_SIDE_WP");
                pros::lcd::print(5, "1: CLOSE_SIDE_WP");
            } else if(selected_program_num == RUN_FAR_SIDE_WP){
                master.set_text(0, 0, "2: FAR_SIDE_WP");
                pros::lcd::print(5, "2: FAR_SIDE_WP");
            } else if(selected_program_num == RUN_CLOSE_SIDE_COMP){
                master.set_text(0, 0, "3: CLOSE_SIDE_COMP");
                pros::lcd::print(5, "3: CLOSE_SIDE_COMP");
            } else if(selected_program_num == RUN_FAR_SIDE_COMP){
                master.set_text(0, 0, "4: FAR_SIDE_COMP");
                pros::lcd::print(5, "4: FAR_SIDE_COMP");
            } else if(selected_program_num == CLOSE_5BALL){
                master.set_text(0, 0, "5: CLOSE_5BALL");
                pros::lcd::print(5, "5: CLOSE_5BALL");
            } else if(selected_program_num == FAR_6BALL){
                master.set_text(0, 0, "6: FAR_6BALL");
                pros::lcd::print(5, "6: FAR_6BALL");
            } else if(selected_program_num == NOT_USED_7){
                master.set_text(0, 0, "7: Not used");
                pros::lcd::print(5, "7: Not used");
            } else if(selected_program_num == NOT_USED_8){
                master.set_text(0, 0, "8: Not used");
                pros::lcd::print(5, "8: Not used");
            } else if(selected_program_num == SKILLS_FAST){
                master.set_text(0, 0, "9: SKILLS FAST");
                pros::lcd::print(5, "9: SKILLS FAST");
            } else if(selected_program_num == RUN_SKILL){
                master.set_text(0, 0, "10: SKILLS");
                pros::lcd::print(5, "10: SKILLS");
            }

        }    
        pros::delay(100);
    }    
}

pros::Task program_select_task(program_select_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "program select");



void initialize()
{
    pros::lcd::initialize();

    pros::motor_brake_mode_e brake_mode = pros::E_MOTOR_BRAKE_COAST;
	l_intake_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	r_intake_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	l_slapper_motor.set_brake_mode(brake_mode);
	r_slapper_motor.set_brake_mode(brake_mode);
	l_f_motor.set_brake_mode(brake_mode);
	l_h_motor.set_brake_mode(brake_mode);
	l_b_motor.set_brake_mode(brake_mode);
	r_f_motor.set_brake_mode(brake_mode);
	r_h_motor.set_brake_mode(brake_mode);
	r_b_motor.set_brake_mode(brake_mode);
    X_encoder.set_data_rate(5);
    Y_encoder.set_data_rate(5);

    left_wing_piston.set_value(false);
    right_wing_piston.set_value(false);
    intake_raise_piston.set_value(true);
    pto_piston.set_value(false);
    latch_piston.set_value(false);
    scooper_piston.set_value(true);
    inertial_sensor.reset();
    pros::delay(2500);
    inertial_sensor.tare();


    // pros::Task odometry(odometry_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "odometry");
    // pros::Task position_trace(position_trace_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "position trace");
    // pros::Task odometry_diff(odometry_diff_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "odometry diff");
    // pros::Task fly_wheel(Fly_wheel_cont_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "fly wheel control");
    // pros::Task LVGL(LVGL_menu, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "LVGL main menu");

    // pros::Task odometry(odometry_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "odometry");
    pros::Task odom(odom2_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "odom");
	pros::lcd::print(6, "1");


}


