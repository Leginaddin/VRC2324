#include "Configuration.hpp"
#include "Movement.hpp"

bool R2_btn = false;
bool L2_btn = false;
bool R_btn = false;
bool Y_btn = false;
bool UP_btn = false;
bool DOWN_btn = false;
bool RIGHT_btn = false;

bool L_btn = false;
bool rightWingState;
bool leftWingState;
bool backWingState;
bool intakeState = true;
bool slapperState = false;
bool ptoState = false;
bool scoopState = true;

float timeRemaining;
float startTime;



void tank_fn(void* param) // TANK DRIVE
{
	double left;
	double right;
	while(true){
		left = master.get_analog(ANALOG_LEFT_Y);
		right = master.get_analog(ANALOG_RIGHT_Y);
		set_motor_move(left, right);
		pros::delay(10);
	}
}

void toggles_fn(void* param) // all wings, lock
{ 
	while (true){
		if (master.get_digital(DIGITAL_L2) == 1){ // LEFT WING
			if (L2_btn == false){
				L2_btn = true;
				if (leftWingState == false){ 
					left_wing_piston.set_value(true);
					leftWingState = true;
					std::cout<<"left wing open"<<std::endl;
				}
				else if (leftWingState == true){
					left_wing_piston.set_value(false);
					leftWingState = false;
					std::cout<<"left wing close"<<std::endl;
				}
			}
		}
		else L2_btn = false;


		if (master.get_digital(DIGITAL_R2) == 1){ // RIGHT WING
			if (R2_btn == false){
				R2_btn = true;
				if (rightWingState == false){ 
					right_wing_piston.set_value(true);
					rightWingState = true;
					std::cout<<"right wing open"<<std::endl;
				}
				else if (rightWingState == true){
					right_wing_piston.set_value(false);
					rightWingState = false;
					std::cout<<"right wing close"<<std::endl;
				}
			}
		}


		else R2_btn = false;		
		if (master.get_digital(DIGITAL_UP) == 1){ // SLAPPER
			if (UP_btn == false){
				UP_btn = true;
				if (slapperState == false){ 
					l_slapper_motor.move(125);
					r_slapper_motor.move(125);
					slapperState = true;
					// std::cout<<"left wing open"<<std::endl;
				}
				else if (slapperState == true){
					l_slapper_motor.move(0);
					r_slapper_motor.move(0);
					slapperState = false;
					// std::cout<<"left wing close"<<std::endl;
				}
			}
		}
		else UP_btn = false;
		
		
		if (master.get_digital(DIGITAL_DOWN) == 1){ // PTO
			if (DOWN_btn == false){
				DOWN_btn = true;
				if (ptoState == false){ 
					pto_piston.set_value(true);
					ptoState = true;
					std::cout<<"pto open"<<std::endl;
				}
				else if (ptoState == true){
					pto_piston.set_value(false);
					ptoState = false;
					std::cout<<"pto close"<<std::endl;
				}
			}
		}
		else DOWN_btn = false;		

		if (master.get_digital(DIGITAL_RIGHT) == 1){ // PTO
			if (RIGHT_btn == false){
				RIGHT_btn = true;
				if (scoopState == false){ 
					scooper_piston.set_value(true);
					scoopState = true;
					std::cout<<"scooper open"<<std::endl;
				}
				else if (scoopState == true){
					scooper_piston.set_value(false);
					scoopState = false;
					std::cout<<"scooper close"<<std::endl;
				}
			}
		}
		else RIGHT_btn = false;		


		if (master.get_digital(DIGITAL_Y) == 1){ // INTAKE TOGGLE
			if (R_btn == false){
				R_btn = true;
				if (intakeState == false){ 
					intake_raise_piston.set_value(true);
					intakeState = true;
				}
				else if (intakeState == true){
					intake_raise_piston.set_value(false);
					intakeState = false;
				}
			}
		}
		else R_btn = false;		

		delay(10);
	}
}

void macros_fn(void* param) // all arm, pto, and booster macros
{
	while (true){
		if (master.get_digital(DIGITAL_A) == 1){ // HANG DEPLOY
			pto_piston.set_value(true);
		}
		if (master.get_digital(DIGITAL_X) == 1){ // MATCHLOAD
			l_slapper_motor.move(110);
			r_slapper_motor.move(110);
		}
		if (master.get_digital(DIGITAL_B) == 1){ // RESET ALL
			pto_piston.set_value(false);
			l_slapper_motor.move(0);
			r_slapper_motor.move(0);
		}	
		pros::delay(10); 
	}
}

void intake_hold_fn(void* param) // intake task
{
	while (true){
		if (master.get_digital(DIGITAL_R1) == 1){
			l_intake_motor.move(127);
			r_intake_motor.move(127);
		} 
		else if (master.get_digital(DIGITAL_L1) == 1){
			l_intake_motor.move(-127);
			r_intake_motor.move(-127);
		} 
		else {
			l_intake_motor.move(0);
			r_intake_motor.move(0);

		}
		pros::delay(10);
	}
}

// void skills_macro_fn(void* param){
// 	op_control_skills();
// }


void opcontrol()
{
	l_intake_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	r_intake_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	l_slapper_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	r_slapper_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	l_f_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	l_h_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	l_b_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	r_f_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	r_h_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	r_b_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

	intake_auton_task.remove();

	startTime = millis();

	if(selected_program_num == RUN_SKILL){
		// op_control_skills();
		// pros::Task skills_macro(skills_macro_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "skills macro");
		// while (true){
		// 	if (master.get_digital(DIGITAL_A) == 1) break;
		// 	delay(10);
		// }
		// skills_macro.remove();
	}
	// program_select_task.remove();

	//stored in slot 8
	//measure_field_width();

	pros::Task tank(tank_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "tank drive");
	pros::Task toggles(toggles_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "toggles");
	pros::Task macros(macros_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "macros");
	pros::Task intake_hold(intake_hold_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "intaking");

    while (true)
	{
		timeRemaining = (pros::millis() - startTime) / 1000;
		Point tempPoint = sys_coordinates.getCoordinate();
		pros::lcd::print(0, "LF:%.1f-LH:%.1f-LB:%.1f", l_f_motor.get_temperature(), l_h_motor.get_temperature(), l_b_motor.get_temperature());
		pros::lcd::print(1, "RF:%.1f-RH:%.1f-RB:%.1f", r_f_motor.get_temperature(), r_h_motor.get_temperature(), r_b_motor.get_temperature());
		pros::lcd::print(2, "INT:%.1f-CATA:%.1f", l_intake_motor.get_temperature(), l_slapper_motor.get_temperature());
		pros::lcd::print(3, "X:%.1f-Y:%.1f-H:%.1f", tempPoint.x, tempPoint.y, get_robot_heading_lib(inertial_sensor));

		if (competitionBool == false){
			master.print(0, 0, ":%d %9.0f%% %d%%", (long)timeRemaining, pros::battery::get_capacity(), master.get_battery_capacity());
			pros::delay(50);
			master.print(1, 0, "L%.0f%.0f%.0f|R%.0f%.0f%.0f|K%.0f", l_f_motor.get_temperature()/5 - 3, l_h_motor.get_temperature()/5 - 3, l_b_motor.get_temperature()/5 - 3, r_f_motor.get_temperature()/5 - 3, r_h_motor.get_temperature()/5 - 3, r_b_motor.get_temperature()/5 - 3, l_slapper_motor.get_temperature()/5 - 3);
			master.clear_line(2);
			pros::delay(50);
			master.print(2, 0, "X%.0f|Y%.0f|H%.0f", tempPoint.x, tempPoint.y, get_robot_heading_lib(inertial_sensor));
		}
      delay(50);
    }
}


