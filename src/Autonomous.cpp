#include "Configuration.hpp"
#include "Movement.hpp"
#include <string.h>

void autonomous()
{
    std::string cmd;
    program_select_task.remove();   //exit background running program selection process

    pros::Task async(async_fn, (void*)"PROS", TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "asynchronous");

    //*************************************************************
    // when you test, put the test function below
    // after testing, put the tested function into if else blocks
    //*************************************************************

    // back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // set_motor_move(127,-127);
    // waitForTouch();
    // test_async();
    // w_close_5ball();
    // waitForTouch();
    // worldSkillsv1(2000);

    // test_PID();
    // waitForTouch();

    if(selected_program_num == RUN_CLOSE_SIDE_WP){
        kala_close_awp();  //slot 1


        master.set_text(0, 0, "CLOSE_SIDE_WP");

    } else if(selected_program_num == RUN_FAR_SIDE_WP){
        allen_far_side_AWP(); //slot 2


        master.set_text(0, 0, "FAR_SIDE_WP");

    } else if(selected_program_num == RUN_CLOSE_SIDE_COMP){
        canopen_close_comp(); // slot 3


        master.set_text(0, 0, "CLOSE_SIDE_COMP");

    } else if(selected_program_num == RUN_FAR_SIDE_COMP){
        canopen_far_comp();  // slot 4


        master.set_text(0, 0, "FAR_SIDE_COMP");

    } else if(selected_program_num == CLOSE_5BALL){
        w_close_5ball(); //slot 5


        master.set_text(0, 0, "CLOSE_5BALL");

    } else if(selected_program_num == FAR_6BALL){
        w_far_6ball_v2(); //slot 6


        master.set_text(0, 0, "FAR_6BALL");

    } else if(selected_program_num == NOT_USED_7){
        w_far_6ball_rush(); //slot 7


        master.set_text(0, 0, "test");

    } else if(selected_program_num == NOT_USED_8){
        test_async(); //slot 7


        master.set_text(0, 0, "test");

    } else if(selected_program_num == SKILLS_FAST){
        worldSkillsv2(2000);


        master.set_text(0, 0, "SKILLS_FAST");

    } else if(selected_program_num == RUN_SKILL){ //maybe make it a back pass
        worldSkillsv2(19000);


        master.set_text(0, 0, "SKILLS RUN");

    }



    // far_side_AWP();  
    // close_side_AWP(); //close side   // relative to standing
    // skills_cross_front_pass();
    // test_PID();
    // test();  
}

void breakAll()
{
  //indexBreak = true;
    intakeBreak = true;
    //tiltBreak = true;
}

void intakeDelayWithBreak(long millis)
{
    long startingTime = pros::millis();
    while (true)
    {
        if (pros::millis() - startingTime >= millis)
        {
            break;
        }
        if (intakeBreak == true)
        {
            break;
        }
        pros::delay(5);
    }
}

void intake_single_action(IntakeAction action)
{
    intakeDelayWithBreak(action.startingDelay_ms);
    l_intake_motor.move(action.motorPower);
    r_intake_motor.move(action.motorPower);
    intakeDelayWithBreak(action.lastingTime_ms);
}

/********************************************************************
simplifies setting the speed of the intake
********************************************************************/
void intake_set_fn(void* param)
{
    intakeAction_1 = { 0, 0, 0, 0, 0 };
    intakeAction_2 = { 0, 0, 0, 0, 0 };
    intakeAction_3 = { 0, 0, 0, 0, 0 };

    while (true)
    {
        switch (intakeAction_1.runTimes)
        {
        case 0:
            break;
        case 1:
            intake_single_action(intakeAction_1);
            intakeBreak = false;
            intakeAction_1.runTimes = 0;
            break;
        case 2:
            intake_single_action(intakeAction_1);
            intake_single_action(intakeAction_2);
            intakeBreak = false;
            intakeAction_1.runTimes = 0;
            break;
        case 3:
            intake_single_action(intakeAction_1);
            intake_single_action(intakeAction_2);
            intake_single_action(intakeAction_3);
            intakeBreak = false;
            intakeAction_1.runTimes = 0;
            break;
        }
        pros::delay(10);
    }
}

void piston_set_fn(void* param){
    while(true){
        if (piston_set.run == true){
            piston_set.piston.set_value(piston_set.first);
            pros::delay(piston_set.delay);
            piston_set.piston.set_value(piston_set.second);
            piston_set.run = false;
        }
        delay(10);
    }
}



// void async_fn(void* param){
    /*Queue every command, each needs a condition, completion flag, and execution
    Use a list, switch or a class and method
    needs to queue every single async function at the start of the movement and complete it by the end


    Conditions: angleErr, distanceErr, time
    Needs to support as many actions as needed.
    Single subsystem needs to be able to sustain multiple actions (without using the dumb 3intakeAction thing) (have a counter and reset it)
    */
// }
