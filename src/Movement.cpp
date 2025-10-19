#include "main.h"
#include "Configuration.hpp"
#include <cstddef>
#include <string>

char cmd_buffer[200];
bool background_action_finished = true;


/**
 * The function `defined_string_to_value` converts a given string into a corresponding integer value
 * based on predefined micro in the file Configuration.hpp.
 * 
 * @param str The parameter `str` is a pointer to a character array, which represents the input string
 * that needs to be converted to a corresponding value.
 * 
 * @return The function `defined_string_to_value` returns an integer value.
 */
int convert_defined_string_to_value(char* str){
    // #define MOVE_FORWARD 1
    char cmd1[] = "MOVE_FORWARD";
    if(strcmp(str, cmd1) == 0){
        return 1;
    }

    // #define MOVE_BACKWARD -1
    char cmd2[] = "MOVE_BACKWARD";
    if(strcmp(str, cmd2) == 0){
        return -1;
    }

    // #define ON_SPOT_TURN 1
    char cmd3[] = "ON_SPOT_TURN";
    if(strcmp(str, cmd3) == 0){
        return 1;
    }

    // #define ONE_WHEEL_TURN_FORWARD 2
    char cmd4[] = "ONE_WHEEL_TURN_FORWARD";
    if(strcmp(str, cmd4) == 0){
        return 2;
    }
    
    // #define ONE_WHEEL_TURN_BACKWARD 3
    char cmd5[] = "ONE_WHEEL_TURN_BACKWARD";
    if(strcmp(str, cmd5) == 0){
        return 3;
    }

    // #define TWO_WHEEL_TURN_FORWARD 4
    char cmd6[] = "TWO_WHEEL_TURN_FORWARD";
    if(strcmp(str, cmd6) == 0){
        return 4;
    }

    // #define TWO_WHEEL_TURN_BACKWARD 5
    char cmd7[] = "TWO_WHEEL_TURN_BACKWARD";
    if(strcmp(str, cmd7) == 0){
        return 5;
    }

    //#define COUNTER_CLOCKWISE -1
    char cmd8[] = "COUNTER_CLOCKWISE";
    if(strcmp(str, cmd8) == 0){
        return -1;
    }

    //#define CLOCKWISE 1
    char cmd9[] = "CLOCKWISE";
    if(strcmp(str, cmd9) == 0){
        return 1;
    }

    //#define TURN_SMALLEST_ANGLE 0
    char cmd10[] = "TURN_SMALLEST_ANGLE";
    if(strcmp(str, cmd10) == 0){
        return 0;
    }

    return 1000;
}


int replace_variable_name_by_value(std::string &cmd, std::string distance_var_name, double distance, 
                                    std::string heading_var_name, double heading) {
    std::string cmd_turn = "turnDegreesPID_lib";
    std::string cmd_goStraight = "goStraightCmPID_lib";
    std::string str_distance_value = std::to_string(distance);
    std::string str_heading_value = std::to_string(heading);
    int length_distance_var = distance_var_name.length();
    int length_heading_var = heading_var_name.length();
    std::size_t found, replace;
    
    found = cmd.find(cmd_turn);
    if(found != std::string::npos){
        replace = cmd.find(heading_var_name);
        if(replace != std::string::npos){ //found heading variable name
            cmd.erase(replace, length_heading_var);  //remove the variable name sub-string
            cmd.insert(replace, str_heading_value);  //insert the heading value string  
        } else {
            return 0;
        }
        return 1;
    } 

    found = cmd.find(cmd_goStraight);
    if(found != std::string::npos){
        if(distance_var_name.empty() == false){
            replace = cmd.find(distance_var_name);
            if(replace != std::string::npos){             //found distance variable name
                cmd.erase(replace, length_distance_var);  //remove the variable name sub-string
                cmd.insert(replace, str_distance_value);  //insert the heading value string  
            } else {
                return 0;
            }
        }

        if(heading_var_name.empty() == false){
            replace = cmd.find(heading_var_name);
            if(replace != std::string::npos){            //found heading variable name
                cmd.erase(replace, length_heading_var);  //remove the variable name sub-string
                cmd.insert(replace, str_heading_value);  //insert the heading value string  
            } else {
                return 0;
            }
        }
        return 1;
    } 

    return 0; //replace failed for some reasons
}


void set_drive_motor_speed_zero(Hardware robot)
{
    robot.leftFrontMotorLib.move(0);
    robot.leftHighMotorLib.move(0);
    robot.leftBackMotorLib.move(0);
    robot.rightFrontMotorLib.move(0);
    robot.rightHighMotorLib.move(0);
    robot.rightBackMotorLib.move(0);
}

void set_drive_motor_speed(DriveSpeedConfig speedCon, Hardware robot)
{
    robot.leftFrontMotorLib.move(speedCon.leftFrontMotorSpeed);
    robot.leftHighMotorLib.move(speedCon.leftFrontMotorSpeed);
    robot.leftBackMotorLib.move(speedCon.leftBackMotorSpeed);
    robot.rightFrontMotorLib.move(speedCon.rightFrontMotorSpeed);
    robot.rightHighMotorLib.move(speedCon.rightFrontMotorSpeed);
    robot.rightBackMotorLib.move(speedCon.rightBackMotorSpeed);
}


void shootXTimes_lib(int shots, int power, pros::Motor left_shooter, pros::Motor right_shooter)
{
    int counter = 0;
    double curr_draw = left_shooter.get_current_draw();
    bool count_toggle = false;
    long start = pros::millis() + 1000;
    left_shooter.move(127);
    right_shooter.move(127);
    while (counter < shots){
        curr_draw = left_shooter.get_current_draw();
        if (curr_draw < 900 && count_toggle == true) {
            count_toggle = false;
            counter ++;
            // std::cout << counter << std::endl;
        }
        if (shots == 1 && pros::millis() > start) break;
        else if (curr_draw >= 900) count_toggle = true;
        pros::delay(10);
    }
    left_shooter.move(0);
    right_shooter.move(0);
    return;
}


/***********************************************************************************************************************************
 * This function is based on the defined coordinate system.
 *
 * turnType has 2 inputs, ONE_WHEEL_TURN_FORWARD, ONE_WHEEL_TURN_BACKWARD, and ON_SPOT_TURN which will call for different PID values,
 * the two wheel turn will be a separate function and means 2 alternate values for powers
 * PLEASE USE ANYWHERE FROM 0 TO 360, the angle out of this range will be normalized into this range
 * turnDirection is CLOCKWISE or COUNTER_CLOCKWISE
 *************************************************************************************************************************************/
void turnDegreesPID_lib(double targetHeadingLib, double turnType, long maxPower, int turnDirection,
    double headingKP, double headingKI, double headingKD, long timeoutMili,
    int exitConditionExpectedPasses, Hardware config)
{
    asyncFlag = 0;
    asyncBool = 1;

    double startingHeading = get_robot_heading_lib(config.inertialSensorLib);
    if (turnDirection == TURN_SMALLEST_ANGLE)
    {
        double angle_clockwise = convert_to_relative_angle_by_turn_direction_lib(
            startingHeading, targetHeadingLib, CLOCKWISE);
        double angle_counter_clockwise = convert_to_relative_angle_by_turn_direction_lib(
            startingHeading, targetHeadingLib, COUNTER_CLOCKWISE);
        if (std::fabs(angle_clockwise) > std::fabs(angle_counter_clockwise))
        {
            turnDirection = COUNTER_CLOCKWISE;
        }
        else
        {
            turnDirection = CLOCKWISE;
        }
    }
    double targetHeading = convert_to_relative_angle_by_turn_direction_lib(
        startingHeading, targetHeadingLib, turnDirection);

    long startingTime = pros::millis();
    long endTime = startingTime + timeoutMili;

    double headingProportionalCorrection = 0;
    double headingIntegralCorrection = 0;
    double headingDerivativeCorrection = 0;
    double currentHeading = startingHeading;
    double priorHeading = startingHeading;
    double currentHeadingError = 0;
    double priorHeadingError = 0;
    double headingChange = 0;
    double accumulatedHeadingError = 0;

    long substitutedTime;
    long enterTime;
    long delayTime = 10;

    double totalHeadingCorrection = 0;
    double totalDistanceCorrection = 0;

    double leftMotorFinalPower = 0;
    double rightMotorFinalPower = 0;

    long exitConditionPasses = 0; // number of times the PID caused the robot to go over the target distance

    // std::cout << "turnDegreesPID_lib  From: " << startingHeading << " To: " << targetHeading << "  Angle: " 
    //             << targetHeading - startingHeading << "  Timeout: " << timeoutMili << "   ";
    while (true)
    {
        currentHeading = get_robot_heading_lib(config.inertialSensorLib);
        currentHeadingError = targetHeading - currentHeading;
        asyncAngleError = std::fabs(currentHeadingError); //SETTING UP ASYNCHRONOUS MOVEMENTS BY ANGLE/DISTANCE
        enterTime = pros::millis();

        if (currentHeadingError == 0)
        {
            exitConditionPasses++;
        }
        else if (priorHeadingError > 0 && currentHeadingError < 0)
        { // uses error to tell how close the robot is to the target
            exitConditionPasses++;
        }
        else if (currentHeadingError > 0 && priorHeadingError < 0)
        {
            exitConditionPasses++;
        }
        //    pros::lcd::print(3, "heading = %f", currentHeading); // distance reached multiple times
        //    pros::lcd::print(4, "heading error = %f", currentHeadingError); // distance reached multiple times
        //    pros::lcd::print(5, "exit passed %d times", exitConditionPasses); // distance reached multiple times
        if (exitConditionPasses >= exitConditionExpectedPasses)
        { // this will determine the number of times you want the bot to cross the target line
          //      pros::lcd::print(6, "heading checkpoint");  // distance reached multiple times
            set_drive_motor_speed_zero(my_robot);
            pros::lcd::print(5, "STOP by exit condition");
            // std::cout << "EFxit by condition ";
            break;
        }

        else if (pros::millis() >= endTime)
        {
          //      pros::lcd::print(6, "timeout checkpoint"); // timer up
            set_drive_motor_speed_zero(my_robot);
            pros::lcd::print(5, "TURN EXIT TIMER");
            // std::cout << "Exit by timer";
            break;
        }
        // Proportional
        headingProportionalCorrection = currentHeadingError * headingKP;
        // Integral
        accumulatedHeadingError = currentHeadingError + accumulatedHeadingError;
        headingIntegralCorrection = accumulatedHeadingError * headingKI;
        // Derivative
        headingChange = (currentHeadingError - priorHeadingError)/(delayTime/1000.0);
        headingDerivativeCorrection = headingChange * headingKD;
        // all
        totalHeadingCorrection = headingProportionalCorrection + headingIntegralCorrection + headingDerivativeCorrection;
        pros::lcd::print(5, "%f", headingChange);
        priorHeading = currentHeading; // resets the heading for next loop
        priorHeadingError = currentHeadingError;

        if (totalHeadingCorrection >= maxPower)
        { // ensures the robot speed stays at the max power you set, it can exceed it if there needs to be heading correction
            totalHeadingCorrection = maxPower;
        }

        if (turnType == ONE_WHEEL_TURN_FORWARD)
        {
            if (turnDirection == COUNTER_CLOCKWISE)
            {
                leftMotorFinalPower = 0;
                rightMotorFinalPower = totalHeadingCorrection;
            }
            else if (turnDirection == CLOCKWISE)
            {
                leftMotorFinalPower = 0 - totalHeadingCorrection;
                rightMotorFinalPower = 0;
            }
            else
            {
                leftMotorFinalPower = 0;
                rightMotorFinalPower = 0;
            }
        }
        else if (turnType == ONE_WHEEL_TURN_BACKWARD)
        {
            if (turnDirection == COUNTER_CLOCKWISE)
            {
                leftMotorFinalPower = 0 - totalHeadingCorrection;
                rightMotorFinalPower = 0;
            }
            else if (turnDirection == CLOCKWISE)
            {
                leftMotorFinalPower = 0;
                rightMotorFinalPower = totalHeadingCorrection;
            }
            else
            {
                leftMotorFinalPower = 0;
                rightMotorFinalPower = 0;
            }
        }
        else if (turnType == ON_SPOT_TURN)
        {
            leftMotorFinalPower = 0 - totalHeadingCorrection;
            rightMotorFinalPower = totalHeadingCorrection;
        }

        // config.leftFrontMotorLib.move(leftMotorFinalPower);
        // config.leftBackMotorLib.move(leftMotorFinalPower);
        // config.rightFrontMotorLib.move(rightMotorFinalPower);
        // config.rightBackMotorLib.move(rightMotorFinalPower);

        config.leftFrontMotorLib.move(leftMotorFinalPower);
        config.leftHighMotorLib.move(leftMotorFinalPower);
        config.leftBackMotorLib.move(leftMotorFinalPower);
        config.rightFrontMotorLib.move(rightMotorFinalPower);
        config.rightHighMotorLib.move(rightMotorFinalPower);
        config.rightBackMotorLib.move(rightMotorFinalPower);

        // std::cout << pros::millis() - startingTime << ", " << currentHeading << std::endl;
        substitutedTime = pros::millis() - enterTime;
        pros::delay(delayTime - substitutedTime);
    }
    asyncFlag = 1;


    // odometry_update_permission = odometry_update_state;
    // std::cout << "  --Time: " << pros::millis() - startingTime << "  Degree turned:" 
    //           << currentHeading - startingHeading << std::endl << std::endl;
    //  pros::lcd::print(7, "function time = %d", (pros::millis() - startingTime));
}



/***************************************************************************************************************
 * void goStraightCmPID_lib()
 *
 * This function is based on the defined coordinate system.
 *
 * float cmDistance (any cm, preferably do not use decimals but there just in case)
 * float robotHeading (can use a global variable as the parametre that changes after every turn; should be the intended heading of a turn)
 * int robotSpeed (from 1-127 ALWAYS POSITIVE, also can be 1-254)
 * int robotDirection (1 or MOVE_FORWARD = forward, -1 MOVE_BACKWARD = backward)
 ******************************************************************************************************************/
void goStraightCmPID_lib(double cmDistance, double robotHeadingLib, int maxPower, int robotDirection, double headingKP,
    double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
    long timeoutMili, int exitConditionExpectedPasses, Hardware robot)
{
    asyncFlag = 0;
    asyncBool = 0;

    long enterTime;
    long currentTime;
    long previousTime = 0;
    long substitutedTime;
    long delayTime = 10; // standardize time per cycle of while loop (so that kD is actually rate and not arbitrary)

    int max_speed = maxPower; // /3;
    int count = 1;

    double startingEncoder = get_average_Y_encoder();
    double currentEncoderError = wheel_distance_cm_to_encoder_degrees(cmDistance, DRIVE_WHEEL_DIAMETER_INCH,
        ENCODER_TO_WHEEL_GEAR_RATIO) * robotDirection;

    double previousEncoderError = currentEncoderError;
    double targetEncoderDegrees = currentEncoderError + startingEncoder;

    double currentEncoder = get_average_Y_encoder();

    double currentHeading = get_robot_heading_lib(inertial_sensor);
    double targetHeading = convert_target_to_relative_angle_lib(currentHeading, robotHeadingLib);
    double priorHeading = currentHeading;
    double currentHeadingError = 0;
    double priorHeadingError = 0;
    double headingChange = 0;
    double accumulatedHeadingError = 0;
    double accumulatedEncoderError = 0;

    double distanceProportionalCorrection = 0;
    double distanceIntegralCorrection = 0;
    double distanceDerivativeCorrection = 0;
    double totalDistanceCorrection = 0;
    double previousDistanceCorrection = 0;
    double slew_rate = 10;
    double increment;

    double headingProportionalCorrection = 0;
    double headingIntegralCorrection = 0;
    double headingDerivativeCorrection = 0;
    double totalHeadingCorrection = 0;

    long exitConditionPasses = 0; // number of times the PID caused the robot to go over the target distance

    DriveSpeedConfig distanceSpeedConfig;
    DriveSpeedConfig headingSpeedConfig;
    DriveSpeedConfig totalSpeedConfig;

    long startingTime = pros::millis();
    long endTime = startingTime + timeoutMili; // timeout calculation

    // std::cout << "goStraightCmPID_lib: " << cmDistance << " cm." << "  Angle: " << targetHeading 
    //           << "  Timeout: " << timeoutMili << "  " << "target Encoder Degree" << targetEncoderDegrees << std::endl;

    while (true)
    {
        count++;
        // max_speed = maxPower / 3 + maxPower * (2 / 3) * count / 10;
        // max_speed = (int)truncateNumber(max_speed, maxPower);

        enterTime = pros::millis();
        currentHeading = get_robot_heading_lib(inertial_sensor);
        currentEncoder = get_average_Y_encoder();
        if(currentEncoder == INFINITY){
            pros::delay(20);
            // std::cout << "encoder=" << currentEncoder << std::endl;
            continue;
        }
            //    std::cout << "encoder=" << currentEncoder << std::endl;

        currentEncoderError = targetEncoderDegrees - currentEncoder;
        asyncDistError = std::fabs(currentEncoderError); //SETTING UP ASYNCHRONOUS MOVEMENTS BY ANGLE/DISTANCE
        if (currentEncoderError == 0)
        {
            exitConditionPasses++;
            accumulatedHeadingError = 0;
        }
        else if (previousEncoderError > 0 && currentEncoderError < 0)
        { // uses error to tell how close the robot is to the target
            exitConditionPasses++;
            accumulatedHeadingError = 0;
        }
        else if (currentEncoderError > 0 && previousEncoderError < 0)
        {
            exitConditionPasses++;
            accumulatedHeadingError = 0;
        }

        if (exitConditionPasses >= exitConditionExpectedPasses)
        { // this will determine the number of times you want the bot to cross the target line
          //        pros::lcd::print(3, "exit by pass number"); // distance reached multiple times
            set_drive_motor_speed_zero(robot);
            // std::cout << "  Exit condition";
            pros::lcd::print(5, "STOP by exit condition");
            master.print(0,5,"cond");
            break;
        }
        else if (pros::millis() >= endTime)
        {
          //        pros::lcd::print(3, "exit by timeout"); // timer up
            set_drive_motor_speed_zero(robot);
            // std::cout << "  Timeout";
            pros::lcd::print(5, "STOP by timer");
            break;
        }
        // HEADING CORRECTION//
        currentHeadingError = targetHeading - currentHeading; // finds the diff between current and target heading
        headingProportionalCorrection = currentHeadingError * headingKP;

        accumulatedHeadingError = currentHeadingError + accumulatedHeadingError;
        headingIntegralCorrection = accumulatedHeadingError / cmDistance * headingKI;
        // Derivative
        headingChange = (currentHeadingError - priorHeadingError)/(delayTime/1000.0);
        headingDerivativeCorrection = headingChange * headingKD;
        // all
        totalHeadingCorrection = headingProportionalCorrection + headingIntegralCorrection + headingDerivativeCorrection;
        totalHeadingCorrection = truncateNumber(totalHeadingCorrection, max_speed);
        priorHeading = currentHeading; // resets the heading for next loop
        priorHeadingError = currentHeadingError;

        // DISTANCE CORRECTION//
        // kP//
        distanceProportionalCorrection = currentEncoderError * distanceKP; // simple proportional calculation
        // kI//
        accumulatedEncoderError = accumulatedEncoderError + currentEncoderError;
        distanceIntegralCorrection = accumulatedEncoderError * distanceKI;
        // kD//
        distanceDerivativeCorrection = (currentEncoderError - previousEncoderError)/(delayTime/1000.0) * distanceKD;                             // error difference in 2 measurements * the kD.
        totalDistanceCorrection = distanceProportionalCorrection + distanceIntegralCorrection + distanceDerivativeCorrection; // sum of the 2 corrections
        totalDistanceCorrection = truncateNumber(totalDistanceCorrection, max_speed);

        increment = totalDistanceCorrection - previousDistanceCorrection;
        if (std::fabs(increment) > slew_rate) totalDistanceCorrection = previousDistanceCorrection + slew_rate*get_sign(increment); //SLEW RATE

        // if (previousDistanceCorrection - totalDistanceCorrection > slew_rate && robotDirection == MOVE_FORWARD)
        // {
        //     totalDistanceCorrection = previousDistanceCorrection - slew_rate; //ADDS A SLEW FOR THE CHANGE IN DISTANCE CORRECTION SO IT DOESNT BUCK.
        // }
        // else if (totalDistanceCorrection - previousDistanceCorrection > slew_rate && robotDirection == MOVE_BACKWARD)
        // {
        //     totalDistanceCorrection = previousDistanceCorrection + slew_rate; //ADDS A SLEW FOR THE CHANGE IN DISTANCE CORRECTION SO IT DOESNT BUCK.
        // }
        // std::cout << "totDist: " << totalDistanceCorrection << "curError: " << currentEncoderError << std::endl;
        // std::cout << "acc: " << accumulatedEncoderError/cmDistance << std::endl;
        //        pros::lcd::print(2, "s=%.2f, c=%.2f, tar=%.2f", totalDistanceCorrection, currentEncoder, targetEncoderDegrees);

        // lcd::print(1, "target: %f", totalDistanceCorrection);

        distanceSpeedConfig = assignDriveSpeed(totalDistanceCorrection, totalDistanceCorrection,
            totalDistanceCorrection, totalDistanceCorrection);

        headingSpeedConfig = assignDriveSpeed(0 - totalHeadingCorrection, totalHeadingCorrection,
            0 - totalHeadingCorrection, totalHeadingCorrection);

        totalSpeedConfig = proportional_projection_two_speed_config(distanceSpeedConfig,
            headingSpeedConfig, max_speed);
        set_drive_motor_speed(totalSpeedConfig, robot);

        //        pros::lcd::print(7, "torque: %f", (left_mid_motor.get_torque() + right_mid_motor.get_torque())/2);

        previousEncoderError = currentEncoderError;
        previousTime = currentTime;
        previousDistanceCorrection = totalDistanceCorrection;

        // std::cout << pros::millis() - startingTime << ", " << currentEncoderError << std::endl;
        substitutedTime = pros::millis() - enterTime;
        pros::delay(delayTime - substitutedTime); // the targeted delay time needs to be consistent every loop by finding how long the execution within the loop took and then subtracting that from the preferred delay time
    }
    asyncFlag = 1;
    // std::cout << " --Time:" << pros::millis() - startingTime << "  Move distance:" 
    //           << encoder_degrees_to_cm(currentEncoder - startingEncoder, DRIVE_WHEEL_DIAMETER_INCH, 
    //              ENCODER_TO_WHEEL_GEAR_RATIO ) << std::endl << std::endl;
}

void goStraightCmPID_lib(Point target_position, int maxPower, int robotDirection, double headingKP,
    double headingKI, double headingKD, double distanceKP, double distanceKI, double distanceKD,
    long timeoutMili, int exitConditionExpectedPasses, Hardware robot)
{
    Point current_p = sys_coordinates.getCoordinate();
    double target_angle = current_p.get_heading_to_point_degree(target_position);
    double distance = current_p.get_length(target_position);
    // std::cout << current_p.to_string(6) << " to " << target_position.to_string(6) << "  ";
    if(robotDirection == MOVE_BACKWARD){
        target_angle = get_normalized_angle_degree(target_angle - 180);
    }
    goStraightCmPID_lib(distance, target_angle, maxPower, robotDirection, headingKP,
                        headingKI, headingKD, distanceKP, distanceKI, distanceKD,
                        timeoutMili, exitConditionExpectedPasses, robot);
}

/**
 * This function is used by the function run_background_action(std::string action) in which a task is 
 * created to run goStraightCmPID_lib() in background.
 * The function `goStraightCmPID_lib_fn` is a C++ function that takes in various parameters and
 * executes the `goStraightCmPID_lib` function in the background.
 * 
 * @param param The `param` parameter is a void pointer that is used to pass a string containing the
 * command and its parameters to the function.
 */
void goStraightCmPID_lib_fn(void * param){
    double cmDistance;
    double robotHeadingLib; 
    int maxPower;
    int robotDirection; 
    double headingKP; 
    double headingKI;
    double headingKD;
    double distanceKP;
    double distanceKI; 
    double distanceKD;
    long timeoutMili;
    int exitConditionExpectedPasses;

    char* cmd;
    char* token;
    cmd = static_cast<char*> (param);

    token = strtok(cmd, ","); //get first token which is targetHeadingLib
    cmDistance = atof(token);

    token = strtok(NULL, ","); //get second token which is turnType
    robotHeadingLib = atof(token); 

    token = strtok(NULL, ","); //get second token which is turnType
    maxPower = atoi(token); 

    token = strtok(NULL, ","); //get second token which is turnType
    robotDirection = convert_defined_string_to_value(token);
    
    token = strtok(NULL, ","); 
    headingKP = atof(token); 

    token = strtok(NULL, ","); 
    headingKI = atof(token); 

    token = strtok(NULL, ","); 
    headingKD = atof(token); 

    token = strtok(NULL, ","); 
    distanceKP = atof(token); 

    token = strtok(NULL, ","); 
    distanceKI = atof(token); 

    token = strtok(NULL, ","); 
    distanceKD = atof(token); 

    token = strtok(NULL, ","); 
    timeoutMili = atol(token);

    token = strtok(NULL, ","); 
    exitConditionExpectedPasses = atoi(token);

    // std::cout << "Background action goStraightCmPID_lib(" << cmDistance << ", " << robotHeadingLib << ", " << maxPower 
    //           << ", " << robotDirection << ", " << headingKP << ", " << headingKI << ", " << headingKD 
    //           << ", " << distanceKP << ", " << distanceKI << ", " << distanceKD 
    //           << ", " << timeoutMili << ", " << exitConditionExpectedPasses << ", my_robot)" << std::endl; 

    while(background_action_finished == false){
        pros::delay(10);
    }
    background_action_finished = false;
    goStraightCmPID_lib(cmDistance, robotHeadingLib, maxPower, robotDirection, 
                        headingKP, headingKI, headingKD, distanceKP, distanceKI, distanceKD, 
                        timeoutMili,  exitConditionExpectedPasses, my_robot);
    background_action_finished = true;
}


/**
 * This function is used by the function run_background_action(std::string action) in which a task is 
 * created to run turnDegreesPID_lib() in background.
 * The function `turnDegreesPID_lib_fn` takes in a string parameter and parses it to extract various
 * values, then calls the `turnDegreesPID_lib` function with those values.
 * 
 * @param param The `param` parameter is a void pointer that is used to pass a command string to the
 * `turnDegreesPID_lib_fn` function. The command string contains comma-separated values that represent
 * the various parameters required for the function.
 */
void turnDegreesPID_lib_fn(void * param){
    double targetHeadingLib;
    double turnType;
    long maxPower; 
    int turnDirection;
    double headingKP;
    double headingKI;
    double headingKD;
    long timeoutMili;
    int exitConditionExpectedPasses;

    char* cmd;
    char* token;
    cmd = static_cast<char*> (param);

    token = strtok(cmd, ","); //get first token which is targetHeadingLib
    targetHeadingLib = atof(token);

    token = strtok(NULL, ","); //get second token which is turnType
    turnType = convert_defined_string_to_value(token);
    
    token = strtok(NULL, ","); 
    maxPower = atol(token); 
    
    token = strtok(NULL, ","); 
    turnDirection = convert_defined_string_to_value(token);

    token = strtok(NULL, ","); 
    headingKP = atof(token);

    token = strtok(NULL, ","); 
    headingKI = atof(token);

    token = strtok(NULL, ","); 
    headingKD = atof(token);

    token = strtok(NULL, ",");
    timeoutMili = atol(token);

    token = strtok(NULL, ","); 
    exitConditionExpectedPasses = atoi(token);

    // std::cout << "Background action turnDegreesPID_lib(" << targetHeadingLib << ", " << turnType << ", " << maxPower; 
    // std::cout << ", " << turnDirection << ", " << headingKP << ", " << headingKI;
    // std::cout << ", " << headingKD << ", " << timeoutMili << ", " << exitConditionExpectedPasses 
    //           << ", my_robot)" << std::endl; 
    while(background_action_finished == false){
        pros::delay(10);
    }
    background_action_finished = false;
    turnDegreesPID_lib(targetHeadingLib, turnType, maxPower, turnDirection,
                       headingKP, headingKI, headingKD, timeoutMili,
                       exitConditionExpectedPasses, my_robot);
    background_action_finished = true;
}

void run_background_action(std::string action){
    char* cmd;
    char* parameters;
    char buf[action.size() + 1];
    action.copy(cmd_buffer, action.size() + 1);
    cmd_buffer[action.size()] = '\0';

    cmd = strtok(cmd_buffer, "("); 
    cmd = remove_space(cmd);

    if(strcmp(cmd, "turnDegreesPID_lib") == 0){
       parameters = strtok(NULL, ")"); //get rest of parameters
       parameters = remove_space(parameters);
	   pros::Task act(turnDegreesPID_lib_fn, (void*)parameters, TASK_PRIORITY_DEFAULT, 
                      TASK_STACK_DEPTH_DEFAULT, "trun");
    } else if(strcmp(cmd, "goStraightCmPID_lib") == 0){
       parameters = strtok(NULL, ")"); //get rest of parameters 
       parameters = remove_space(parameters);
	   pros::Task act(goStraightCmPID_lib_fn, (void*)parameters, TASK_PRIORITY_DEFAULT, 
                      TASK_STACK_DEPTH_DEFAULT, "go straight");
    } else {
        //does nothing
    }
}

void test_task(){
    std::string cmd = "turnDegreesPID_lib(0, ON_SPOT_TURN, 127, CLOCKWISE, 4, 0, 0.3, 1000, 1, my_robot)";
    run_background_action(cmd);

    cmd = "goStraightCmPID_lib(45, 215, 127, MOVE_FORWARD, 5, 0, 0.1, 1, 0, 0.10, 1200, 1, my_robot)"; 
    run_background_action(cmd);

    while(true){
        pros::delay(100);
    }
}


/******************************************************************************************************
moveToPoint Function Explanations:
targetP: target point, use {x,y}
direction: MOVE_FORWARD (1) or MOVE_BACKWARD (-1)
maxSpeed: (127 -> -127), 
exitSpeed: moveToPoints are chained, exitSpeed should be inversely proportional to how sharp the turn will be
exitRadius: accepted error to terminate function
exitMillis: funciton timeout
headingPID: use as {kP, kI, kD}, moveToPoint is only a PD controller, kI is ignored
distancePID: use as {kP, kI, kD}, moveToPoint is only a PD controller, kI is ignored
distanceScaleFactor: moveToPoint adjusts the weights of the distance and heading corrections according to the distance away from the target
                     and the heading error from the target
                     PRIORITY_SHARP (1): prioritizes heading, distance to 0
                     PRIORITY_GRADUAL (2): no correction curve
                     PRIORITY_SMOOTH (3): same algorithm as sharp just with smoother gains (robot will still travel when 90 degrees off target)
robot: specified motors and sensors
******************************************************************************************************/

void moveToPoint(Point targetP, int direction, double maxSpeed, double exitSpeed, double exitRadius, long exitMillis, 
                 PIDGains headingPID, PIDGains distancePID, int distanceScaleFactor, Hardware robot){

    asyncFlag = 0;
    asyncBool = 0;

    double enter_time = pros::millis();

    Point currentP = sys_coordinates.getCoordinate();
    double iniEncoder = get_average_Y_encoder(); // setting a line crossing exit condition
    double dist_error = currentP.get_length(targetP);
    double pre_dist_error = dist_error;
    double dist_error_derivative = 0;
    double cur_heading = get_robot_heading_lib(inertial_sensor);
    double target_heading;
    if(direction == MOVE_FORWARD) target_heading = convert_target_to_relative_angle_lib(cur_heading, currentP.get_heading_to_point_degree(targetP));
    else target_heading = convert_target_to_relative_angle_lib(cur_heading, targetP.get_heading_to_point_degree(currentP));
    double heading_error = target_heading - cur_heading;
    double pre_heading_error = heading_error;
    double heading_error_derivative = 0;
    double deadzone_cm = exitRadius * 0.8;
    double max_travel = dist_error + 3; // if the robot travels further than the target, cancel the movement (even if it is off target)

    double heading_correction, distance_correction;
    double heading_correction_deadzone = std::atan2(dist_error,exitRadius); //if absolute value of error is smaller than this, do not use heading correction
    double distance_correction_scale = heading_error/180.0;

    DriveSpeedConfig distanceSpeedConfig;
    DriveSpeedConfig headingSpeedConfig;
    DriveSpeedConfig totalSpeedConfig;

    double dt = 10;
    int printcount = 1;

    while (true){
        //distance calculations
        currentP = sys_coordinates.getCoordinate();
        dist_error = currentP.get_length(targetP);
        asyncDistError = std::fabs(dist_error); //SETTING UP ASYNCHRONOUS MOVEMENTS BY ANGLE/DISTANCE
        dist_error_derivative = (dist_error - pre_dist_error)/(dt/1000);
        pre_dist_error = dist_error;

        //heading calculations
        cur_heading = get_robot_heading_lib(inertial_sensor);
        if (direction == MOVE_FORWARD) target_heading = convert_target_to_relative_angle_lib(cur_heading, currentP.get_heading_to_point_degree(targetP)); // forward get line segment from cur->target
        else if (direction == MOVE_BACKWARD) target_heading = convert_target_to_relative_angle_lib(cur_heading, targetP.get_heading_to_point_degree(currentP)); // backward get line segment from target->cur
        heading_error = target_heading - cur_heading;
        heading_error_derivative = (heading_error - pre_heading_error)/(dt/1000);
        pre_heading_error = heading_error;

        //PD calculations
        distance_correction = truncateNumber(PD_calculator(dist_error, dist_error_derivative, distancePID) + exitSpeed, maxSpeed);
        heading_correction = truncateNumber(PD_calculator(heading_error, heading_error_derivative, headingPID), maxSpeed);

        //Other conditions
        // heading_correction_deadzone = std::atan2(dist_error,exitRadius);   // deadzone as robot approaches point
        heading_correction_deadzone = M_PI_2 - std::atan2(dist_error,deadzone_cm); 
        if (std::fabs(heading_error) < std::fabs(heading_correction_deadzone)) heading_correction = 0;      // setting headingCorr to 0 if within deadzone     // distance_correction_scale = std::fabs(1 - std::fabs(heading_error/180.0));
        // if (distanceScaleFactor == PRIORITY_SHARP) distance_correction_scale = std::cos(degrees_to_radians(heading_error)); // distance corr is highest when heading is correct, lowest from 90 degrees or worse.
        // else if (distanceScaleFactor == PRIORITY_GRADUAL) distance_correction_scale = 1;
        // else if (distanceScaleFactor == PRIORITY_SMOOTH) distance_correction_scale = 0.5 + std::cos(degrees_to_radians(heading_error)) / 2.0; //
        distance_correction_scale = 1 - std::fabs(degrees_to_radians(heading_error)/1); // distance corr is highest when heading is correct, lowest from 90 degrees or worse.
        if (distance_correction_scale < 0) distance_correction_scale = 0; // ensure no negative distance corr
        else if (distance_correction_scale > 1) distance_correction_scale = 1; // ensure no negative distance corr
        distance_correction = direction * distance_correction * distance_correction_scale; // ADD DIFFERENT SCALE FACTORS  // DIRECTION IS CHANGED HERE

        //Set motor speeds
        distanceSpeedConfig = assignDriveSpeed(distance_correction, distance_correction, distance_correction, distance_correction);

        headingSpeedConfig = assignDriveSpeed(0 - heading_correction, heading_correction, 0 - heading_correction, heading_correction);

        totalSpeedConfig = proportional_projection_two_speed_config(distanceSpeedConfig, headingSpeedConfig, maxSpeed);
        set_drive_motor_speed(totalSpeedConfig, robot);


        //exit conditions:
        if (pros::millis() >= enter_time + exitMillis) {
            // std::cout<< "exit time" << std::endl;
            break;
        }
        if (dist_error <= exitRadius) {
            // std::cout<< "exit condition" << std::endl;
            break;
        }
        // if (std::fabs(encoder_degrees_to_cm(get_average_Y_encoder() - iniEncoder, ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO)) > max_travel){
        //     std::cout << "exit distance" << std::endl;
        //     break;
        // }

        // printcount ++;
        // if (printcount % 5 == 0) std::cout << "d_corr: " << distance_correction << " scale: " << distance_correction_scale << " d_err: " 
        //                                    << dist_error << " d_vel: " << dist_error_derivative <<" h_corr: " << heading_correction << 
        //                                    " h_err: " << heading_error << " h_vel: " << heading_error_derivative << " deadzone: " << 
        //                                    heading_correction_deadzone << " : " <<
        //                                    std::endl;
        pros::delay(dt);
    }
    asyncFlag = 1;  
}