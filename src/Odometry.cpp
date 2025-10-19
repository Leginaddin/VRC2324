#include "main.h"
#include "Configuration.hpp"
#include "Odometry.hpp"
#include <cmath>
#include <iostream>

/*******************************************************************************************
* The following variables are used by the function distance_sensor_update()
*******************************************************************************************/
long sys_start_time = pros::millis();
double field_width = FIELD_WIDTH; //measured value for our fields
Point P_0_0 = { 0, 0 };
Point P_1_0 = { field_width, 0 };
Point P_1_1 = { field_width, field_width };  // 12 feet == 365.76 cm
Point P_0_1 = { 0, field_width };
Directed_Line_Segment L_0 = { P_0_0, P_1_0 };  //boundary on x axis
Directed_Line_Segment L_1 = { P_1_0, P_1_1 };  //far boundary parallel to y axis
Directed_Line_Segment L_2 = { P_1_1, P_0_1 };  //far boundary parallel to x axis
Directed_Line_Segment L_3 = { P_0_1, P_0_0 };  //boundary on y axis

//double back_front_sensor_distance = 35.0;               
double front_sensor_to_center_cm = 0; //back_front_sensor_distance / 2;
double back_sensor_to_center_cm = 10.0;
double right_sensor_to_center_cm = 6.0 ;                  
double left_sensor_to_center_cm = 6.0;                  

double PI_15_degree = M_PI / 12.0;
double max_distance_cm = 300;
double confident_threshold = 9;  //
double error_threshold = 20;  // the minimum size in cm of an object which blocks the distance sensor to the boundry 

/*******************************************************************************************
* when the distance sensor angle < 15 && > -15 perpandicular to the wall, the confidence is 63
* so robot will update coordinates when heading A is in the following ranges:
*  1. "345 <= A || A <= 15",
*  2. "75 <= A <= 105",
*  3. "165 <= A || A <= 195",
*  4. "255 <= A <= 285",
*******************************************************************************************/
void distance_sensor_update()
{
    Point p_start = sys_coordinates.getCoordinate();
    Point p_end;
    double cur_robot_heading_radian = get_robot_heading_radians_lib(inertial_sensor);
    //double cur_robot_heading_degree = get_robot_heading_lib(hardwareParameter);
    double cur_robot_heading_degree = radianToDegree(cur_robot_heading_radian);
    //pros::lcd::print(3, "radian= %.1f, degree = %.1f", cur_robot_heading_radian, cur_robot_heading_degree);
    double cur_normalized_heading_radian = get_normalized_angle_radian(cur_robot_heading_radian);
    double cur_normalized_heading_degree = get_normalized_angle_degree(cur_robot_heading_degree);
    if (cur_normalized_heading_radian == (M_PI / 2) || cur_normalized_heading_radian == (M_PI * 3 / 2))
    {
        cur_normalized_heading_radian = cur_normalized_heading_radian - 0.00001;
    } //avoid tan(90) return INFINITY      

    Point cur_position;
    Point back_intersect_p = { 9999, 9999 };
    Point front_intersect_p = { 9999, 9999 };
    Point right_intersect_p = { 9999, 9999 };
    Point left_intersect_p = { 9999, 9999 };
    Line back_line;
    Line front_line;
    Line right_line;
    Line left_line;

    double projection_length_x;
    double projection_length_y;
    bool angle_process_condition = false;

    double front_dis_cm;
    double front_confidence;
    Odometry_Distance_Update front_update;
    double back_dis_cm;
    double back_confidence;
    Odometry_Distance_Update back_update;

    double right_dis_cm;
    double right_confidence;
    double left_dis_cm;
    double left_confidence;
    
    double tmp_angle_radian;
    if (cur_normalized_heading_degree <= 15 || cur_normalized_heading_degree >= 345)
    {
        angle_process_condition = true;
    }
    else if (cur_normalized_heading_degree >= 75 && cur_normalized_heading_degree <= 105)
    {
        angle_process_condition = true;
    }
    else if (cur_normalized_heading_degree >= 165 && cur_normalized_heading_degree <= 195)
    {
        angle_process_condition = true;
    }
    else if (cur_normalized_heading_degree >= 255 && cur_normalized_heading_degree <= 285)
    {
        angle_process_condition = true;
    }

    if (angle_process_condition == false)
    {
        return;
    }
    cur_position = sys_coordinates.getCoordinate();


    if(right_distance_detect_permission == DISTANCE_SENSOR_DETECT_ON){
        right_dis_cm = right_distance_sensor.get();
        right_dis_cm = right_dis_cm / 10.0;
        if(std::abs(right_dis_cm) > field_width){   //distance sensor reading err
            right_confidence = 0;
            // std::cout<< "R_distance_sensor reading err:" << right_dis_cm << std::endl; 
        } else {
            right_confidence = right_distance_sensor.get_confidence();
        }
    } else {
        right_confidence = 0;
    }
    if (right_confidence > confident_threshold) {  //maximum is 63, the higher the better
        if (cur_normalized_heading_degree <= 15 ||
            cur_normalized_heading_degree >= 345)
        { // right vision towards x axis
            right_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };  //heading + 270
            right_intersect_p = right_line.get_intersection(L_0.get_line_segment().get_line());
            if (L_0.is_point_inside_segment(right_intersect_p) == true)
            {
                projection_length_y = (right_dis_cm + right_sensor_to_center_cm) *
                    std::abs(std::sin(cur_normalized_heading_radian + M_PI * 1.5));
                if (std::abs(projection_length_y - cur_position.y) < error_threshold)
                {
                    if (std::abs(projection_length_y - cur_position.y) > 1.0)
                    {
                        // std::cout<< "Right_sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, projection_length_y);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 75 &&
            cur_normalized_heading_degree <= 105)
        {   //right vision towards far border parallel to y axis
            right_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };
            right_intersect_p = right_line.get_intersection(L_1.get_line_segment().get_line());
            if (L_1.is_point_inside_segment(right_intersect_p) == true)
            {
                projection_length_x = (right_dis_cm + right_sensor_to_center_cm) *
                    std::abs(std::cos(cur_normalized_heading_radian + M_PI * 1.5));
                projection_length_x = field_width - std::abs(projection_length_x);
                if (std::abs(projection_length_x - cur_position.x) < error_threshold)
                {
                    if (std::abs(projection_length_x - cur_position.x) > 1.0)
                    {
                        // std::cout<< "Right-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, projection_length_x);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 165 &&
            cur_normalized_heading_degree <= 195)
        { //right vision towards far boundary parallel to x axis
            right_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };
            right_intersect_p = right_line.get_intersection(L_2.get_line_segment().get_line());
            if (L_2.is_point_inside_segment(right_intersect_p) == true)
            {
                projection_length_y = (right_dis_cm + right_sensor_to_center_cm) *
                    std::abs(std::sin(cur_normalized_heading_radian + M_PI * 1.5));
                projection_length_y = field_width - std::abs(projection_length_y);
                if (std::abs(projection_length_y - cur_position.y) < error_threshold)
                {
                    if (std::abs(projection_length_y - cur_position.y) > 1.0)
                    {
                        // std::cout<< "Right-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, projection_length_y);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 255 &&
            cur_normalized_heading_degree <= 285)
        { //right vision towards y axis
            right_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };  //M_2_PI has wrong value
            right_intersect_p = right_line.get_intersection(L_3.get_line_segment().get_line());
            if (L_3.is_point_inside_segment(right_intersect_p) == true)
            {
                projection_length_x = (right_dis_cm + right_sensor_to_center_cm) *
                    std::abs(std::cos(cur_normalized_heading_radian + M_PI * 1.5)); //error 1  sin
                if (std::abs(projection_length_x - cur_position.x) < error_threshold)
                {
                    if (std::abs(projection_length_x - cur_position.x) > 1.0)
                    {
                        // std::cout<< "Right-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, projection_length_x);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    }
                }
            }
        }
    }


    if(left_distance_detect_permission == DISTANCE_SENSOR_DETECT_ON){
        left_dis_cm = left_distance_sensor.get();
        left_dis_cm = left_dis_cm / 10.0;
        if(std::abs(left_dis_cm) > field_width){   //distance sensor reading err
            left_confidence = 0;
            // std::cout<< "L_distance_sensor reading err:" << left_dis_cm << std::endl; 
        } else {
            left_confidence = left_distance_sensor.get_confidence();
        }
    } else {
        left_confidence = 0;
    }
    if (left_confidence > confident_threshold){  //maximum is 63, the higher the better
        if (cur_normalized_heading_degree <= 15 ||
            cur_normalized_heading_degree >= 345)
        { // left vision towards far border parallel to x axis
            left_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };  //heading + 270
            left_intersect_p = left_line.get_intersection(L_2.get_line_segment().get_line());
            if (L_2.is_point_inside_segment(left_intersect_p) == true)
            {
                projection_length_y = (left_dis_cm + left_sensor_to_center_cm) *
                    std::abs(std::sin(cur_normalized_heading_radian + M_PI * 1.5));
                projection_length_y = field_width - std::abs(projection_length_y);
                if (std::abs(projection_length_y - cur_position.y) < error_threshold)
                {
                    if (std::abs(projection_length_y - cur_position.y) > 1.0)
                    {
                        // std::cout<< "Left_sensor 0:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, projection_length_y);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    } else {
                        //// std::cout<< "L0"; 
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 75 &&
            cur_normalized_heading_degree <= 105)
        {   //left vision towards y axis
            left_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };
            left_intersect_p = left_line.get_intersection(L_3.get_line_segment().get_line());
            if (L_3.is_point_inside_segment(left_intersect_p) == true)
            {
                projection_length_x = (left_dis_cm + left_sensor_to_center_cm) *
                    std::abs(std::cos(cur_normalized_heading_radian + M_PI * 1.5));
                if (std::abs(projection_length_x - cur_position.x) < error_threshold)
                {
                    if (std::abs(projection_length_x - cur_position.x) > 1.0)
                    {
                        // std::cout<< "Left-sensor 90:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, projection_length_x);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    } else {
                        //// std::cout<< "L90"; 
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 165 &&
            cur_normalized_heading_degree <= 195)
        { //left vision towards x axis
            left_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };
            left_intersect_p = left_line.get_intersection(L_0.get_line_segment().get_line());
            if (L_0.is_point_inside_segment(left_intersect_p) == true)
            {
                projection_length_y = (left_dis_cm + left_sensor_to_center_cm) *
                    std::abs(std::sin(cur_normalized_heading_radian + M_PI * 1.5));
                if (std::abs(projection_length_y - cur_position.y) < error_threshold)
                {
                    if (std::abs(projection_length_y - cur_position.y) > 1.0)
                    {
                        // std::cout<< "Left-sensor 180:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, projection_length_y);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    } else {
                        //// std::cout<< "L180"; 
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 255 &&
            cur_normalized_heading_degree <= 285)
        { //left vision towards far border parallel to y axis
            left_line = { cur_position, std::tan(cur_normalized_heading_radian + M_PI * 1.5) };  //M_2_PI has wrong value
            left_intersect_p = left_line.get_intersection(L_1.get_line_segment().get_line());
            if (L_1.is_point_inside_segment(left_intersect_p) == true)
            {
                projection_length_x = (left_dis_cm + left_sensor_to_center_cm) *
                    std::abs(std::cos(cur_normalized_heading_radian + M_PI * 1.5)); //error 1  sin
                projection_length_x = field_width - std::abs(projection_length_x);
                if (std::abs(projection_length_x - cur_position.x) < error_threshold)
                {
                    if (std::abs(projection_length_x - cur_position.x) > 1.0)
                    {
                        // std::cout<< "Left-sensor 270:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                        sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, projection_length_x);
                        // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
                    } else {
                        //// std::cout<< "L270"; 
                    }
                }
            }
        }
    }




    // front_dis_cm = front_distance_sensor.get();
    // front_dis_cm = front_dis_cm / 10.0;
    // front_confidence = front_distance_sensor.get_confidence();
    front_update = { false, COORDINATE_UPDATE_X, UPDATE_TO_AXIS, 0, 0, 0 };

    // if (front_confidence > confident_threshold &&
    //     front_distance_detect_permission == FRONT_DISTANCE_SENSOR_DETECT_ON)
    // {  //maximum is 63, the higher the better
    //     if (cur_normalized_heading_degree >= 165 &&
    //         cur_normalized_heading_degree <= 195)
    //     { // front distance sensor towards y axis
    //         front_line = { cur_position, std::tan(cur_normalized_heading_radian) };
    //         front_intersect_p = front_line.get_intersection(L_3.get_line_segment().get_line());
    //         if (L_3.is_point_inside_segment(front_intersect_p) == true)
    //         {
    //             projection_length_x = (front_dis_cm + front_sensor_to_center_cm) *
    //                 std::abs(std::cos(cur_normalized_heading_radian));
    //             if (std::abs(projection_length_x - cur_position.x) < error_threshold)
    //             {
    //                 if (std::abs(projection_length_x - cur_position.x) > 1.0)
    //                 {
    //                     front_update = { true, COORDINATE_UPDATE_X, UPDATE_TO_AXIS, front_confidence, projection_length_x, -1 };
    //                 }
    //             }
    //         }
    //     }
    //     else if (cur_normalized_heading_degree >= 255 &&
    //         cur_normalized_heading_degree <= 285)
    //     {   //front distance sensor towards x axis
    //         front_line = { cur_position, std::tan(cur_normalized_heading_radian) };
    //         front_intersect_p = front_line.get_intersection(L_0.get_line_segment().get_line());
    //         if (L_0.is_point_inside_segment(front_intersect_p) == true)
    //         {
    //             projection_length_y = (front_dis_cm + front_sensor_to_center_cm) *
    //                 std::abs(std::sin(cur_normalized_heading_radian));
    //             if (std::abs(projection_length_y - cur_position.y) < error_threshold)
    //             {
    //                 if (std::abs(projection_length_y - cur_position.y) > 1.0)
    //                 {
    //                     front_update = { true, COORDINATE_UPDATE_Y, UPDATE_TO_AXIS, front_confidence, -1, projection_length_y };
    //                 }
    //             }
    //         }
    //     }
    //     else if (cur_normalized_heading_degree <= 15 ||
    //         cur_normalized_heading_degree >= 345)
    //     { //front distance sensor towards far boundary parallel to y axis
    //         front_line = { cur_position, std::tan(cur_normalized_heading_radian) };
    //         front_intersect_p = front_line.get_intersection(L_1.get_line_segment().get_line());
    //         if (L_1.is_point_inside_segment(front_intersect_p) == true)
    //         {
    //             projection_length_x = (front_dis_cm + front_sensor_to_center_cm) * std::abs(std::cos(cur_normalized_heading_radian));
    //             projection_length_x = field_width - projection_length_x;
    //             if (std::abs(projection_length_x - cur_position.x) < error_threshold)
    //             {
    //                 if (std::abs(projection_length_x - cur_position.x) > 1.0)
    //                 {
    //                     front_update = { true, COORDINATE_UPDATE_X, UPDATE_TO_FAR_BORDER, front_confidence, projection_length_x, -1 };
    //                 }
    //             }
    //         }
    //     }
    //     else if (cur_normalized_heading_degree >= 75 && cur_normalized_heading_degree <= 105)
    //     {
    // //front distance sensor towards far boundary parallel to x axis
    //         front_line = { cur_position, std::tan(cur_normalized_heading_radian) };
    //         front_intersect_p = front_line.get_intersection(L_2.get_line_segment().get_line());
    //         if (L_2.is_point_inside_segment(front_intersect_p) == true)
    //         {
    //             projection_length_y = (front_dis_cm + front_sensor_to_center_cm) * std::abs(std::sin(cur_normalized_heading_radian));
    //             projection_length_y = field_width - projection_length_y;
    //             if (std::abs(projection_length_y - cur_position.y) < error_threshold)
    //             {
    //                 if (std::abs(projection_length_y - cur_position.y) > 1.0)
    //                 {
    //                     front_update = { true, COORDINATE_UPDATE_Y, UPDATE_TO_FAR_BORDER, front_confidence, -1, projection_length_y };
    //                 }
    //             }
    //         }
    //     }
    // } //end of front distance sensor calculation

    if(back_distance_detect_permission == DISTANCE_SENSOR_DETECT_ON){
        back_dis_cm = back_distance_sensor.get();
        back_dis_cm = back_dis_cm / 10.0;
        if(std::abs(back_dis_cm) > field_width){   //distance sensor reading err
            back_confidence = 0;
            // std::cout<< "Back_distance_sensor reading err:" << back_dis_cm << std::endl; 
        } else {
            back_confidence = back_distance_sensor.get_confidence();
        }
    } else {
        back_confidence = 0;
    }

    back_update = { false, COORDINATE_UPDATE_X, UPDATE_TO_AXIS, 0, 0, 0 };
    if (back_confidence > confident_threshold){  //maximum is 63, the higher the better
        if (cur_normalized_heading_degree <= 15 ||
            cur_normalized_heading_degree >= 345)
        { // back vision towards y axis
            back_line = { cur_position, std::tan(cur_normalized_heading_radian) };
            back_intersect_p = back_line.get_intersection(L_3.get_line_segment().get_line());
            if (L_3.is_point_inside_segment(back_intersect_p) == true)
            {
                projection_length_x = (back_dis_cm + back_sensor_to_center_cm) *
                    std::abs(std::cos(cur_normalized_heading_radian));
                if (std::abs(projection_length_x - cur_position.x) < error_threshold)
                {
                    if (std::abs(projection_length_x - cur_position.x) > 1.0)
                    {
                        back_update = { true, COORDINATE_UPDATE_X, UPDATE_TO_AXIS, back_confidence, projection_length_x, -1 };
                        // sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE , projection_length_x);
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 75 &&
            cur_normalized_heading_degree <= 105)
        {   //back vision towards x axis
        back_line = { cur_position, std::tan(cur_normalized_heading_radian) };
            back_intersect_p = back_line.get_intersection(L_0.get_line_segment().get_line());
            if (L_0.is_point_inside_segment(back_intersect_p) == true)
            {
                projection_length_y = (back_dis_cm + back_sensor_to_center_cm) *
                    std::abs(std::sin(cur_normalized_heading_radian));
                if (std::abs(projection_length_y - cur_position.y) < error_threshold)
                {
                    if (std::abs(projection_length_y - cur_position.y) > 1.0)
                    {
                        back_update = { true, COORDINATE_UPDATE_Y, UPDATE_TO_AXIS, back_confidence, -1, projection_length_y };
                        // sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE , projection_length_y);
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 165 &&
            cur_normalized_heading_degree <= 195)
        { //back vision towards far boundary parallel to y axis
            back_line = { cur_position, std::tan(cur_normalized_heading_radian) };
            back_intersect_p = back_line.get_intersection(L_1.get_line_segment().get_line());
            if (L_1.is_point_inside_segment(back_intersect_p) == true)
            {
                projection_length_x = (back_dis_cm + back_sensor_to_center_cm) * std::abs(std::cos(cur_normalized_heading_radian));
                projection_length_x = field_width - projection_length_x;
                if (std::abs(projection_length_x - cur_position.x) < error_threshold)
                {
                    if (std::abs(projection_length_x - cur_position.x) > 1.0)
                    {
                        back_update = { true, COORDINATE_UPDATE_X, UPDATE_TO_FAR_BORDER, back_confidence, projection_length_x, -1 };
                        // sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE , projection_length_x);
                    }
                }
            }
        }
        else if (cur_normalized_heading_degree >= 255 &&
            cur_normalized_heading_degree <= 285)
        { //back vision towards far boundary parallel to x axis
            back_line = { cur_position, std::tan(cur_normalized_heading_radian) };
            back_intersect_p = back_line.get_intersection(L_2.get_line_segment().get_line());
            if (L_2.is_point_inside_segment(back_intersect_p) == true)
            {
                projection_length_y = (back_dis_cm + back_sensor_to_center_cm) * std::abs(std::sin(cur_normalized_heading_radian));
                projection_length_y = field_width - projection_length_y;
                if (std::abs(projection_length_y - cur_position.y) < error_threshold)
                {
                    if (std::abs(projection_length_y - cur_position.y) > 1.0)
                    {
                        back_update = { true, COORDINATE_UPDATE_Y, UPDATE_TO_FAR_BORDER, back_confidence, -1, projection_length_y };
                        // sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE , projection_length_y);
                    }
                }
            }
        }
    } //end of back distance sensor calculation

    if (front_update.is_update_required && back_update.is_update_required)
    {
        // // std::cout<< "update" << std::endl;
        if (front_update.update_border == UPDATE_TO_AXIS)
        {
            if (front_update.update_type == COORDINATE_UPDATE_X)
            {
                // std::cout<< "Front-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, front_update.update_x_value);
                // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
            }
            else
            {
                // std::cout<< "Front-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, front_update.update_y_value);
                // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
            }
        }
        else
        {
            if (back_update.update_type == COORDINATE_UPDATE_X)
            {
                // std::cout<< "Back-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, back_update.update_x_value);
                // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
            }
            else
            {
                // std::cout<< "Back-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
                sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, back_update.update_y_value);
                // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
            }
        }
    }
    else if (front_update.is_update_required)
    {
        // // std::cout<< "update" << std::endl;
        if (front_update.update_type == COORDINATE_UPDATE_X)
        {
            // std::cout<< "Front-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
            sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, front_update.update_x_value);
            // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
        }
        else
        {
            // std::cout<< "Front-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
            sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, front_update.update_y_value);
            // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
        }
    }
    else if (back_update.is_update_required)
    {
        // // std::cout<< "update" << std::endl;
        if (back_update.update_type == COORDINATE_UPDATE_X)
        {
            // std::cout<< "Back-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
            sys_coordinates.updateCoordinate_X(COORDINATE_UPDATE_REPLACE, back_update.update_x_value);
            // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
        }
        else
        {
            // std::cout<< "Back-sensor:" << sys_coordinates.getCoordinate().to_string(6) << "-->>"; 
            sys_coordinates.updateCoordinate_Y(COORDINATE_UPDATE_REPLACE, back_update.update_y_value);
            // std::cout<< sys_coordinates.getCoordinate().to_string(6) << std::endl; 
        }
    }

    p_end = sys_coordinates.getCoordinate();
    if (p_start.x > 0 && p_start.y > 0)
    {
        if (p_end.x < 0 || p_end.y < 0)
        {
            // std::cout<< "DIS ERR" << std::endl;
        }
    }
}


void odometry_fn(void* param)
{ // using 5225a intro to position tracking
    int c = 0;
    bool negative_display = true;
    bool using_rotation_sensor = false;
    bool inertial_theta = true; // true is inertial, false is state function
    Point p;
    double theta = 0; //theta in radians
    // double x_pre, y_pre, theta_pre;
    double dx, dy;
    double dtheta, theta_pre = get_robot_heading_radians_lib(inertial_sensor);
    double R_encoder, L_encoder, X_encoder;
    double R_encoder_pre = encoder_degrees_to_cm(get_right_encoder_deg(using_rotation_sensor), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
    double L_encoder_pre = encoder_degrees_to_cm(get_left_encoder_deg(using_rotation_sensor), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
    double X_encoder_pre;
    if (odometry_X == true) X_encoder_pre = encoder_degrees_to_cm(get_X_encoder_deg(), X_ENCODER_DIAMETER_IN, X_ENCODER_GEAR_RATIO);
    else X_encoder_pre = 0;
    double delta_R_encoder, delta_L_encoder, delta_X_encoder;
    double delta_L, delta_R, delta_S, delta_theta;
    double trackwidth = 13.5; // 14.0cm from center to L Encoder 
    double tracklength = 13; // X_encoder to centre distance
    double arc_radius, horizontal_arc_radius; //used in arc tracking algo
    double local_dy, local_dx;
    double theta_middle; //used to find local coordinate system
    double time, time_ini, dt; //curtime, time at loop beginning, change in time
    double looptime = 5; 
    double deltatheta;

    long distance_sensing_interval = 15;
    long pre_distance_sensing_time = pros::millis();
    int print_count = 0;

    // back_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // right_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;
    // left_distance_detect_permission = DISTANCE_SENSOR_DETECT_OFF;


    while (true)
    {
        time_ini = pros::millis();

        L_encoder = encoder_degrees_to_cm(get_left_encoder_deg(using_rotation_sensor), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        R_encoder = encoder_degrees_to_cm(get_right_encoder_deg(using_rotation_sensor), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        X_encoder = encoder_degrees_to_cm(get_X_encoder_deg(), X_ENCODER_DIAMETER_IN, X_ENCODER_GEAR_RATIO);
        // L_encoder = encoder_degrees_to_cm(Y_left_encoder.get_position()/100.0, ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        // R_encoder = encoder_degrees_to_cm(Y_right_encoder.get_position()/100.0, ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        if (odometry_X == true) double X_encoder = encoder_degrees_to_cm(get_X_encoder_deg(), X_ENCODER_DIAMETER_IN, X_ENCODER_GEAR_RATIO);
        else double X_encoder = 0;
        delta_L = L_encoder - L_encoder_pre;
        delta_R = R_encoder - R_encoder_pre;
        delta_S = X_encoder - X_encoder_pre;
        L_encoder_pre = L_encoder;
        R_encoder_pre = R_encoder;
        X_encoder_pre = X_encoder;
        // pros::lcd::print(5, "dL: %f, dR: %f", delta_L, delta_R);

        if (inertial_theta == true) {
            theta = get_robot_heading_radians_lib(inertial_sensor);
            dtheta = theta - theta_pre;
        } else {
            dtheta = (delta_L - delta_R) / (2 * trackwidth);
            theta += dtheta;
        }

        deltatheta = (delta_L - delta_R) / (2 * trackwidth);
        if (std::abs(dtheta) <= 0.0001) {
            local_dy = (delta_L + delta_R) / 2;
            local_dx = delta_S;
        } else {
            arc_radius = (delta_R / dtheta) + trackwidth;
            horizontal_arc_radius = (delta_S / dtheta) + tracklength;
            local_dy = 2 * std::sin(dtheta / 2) * arc_radius;
            local_dx = 2 * std::sin(dtheta / 2) * horizontal_arc_radius;
        }

        theta_middle = theta_pre + dtheta / 2;

        local_dy = (delta_L + delta_R) * 0.5;
        dx = local_dy * std::cos(theta_middle) + local_dx * std::cos(theta_middle - (M_PI_2)); // the dx translation is always 90 degrees from the dy
        dy = local_dy * std::sin(theta_middle) + local_dx * std::sin(theta_middle - (M_PI_2));

        // robot.set_x(robot.get_x() + dx);
        // robot.set_y(robot.get_y() + dy);
        // robot.set_theta(inertial_sensor.get_rotation());
        // pros::lcd::print(6, "arc: %.2f, dtheta: %f", arc_radius, dtheta);
        if (odometry_update_permission == ODOMETRY_UPDATE_ENABLE) {
            sys_coordinates.updateCoordinate(COORDINATE_UPDATE_INCREMENT, dx, dy);
            p = sys_coordinates.getCoordinate();
            if ((p.x < 0 || p.y < 0) && negative_display == true )
            {
                // std::cout<< "ERR  x=" << p.x << " dx=" << dx << " a=" << theta_middle << std::endl;
                // std::cout<< "ERR  y=" << p.y << " yx=" << dx << std::endl;
                negative_display = false;
            }
        }

        if (pros::millis() - pre_distance_sensing_time >= distance_sensing_interval) {
            //distance_sensor_odom_vert(sys_coordinates);
            distance_sensor_update();
            pre_distance_sensing_time = pros::millis();
        }

        p = sys_coordinates.getCoordinate();
        // pros::lcd::print(4, "dL: %f, Lpr: %f", dx, L_encoder_pre);
        pros::lcd::print(7, "x: %.2f, y: %.2f, H: %.2f", p.x, p.y, get_robot_heading_lib(inertial_sensor));
        //pros::lcd::print(7, "x: %.2f, y: %.2f, H: %.2f----------------------", LVGL_coord.get_X(), LVGL_coord.get_Y(), radians_to_degrees(theta));
        // master.clear_line(0);
        // delay(20);
        // master.print(0,0, "x: %.2f, y: %.2f, H: %.0f", p.x, p.y, get_robot_heading_lib(inertial_sensor));

        // if (c > 10){
        //     // std::cout<< X_encoder << ", " << X_encoder_pre << ", " << pros::millis()/100 << std::endl; 
        //     c = 0;
        // }
        // else{
        //     c++;
        // }

        theta = mod_lib(get_robot_heading_radians_lib(inertial_sensor), 2 * M_PI);
        theta_pre = theta;

        dt = pros::millis() - time_ini;
        pros::delay(looptime - dt); // the targeted delay time needs to be consistent every loop by finding how long the execution within the loop took and then subtracting that from the preferred delay time
    }
}



void odom_fn(void* param){
    double dForward, dSideways, dRightEncoder, dLeftEncoder, dtheta; // delta values
    double X_encoder, Y_encoder, L_encoder, R_encoder, F_encoder, heading_rad; 
    double pre_X_encoder = encoder_degrees_to_cm(get_X_encoder_deg(), X_ENCODER_DIAMETER_IN, X_ENCODER_GEAR_RATIO);
    double pre_Y_encoder = encoder_degrees_to_cm(get_Y_encoder_deg(), Y_ENCODER_DIAMETER_IN, Y_ENCODER_GEAR_RATIO);
    double pre_L_encoder = encoder_degrees_to_cm(get_left_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
    double pre_R_encoder = encoder_degrees_to_cm(get_right_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
    double pre_F_encoder = (pre_L_encoder + pre_R_encoder) / 2.0;
    double pre_heading_rad = degrees_to_radians(get_robot_heading_lib(inertial_sensor));
    double trackwidth = 13.5; //cm
    double tracklength = 11.0; //cm
    double local_dx, local_dy; // local delta change vectors
    double local_polar_length, local_polar_angle;
    double global_dx, global_dy, global_polar_angle;
    double time, time_ini, dt; //curtime, time at loop beginning, change in time
    double looptime = 10.0; 
    double global_x = 0.0;
    double global_y = 0.0;
    int printCounter = 0;

    int pre_distance_sensing_time = pros::millis();
    int distance_sensing_interval = 15;

    while (true){
        time_ini = pros::millis(); // looptime

        //receive sensor data
        X_encoder = encoder_degrees_to_cm(get_X_encoder_deg(), X_ENCODER_DIAMETER_IN, X_ENCODER_GEAR_RATIO); 
        Y_encoder = encoder_degrees_to_cm(get_Y_encoder_deg(), Y_ENCODER_DIAMETER_IN, Y_ENCODER_GEAR_RATIO); 
        L_encoder = encoder_degrees_to_cm(get_left_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        R_encoder = encoder_degrees_to_cm(get_right_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        F_encoder = (L_encoder + R_encoder) / 2.0;
        heading_rad = degrees_to_radians(get_robot_heading_lib(inertial_sensor)); //there is a negative sign here
        
        //calculate increments
        dForward = F_encoder - pre_F_encoder; 
        dSideways = X_encoder - pre_X_encoder;
        dRightEncoder = R_encoder - pre_R_encoder;
        dLeftEncoder = L_encoder - pre_L_encoder;
        // dtheta = heading_rad - pre_heading_rad;
        dtheta = (dRightEncoder - dLeftEncoder)/(2*trackwidth); //switch left and right to achieve counterclockwise = + theta

        //calculate local offsets
        if (dtheta == 0){   
            local_dx = dSideways;
            local_dy = dForward;
        } 
        else {
            local_dx = (2*std::sin(dtheta / 2.0))*((dSideways/dtheta) - tracklength);
            local_dy = (2*std::sin(dtheta / 2.0))*(((dRightEncoder/dtheta) - trackwidth) + ((dLeftEncoder/dtheta) + trackwidth)) / 2.0;
        }
        
        if (local_dx == 0 && local_dy == 0){
            local_polar_angle = 0;
            local_polar_length = 0;
        }
        else {
            local_polar_angle = std::atan2(local_dy, local_dx);
            local_polar_length = std::sqrt(std::pow(local_dx, 2) + std::pow(local_dy, 2));
        }

        global_polar_angle = local_polar_angle + pre_heading_rad + (dtheta/2.0) - M_PI_2;
        global_dx = local_polar_length*std::cos(global_polar_angle);
        global_dy = local_polar_length*std::sin(global_polar_angle);    

        global_x += global_dx;
        global_y += global_dy;


        // printCounter ++;
        // if (printCounter > 10){
        //     // std::cout<< global_x << ", " << global_y << ", x_g:" << global_dx << ", y_g:" << global_dy << ", x_l:" << local_dx << ", y_l:" << local_dy << ", R:" << R_encoder << ", X:" << X_encoder << std::endl;
        //     printCounter = 0;
        // }
        sys_coordinates.updateCoordinate(COORDINATE_UPDATE_INCREMENT, global_dx, global_dy);
        
        if (pros::millis() - pre_distance_sensing_time >= distance_sensing_interval) {
            //distance_sensor_odom_vert(sys_coordinates);
            distance_sensor_update();
            pre_distance_sensing_time = pros::millis();
        }
        //all set to previous values
        pre_X_encoder = X_encoder; 
        pre_L_encoder = L_encoder;
        pre_R_encoder = R_encoder;
        pre_F_encoder = F_encoder;
        pre_heading_rad = heading_rad;

        dt = pros::millis() - time_ini;
        pros::delay(looptime - dt); // the targeted delay time needs to be consistent every loop by finding how long the execution within the loop took and then subtracting that from the preferred delay time
    }

}





void odom2_fn(void* param){
    double dForward, dSideways, dRightEncoder, dLeftEncoder, dtheta; // delta values
    double X_encoder, Y_encoder, L_encoder, R_encoder, F_encoder, heading_rad; 
    double pre_X_encoder = encoder_degrees_to_cm(get_X_encoder_deg(), X_ENCODER_DIAMETER_IN, X_ENCODER_GEAR_RATIO);
    double pre_Y_encoder = encoder_degrees_to_cm(get_Y_encoder_deg(), Y_ENCODER_DIAMETER_IN, Y_ENCODER_GEAR_RATIO);
    double pre_L_encoder = encoder_degrees_to_cm(get_left_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
    double pre_R_encoder = encoder_degrees_to_cm(get_right_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
    double pre_F_encoder = (pre_L_encoder + pre_R_encoder) / 2.0;
    double pre_heading_rad = degrees_to_radians(get_robot_heading_lib(inertial_sensor));
    double chassiswidth = 12.25; //distance between drivetrain halves
    double trackwidth = 7.6; //distance from encoder to middle     7.6 cm
    double tracklength = 12.5; //cm   5 1/8 in.  13 cm
    double local_dx, local_dy; // local delta change vectors
    double local_polar_length, local_polar_angle;
    double global_dx, global_dy, global_polar_angle;
    double time, time_ini, dt; //curtime, time at loop beginning, change in time
    double looptime = 10.0; 
    double global_x = 0.0;
    double global_y = 0.0;
    int printCounter = 0;
    long printTime = pros::millis();

    int pre_distance_sensing_time = pros::millis();
    int distance_sensing_interval = 15;

    while (true){
        time_ini = pros::millis(); // looptime

        //receive sensor data
        X_encoder = encoder_degrees_to_cm(get_X_encoder_deg(), X_ENCODER_DIAMETER_IN, X_ENCODER_GEAR_RATIO); 
        Y_encoder = encoder_degrees_to_cm(get_Y_encoder_deg(), Y_ENCODER_DIAMETER_IN, Y_ENCODER_GEAR_RATIO); 
        L_encoder = encoder_degrees_to_cm(get_left_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        R_encoder = encoder_degrees_to_cm(get_right_encoder_deg(false), ENCODER_DIAMETER_IN, ENCODER_GEAR_RATIO);
        // F_encoder = (L_encoder + R_encoder) / 2.0;
        heading_rad = degrees_to_radians(get_robot_heading_lib(inertial_sensor)); //there is a negative sign here
        
        //calculate increments
        dForward = Y_encoder - pre_Y_encoder; 
        dSideways = X_encoder - pre_X_encoder;
        dRightEncoder = R_encoder - pre_R_encoder;
        dLeftEncoder = L_encoder - pre_L_encoder;
        dtheta = heading_rad - pre_heading_rad;
        // dtheta = (dRightEncoder - dLeftEncoder)/(2*chassiswidth); //switch left and right to achieve counterclockwise = + theta

        //calculate local offsets
        if (dtheta == 0){   
            local_dx = dSideways;
            local_dy = dForward;
        } 
        else {
            local_dx = (2*std::sin(dtheta / 2.0))*((dSideways/dtheta) - tracklength);
            // local_dy = (2*std::sin(dtheta / 2.0))*((dRightEncoder/dtheta) - trackwidth);
            local_dy = (2*std::sin(dtheta / 2.0))*((dForward/dtheta) + trackwidth);
            // local_dy = 0;
        }
        
        if (local_dx == 0 && local_dy == 0){
            local_polar_angle = 0;
            local_polar_length = 0;
        }
        else {
            local_polar_angle = std::atan2(local_dy, local_dx);
            local_polar_length = std::sqrt(std::pow(local_dx, 2) + std::pow(local_dy, 2));
        }

        global_polar_angle = local_polar_angle + pre_heading_rad + (dtheta/2.0) - M_PI_2;
        global_dx = local_polar_length*std::cos(global_polar_angle);
        global_dy = local_polar_length*std::sin(global_polar_angle);    

        if (std::fabs(global_dx) < 5 && std::fabs(global_dy) < 5){

            global_x += global_dx;
            global_y += global_dy;
            sys_coordinates.updateCoordinate(COORDINATE_UPDATE_INCREMENT, global_dx, global_dy);
        }

        printCounter ++;
        if (printCounter >= 5){
            double temp = dSideways/dtheta;
    		Point tempPoint = sys_coordinates.getCoordinate();
            std::cout << pros::millis() - printTime << "," << tempPoint.x << "," << tempPoint.y << "," << get_robot_heading_lib(inertial_sensor) << std::endl;
            // std::cout << pros::millis() - printTime << "," << tempPoint.x << "," << tempPoint.y << "," << get_robot_heading_lib(inertial_sensor) << "," << global_dy << "," << global_dx << std::endl;
            // // std::cout<< global_x << ", " << global_y << ", x_g:" << global_dx << ", y_g:" << global_dy << ", x_l:" << local_dx << ", y_l:" << local_dy << ", R:" << R_encoder << ", X:" << X_encoder << std::endl;
            // // std::cout << Y_encoder << ", " << pre_Y_encoder << std::endl;
            printCounter = 0;
        }
        
        if (pros::millis() - pre_distance_sensing_time >= distance_sensing_interval) {
            //distance_sensor_odom_vert(sys_coordinates);
            // distance_sensor_update();
            pre_distance_sensing_time = pros::millis();
        }
        //all set to previous values
        pre_X_encoder = X_encoder; 
        pre_Y_encoder = Y_encoder; 
        pre_L_encoder = L_encoder;
        pre_R_encoder = R_encoder;
        pre_F_encoder = F_encoder;
        pre_heading_rad = heading_rad;

        dt = pros::millis() - time_ini;
        pros::delay(looptime - dt); // the targeted delay time needs to be consistent every loop by finding how long the execution within the loop took and then subtracting that from the preferred delay time
    }

}