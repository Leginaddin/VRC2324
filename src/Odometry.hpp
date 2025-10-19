#include "main.h"
#include "Math_v3.hpp"

#ifndef ODOMETRY_HPP
#define ODOMETRY_HPP

#define FIELD_WIDTH 361.00
#define ROBOT_INITIAL_HEADING 90.0

//********************************************************************************** 
// For two tiles 15s, we set the coordinate system such that the back distance 
// sensor towards y axis and right distance sensor towards x axis
//**********************************************************************************
#define TWO_TILE_15s_GOAL_X 315.0
#define TWO_TILE_15s_GOAL_Y 45.0

#define TWO_TILES_ROBOT_INITIAL_X_15s 35.0
#define TWO_TILES_ROBOT_INITIAL_Y_15s 134.0

#define TWO_TILES_ALT_INITIAL_X 42.0             //verified on April 21, 2023
#define TWO_TILES_ALT_INITIAL_Y 140.0            //verified on April 21, 2023

#define TWO_TILES_ROBOT_INITIAL_X_15s_PUSH 37.0
#define TWO_TILES_ROBOT_INITIAL_Y_15s_PUSH 135.0


#define ROBOT_INITIAL_X_60s 89               //verified on April 18
#define ROBOT_INITIAL_Y_60s 30               //verified on April 18 

// coordinates of centre of robot
#define THREE_TILES_ROBOT_INITIAL_X_15s 89.0            //verified on April 18
#define THREE_TILES_ROBOT_INITIAL_Y_15s 30.0            //verified on April 18
#define THREE_TILE_GOAL_X 45.0
#define THREE_TILE_GOAL_Y 315.0


#define ROBOT_INITIAL_X_15s_SOLO 94.0
#define ROBOT_INITIAL_Y_15s_SOLO 31.0

#define COORDINATE_UPDATE_REPLACE 1
#define COORDINATE_UPDATE_INCREMENT 2

#define COORDINATE_UPDATE_X 3
#define COORDINATE_UPDATE_Y 4
#define UPDATE_TO_AXIS 1
#define UPDATE_TO_FAR_BORDER -1

#define DISTANCE_SENSOR_DETECT_ON 1
#define DISTANCE_SENSOR_DETECT_OFF 0

#define ODOMETRY_UPDATE_ENABLE true
#define ODOMETRY_UPDATE_DISABLE false


class RobotCoordinate
{
    protected:
    Point pos;
    bool coordinateAccessAllowed;
    double angular_velocity;
    double moving_velocity;

    public:
    RobotCoordinate()
    {
        pos = { 0, 0 };
        coordinateAccessAllowed = true;
        angular_velocity = 0;
        moving_velocity = 0;
    }

    RobotCoordinate(double position_X, double position_Y)
    {
        pos = { position_X, position_Y };
        coordinateAccessAllowed = true;
        angular_velocity = 0;
        moving_velocity = 0;
    }

    RobotCoordinate(Point& position)
    {
        pos.x = position.x;
        pos.x = position.y;
        coordinateAccessAllowed = true;
        angular_velocity = 0;
        moving_velocity = 0;
    }

    Point getCoordinate()
    {
        Point p = { pos.x, pos.y };
        while (coordinateAccessAllowed == false)
        {
        }
        return p;
    }

    bool updateCoordinate(int updateType, double xPos, double yPos)
    {
        while (true)
        {
            if (coordinateAccessAllowed == true)
            {
                coordinateAccessAllowed = false;  //set this  value to avoid other tasks update the following variables
                break;
            }
        }

        if (updateType == COORDINATE_UPDATE_REPLACE)
        {
            pos.x = xPos;
            pos.y = yPos;
        }
        else if (updateType == COORDINATE_UPDATE_INCREMENT)
        {
            pos.x = pos.x + xPos;
            pos.y = pos.y + yPos;
        }
        else
        {
            coordinateAccessAllowed = true;
            return false;   //wrong updateType
        }
        coordinateAccessAllowed = true; //free permission to allow other tasks update the variables
        return true;
    }

    bool updateCoordinate(int updateType, Point position)
    {
        while (true)
        {
            if (coordinateAccessAllowed == true)
            {
                coordinateAccessAllowed = false;  //set this  value to avoid other tasks update the following variables
                break;
            }
        }

        if (updateType == COORDINATE_UPDATE_REPLACE)
        {
            pos.x = position.x;
            pos.y = position.y;
        }
        else if (updateType == COORDINATE_UPDATE_INCREMENT)
        {
            pos.x = pos.x + position.x;
            pos.y = pos.y + position.y;
        }
        else
        {
            coordinateAccessAllowed = true;
            return false;   //wrong updateType
        }
        coordinateAccessAllowed = true; //free permission to allow other tasks update the variables
        return true;
    }

    bool updateCoordinate_X(int updateType, double coordinate_X)
    {
        while (true)
        {
            if (coordinateAccessAllowed == true)
            {
                coordinateAccessAllowed = false;  //set this  value to avoid other tasks update the following variables
                break;
            }
        }
        if (updateType == COORDINATE_UPDATE_REPLACE)
        {
            pos.x = coordinate_X;
        }
        else if (updateType == COORDINATE_UPDATE_INCREMENT)
        {
            pos.x = pos.x + coordinate_X;
        }
        else
        {
            coordinateAccessAllowed = true;
            return false;
        }
        coordinateAccessAllowed = true; //free permission to allow other tasks update the variables
        return true;
    }

    bool updateCoordinate_Y(int updateType, double coordinate_Y)
    {
        while (true)
        {
            if (coordinateAccessAllowed == true)
            {
                coordinateAccessAllowed = false;  //set this  value to avoid other tasks update the following variables
                break;
            }
        }
        if (updateType == COORDINATE_UPDATE_REPLACE)
        {
            pos.y = coordinate_Y;
        }
        else if (updateType == COORDINATE_UPDATE_INCREMENT)
        {
            pos.y = pos.y + coordinate_Y;
        }
        else
        {
            coordinateAccessAllowed = true;
            return false;
        }
        coordinateAccessAllowed = true; //free permission to allow other tasks update the variables
        return true;
    }

}; // end of class RobotCoordinate

typedef struct
{
    bool is_update_required;
    int update_type;   //update x or y   possible values are COORDINATE_UPDATE_X and COORDINATE_UPDATE_Y 
    int update_border;
    double confidence_level;
    double update_x_value;
    double update_y_value;
} Odometry_Distance_Update;


extern double field_width; //measured value for our fields
//extern bool front_distance_detect_permission;  //determine if the front distance sensor correction is allowed
extern bool back_distance_detect_permission;  //determine if the back distance sensor correction is allowed
extern bool right_distance_detect_permission;  //determine if the right distance sensor correction is allowed
extern bool left_distance_detect_permission;  //determine if the left distance sensor correction is allowed
extern bool odometry_update_permission; //determine if the odometry update is allowed
extern bool odometry_X;
extern double error_threshold;  // the minimum size in cm of an object which blocks the distance sensor to the boundry 


void distance_sensor_odom_vert(RobotCoordinate sys_coord);
void odometry_fn(void* param);
void odom_fn(void* param);
void odom2_fn(void* param);
void distance_sensor_update();


#endif
