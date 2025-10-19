#pragma once

/**********************************************************************************************
* The classes and functions in this library are implemented in math_lib.cpp
**********************************************************************************************/
#include <iostream>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// #ifndef MATHLIB_V3_HPP
// #define MATHLIB_V3_HPP

#define MAJOR_ARC 1
#define MINOR_ARC -1

#define COUNTER_CLOCKWISE -1
#define CLOCKWISE 1
#define TURN_SMALLEST_ANGLE 0
#define NO_TURN_DIRECTION 0

class Point {
    public:
        double x;
        double y;

        Point() { x = 0; y = 0; };
        Point(double xx, double yy);
        Point(const Point& p);
        double get_X() { return x; };
        double get_Y() { return y; };
        void set_X(double xx) { x = xx; };
        void set_Y(double yy) { y = yy; };

        double get_length(Point p);
        double get_heading_to_point_degree(Point p);
        double get_angle(Point p);
        std::string to_string(int length);
};

class Line {
    public:
        //using Ax + By + C = 0
        double A;
        double B;
        double C;

        Line() { A = -1;  B = 1; C = 0; };
        Line(double AA, double BB, double CC) { A = AA;  B = BB; C = CC; };
        Line(Point p, double slope);
        Line(double heading_degree, Point p);
        Line(Point p1, Point p2);

    private:
        void creat_line(Point p, double slope);

    public:
        Line get_line() { return *this; }
        double get_slope();
        Point get_intersection(Line line);
        Point get_projection_point(Point p);
        double get_point_line_distance(Point p);
        Line get_perpendicular_line(Point p);
        bool is_point_on_line(Point p);
        std::string to_string(int length);
};

class Directed_Line: public Line {
    public:
        double normalized_heading_degree;

        Directed_Line(): Line() { normalized_heading_degree = 45; };
        Directed_Line(double heading_degree, Point p);
        Directed_Line(Point initial, Point terminal);
        static double get_normalized_angle_from_two_points(Point initial, Point terminal);
        double get_normalized_heading() { return normalized_heading_degree; };
        std::string to_string(int length);
};


class Line_Segment: public Line {
    public:
        Point initial;
        Point terminal;

        Line_Segment();
        Line_Segment(Point initialPoint, Point terminalPoint);
        double get_length();
        Line_Segment get_line_segment() { return *this; };
        bool is_point_inside_segment(Point p);
        Point get_middle_point();
        std::string to_string(int length);
};


class Directed_Line_Segment: public Line_Segment, public Directed_Line {
    public:
        Directed_Line_Segment(): Directed_Line(), Line_Segment() {};
        Directed_Line_Segment(Point initialPoint, Point terminalPoint);
        Directed_Line_Segment get_directed_line_segment() { return *this; };
        std::string to_string(int length);
};


class Rectangle
{
    public:
        Point up_left_corner;
        double width;
        double height;

        Rectangle() {up_left_corner = { 0,0 }; width = 10; height = 10;};
        Rectangle(Point up_left_corner_point, double w, double h) { up_left_corner = { up_left_corner_point };  width = w; height= h; };
        Point get_up_left_corner() { return up_left_corner; };
        double get_width() { return width; };
        double get_height() { return height; };

        bool is_point_inside_rect(Point p);
        std::string to_string(int length);
};


class Circle
{
    public:
        Point center;
        double radius;

        Circle() { center = { 0,0 }; radius = 1; };
        Circle(Point c, double r) { center = { c }; radius = r; };
        Point get_center() { return center; };
        double get_radius() { return radius; };
        double distance_to_point(Point p);
        bool is_point_on_circle(Point p);
        std::string to_string(int length);
        Line get_tangent_line(Point p);
};

class Directed_Circular_Arc: public Circle
{
    public:
        double direction;  //indicate the arc is clockwise or counter clockwise.
        Point start_xy;
        Point end_xy;
        double end_xy_heading_degree;

        Directed_Circular_Arc(): Circle()
        {
            start_xy = { 1, 0 }; end_xy = { 0, 1 }; direction = COUNTER_CLOCKWISE; end_xy_heading_degree = 180;
        }
        Directed_Circular_Arc(Point start_position, Point end_position, double end_position_heading);

        double get_arc_length();
        double get_current_desired_moving_heading_degree();
};



//not used yet
class HeadingConfig
{
    public:
        Point cur_xy;
        Point end_xy;
        double end_xy_heading_degree;
        double normalized_target_heading;  //this variable contains the current target heading which the movement wants to achieve 

        HeadingConfig(Point cur_position, Point end_position, double end_position_heading_degree);
        double get_normalized_heading() { return normalized_target_heading; }

        protected:
        virtual void compute_target_heading() = 0;
};

class CircularHeadingConfig: public HeadingConfig
{
    public:
        Circle circle;
        CircularHeadingConfig(Point cur_position, Point end_position, double end_position_heading_degree);

        protected:
        void compute_target_heading();
};



struct DriveSpeedConfig
{
    double leftFrontMotorSpeed;
    double rightFrontMotorSpeed;
    double leftBackMotorSpeed;
    double rightBackMotorSpeed;
};

struct PIDGains
{
    double kP;
    double kI;
    double kD;
};

/***************************************************************************
* double mod(double a, double b)
*   return positive reminder of a/b less than b
*
*   double a:  numerator
*   double b:  positive denominator
****************************************************************************/
double mod_lib(double a, double b);

/***************************************************************************************************************************************
* double get_normalized_angle_degree(double angle_lib_degree)
*   return value related to angle_lib_degree which is mapped into 0 and 360 degree.
*
*   double angle_lib_degree:
*   for example: get_normalized_angle_degree(370)  will return 10
*                get_normalized_angle_degree(-350) will return 10
***************************************************************************************************************************************/
double get_normalized_angle_degree(double angle_lib_degree);

/***************************************************************************************************************************************
* double get_normalized_angle_radian(double angle_lib_radian)
*   return value related to angle_lib_radian which is mapped into 0 and 2 Pi degree.
*
*   double angle_lib_radian:
***************************************************************************************************************************************/
double get_normalized_angle_radian(double angle_lib_radian);

double degreeToRadian(double degree);

double radianToDegree(double radian);

double wheel_distance_cm_to_encoder_degrees(double distance_cm, double wheel_diameter_inch, double encoder_to_wheel_gear_ratio);

double encoder_degrees_to_wheel_distance_cm(double degree, double wheel_diameter_inch, double encoder_to_wheel_gear_ratio);

double getSign(double x);

double abs_double(double value);

double truncateNumber(double a, double limit);

double max_abs_4_numbers(DriveSpeedConfig con);

double max_abs_4_numbers(double a, double b, double c, double d);

DriveSpeedConfig add_two_speed_config(DriveSpeedConfig config_1, DriveSpeedConfig config_2);

DriveSpeedConfig add_three_speed_config(DriveSpeedConfig config_1, DriveSpeedConfig config_2, DriveSpeedConfig config_3);

DriveSpeedConfig proportional_enlarge_speed_config(DriveSpeedConfig config, double speedLimit);

DriveSpeedConfig proportional_projection_one_speed_config(DriveSpeedConfig config, double speedLimit);

DriveSpeedConfig proportional_projection_two_speed_config(DriveSpeedConfig config_1,
                 DriveSpeedConfig config_2, double maxSpeed);

DriveSpeedConfig proportional_projection_three_speed_config(DriveSpeedConfig config_1,
                 DriveSpeedConfig config_2,
                 DriveSpeedConfig config_3, double maxSpeed);

DriveSpeedConfig assignDriveSpeed(double leftFront, double rightFront, double leftBack, double rightBack);

DriveSpeedConfig get_diagonal_moving_config(double movingDirection, double currentHeading, double maxSpeed);

double convert_target_to_relative_angle_lib(double currentHeading, double targetHeading);

double convert_to_relative_angle_by_turn_direction_lib(double currentHeading, double targetHeading, int turnDirection);

char* remove_space(char* input);                                                  

double PD_calculator(double error, double derivative_error, PIDGains pid);
//#endif
