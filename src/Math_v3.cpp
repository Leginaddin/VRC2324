#include "Math_v3.hpp"
#include <cmath>
#include <math.h>
#include <math.h>
#include <iostream>
#include <stdio.h>
#include <string>
#include <string.h>

using namespace std;


/****************************************************************
* Point class member functions are defined here
****************************************************************/
Point::Point(double xx, double yy)
{
    x = xx;
    y = yy;
}

Point::Point(const Point& p) { x = p.x;  y = p.y; }

inline double Point::get_length(Point p)
{
    double xx = p.x - x;
    double yy = p.y - y;
    double len = sqrt(xx * xx + yy * yy);
    return len;
}

std::string Point::to_string(int length)
{
    std::string str1;
    std::string str2;
    if (x == 0)
    {
        str1 = "0";
    }
    else
    {
        str1 = std::to_string(x).substr(0, length);
    }
    if (y == 0)
    {
        str2 = "0";
    }
    else
    {
        str2 = std::to_string(y).substr(0, length);
    }
    std::string s = "(" + str1 + ", " + str2 + ")";
    return s;
}

/**************************************************************************************
*  Find abslute heading angle in degree from this point to the destination
*  point p return angle 0 <= angle < 360
**************************************************************************************/
double Point::get_heading_to_point_degree(Point p)
{
    double angle = 0;
    double tmpX = p.get_X() - x;
    double tmpY = p.get_Y() - y;
    if (tmpX == 0)
    {
        if (tmpY >= 0)
        {
            angle = 90;
        }
        else
        {
            angle = 270;
        }
    }
    else
    {
        angle = radianToDegree(atan(tmpY / tmpX));
        if (tmpX > 0 && tmpY >= 0)
        { // in the first quadrant
            angle = angle;
        }
        else if (tmpX < 0 && tmpY >= 0)
        { // in the second quadrant
            angle = angle + 180;
        }
        else if (tmpX < 0 && tmpY < 0)
        { // in the third quadrant
            angle = angle + 180;
        }
        else if (tmpX > 0 && tmpY < 0)
        { // in the forth quadrant
            angle = angle + 360;
        }
    }
    return angle;
}


double Point::get_angle(Point p)
{
    double angle;
    if (p.x - x == 0)
    {
        if (y <= p.y)
        {
            angle = M_PI / 2; // 90
        }
        else
        {
            angle = M_PI / 2 * 3; // 270
        }
    }
    else
    {
        angle = atan((p.y - y) / (p.x - x));
        if (p.x < x)
        {
            angle = angle + M_PI;
        }
    }
    return angle;
}
/****************************************************************
* Point class member functions end
****************************************************************/





/****************************************************************
* Line class member functions are defined here
****************************************************************/
  /*****************************************************************************************
  *  Given a line equation (y - y1) = slope (x - x1), we need to find A, B, C in
  *our equation Ax + By + C = 0 rewrite: -slope*x + y + (-y1 + slope * x1), we
  *have A = -slope, B = 1, C= -y1 + slope * x1
  ******************************************************************************************/
Line::Line(Point p, double slope)
{
    creat_line(p, slope);
}

Line::Line(double heading_degree, Point p)
{
    double angle_radian = degreeToRadian(get_normalized_angle_degree(heading_degree));
    double slope;
    if (angle_radian >= M_PI)
    {
        angle_radian = angle_radian - M_PI;
    }
    if (angle_radian == M_PI / 2.0)
    {
        slope = INFINITY;
    }
    else
    {
        slope = std::tan(angle_radian);
    }
    creat_line(p, slope);
}


Line::Line(Point p1, Point p2)
{
    A = p2.y - p1.y;
    B = -(p2.x - p1.x);
    C = -(p2.y - p1.y) * p1.x + (p2.x - p1.x) * p1.y;

    if (B != 0)
    {
        A = A / B;
        C = C / B;
        B = 1;
    }
    else
    {
        B = 0;
        C = C / A;
        A = 1;
    }
}


void Line::creat_line(Point p, double slope)
{
    if (slope == INFINITY)
    { // 90 degree or its odd number multiples
        A = 1;
        B = 0;
        C = -p.x;
    }
    else
    {
        A = -slope;
        B = 1;
        C = slope * p.x - p.y;
    }

    if (B != 0)
    {
        A = A / B;
        B = 1;
        C = C / B;
    }
    else
    {
        A = 1;
        B = 0;
        C = C / A;
    }
}


double Line::get_slope()
{
    if (B == 0)
    {
        return INFINITY;
    }
    return -A / B;
}

// using Ax + By + C = 0
bool Line::is_point_on_line(Point p)
{
    if (std::abs(A * p.x + B * p.y + C) <= 0.00001)
    {
        return true;
    }
    return false;
}

/***************************************************************************************
* To find the point at which the two lines intersect,
*    A1x + B1y + C1 = 0
*    A2x + B2y + C2 = 0
* wewe have solution as follows
*
* double det = A1 * B2 - A2 * B1
* if (det == 0) {
*   //Lines are parallel
* } else {
*   double x = (B1 * C2 - B2 * C1) / det
*   double y = (A2 * C1 - A1 * C2) / det
* }
******************************************************************************************/
Point Line::get_intersection(Line L2)
{
    double xx;
    double yy;
    double det = A * L2.B - L2.A * B;
    if (det == 0)
    { // lines are parallel
        Point tmp{ INFINITY, INFINITY };
        return tmp;
    }
    else
    {
        xx = (B * L2.C - L2.B * C) / det;
        yy = (L2.A * C - A * L2.C) / det;
    }
    return Point(xx, yy);
}

Point Line::get_projection_point(Point p)
{
    double xx, yy;
    if (is_point_on_line(p) == true)
    {
        return p;
    }
    if (A == 0)
    { //this line is horizontal, the slope of its perpendicular line is infinity  
        xx = p.x;
        yy = -C / B;
        Point tmp(xx, yy);
        return tmp;
    }
    Line L2 = { p, -1.0 / get_slope() };
    return get_intersection(L2);
}

Line Line::get_perpendicular_line(Point p)
{
    double slope = get_slope();
    if (slope == 0)
    {
        slope = INFINITY;
    }
    else
    {
        slope = -1.0 / slope;
    }
    return Line{ p, slope };
}

double Line::get_point_line_distance(Point p)
{
    Point intersection = get_projection_point(p);
    return p.get_length(intersection);
}

std::string Line::to_string(int length)
{
    std::string str = "", str_A, str_B, str_C;

    if (A == 0)
    {
        str_A = "";
    }
    else
    {
        if (A == 1)
        {
            str_A = "-x ";
        }
        else if (A == -1)
        {
            str_A = "x ";
        }
        else
        {
            str_A = std::to_string(-A).substr(0, length) + "x ";
        }
    }

    if (B == 0)
    {
        str_B = "";
    }
    else
    {
        str_B = "y";
    }

    if (C == 0)
    {
        str_C = "0";
    }
    else
    {
        str_C = std::to_string(-C).substr(0, length);
    }

    if (B != 0)
    {
        if (A != 0 && C == 0)
        {
            str = str_B + " = " + str_A;
        }
        else
        {
            if (C > 0)
            {
                str = str_B + " = " + str_A + str_C;
            }
            else
            {
                str = str_B + " = " + str_A + "+" + str_C;
            }
        }
    }
    else
    { //B == 0
        if (A == 1)
        {
            str = "x = " + str_C;
        }
        else if (A == -1)
        {
            str = "x = " + std::to_string(C).substr(0, length);
        }
        else
        {
            str = std::to_string(A).substr(0, length) + "x = " + str_C;
        }
    }

    return str;
}
/****************************************************************
* Line class member functions end
****************************************************************/



/****************************************************************
* Directed_Line class member functions are defined here
****************************************************************/
Directed_Line::Directed_Line(double heading_degree, Point p): Line(heading_degree, p)
{
    normalized_heading_degree = get_normalized_angle_degree(heading_degree);
}

Directed_Line::Directed_Line(Point initial_p, Point terminal_p): Line(initial_p, terminal_p)
{
    normalized_heading_degree = get_normalized_angle_from_two_points(initial_p, terminal_p);
}

/******************************************************************************************
* return angle between 0 and 360 degree, starting from the point "initial"
*        to the point "terminal"
******************************************************************************************/
double Directed_Line::get_normalized_angle_from_two_points(Point initial_p, Point terminal_p)
{
    double angle = 0;
    double X_diff = terminal_p.x - initial_p.x;
    double Y_diff = terminal_p.y - initial_p.y;

    if (X_diff == 0)
    {
        if (Y_diff >= 0)
        {
            angle = 90;
        }
        else
        {
            angle = 270;
        }
    }
    else
    {
        angle = radianToDegree(atan(Y_diff / X_diff));
        if (X_diff > 0 && Y_diff >= 0)
        { // in the first quadrant
            angle = angle;
        }
        else if (X_diff < 0 && Y_diff >= 0)
        { // in the second quadrant
            angle = angle + 180;
        }
        else if (X_diff < 0 && Y_diff < 0)
        { // in the third quadrant
            angle = angle + 180;
        }
        else if (X_diff > 0 && Y_diff < 0)
        { // in the forth quadrant
            angle = angle + 360;
        }
    }
    return angle;
}

std::string Directed_Line::to_string(int length)
{
    return Line::to_string(length) + " " + std::to_string(normalized_heading_degree).substr(0, length);
}

/****************************************************************
* Directed_Line class member functions end
****************************************************************/


/****************************************************************
* Line_Segment class member functions are defined here
****************************************************************/
Line_Segment::Line_Segment(): Line({ 0, 0 }, { 1, 0 })
{
    initial = { 0, 0 };
    terminal = { 1, 0 };
}

Line_Segment::Line_Segment(Point initial_point,
    Point terminal_point): Line(initial_point, terminal_point)
{
    initial = { initial_point };
    terminal = { terminal_point };
}

double Line_Segment::get_length()
{
    return initial.get_length(terminal);
}

bool Line_Segment::is_point_inside_segment(Point p)
{
    double distance_to_initial = p.get_length(initial);
    double distance_to_terminal = p.get_length(terminal);
    if (distance_to_initial + distance_to_terminal > this->get_length())
    {
        return false;
    }
    return true;
}

Point Line_Segment::get_middle_point()
{
    return Point{ (initial.x + terminal.x) / 2.0, (initial.y + terminal.y) / 2.0 };
}

std::string Line_Segment::to_string(int length)
{
    return this->get_line().to_string(length) + " " + initial.to_string(length) + " " + terminal.to_string(length);
}
/****************************************************************
* Line_Segment class member functions end
****************************************************************/




/****************************************************************
* Directed_Line_Segment class member functions are defined here
****************************************************************/
Directed_Line_Segment::Directed_Line_Segment(Point initial_point, Point terminal_point)
    :Directed_Line(initial_point, terminal_point),
    Line_Segment(initial_point, terminal_point)
{}

std::string Directed_Line_Segment::to_string(int length)
{
    return "{" + Directed_Line::to_string(length) + " *** " + Line_Segment::to_string(length) + "}";
}

/****************************************************************
* Directed_Line_Segment class member functions end
****************************************************************/


/****************************************************************
* Rectangle class member functions are defined here
* This Rectangle class is based on X-Y coordinate system on a 
* Cartesian plane
****************************************************************/
bool Rectangle::is_point_inside_rect(Point p){
   if(p.get_X() < up_left_corner.get_X()){
      return false;
   } 
   
   if(p.get_X() > up_left_corner.get_X() + width) {
      return false;
   } 

   if(p.get_Y() > up_left_corner.get_Y()){
      return false;
   } 
   
   if(p.get_Y() < up_left_corner.get_Y() - height) {
      return false;
   } 

   return true;
  
}

std::string Rectangle::to_string(int length){
    std::string w = std::to_string(width).substr(0, length);
    std::string h = std::to_string(height).substr(0, length);
    return "{" + up_left_corner.to_string(length) + " *** " + w + " X " + h + " }";
}

/****************************************************************
* Rectangle class member functions end
****************************************************************/




/****************************************************************
* Circle class member functions are defined here
****************************************************************/
bool Circle::is_point_on_circle(Point p)
{
    if (center.get_length(p) == radius)
    {
        return true;
    }
    return false;
}

double Circle::distance_to_point(Point p)
{
    return std::abs(p.get_length(center) - radius);
}

Line Circle::get_tangent_line(Point point_on_circle)
{
    Line L1 = { center, point_on_circle };
    Line L2 = L1.get_perpendicular_line(point_on_circle);
    return L2;
}

/**
* The function `to_string` takes an integer `length` as an argument and returns a string that contains
* the center point and radius of the circle
*
* @param size The length of each double value.
*
* @return A string.
*/
std::string Circle::to_string(int length)
{
    return "{ " + center.to_string(length) + " r = " + std::to_string(radius) + " }";
}
/****************************************************************
* Circle class member functions end
****************************************************************/




/****************************************************************
* Diredted_Circular_Arc class member functions are defined here
****************************************************************/
Directed_Circular_Arc::Directed_Circular_Arc(Point start_position, Point end_position, double end_position_heading_degree)
{
    this->start_xy = { start_position };
    this->end_xy = { end_position };
    this->end_xy_heading_degree = get_normalized_angle_degree(end_position_heading_degree);

    Directed_Line_Segment chord = { start_xy, end_xy };
    // std::cout << "chord = " << chord.to_string(6) << std::endl;

    //get the the middle point of the chord
    Point middle_point = chord.get_middle_point();
    // std::cout << "mid point = " << middle_point.to_string(6) << std::endl;
    //get the line perpendicular to the chord and passing the middle point of the chord
    Line L1 = chord.Directed_Line::get_perpendicular_line(middle_point);
    // std::cout << "perpendicular = " << L1.to_string(6) << std::endl;

    double end_normalized_angle_degree = get_normalized_angle_degree(end_xy_heading_degree);
    // std::cout << "nomal angle = " << end_normalized_angle_degree << std::endl;
   //get the tangent line at the end position towards the desired heading
    Line tangent_line = { end_normalized_angle_degree, end_xy };
    // std::cout << "tangent line = " << tangent_line.to_string(6) << std::endl;
    //get another line passing through the center of the circle
    Line L2 = tangent_line.get_perpendicular_line(end_xy);
    // std::cout << "perpendicular tangent line = " << L2.to_string(6) << std::endl;
    //get center of the circle
    this->center = { L1.get_intersection(L2) };
    this->radius = end_xy.get_length(this->center);

    if (chord.get_normalized_heading() > end_xy_heading_degree)
    {
        this->direction = CLOCKWISE;
    }
    else if (chord.get_normalized_heading() < end_xy_heading_degree)
    {
        this->direction = COUNTER_CLOCKWISE;
    }
    else
    {
        this->direction = NO_TURN_DIRECTION;  //means the end heading is the same as the chord heading
    }
}

double Directed_Circular_Arc::get_arc_length()
{
    return 0;
}

double Directed_Circular_Arc::get_current_desired_moving_heading_degree()
{
    double angle = Directed_Line::get_normalized_angle_from_two_points(center, start_xy);
    if (direction == CLOCKWISE)
    {
        return get_normalized_angle_degree(angle - 90);
    }
    else if (direction == COUNTER_CLOCKWISE)
    {
        return get_normalized_angle_degree(angle + 90);
    }
    else
    {    //direction == NO_TURN_DIRECTION
        ;  //means the end heading is the same as the chord heading
    }
    return Directed_Line_Segment(start_xy, end_xy).get_normalized_heading();

}
/****************************************************************
* Diredted_Circular_Arc class member functions end
****************************************************************/




/****************************************************************
* HeadingConfig class member functions are defined here
****************************************************************/
HeadingConfig::HeadingConfig(Point cur_position, Point end_position, double end_position_heading_degree)
{
    cur_xy = { cur_position };
    end_xy = { end_position };
    end_xy_heading_degree = end_position_heading_degree;
    normalized_target_heading = 0;
};
/****************************************************************
* HeadingConfig class end
****************************************************************/



/****************************************************************
* CircularHeadingConfig class member functions are defined here
****************************************************************/
CircularHeadingConfig::CircularHeadingConfig(Point cur_position, Point end_position, double end_position_heading_degree)
    :HeadingConfig(cur_position, end_position, end_position_heading_degree)
{
    compute_target_heading(); //this function will fill the two variables: normalized_target_heading and circle 
}

void CircularHeadingConfig::compute_target_heading()
{
    Line_Segment chord = { cur_xy, end_xy };
    //get the the middle point of the chord
    Point middle_point = chord.get_middle_point();
    //get the line perpendicular to the chord and passing the middle point of the chord
    Line L1 = chord.get_perpendicular_line(middle_point);

    double end_normalized_angle_degree = get_normalized_angle_degree(end_xy_heading_degree);
    //get the tangent line at the end position towards the desired heading
    Line tangent_line = { end_normalized_angle_degree, end_xy };
    //get another line passing through the center of the circle
    Line L2 = tangent_line.get_perpendicular_line(end_xy);
    //get center of the circle
    Point circle_center = L1.get_intersection(L2);
    this->circle = { circle_center, end_xy.get_length(circle_center) };

}
/****************************************************************
* HeadingConfig class member functions end
****************************************************************/


double convert_target_to_relative_angle_lib(double currentRelativeHeading, double targetHeading)
{
    double targetRelativeHeading;
    double tmp = abs_double(get_normalized_angle_degree(targetHeading) - get_normalized_angle_degree(currentRelativeHeading));
    // always follow the smallest angle from currentHeading to targetRelativeHeading.
    if (tmp <= 180)
    {
        if (get_normalized_angle_degree(currentRelativeHeading) <= get_normalized_angle_degree(targetHeading))
        {
            targetRelativeHeading = currentRelativeHeading + tmp;
        }
        else
        {
            targetRelativeHeading = currentRelativeHeading - tmp;
        }
    }
    else
    {
        if (get_normalized_angle_degree(currentRelativeHeading) <= get_normalized_angle_degree(targetHeading))
        {
            targetRelativeHeading = currentRelativeHeading - (360 - tmp);
        }
        else
        {
            targetRelativeHeading = currentRelativeHeading + (360 - tmp);
        }
    }
    return targetRelativeHeading;
}



/***********************************************************************************************
 * double convert_to_relative_angle_by_turn_direction_lib(double currentRelativeHeading, double targetHeading, int turnDirection){
 *   Calculate the targetHeading relative to the currentHeading angle.
 *   This function maintains the property: if turn clockwise, currentRelativeHeading > target_to_relative_angle.
 *          If turn counter_clockwise, currentRelativeHeading < target_to_relative_angle.
 *   double currentRelativeHeading: the current angle of the robot, this angle is based on the
 *                                  defined coordinate system and is not normalized.
 *   double targetHeading: this angle can be normalized or not normalized.
 *   int turnDirection: either CLOCKWISE or COUNTER_CLOCKWISE
 *   return: relative target angle to the currentHeading angle.
 ***********************************************************************************************/
double convert_to_relative_angle_by_turn_direction_lib(double currentRelativeHeading, double targetHeading, int turnDirection)
{
    double targetRelativeHeading;
    double normalTarget = get_normalized_angle_degree(targetHeading);           // 0 <= angle < 360
    double normalCurrent = get_normalized_angle_degree(currentRelativeHeading); // 0 <= angle < 360
    double diff = abs_double(normalTarget - normalCurrent);

    if (turnDirection == CLOCKWISE)
    {
        if (normalTarget <= normalCurrent)
        {
            targetRelativeHeading = currentRelativeHeading - diff;
        }
        else
        {
            targetRelativeHeading = currentRelativeHeading - (360 - diff);
        }
    }

    else if (turnDirection == COUNTER_CLOCKWISE)
    {
        if (normalTarget >= normalCurrent)
        {
            targetRelativeHeading = currentRelativeHeading + diff;
        }
        else
        {
            targetRelativeHeading = currentRelativeHeading + (360 - diff);
        }
    }

    else if (turnDirection == TURN_SMALLEST_ANGLE)
    {
        targetRelativeHeading = convert_target_to_relative_angle_lib(currentRelativeHeading, targetHeading);
    }

    else
    {
        targetRelativeHeading = 0;
    }

    return targetRelativeHeading;
}



double getSign(double x)
{
    if (x > 0)
    {
        return 1;
    }
    if (x < 0)
    {
        return -1;
    }
    return 0;
}

double abs_double(double value)
{
    if (value < 0)
    {
        return (-1 * value);
    }
    return value;
}

// cut a specified number in a range (limit)
// positive or negative limit does not affect result
double truncateNumber(double a, double limit)
{
    double sign = getSign(a);
    a = std::abs(a);
    limit = std::abs(limit);
    if (a > limit)
    {
        return limit * sign;
    }
    else
    { // limit < 0
        return a * sign;
    }
}

double max_abs_4_numbers(double a, double b, double c, double d)
{
    a = std::abs(a);
    b = std::abs(b);
    c = std::abs(c);
    d = std::abs(d);

    if (a < b)
    {
        a = b;
    }
    if (a < c)
    {
        a = c;
    }
    if (a < d)
    {
        a = d;
    }
    return a;
}

/**********************************************************************************************************
 * The maximum absolute value of the four speeds.
 *
 * @param con
 *
 * @return The maximum absolute value of the four numbers.
 **********************************************************************************************************/
double max_abs_4_numbers(DriveSpeedConfig con)
{
    double a = std::abs(con.leftBackMotorSpeed);
    double b = std::abs(con.leftFrontMotorSpeed);
    double c = std::abs(con.rightBackMotorSpeed);
    double d = std::abs(con.rightFrontMotorSpeed);

    if (a < b)
    {
        a = b;
    }
    if (a < c)
    {
        a = c;
    }
    if (a < d)
    {
        a = d;
    }
    return a;
}

DriveSpeedConfig assignDriveSpeed(double leftFront, double rightFront,
    double leftBack, double rightBack)
{
    DriveSpeedConfig con;
    con.leftFrontMotorSpeed = leftFront;
    con.leftBackMotorSpeed = leftBack;
    con.rightFrontMotorSpeed = rightFront;
    con.rightBackMotorSpeed = rightBack;
    return con;
}

DriveSpeedConfig add_two_speed_config(DriveSpeedConfig config_1,
    DriveSpeedConfig config_2)
{
    DriveSpeedConfig con;
    con.leftBackMotorSpeed = config_1.leftBackMotorSpeed + config_2.leftBackMotorSpeed;
    con.leftFrontMotorSpeed = config_1.leftFrontMotorSpeed + config_2.leftFrontMotorSpeed;
    con.rightBackMotorSpeed = config_1.rightBackMotorSpeed + config_2.rightBackMotorSpeed;
    con.rightFrontMotorSpeed = config_1.rightFrontMotorSpeed + config_2.rightFrontMotorSpeed;
    return con;
}

DriveSpeedConfig add_three_speed_config(DriveSpeedConfig con1,
    DriveSpeedConfig con2,
    DriveSpeedConfig con3)
{
    DriveSpeedConfig con;
    con.leftBackMotorSpeed = con1.leftBackMotorSpeed + con2.leftBackMotorSpeed + con3.leftBackMotorSpeed;
    con.leftFrontMotorSpeed = con1.leftFrontMotorSpeed + con2.leftFrontMotorSpeed + con3.leftFrontMotorSpeed;
    con.rightBackMotorSpeed = con1.rightBackMotorSpeed + con2.rightBackMotorSpeed + con3.rightBackMotorSpeed;
    con.rightFrontMotorSpeed = con1.rightFrontMotorSpeed + con2.rightFrontMotorSpeed + con3.rightFrontMotorSpeed;
    return con;
}

DriveSpeedConfig proportional_enlarge_speed_config(DriveSpeedConfig config, double speedLimit)
{
    DriveSpeedConfig con = { 0, 0, 0, 0 };
    double maxSpeed = max_abs_4_numbers(config);
    speedLimit = std::abs(speedLimit);

    if (speedLimit == 0)
    {
        return con;
    }

    if (maxSpeed == 0)
    {
        return con;
    }

    if (maxSpeed <= speedLimit)
    {
        con.leftBackMotorSpeed = config.leftBackMotorSpeed / maxSpeed * speedLimit;
        con.leftFrontMotorSpeed = config.leftFrontMotorSpeed / maxSpeed * speedLimit;
        con.rightBackMotorSpeed = config.rightBackMotorSpeed / maxSpeed * speedLimit;
        con.rightFrontMotorSpeed = config.rightFrontMotorSpeed / maxSpeed * speedLimit;
    }
    else if (maxSpeed > speedLimit)
    {
        con = proportional_projection_one_speed_config(config, speedLimit);
    }
    return con;
}

DriveSpeedConfig proportional_projection_one_speed_config(DriveSpeedConfig config,
    double speedLimit)
{
    DriveSpeedConfig con = { 0, 0, 0, 0 };
    double maxSpeed = max_abs_4_numbers(config);
    speedLimit = std::abs(speedLimit);

    if (speedLimit == 0)
    {
        return con;
    }

    if (maxSpeed == 0)
    {
        return con;
    }
    else if (maxSpeed <= speedLimit)
    {
        con.leftBackMotorSpeed = config.leftBackMotorSpeed;
        con.leftFrontMotorSpeed = config.leftFrontMotorSpeed;
        con.rightBackMotorSpeed = config.rightBackMotorSpeed;
        con.rightFrontMotorSpeed = config.rightFrontMotorSpeed;
    }
    else
    {
        con.leftBackMotorSpeed = speedLimit * config.leftBackMotorSpeed / maxSpeed;
        con.leftFrontMotorSpeed = speedLimit * config.leftFrontMotorSpeed / maxSpeed;
        con.rightBackMotorSpeed = speedLimit * config.rightBackMotorSpeed / maxSpeed;
        con.rightFrontMotorSpeed = speedLimit * config.rightFrontMotorSpeed / maxSpeed;
    }
    return con;
}

DriveSpeedConfig proportional_projection_two_speed_config(
    DriveSpeedConfig config_1, DriveSpeedConfig config_2, double maxSpeed)
{
    DriveSpeedConfig con1;
    DriveSpeedConfig con2;
    DriveSpeedConfig con;
    maxSpeed = std::abs(maxSpeed);
    con1 = proportional_projection_one_speed_config(config_1, maxSpeed);
    con2 = proportional_projection_one_speed_config(config_2, maxSpeed);
    con = add_two_speed_config(con1, con2);
    con = proportional_projection_one_speed_config(con, maxSpeed);
    return con;
}

DriveSpeedConfig proportional_projection_three_speed_config(
    DriveSpeedConfig config_1, DriveSpeedConfig config_2,
    DriveSpeedConfig config_3, double maxSpeed)
{
    DriveSpeedConfig con1;
    DriveSpeedConfig con2;
    DriveSpeedConfig con3;
    DriveSpeedConfig con;
    maxSpeed = std::abs(maxSpeed);
    con1 = proportional_projection_one_speed_config(config_1, maxSpeed);
    con2 = proportional_projection_one_speed_config(config_2, maxSpeed);
    con3 = proportional_projection_one_speed_config(config_3, maxSpeed);
    con = add_three_speed_config(con1, con2, con3);
    con = proportional_projection_one_speed_config(con, maxSpeed);
    return con;
}

double degreeToRadian(double degree) { return (degree * M_PI / 180); }

double radianToDegree(double radians) { return (radians * 180 / M_PI); }

/*****************************************************************************************
 * Convert a distance in centimeters to degrees of rotation of the encoder
 *
 * @param distance_cm the distance you want to travel in centimeters
 * @param wheel_diameter_inch The diameter of the wheel in inches.
 * @param encoder_to_wheel_gear_ratio The ratio of the gear between the encoder and the wheel.
 *
 * @return the number of degrees the wheel needs to turn to travel the distance.
 ******************************************************************************************/
double wheel_distance_cm_to_encoder_degrees(double distance_cm, double wheel_diameter_inch, double encoder_to_wheel_gear_ratio)
{
    double degree = 360 * distance_cm / (wheel_diameter_inch * M_PI * 2.54) / encoder_to_wheel_gear_ratio;
    return degree;
}

/*******************************************************************************************************
 * Convert a number of degrees of encoder rotation to a distance in centimeters
 *
 * @param degree the number of degrees the encoder has turned
 * @param wheel_diameter_inch The diameter of the wheel in inches.
 * @param encoder_to_wheel_gear_ratio The ratio of the encoder to the wheel. For example, if the
 * encoder is on the motor shaft, and the motor shaft is connected to the wheel with a gear ratio of
 * 1:2, then the encoder_to_wheel_gear_ratio is 2.
 *
 * @return The distance in centimeters that the wheel has traveled.
 ********************************************************************************************************/
double encoder_degrees_to_wheel_distance_cm(double degree, double wheel_diameter_inch, double encoder_to_wheel_gear_ratio)
{
    double distance_CM = degree / 360.0 * (wheel_diameter_inch * M_PI * 2.54) * encoder_to_wheel_gear_ratio;
    return distance_CM;
}


/*************************************************************************************
 * double mod(double a, double b)
 *
 * return positive reminder of a/b less than b.
 * If b is zero, return NAN. Otherwise, return the remainder of a divided by b.
 *
 * @param a numerator
 * @param b positive denominator
 *
 * @return The remainder of a/b
 *************************************************************************************/
double mod_lib(double a, double b)
{
    if (b == 0)
    {
        return NAN;
    }
    b = std::abs(b);
    double tmp = (double)((long)(a / b));
    tmp = a - tmp * b;
    if (tmp < 0)
    {
        tmp = tmp + b;
    }
    return tmp;
}


/*******************************************************************************************************
 * The function returns the angle in degrees, normalized to the range [0, 360).
 *
 * @param angle_lib_degree the angle in degrees
 *
 * @return The remainder of the angle_lib_degree divided by 360.
 *
 * Example: get_normalized_angle_degree(370)  will return 10
 *          get_normalized_angle_degree(-350) will return 10
 *******************************************************************************************************/
double get_normalized_angle_degree(double angle_lib_degree)
{
    return mod_lib(angle_lib_degree, 360);
}

/***************************************************************************************************************************************
 * double get_normalized_angle_radian(double angle_lib_radian)
 *   return value related to angle_lib_radian which is mapped into 0 and 2 Pi
 *degree.
 *
 *   double angle_lib_radian:
 ***************************************************************************************************************************************/
double get_normalized_angle_radian(double angle_lib_radian)
{
    return mod_lib(angle_lib_radian, 2 * M_PI);
}

char* remove_space(char* input)                                                  
{
    char *output = input;
    int i, j;
    for (i = 0, j = 0; i < strlen(input); i++, j++)                     
    {
        if (input[i]!=' ')
            output[j] = input[i];
        else
            j--;
    }
    output[j] = '\0';
    return output;  
}

double PD_calculator(double error, double derivative_error, PIDGains pid){
    return error*pid.kP + derivative_error*pid.kD;
}

