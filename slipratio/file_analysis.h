#pragma once
#include "car.h"
#include <string>
using namespace std;

typedef struct FileContent {
		vector<double> time;
		vector<double> a_x, tps;
		vector<double> front_brake_pressure, rear_brake_pressure;
		vector<double> front_right_speed, front_left_speed, rear_right_speed, rear_left_speed;
		vector<double> speed_gps, speed_racebox, speed_ref;
		vector<double> gear, gear_change_time;
		vector<double> gyro_z, yaw_rate_front, yaw_rate_rear;
		vector<double> rpm;
};

class file_analysis
{
	car car;
	string filename;
public:
	
};

