#pragma once
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>
#include "constants.cpp"
#include "brake_rls.h"
#include "car.h"
#include "file_manipulation.h"

using namespace std;

#define ERROR_NEGATIVE_FZ 0
#define ERROR_GEAR_CHANGE 1
#define ERROR_EXCESSIVE_YAW 2
#define ERROR_NO_REAR_WHEEL_SPEED 3
#define ERROR_NO_VEHICLE_SPEED 4
#define ERROR_TYPES_COUNT 5

#define NO_GEAR_CHANGE 255 // "[gear change time] 255 oznacza że bieg nie został wbity - W sensie została wciśnięta manetka ale bieg się nie wbił" ~Malwina

typedef struct state_sample
{
    double time = 0;
    double tps = 0;
	double ax = 0, v = 0, vF = 0, vR = 0, vFL = 0, vFR = 0, vRL = 0, vRR = 0;
	double omega_rr = 0, omega_rl = 0, omega_fr = 0, omega_fl = 0;
	double SL = NAN, SR = NAN;
	double brake_front = 0.0, brake_rear = 0.0;
	double gyro_z = 0.0, yaw_rate_front = 0.0, yaw_rate_rear = 0.0;

	bool addSample(FileContent data, size_t i, vector<bool> filters, vector<vector<int>> &logLines)
	{
		time = data.time[i];
        ax = data.a_x[i];
		tps = filters[FILTER_TPS] ? data.tps[i] : 0.0;

        if (filters[FILTER_REAR_SPEEDS]) {
            vRR = data.rear_right_speed[i];
            vRL = data.rear_left_speed[i];
            vR = 0.5 * (vRR + vRL);  // rear axle mean
            omega_rr = (vRR * KPH_TO_MPS) / R_NOMINAL_M;   // rad/s
            omega_rl = (vRL * KPH_TO_MPS) / R_NOMINAL_M;   // rad/s
        }
        else
        {
			logLines[ERROR_NO_REAR_WHEEL_SPEED][0]++;
			logLines[ERROR_NO_REAR_WHEEL_SPEED].push_back(time);
            return 0;
        }

        if (filters[FILTER_FRONT_BRAKE]) {
            brake_front = data.front_brake_pressure[i];
        }
        if (filters[FILTER_REAR_BRAKE]) {
            brake_rear = data.rear_brake_pressure[i];
        }

        if (filters[FILTER_FRONT_SPEEDS]) {
            vFR = data.front_right_speed[i];
            vFL = data.front_left_speed[i];
            vF = 0.5 * (vFR + vFL);  // front axle mean
            omega_fr = (vFR * KPH_TO_MPS) / R_NOMINAL_M;  // rad/s
            omega_fl = (vFL * KPH_TO_MPS) / R_NOMINAL_M;  // rad/s
            if (brake_front == 0.0 && brake_rear == 0.0)
                v = vF; // TODO: loaded radius should be taken into account here or there should be other reference speed including it
        }
        if (!filters[FILTER_FRONT_SPEEDS] || ENABLE_BRAKE_SLIP_ANALYSIS) {
            if (USE_RACEBOX_GPS_SPEED) {
                if (filters[FILTER_RACEBOX_SPEED]) {
                    v = data.speed_racebox[i];
                }
                else if (filters[FILTER_GPS_SPEED]) {
                    v = data.speed_gps[i];
                }
                else if (filters[FILTER_REF_SPEED]) {
                    v = data.speed_ref[i];
                }
                else
                {
					logLines[ERROR_NO_VEHICLE_SPEED][0]++;
					logLines[ERROR_NO_VEHICLE_SPEED].push_back(time);
                    return 0;
                }
            }
            else {
                if (filters[FILTER_GPS_SPEED]) {
                    v = data.speed_gps[i];
                }
                else if (filters[FILTER_RACEBOX_SPEED]) {
                    v = data.speed_racebox[i];
                }
                else if (filters[FILTER_REF_SPEED]) {
                    v = data.speed_ref[i];
                }
                else
                {
                    logLines[ERROR_NO_VEHICLE_SPEED][0]++;
                    logLines[ERROR_NO_VEHICLE_SPEED].push_back(time);
                    return 0;
                }
            }
        }
        if (filters[FILTER_YAW]) {
            gyro_z = data.gyro_z[i];
            yaw_rate_front = data.yaw_rate_front[i];
            yaw_rate_rear = data.yaw_rate_rear[i];
		}
        return 1;
	}
};

typedef struct brakeState
{
    bool isBraking = false;
    int brakeEvent = -1;

	brake_rls rls = { BRAKE_RLS_INITIAL_MU, BRAKE_RLS_INITIAL_P0 };
};

class file_analysis
{
	car* Car;
	file_manipulation sourceFile;
    vector<vector<int>> logLines;

    double detectGC(FileContent* data, size_t i);
    bool checkFutureGC(FileContent* data, size_t i);

    bool isBrakingTyre(tyre tyre, state_sample* sample);
    void brakeSlipAnalysis(vector<state_sample>* samples, vector<bool>* filters, int n, vector<brakeState>* brakeEventState, double radius_rear, double radius_front, double Fz_rear, double Fz_front);

    string logFilePath() { return sourceFile.getFilename() + "-analysis.log"; }
    void exportLog();
public:
	// TODO: file analysis constructor and then methods to perform slip ratio analysis, coastdown etc.
	file_analysis(car* inCar, string inFile) : Car(inCar), sourceFile(inFile) {
		for (int i = 0; i < ERROR_TYPES_COUNT; i++) {
			logLines.push_back({ 0 }); // Initialize count to 0 for each error type
		}
    };
    
	void stateGateway();
	
	// TODO: methods for state machine (coast/wot/brake/none) saving proper samples and retrospective method to apply coasdown to saved samples
};

