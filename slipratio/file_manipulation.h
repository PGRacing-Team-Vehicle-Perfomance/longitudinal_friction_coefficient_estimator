#pragma once
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace std;

// Sparse Channels Vector Indexing
#define SPARSE_AX 0
#define SPARSE_FL 1
#define SPARSE_FR 2
#define SPARSE_RL 3
#define SPARSE_RR 4
#define SPARSE_GPSSPEED 5
#define SPARSE_RACEBOXSPEED 6
#define SPARSE_REFSPEED 7
#define SPARSE_BRAKE_FRONT 8
#define SPARSE_BRAKE_REAR 9
#define SPARSE_GYROZ 10
#define SPARSE_YAWRATE_FRONT 11
#define SPARSE_YAWRATE_REAR 12
#define SPARSE_TPS 13
#define SPARSE_RPM 14
#define SPARSE_GEAR_CHANGE_TIME 15
#define SPARSE_GEAR 16
#define SPARSE_CHANNELS 17

// Channel Availibility Filter Vector Indexing
#define FILTER_FRONT_SPEEDS 0
#define FILTER_REAR_SPEEDS 1
#define FILTER_FRONT_BRAKE 2
#define FILTER_REAR_BRAKE 3
#define FILTER_GPS_SPEED 4
#define FILTER_RACEBOX_SPEED 5
#define FILTER_REF_SPEED 6
#define FILTER_YAW 7
#define FILTER_RPM 8
#define FILTER_TPS 9
#define FILTER_GEAR 10
#define CHANNEL_FILTERS 11

using namespace std;

typedef struct SparseChannel {
    vector<double> times;
    vector<double> values;

    void addSample(double t, double v) {
        times.push_back(t);
        values.push_back(v);
    }

    bool empty() const { return times.empty(); }

    double getFirst() const { return values.empty() ? 0.0 : values.front(); }

    // Get time coverage range
    double getStartTime() const { return times.empty() ? 0.0 : times.front(); }
    double getEndTime() const { return times.empty() ? 0.0 : times.back(); }
};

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

class file_manipulation
{
	string filename;
	FileContent data;
	vector<SparseChannel> SparseChannels;  // Indexed by SPARSE_*
	vector<bool> Filters;  // Indexed by FILTER_*
	double sampleRateHz;

	// file-specific operations
	string stripBOM(const string& s);
	vector<string> parseCSVLine(const string& line);
	static int findColByKey(const vector<string>& header, const vector<string>& keys);

	// file-data operations
	static double getSampleRate(vector<SparseChannel>& channels);
    static vector<double> generateUniformTimeGrid(double tStart, double tEnd, double sampleRateHz);
    static int estimateGpsDelaySamples(const vector<double>& wheelSpeed, const vector<double>& gpsSpeed, const vector<double>& ax_mps2, double sampleRate, const vector<bool>& cleanMask);
    SparseChannel correctGpsDelay(double* tMin, double* tMax, double sampleRate, int channel);
    FileContent readFile();
public:
    file_manipulation(string filename);
    ~file_manipulation();

    // Rule of Five - prevent unwanted copying (file objects should be unique)
    file_manipulation(const file_manipulation&) = delete;              // Copy constructor
    file_manipulation& operator=(const file_manipulation&) = delete;   // Copy assignment
    file_manipulation(file_manipulation&&) = default;                  // Move constructor
    file_manipulation& operator=(file_manipulation&&) = default;       // Move assignment
    
    // Getters:
	FileContent getFileContent() const { return data; }
	string getFilename() const { return filename; }
	vector<bool> getFilters() const { return Filters; }
	double getSampleRateHz() const { return sampleRateHz; }
};

