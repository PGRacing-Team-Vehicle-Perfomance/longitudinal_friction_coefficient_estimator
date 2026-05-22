#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <iostream>
#include "constants.cpp"
#include "types.h"
#include "math_helper.h"
#include "csv_helpers.h"
#include "BrakeSamples.h"
#include "WOTSamples.h"
#include "CoastSamples.h"


#define NOT_DEFINED -1

#define BRAKE_SAMPLES 0
#define WOT_SAMPLES 1
#define COASTDOWN_SAMPLES 2

#define CAR_DATA_PARAMETERS "[Parameters]"
#define CAR_DATA_WOT_SAMPLES "[WOTSamples]"
#define CAR_DATA_BRAKE_SAMPLES "[BrakeSamples]"
#define CAR_DATA_COAST_SAMPLES "[CoastSamples]"

using namespace std;

class car // TODO: save which files were analysed for that car and make it unable to analyse the same file in the same car twice
{
	string name;
	double mass, wheelbase, cg_height, cg_dist_front, cla = NOT_DEFINED, cda = NOT_DEFINED, aero_dist_front;
	double drag_a, drag_b, drag_c;
	
	unique_ptr<BrakeSamples> brake_samples;
	unique_ptr<WOTSamples> wot_samples;
	unique_ptr<CoastSamples> coast_samples;
	vector<Samples*> samples;
public:
	car(string name, double mass, double wheelbase, double cg_height, double cg_dist_front, double cla, double aero_dist_front, double cda)
		: name(name), mass(mass), wheelbase(wheelbase), cg_height(cg_height), cg_dist_front(cg_dist_front), cla(cla), aero_dist_front(aero_dist_front), cda(cda), drag_a(NOT_DEFINED), drag_b(NOT_DEFINED), drag_c(NOT_DEFINED) {
		brake_samples = make_unique<BrakeSamples>();
		wot_samples = make_unique<WOTSamples>();
		coast_samples = make_unique<CoastSamples>();
				
		samples.push_back(new BrakeSamples());
		samples.push_back(new WOTSamples());
		samples.push_back(new CoastSamples());
	};
	car(string name) : name(name) {
		brake_samples = make_unique<BrakeSamples>();
		wot_samples = make_unique<WOTSamples>();
		coast_samples = make_unique<CoastSamples>();

		samples.push_back(new BrakeSamples());
		samples.push_back(new WOTSamples());
		samples.push_back(new CoastSamples());

		ifstream file(getCarFilePath());
		string line;

		if (getline(file, line) && trim(line) == CAR_DATA_PARAMETERS)
		{
			// general parameters:
			if (!getline(file, line)) return;
			vector<string> parts = splitCSV(line);

			if (parts.size() >= 7)
			{
				mass = stod(parts[0]);
				wheelbase = stod(parts[1]);
				cg_height = stod(parts[2]);
				cg_dist_front = stod(parts[3]);
				cla = stod(parts[4]);
				aero_dist_front = stod(parts[5]);
				cda = stod(parts[6]);
			}

			//drag parameters:
			if (!getline(file, line)) return;
			parts = splitCSV(line);
			if (parts.size() >= 3)
			{
				drag_a = stod(parts[0]);
				drag_b = stod(parts[1]);
				drag_c = stod(parts[2]);
			}

			// samples:
			if (!getline(file, line)) return ;
			if (trim(line) != CAR_DATA_WOT_SAMPLES) return ;
			if (!getline(file, line)) return; // header line

			while (getline(file, line) && trim(line) != CAR_DATA_BRAKE_SAMPLES)
			{
				wot_samples->addSample(line);
			}

			if (trim(line) != CAR_DATA_BRAKE_SAMPLES) return ;
			if (!getline(file, line)) return; // header line

			while (getline(file, line) && trim(line) != CAR_DATA_COAST_SAMPLES)
			{
				brake_samples->addSample(line);
			}

			if (trim(line) != CAR_DATA_COAST_SAMPLES) return ;
			if (!getline(file, line)) return; // header line

			while (getline(file, line) && !line.empty())
			{
				coast_samples->addSample(line);
			}
		}
	}
	
	void addCoastdownSample(double speed, double force);
	bool fitTotalDragABC(const vector<double>& speeds, const vector<double>& forces, double& a, double& b, double& c);
	bool fitTotalDragAB(const vector<double>& speeds, const vector<double>& forces, double& a, double& b);

	void addWOTSample(double SL, double SR, double radius, double speed, double ax, double fx, double fz);

	void addBrakeSample(int event_id, double time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mu_hatn_1, double Pn_1, double omegan_1, double sampleRateHz);
	brake_rls getLastEstimations() const {
		return brake_samples->getLastRLS();
	}
	void exportSamples();

	string getName() const { return name; }
	void printDetails() const;
	string getCarFilePath() {
		return string(CAR_DATA_DIR) + "/" + name + ".car";
	}
	bool exportCarData();

	bool hasDownforce() const { return cla != NOT_DEFINED; }
	bool hasDrag() const { return cda != NOT_DEFINED; }
	double getMass() const {
		return mass; 
	}
	double getWheelbase() const { return wheelbase; }
	double getCgHeight() const { return cg_height; }
	double getCgDistToFrontM() const { return (wheelbase * (1 - cg_dist_front)); }
	double getCgDistToRearM() const { return (wheelbase * cg_dist_front); }
	static double calcLoadedRadius(double Fz_wheel);

  double calcDragForce(double speed);
	double calcTotalDrag(double speed);

	double calcDownForce(double speed);
	double calcDownForce(double speed, axle axle);
	
};

