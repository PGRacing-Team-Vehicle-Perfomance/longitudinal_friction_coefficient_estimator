#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <iostream>
#include "constants.cpp"
#include "math_helper.h"
#include "BrakeSamples.h"
#include "WOTSamples.h"
#include "CoastSamples.h"


#define NOT_DEFINED -1

#define BRAKE_SAMPLES 0
#define WOT_SAMPLES 1
#define COASTDOWN_SAMPLES 2

using namespace std;

typedef enum axle {
	FRONT, REAR
};

typedef enum tyre {
	FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT
};

typedef struct brake_rls
{
	double mu_hat, P;

	void addSample(double mass, double mu_hatn_1, double radius, axle axle, double Pn_1, double omegan, double omegan_1, double b_pressure, double sampleRateHz)
	{
		mu_hat = mu_hatn(mass, mu_hatn_1, radius, axle, Pn_1, omegan, omegan_1, b_pressure, sampleRateHz);
		P = Pn(mu_hat, omegan, omegan_1, b_pressure, axle, sampleRateHz, mass, radius);
	}
};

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
	
	void addCoastdownSample(double speed, double force);
	bool fitTotalDragABC(const vector<double>& speeds, const vector<double>& forces, double& a, double& b, double& c);
	bool fitTotalDragAB(const vector<double>& speeds, const vector<double>& forces, double& a, double& b);

	void addWOTSample(double SL, double SR, double radius, double speed, double ax, double fx, double fz) {
		wot_samples->addSample(SL, SR, radius, speed, ax, fx, fz);
	}
	void addBrakeSample(int event_id, int time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mu_hatn_1, double Pn_1, double omegan_1, double sampleRateHz) {
		brake_samples->addSample(event_id, time, SL, SR, radius, Vspeed, Wspeed, omega, ax, fz, b_pressure, wheel, getMass(), mu_hatn_1, Pn_1, omegan_1, sampleRateHz); // TODO: pass neccessary parameters, read what possible from attributes
	}
	brake_rls getLastEstimations() const {
		return brake_samples->getLastRLS();
	}
	void exportSamples();

	string getName() const { return name; }
	bool hasDownforce() const { return cla != NOT_DEFINED; }
	bool hasDrag() const { return cda != NOT_DEFINED; }
	double getMass() const { return mass; }
	double getWheelbase() const { return wheelbase; }
	double getCgHeight() const { return cg_height; }
	double getCgDistToFrontM() const { return (wheelbase * (1 - cg_dist_front)); }
	double getCgDistToRearM() const { return (wheelbase * cg_dist_front); }
	static double calcLoadedRadius(double Fz_wheel);

	inline double calcDragForce(double speed);
	inline double calcTotalDrag(double speed);

	inline double calcDownForce(double speed);
	inline double calcDownForce(double speed, axle axle);
	
};

