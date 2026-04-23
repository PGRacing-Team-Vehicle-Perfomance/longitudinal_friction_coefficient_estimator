#pragma once
#include <vector>
#include <string>
#include "math_helper.h"
#include "constants.cpp"

#define NOT_DEFINED -1

using namespace std;

typedef enum axle {
	FRONT, REAR
};

typedef enum tyre {
	FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT
};

// TODO: make samples a class with inheritance and/or move all data structures to separate .cpp and .h
typedef struct WOT_Samples {
	vector<double> SL, SR; // Slip Ratio using nominal radius (SL) and loaded radius (SR)
	vector<double> speed;
	vector<double> ax;
	vector<double> fx, fz;

	// TODO: add method
	// samples as class with inheritance - would it help with just 3 different samples kind?
	// save loaded radius as well?

	void addSample(double SL, double SR, double speed, double ax, double fx, double fz) {
		this->SL.push_back(SL);
		this->SR.push_back(SR);
		this->speed.push_back(speed);
		this->ax.push_back(ax);
		this->fx.push_back(fx);
		this->fz.push_back(fz);
	}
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

typedef struct BRAKE_Samples {
	vector<int> event_id, time;
	vector<double> SL, SR, radius; // Slip Ratio using nominal radius (SL) and loaded radius (SR)
	vector<double> Vspeed, Wspeed, omega;
	vector<double> ax;
	vector<double> fx, fz;
	vector<double> b_pressure;
	vector<tyre> wheel;
	vector<brake_rls> rls_state; // state for brake release slip ratio events (RLS)

	void addSample(int event_id, int time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mass, double mu_hatn_1, double Pn_1, double omegan_1, double sampleRateHz) {
		this->event_id.push_back(event_id);
		this->time.push_back(time);
		this->SL.push_back(SL);
		this->SR.push_back(SR);
		this->radius.push_back(radius);
		this->Vspeed.push_back(Vspeed);
		this->Wspeed.push_back(Wspeed);
		this->omega.push_back(omega);
		this->ax.push_back(ax);
		this->fz.push_back(fz);
		this->b_pressure.push_back(b_pressure);
		this->wheel.push_back(wheel);
		brake_rls new_rls;
		new_rls.addSample(mass, mu_hatn_1, radius, getAxle(wheel), Pn_1, omega, omegan_1, b_pressure, sampleRateHz);
		this->rls_state.push_back(new_rls);
		this->fx.push_back(new_rls.mu_hat * fz);
	}
};

class car
{
	string name;
	double mass, wheelbase, cg_height, cg_dist_front, cla = NOT_DEFINED, cda = NOT_DEFINED, aero_dist_front;
	vector<vector<double>> coastdown_samples;
	double drag_a, drag_b, drag_c;
	WOT_Samples wot_samples;
	BRAKE_Samples brake_samples;
public:
	car(string name, double mass, double wheelbase, double cg_height, double cg_dist_front, double cla, double aero_dist_front, double cda)
		: name(name), mass(mass), wheelbase(wheelbase), cg_height(cg_height), cg_dist_front(cg_dist_front), cla(cla), aero_dist_front(aero_dist_front), cda(cda), drag_a(NOT_DEFINED), drag_b(NOT_DEFINED), drag_c(NOT_DEFINED) {};
	
	void addCoastdownSample(double speed, double force);
	bool fitTotalDragABC(const vector<double>& speeds, const vector<double>& forces, double& a, double& b, double& c);
	bool fitTotalDragAB(const vector<double>& speeds, const vector<double>& forces, double& a, double& b);

	void addWOTSample(double SL, double SR, double speed, double ax, double fx, double fz) {
		wot_samples.addSample(SL, SR, speed, ax, fx, fz);
	}
	void addBrakeSample(int event_id, int time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mu_hatn_1, double Pn_1, double omegan_1, double sampleRateHz) {
		brake_samples.addSample(event_id, time, SL, SR, radius, Vspeed, Wspeed, omega, ax, fz, b_pressure, wheel, getMass(), mu_hatn_1, Pn_1, omegan_1, sampleRateHz); // TODO: pass neccessary parameters, read what possible from attributes
	}
	brake_rls getLastEstimations() const {
		if (brake_samples.rls_state.empty()) return { BRAKE_RLS_INITIAL_MU, BRAKE_RLS_INITIAL_P0 };
		return brake_samples.rls_state.back();
	}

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

