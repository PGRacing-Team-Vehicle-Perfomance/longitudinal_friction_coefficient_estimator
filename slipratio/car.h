#pragma once
#include <vector>
#include <string>
#include "math_helper.cpp"
#include "constants.cpp"

#define NOT_DEFINED -1

using namespace std;

typedef enum tyre {
	FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT
};

typedef enum axle {
	FRONT, REAR
};

typedef struct WOT_Samples {
	vector<double> SR, SRL; // Slip Ratio using nominal radius (SR) and loaded radius (SRL)
	vector<double> speed;
	vector<double> ax;
	vector<double> fx, fz;

	// TODO: add method
	// samples as class with inheritance - would it help with just 3 different samples kind?
	// save loaded radius as well?

	void addSample(double SR, double SRL, double speed, double ax, double fx, double fz) {
		this->SR.push_back(SR);
		this->SRL.push_back(SRL);
		this->speed.push_back(speed);
		this->ax.push_back(ax);
		this->fx.push_back(fx);
		this->fz.push_back(fz);
	}
};

typedef struct BRAKE_Samples {
	vector<double> SR, SRL; // Slip Ratio using nominal radius (SR) and loaded radius (SRL)
	vector<double> speed;
	vector<double> ax;
	vector<double> fx, fz;
	vector<double> b_pressure;
	vector<tyre> wheel;

	void addSample(double SR, double SRL, double speed, double ax, double fx, double fz, double b_pressure, tyre wheel) {
		this->SR.push_back(SR);
		this->SRL.push_back(SRL);
		this->speed.push_back(speed);
		this->ax.push_back(ax);
		this->fx.push_back(fx);
		this->fz.push_back(fz);
		this->b_pressure.push_back(b_pressure);
		this->wheel.push_back(wheel);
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

	void addWOTSample(double SR, double SRL, double speed, double ax, double fx, double fz) {
		wot_samples.addSample(SR, SRL, speed, ax, fx, fz);
	}
	void addBrakeSample(double SR, double SRL, double speed, double ax, double fx, double fz, double b_pressure, tyre wheel) {
		brake_samples.addSample(SR, SRL, speed, ax, fx, fz, b_pressure, wheel);
	}

	bool hasDownforce() const { return cla != NOT_DEFINED; }
	bool hasDrag() const { return cda != NOT_DEFINED; }
	double getMass() const { return mass; }
	double getWheelbase() const { return wheelbase; }
	double getCgHeight() const { return cg_height; }
	double getCgDistToFrontM() const { return (wheelbase * (1 - cg_dist_front)); }
	double getCgDistToRearM() const { return (wheelbase * cg_dist_front); }
	static double calcEffectiveRadius(double Fz_wheel);

	inline double calcDragForce(double speed);
	inline double calcTotalDrag(double speed);

	inline double calcDownForce(double speed);
	inline double calcDownForce(double speed, axle axle);
	
};

