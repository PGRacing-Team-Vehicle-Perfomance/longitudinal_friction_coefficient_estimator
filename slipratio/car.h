#pragma once
#include <vector>
#include <string>
#include "math_helper.cpp"
#include "constants.cpp"

#define NOT_DEFINED -1

typedef enum tyre {
	FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT
};

typedef enum axle {
	FRONT, REAR
};

class car
{
	std::string name;
	double mass, wheelbase, cg_height, cg_dist_front, cla = NOT_DEFINED, cda = NOT_DEFINED, aero_dist_front;
	std::vector<std::vector<double>> coastdown_samples;
	double drag_a, drag_b, drag_c;
public:
	car(std::string name, double mass, double wheelbase, double cg_height, double cg_dist_front, double cla, double aero_dist_front, double cda)
		: name(name), mass(mass), wheelbase(wheelbase), cg_height(cg_height), cg_dist_front(cg_dist_front), cla(cla), aero_dist_front(aero_dist_front), cda(cda), drag_a(NOT_DEFINED), drag_b(NOT_DEFINED), drag_c(NOT_DEFINED) {};
	void addCoastdownSample(double speed, double force);
	bool fitTotalDragABC(const std::vector<double>& speeds, const std::vector<double>& forces, double& a, double& b, double& c);
	bool fitTotalDragAB(const std::vector<double>& speeds, const std::vector<double>& forces, double& a, double& b);

	inline double calcDragForce(double speed);
	inline double calcTotalDrag(double speed);

	inline double calcDownForce(double speed);
	inline double calcDownForce(double speed, axle axle);
};

