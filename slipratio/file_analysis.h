#pragma once
#include "car.h"
#include "file_manipulation.h"
#include <string>
using namespace std;

typedef struct WOT_Samples {
	vector<double> SR, SRL; // Slip Ratio using nominal radius (SR) and loaded radius (SRL)
	vector<double> speed;
	vector<double> ax;
	vector<double> fx, fz;

	// TODO: add method
	// samples as class with inheritance - would it help with just 3 different samples kind?

	/*void addSample(double t, double v) {
		times.push_back(t);
		values.push_back(v);
	}*/
};

typedef struct WOT_Samples {
	vector<double> SR, SRL; // Slip Ratio using nominal radius (SR) and loaded radius (SRL)
	vector<double> speed;
	vector<double> ax;
	vector<double> fx, fz;
};

// TODO: samples data structures

class file_analysis
{
	car Car;
	file_manipulation sourceFile;


public:
	// TODO: file analysis constructor and then methods to perform slip ratio analysis, coastdown etc.
	file_analysis(car inCar, string inFile) : Car(inCar), sourceFile(inFile) {};

	
	// TODO: methods for state machine (coast/wot/brake/none) saving proper samples and retrospective method to apply coasdown to saved samples
};

