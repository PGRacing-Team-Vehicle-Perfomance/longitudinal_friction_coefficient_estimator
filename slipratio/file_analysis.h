#pragma once
#include "car.h"
#include "file_manipulation.h"
#include <string>
using namespace std;

class file_analysis
{
	car Car;
	file_manipulation sourceFile;

public:
	// TODO: file analysis constructor and then methods to perform slip ratio analysis, coastdown etc.
	file_analysis(car inCar, string inFile) : Car(inCar), sourceFile(inFile) {};

	void stateGateway();
	
	// TODO: methods for state machine (coast/wot/brake/none) saving proper samples and retrospective method to apply coasdown to saved samples
};

