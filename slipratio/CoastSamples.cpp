#include "CoastSamples.h"
#include "car.h"
#include "csv_helpers.h"

void CoastSamples::addSample(double speed, double fx)
{
	this->speed.push_back(speed);
	this->fx.push_back(fx);
}

void CoastSamples::addSample(string line)
{
	vector<string> parts = splitCSV(line);

	if (parts.size() >= 2)
	{
		this->speed.push_back(stod(parts[0]));
		this->fx.push_back(stod(parts[1]));
	}
}
