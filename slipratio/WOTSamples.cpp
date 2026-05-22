#include "WOTSamples.h"
#include "car.h"
#include "csv_helpers.h"

void WOTSamples::addSample(double SL, double SR, double radius, double speed, double ax, double fx, double fz)
{
	this->SL.push_back(SL);
	this->SR.push_back(SR);
	this->radius.push_back(radius);
	this->speed.push_back(speed);
	this->ax.push_back(ax);
	this->fx.push_back(fx);
	this->fz.push_back(fz);
}

void WOTSamples::addSample(string line)
{
	vector<string> parts = splitCSV(line);

	if (parts.size() >= 7)
	{
		this->SL.push_back(stod(parts[0]));
		this->SR.push_back(stod(parts[1]));
		this->radius.push_back(stod(parts[2]));
		this->speed.push_back(stod(parts[3]));
		this->ax.push_back(stod(parts[4]));
		this->fx.push_back(stod(parts[5]));
		this->fz.push_back(stod(parts[6]));
	}
}
