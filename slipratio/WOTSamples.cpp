#include "WOTSamples.h"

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
