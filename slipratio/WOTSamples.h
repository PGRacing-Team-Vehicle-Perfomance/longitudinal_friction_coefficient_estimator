#pragma once
#include "Samples.h"
#include <vector>
#include <fstream>
#include <iomanip>
#include <limits>
using namespace std;

class WOTSamples :
    public Samples
{
	vector<double> SL, SR, radius; // Slip Ratio using nominal radius (SL) and loaded radius (SR)
	vector<double> speed;
	vector<double> ax;
	vector<double> fx, fz;

public:
	void exportSamplesToCSV(ofstream& out) const override {
		out << setprecision(numeric_limits<double>::max_digits10);
		out << "SL,SR,LoadedRadius,Vx,Ax,Fx,Fz\n";
		for (size_t i = 0; i < SL.size(); i++)
			out << SL[i] << "," << SR[i] << "," << radius[i] << ","
			<< speed[i] << ","
			<< ax[i] << ","
			<< fx[i] << "," << fz[i] << "\n";
	}
	int getSampleCount() const override { return SL.size(); }
	void addSample(double SL, double SR, double radius, double speed, double ax, double fx, double fz);
	void addSample(string line);
	string getType() const override { return "WOTSamples"; }
};
