#pragma once
#include "Samples.h"
#include <vector>
#include <fstream>
using namespace std;

class WOTSamples :
    public Samples
{
	vector<double> SL, SR, radius; // Slip Ratio using nominal radius (SL) and loaded radius (SR)
	vector<double> speed;
	vector<double> ax;
	vector<double> fx, fz;

public:
	void exportSamplesToCSV(const string& filename) const override {
		ofstream out(filename);
		out << "SL,SR,LoadedRadius,Vx,Ax,Fx,Fz\n";
		for (size_t i = 0; i < SL.size(); i++)
			out << SL[i] << "," << SR[i] << "," << radius[i] << ","
			<< speed[i] << ","
			<< ax[i] << ","
			<< fx[i] << "," << fz[i] << ",";
		out.close();
	}
	int getSampleCount() const override { return SL.size(); }
	void addSample(double SL, double SR, double radius, double speed, double ax, double fx, double fz);
	string getType() const override { return "WOTSamples"; }
};
