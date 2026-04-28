#pragma once
#include "Samples.h"
#include <vector>
#include <fstream>
using namespace std;

class CoastSamples :
    public Samples
{
    vector<double> speed, fx;

public:
	void exportSamplesToCSV(const string& filename) const override {
		ofstream out(filename);
		out << "Vx,Fx\n";
		for (size_t i = 0; i < fx.size(); i++)
			out << speed[i] << fx[i];
		out.close();
	}
	int getSampleCount() const override { return fx.size(); }
	void addSample(double speed, double fx);
	string getType() const override { return "CoastSamples"; }

	vector<double> getSpeeds() const { return speed; }
	vector<double> getFx() const { return fx; }
};

