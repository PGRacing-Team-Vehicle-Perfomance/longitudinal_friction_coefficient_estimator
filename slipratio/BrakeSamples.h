#pragma once
#include "Samples.h"
#include "constants.cpp"
#include "types.h"
#include "brake_rls.h"
#include <fstream>
#include <string>
#include <vector>

using namespace std;

class BrakeSamples :
    public Samples
{
	vector<int> event_id;
	vector<double> time;
	vector<double> SL, SR, radius; // Slip Ratio using nominal radius (SL) and loaded radius (SR)
	vector<double> Vspeed, Wspeed, omega;
	vector<double> ax;
	vector<double> fx, fz;
	vector<double> b_pressure;
	vector<tyre> wheel;
	vector<brake_rls> rls_state; // state for brake slip ratio events (RLS)

public:
	void exportSamplesToCSV(ofstream& out) const override {
		out << "event_id,time,SL,SR,LoadedRadius,Vx,Vw,Omega,Ax,Fx,Fz,BrakePressure,WheelId,MuHat,P\n";
		for (size_t i = 0; i < SL.size(); i++)
			out << event_id[i] << "," << time[i] << ","
				<< SL[i] << "," << SR[i] << "," << radius[i] << ","
				<< Vspeed[i] << "," << Wspeed[i] << "," << omega[i] << ","
				<< ax[i] << ","
				<< fx[i] << "," << fz[i] << ","
				<< b_pressure[i] << ","
				<< wheel[i] << ","
				<< rls_state[i].mu_hat << "," << rls_state[i].P << "\n";
	}
	int getSampleCount() const override { return SL.size(); }
	void addSample(int event_id, double time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mass, double mu_hatn_1, double Pn_1, double omegan_1, double sampleRateHz);
	void addSample(string line) override;
	string getType() const override { return "BrakeSamples"; }

	brake_rls getLastRLS() const { return rls_state.empty() ? brake_rls{ BRAKE_RLS_INITIAL_MU, BRAKE_RLS_INITIAL_P0 } : rls_state.back(); }
};

