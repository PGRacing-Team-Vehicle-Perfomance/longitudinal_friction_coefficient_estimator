#pragma once
#include "math_helper.h"

typedef struct brake_rls
{
    double mu_hat, P;

    void addSample(double mass, double mu_hatn_1, double radius, axle axle, double Pn_1, double omegan, double omegan_1, double b_pressure, double sampleRateHz)
    {
        mu_hat = mu_hatn(mass, mu_hatn_1, radius, axle, Pn_1, omegan, omegan_1, b_pressure, sampleRateHz);
        P = Pn(mu_hat, omegan, omegan_1, b_pressure, axle, sampleRateHz, mass, radius);
    }
	void addSample(double mu_hat, double P)
	{
		this->mu_hat = mu_hat;
		this->P = P;
	}
};
