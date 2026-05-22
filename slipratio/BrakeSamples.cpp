#include "BrakeSamples.h"
#include "car.h"
#include "math_helper.h"
#include "brake_rls.h"

void BrakeSamples::addSample(int event_id, double time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mass, double mu_hatn_1, double Pn_1, double omegan_1, double sampleRateHz)
{
	this->event_id.push_back(event_id);
	this->time.push_back(time);
	this->SL.push_back(SL);
	this->SR.push_back(SR);
	this->radius.push_back(radius);
	this->Vspeed.push_back(Vspeed);
	this->Wspeed.push_back(Wspeed);
	this->omega.push_back(omega);
	this->ax.push_back(ax);
	this->fz.push_back(fz);
	this->b_pressure.push_back(b_pressure);
	this->wheel.push_back(wheel);
	brake_rls new_rls;
	new_rls.addSample(mass, mu_hatn_1, radius, getAxle(wheel), Pn_1, omega, omegan_1, b_pressure, sampleRateHz);
	this->rls_state.push_back(new_rls);
	this->fx.push_back(new_rls.mu_hat * fz); // CONSULT: fx from mu or ax? can we use the difference for total drag function?

}
