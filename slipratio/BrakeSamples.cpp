#include "BrakeSamples.h"
#include "car.h"
#include "math_helper.h"
#include "brake_rls.h"
#include "csv_helpers.h"

void BrakeSamples::addSample(int event_id, double time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mass, double mu_hatn_1, double Pn_1, double omegan_1, double dt, double fx_direct, double mu_direct)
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
	new_rls.addSample(fz, mu_hatn_1, radius, getAxle(wheel), Pn_1, omega, omegan_1, b_pressure, dt);
	this->rls_state.push_back(new_rls);
	this->fx.push_back(new_rls.mu_hat * fz); // CONSULT: fx from mu or ax? can we use the difference for total drag function?
	this->fx_direct.push_back(fx_direct);
	this->mu_direct.push_back(mu_direct);
}

void BrakeSamples::addSample(string line)
{
	vector<string> parts = splitCSV(line);

	if (parts.size() >= 14)
	{
		this->event_id.push_back(stoi(parts[0]));
		this->time.push_back(stod(parts[1]));
		this->SL.push_back(stod(parts[2]));
		this->SR.push_back(stod(parts[3]));
		this->radius.push_back(stod(parts[4]));
		this->Vspeed.push_back(stod(parts[5]));
		this->Wspeed.push_back(stod(parts[6]));
		this->omega.push_back(stod(parts[7]));
		this->ax.push_back(stod(parts[8]));
		this->fz.push_back(stod(parts[9]));
		this->b_pressure.push_back(stod(parts[10]));
		this->wheel.push_back(parseTyre(parts[11]));
		brake_rls new_rls;
		new_rls.addSample(stod(parts[12]), stod(parts[13]));
		this->rls_state.push_back(new_rls);
		this->fx.push_back(new_rls.mu_hat * stod(parts[9]));
	}
}
