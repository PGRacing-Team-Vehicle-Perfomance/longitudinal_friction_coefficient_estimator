#include "BrakeSamples.h"
#include "car.h"
#include "math_helper.h"
#include "brake_rls.h"
#include "csv_helpers.h"

void BrakeSamples::addSample(int event_id, double time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, const brake_rls& rls, double fx_direct, double mu_direct)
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
	this->rls_state.push_back(rls);
	this->fx.push_back(rls.mu_hat * fz); // CONSULT: fx from mu or ax? can we use the difference for total drag function?
	this->fx_direct.push_back(fx_direct);
	this->mu_direct.push_back(mu_direct);
}

void BrakeSamples::addSample(string line)
{
	vector<string> parts = splitCSV(line);

    if (parts.size() != 17) return;

    int wheel_id = stoi(parts[12]);

    if (wheel_id < FRONT_LEFT || wheel_id > REAR_RIGHT)
        return;

    brake_rls rls;

    rls.addSample(stod(parts[13]), stod(parts[14]));

    addSample(
        stoi(parts[0]),             // event_id
        stod(parts[1]),             // time
        stod(parts[2]),             // SL
        stod(parts[3]),             // SR
        stod(parts[4]),             // radius
        stod(parts[5]),             // Vspeed
        stod(parts[6]),             // Wspeed
        stod(parts[7]),             // omega
        stod(parts[8]),             // ax
        stod(parts[10]),            // fz
        stod(parts[11]),            // b_pressure
        static_cast<tyre>(wheel_id),
        rls,
        stod(parts[15]),            // fx_direct
        stod(parts[16])             // mu_direct
    );
}
