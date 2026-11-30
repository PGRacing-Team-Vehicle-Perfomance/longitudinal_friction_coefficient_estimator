#include "car.h"

void car::addCoastdownSample(double speed, double force)
{
    coast_samples->addSample(speed, force);
}

bool car::fitTotalDragABC(const std::vector<double>& speeds, const std::vector<double>& forces, double& a, double& b, double& c)
{
    if (speeds.size() < 12) return false;

    double S0 = 0, S1 = 0, S2 = 0, S3 = 0, S4 = 0;
    double T0 = 0, T1 = 0, T2 = 0;

    for (size_t i = 0; i < speeds.size(); i++) {
        double x = speeds[i];
        double y = forces[i];
        double x2 = x * x;
        S0 += 1.0;
        S1 += x;
        S2 += x2;
        S3 += x2 * x;
        S4 += x2 * x2;

        T0 += y;
        T1 += x * y;
        T2 += x2 * y;
    }

    double M[3][3] = {
        {S0, S1, S2},
        {S1, S2, S3},
        {S2, S3, S4}
    };
    double bb[3] = { T0, T1, T2 };
    double xx[3];

    if (!solve3x3(M, bb, xx)) return false;

    a = xx[0];
    b = xx[1];
    c = xx[2];
    return true;
}

bool car::fitTotalDragAB(const std::vector<double>& speeds, const std::vector<double>& forces, double& a, double& b)
{
    if (speeds.size() < 6) return false;

    // Subtract known drag force from measured force
    // F_rolling = F_total - F_drag
    // Fit: F_rolling = A + B*v

    double S0 = 0, S1 = 0, S2 = 0;
    double T0 = 0, T1 = 0;

    for (size_t i = 0; i < speeds.size(); i++) {
        double x = speeds[i];
        double F_drag = this->calcDragForce(x);
        double F_rolling = forces[i] - F_drag;

        S0 += 1.0;
        S1 += x;
        S2 += x * x;

        T0 += F_rolling;
        T1 += x * F_rolling;
    }

    double M[2][2] = {
        {S0, S1},
        {S1, S2}
    };
    double bb[2] = { T0, T1 };
    double xx[2];

    if (!solve2x2(M, bb, xx)) return false;

    a = xx[0];
    b = xx[1];
    return true;
}

void car::addWOTSample(double SL, double SR, double radius, double speed, double ax, double fx, double fz)
{
    wot_samples->addSample(SL, SR, radius, speed, ax, fx, fz);
}

double car::calcDragForce(double speed)
{
    if (cda == NOT_DEFINED) return 0;
    double v_mps = speed * KPH_TO_MPS;

	return 0.5 * cda * AIR_DENSITY * v_mps * v_mps;
}

double car::calcTotalDrag(double speed) // TODO: check whether a, b, and (optionally) c should be still recomputed even when they exist - they aren't now
{
    if (drag_a == NOT_DEFINED)
    {
        if (cda == NOT_DEFINED)
            fitTotalDragABC(coast_samples->getSpeeds(), coast_samples->getFx(), drag_a, drag_b, drag_c);
        else
            fitTotalDragAB(coast_samples->getSpeeds(), coast_samples->getFx(), drag_a, drag_b);
    }
    if (cda == NOT_DEFINED)
    {
        return drag_a + drag_b * speed + drag_c * speed * speed;
    }
    else
		return drag_a + drag_b * speed + calcDragForce(speed); // opcjonalość wyliczenia (założenia oporów) vs fit funkcji i empiryczne dane
}

double car::calcDownForce(double speed)
{
    if (cla == NOT_DEFINED) return 0.0;
	double v_mps = speed * KPH_TO_MPS;

	return 0.5 * cla * AIR_DENSITY * v_mps * v_mps;
}

double car::calcDownForce(double speed, axle axle)
{
	if (cla == NOT_DEFINED) return 0.0;

	double aero_dist = axle == FRONT ? (aero_dist_front) : (1 - aero_dist_front);

    return calcDownForce(speed) * aero_dist;
}

void car::addBrakeSample(int event_id, double time, double SL, double SR, double radius, double Vspeed, double Wspeed, double omega, double ax, double fz, double b_pressure, tyre wheel, double mu_hatn_1, double Pn_1, double omegan_1, double dt, double fx_direct, double mu_direct)
{
    brake_samples->addSample(event_id, time, SL, SR, radius, Vspeed, Wspeed, omega, ax, fz, b_pressure, wheel, getMass(), mu_hatn_1, Pn_1, omegan_1, dt, fx_direct, mu_direct);
}

void car::exportSamples()
{
    /*for (auto sample : samples) {
        sample->exportSamplesToCSV(getName() + "-" + sample->getType() + ".csv");
    }*/
	ofstream out(getName() + "-BrakeSamples.csv");
	brake_samples->exportSamplesToCSV(out);
    out.close();

	out.open(getName() + "-WOTSamples.csv");
	wot_samples->exportSamplesToCSV(out);
	out.close();

	out.open(getName() + "-CoastSamples.csv");
	coast_samples->exportSamplesToCSV(out);
	out.close();
}

void car::printDetails() const
{
	cout << "----- Details for car: " << name << " -----\n";
	cout << "Mass: " << mass << " kg\n";
	cout << "Wheelbase: " << wheelbase << " m\n";
	cout << "CG Height: " << cg_height << " m\n";
	cout << "CG Dist Front: " << cg_dist_front * 100 << "%\n";
	if (cla != NOT_DEFINED) {
		cout << "Cla: " << cla << "\n";
		cout << "Aero Dist Front: " << aero_dist_front * 100 << "%\n";
	}
	if (cda != NOT_DEFINED) {
		cout << "CdA: " << cda << " m^2\n";
	}
	if (drag_a != NOT_DEFINED && drag_b != NOT_DEFINED) {
		cout << "Drag model: F_drag = " << drag_a << " + " << drag_b << " * v";
		if (drag_c != NOT_DEFINED) {
			cout << " + " << drag_c << " * v^2";
		}
		cout << "\n";
	}
	cout << "Brake Samples: " << brake_samples->getSampleCount() << "\n";
	cout << "WOT Samples: " << wot_samples->getSampleCount() << "\n";
	cout << "Coast Samples: " << coast_samples->getSampleCount() << "\n";
	cout << "-----------------------------\n";
}

bool car::exportCarData()
{
	ofstream out(getCarFilePath());
    if (!out.is_open()) return false;
    out << CAR_DATA_PARAMETERS << "\n";
	out << mass << "," << wheelbase << "," << cg_height << "," << cg_dist_front << "," << cla << "," << aero_dist_front << "," << cda << "\n";
	out << drag_a << "," << drag_b << "," << drag_c << "\n";
	
    out << CAR_DATA_WOT_SAMPLES << "\n";
	wot_samples->exportSamplesToCSV(out);

	out << CAR_DATA_BRAKE_SAMPLES << "\n";
	brake_samples->exportSamplesToCSV(out);

	out << CAR_DATA_COAST_SAMPLES << "\n";
	coast_samples->exportSamplesToCSV(out);
    
    out.close();
    return true;
}

double car::calcLoadedRadius(double Fz_wheel) {
    double r = R_EFF_A * (-1 * Fz_wheel) + R_EFF_B;
    //return max(R_NOMINAL_M, r); // TODO: check correctness
    return r; // TODO: check correctness
}