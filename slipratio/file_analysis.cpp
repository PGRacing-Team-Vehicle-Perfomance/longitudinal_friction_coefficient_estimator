#pragma once
#include "file_analysis.h"

int file_analysis::detectGC(FileContent* data, size_t i)
{
    if (GEAR_CHANGE_FILTER_MODE == 2) {
        if (data->gear_change_time[i] != 0 && data->gear_change_time[i] != NO_GEAR_CHANGE)
            return data->gear_change_time[i] + GEAR_CHANGE_POST_SHIFT_FILTER_SEC * SEC_TO_MS;
        else if (data->gear[i] != data->gear[i - 1])
            return GEAR_CHANGE_POST_SHIFT_FILTER_SEC * SEC_TO_MS; // + GEAR_CHANGE_POST_SHIFT_FILTER_SEC*SEC_TO_MS ??
    }
    else if (GEAR_CHANGE_FILTER_MODE == 1)
        if (data->gear_change_time[i] != 0 || data->gear[i] != data->gear[i - 1])
            return GEAR_CHANGE_POST_SHIFT_FILTER_SEC * SEC_TO_MS;
    return 0;
}

bool file_analysis::checkFutureGC(FileContent* data, size_t i)
{
    // TODO: iterate through [GEAR_CHANGE_PRE_SHIFT_FILTER_SEC * 1000] time after i and check for gear change; if found -> true
    int t_start = data->time[i], t_end = t_start + (GEAR_CHANGE_PRE_SHIFT_FILTER_SEC * SEC_TO_MS);
    for (size_t j = i; data->time[j] <= t_end; j++)
        if (detectGC(data, j)) return true;
    return false;
}

bool file_analysis::isBrakingTyre(tyre tyre, state_sample* sample)
{
    axle axle = getAxle(tyre);
    bool pressure_on = (axle == FRONT) ? (sample->brake_front >= BRAKE_PRESSURE_ON_THRESHOLD) : (sample->brake_rear >= BRAKE_PRESSURE_ON_THRESHOLD);
    return pressure_on && sample->v >= SPEED_BRAKE_MIN;
}

void file_analysis::stateGateway()
{
	FileContent data = sourceFile.getFileContent();
	vector<bool> filters = sourceFile.getFilters();
    vector<state_sample> samples;
    int gearChange = 0;
	vector<brakeState> brakeEventState(4);

	for (size_t i = 0; i < data.time.size(); i++)
	{
        // ----- state read: -----

		state_sample sample;
		if (!sample.addSample(data, i, filters)) continue;
        samples.push_back(sample);

        // ----- state compute: -----
		double F_down_front = 0.0, F_down_rear = 0.0, F_drag = 0.0;
        if (Car.hasDownforce()) {
            F_down_front = Car.calcDownForce(samples[i].v, FRONT);
            F_down_rear = Car.calcDownForce(samples[i].v, REAR);
        }
        double fzF = Car.getMass() * G_MPS2 * (Car.getCgDistToRearM() / Car.getWheelbase())
                - Car.getMass() * samples[i].ax * (Car.getCgHeight() / Car.getWheelbase()) + F_down_front;
        double fzR = Car.getMass() * G_MPS2 * (Car.getCgDistToFrontM() / Car.getWheelbase())
                + Car.getMass() * samples[i].ax * (Car.getCgHeight() / Car.getWheelbase()) + F_down_rear;

        // TODO: log an error if any fz <= 0
        if (fzF <= 0.0) {
            fzF = 0;
        }
        if (fzR <= 0.0) {
            fzR = 0;
        }

        double rf = Car.calcLoadedRadius(fzF * 0.5);
        double rr = Car.calcLoadedRadius(fzR * 0.5);

		double omega_front = (samples[i].omega_fl + samples[i].omega_fr) * 0.5;
		double omega_rear = (samples[i].omega_rl + samples[i].omega_rr) * 0.5;

        samples[i].SL = (samples[i].vR / samples[i].v) - 1;
        samples[i].SR = (omega_rear * rr) / ((!filters[FILTER_FRONT_SPEEDS] ? samples[i].v : omega_front * rf)) - 1;
	
        // ----- state read: -----
		bool isWOT = (filters[FILTER_TPS] && data.tps[i] >= TPS_WOT_MIN) && (samples[i].v >= SPEED_WOT_MIN) && (samples[i].ax >= ACCEL_WOT_MIN);
		bool isBraking = false;
       
        
        // filtering out gear-change events:
        gearChange = detectGC(&data, i);
        if (gearChange || checkFutureGC(&data, i))
        {
            int t_delta = data.time[i] - data.time[i - 1];
            if (gearChange > t_delta) gearChange -= t_delta;
            else gearChange = 0;
            continue;
        }

        // samples:
        if (isWOT) {
			double fx = Car.getMass() * samples[i].ax + Car.calcTotalDrag(samples[i].v); // CONSULT: should drag be added to or subtracted from the longitudinal force?
            Car.addWOTSample(samples[i].SL, samples[i].SR, samples[i].v, samples[i].ax, fx, fzR);
        } 
        if (ENABLE_BRAKE_SLIP_ANALYSIS) // TODO: this overall "gateway" function is too long: try to divide into smaller ones
        {
            for (int i = FRONT_LEFT; i <= REAR_RIGHT; i++)
            {
				if ((!filters[FILTER_FRONT_SPEEDS] && (i == FRONT_LEFT || i == FRONT_RIGHT)) || (!filters[FILTER_REAR_SPEEDS] && (i == REAR_LEFT || i == REAR_RIGHT))) continue;
                tyre current_tyre = static_cast<tyre>(i);
                if (isBrakingTyre(current_tyre, &samples[i]))
                {
                    axle axle = getAxle(current_tyre);
                    double radius = (axle == FRONT) ? rf : rr;
                    double wheel_speed, last_omega;
                    switch (current_tyre) {
                    case FRONT_LEFT:
                        wheel_speed = samples[i].vFL;
                        if (i > 0) last_omega = samples[i - 1].omega_fl;
                        break;
                    case FRONT_RIGHT:
                        wheel_speed = samples[i].vFR;
						if (i > 0) last_omega = samples[i - 1].omega_fr;
                        break;
                    case REAR_LEFT:
                        wheel_speed = samples[i].vRL;
                        if (i > 0) last_omega = samples[i - 1].omega_rl;
                        break;
                    case REAR_RIGHT:
                        wheel_speed = samples[i].vRR;
						if (i > 0) last_omega = samples[i - 1].omega_rr;
                        break;
                    }
                    double wheel_omega = (wheel_speed * KPH_TO_MPS) / R_NOMINAL_M;
                    double fz_wheel = (axle == FRONT) ? fzF * 0.5 : fzR * 0.5;
					double b_pressure = (axle == FRONT) ? samples[i].brake_front : samples[i].brake_rear;
					brake_rls last_rls = Car.getLastEstimations();

                    if (!brakeEventState[current_tyre].isBraking)
                    {
                        brakeEventState[current_tyre].brakeEvent++;
                        brakeEventState[current_tyre].isBraking = true;
                    }

                    Car.addBrakeSample(brakeEventState[current_tyre].brakeEvent, samples[i].time, samples[i].SL, samples[i].SR, radius, samples[i].v, wheel_speed, wheel_omega, samples[i].ax, fz_wheel, b_pressure, current_tyre, last_rls.mu_hat, last_rls.P, last_omega, sourceFile.getSampleRateHz());
                }
                else if (brakeEventState[current_tyre].isBraking)
                    brakeEventState[current_tyre].isBraking = false;
            }
        }
    }
}
