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

void file_analysis::brakeSlipAnalysis(vector<state_sample>* samples, vector<bool>* filters, size_t n, vector<brakeState>* brakeEventState, double radius_rear, double radius_front, double Fz_rear, double Fz_front)
{
    for (int i = FRONT_LEFT; i <= REAR_RIGHT; i++)
    {
        if ((!(*filters)[FILTER_FRONT_SPEEDS] && (i == FRONT_LEFT || i == FRONT_RIGHT)) || (!(*filters)[FILTER_REAR_SPEEDS] && (i == REAR_LEFT || i == REAR_RIGHT))) continue;
        tyre current_tyre = static_cast<tyre>(i);
        size_t tyreIndex = static_cast<size_t>(current_tyre);
        if (isBrakingTyre(current_tyre, &(*samples)[n]))
        {
            axle axle = getAxle(current_tyre);
            double radius = (axle == FRONT) ? radius_front : radius_rear;
            double wheel_speed = 0.0, last_omega = 0.0;
            switch (current_tyre) {
            case FRONT_LEFT:
                wheel_speed = (*samples)[n].vFL;
                if (n > 0) last_omega = (*samples)[n - 1].omega_fl;
                break;
            case FRONT_RIGHT:
                wheel_speed = (*samples)[n].vFR;
                if (n > 0) last_omega = (*samples)[n - 1].omega_fr;
                break;
            case REAR_LEFT:
                wheel_speed = (*samples)[n].vRL;
                if (n > 0) last_omega = (*samples)[n - 1].omega_rl;
                break;
            case REAR_RIGHT:
                wheel_speed = (*samples)[n].vRR;
                if (n > 0) last_omega = (*samples)[n - 1].omega_rr;
                break;
            }
            double wheel_omega = (wheel_speed * KPH_TO_MPS) / R_NOMINAL_M;
            double fz_wheel = (axle == FRONT) ? Fz_front * 0.5 : Fz_rear * 0.5;
            double b_pressure = (axle == FRONT) ? (*samples)[n].brake_front : (*samples)[n].brake_rear;
            brake_rls last_rls = (*Car).getLastEstimations();

            if (!(*brakeEventState)[tyreIndex].isBraking)
            {
                (*brakeEventState)[tyreIndex].brakeEvent++;
                (*brakeEventState)[tyreIndex].isBraking = true;
            }

            (*Car).addBrakeSample((*brakeEventState)[tyreIndex].brakeEvent, (*samples)[n].time, (*samples)[n].SL, (*samples)[n].SR, radius, (*samples)[n].v, wheel_speed, wheel_omega, (*samples)[n].ax, fz_wheel, b_pressure, current_tyre, last_rls.mu_hat, last_rls.P, last_omega, sourceFile.getSampleRateHz());
        }
        else if ((*brakeEventState)[tyreIndex].isBraking)
            (*brakeEventState)[tyreIndex].isBraking = false;
    }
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
        if ((*Car).hasDownforce()) {
            F_down_front = (*Car).calcDownForce(samples[i].v, FRONT);
            F_down_rear = (*Car).calcDownForce(samples[i].v, REAR);
        }
        double fzF = (*Car).getMass() * G_MPS2 * ((*Car).getCgDistToRearM() / (*Car).getWheelbase()) - (*Car).getMass() * samples[i].ax * ((*Car).getCgHeight() / (*Car).getWheelbase()) + F_down_front;
        double fzR = (*Car).getMass() * G_MPS2 * ((*Car).getCgDistToFrontM() / (*Car).getWheelbase()) + (*Car).getMass() * samples[i].ax * ((*Car).getCgHeight() / (*Car).getWheelbase()) + F_down_rear;

        // TODO: log an error if any fz <= 0
        if (fzF <= 0.0) {
            fzF = 0;
        }
        if (fzR <= 0.0) {
            fzR = 0;
        }

        double rf = (*Car).calcLoadedRadius(fzF * 0.5);
        double rr = (*Car).calcLoadedRadius(fzR * 0.5);

		double omega_front = (samples[i].omega_fl + samples[i].omega_fr) * 0.5;
		double omega_rear = (samples[i].omega_rl + samples[i].omega_rr) * 0.5;

        samples[i].SL = (samples[i].vR / samples[i].v) - 1;
        samples[i].SR = (omega_rear * rr) / ((!filters[FILTER_FRONT_SPEEDS] ? samples[i].v : omega_front * rf)) - 1;
	
        // ----- state read: -----
		bool isWOT = (filters[FILTER_TPS] && samples[i].tps >= TPS_WOT_MIN) && (samples[i].v >= SPEED_WOT_MIN) && (samples[i].ax >= ACCEL_WOT_MIN);
        bool isCoast = !isWOT && (samples[i].v >= SPEED_COAST_MIN && samples[i].tps <= TPS_COAST_MAX && samples[i].ax >= DECEL_COAST_MIN && samples[i].ax <= DECEL_COAST_MAX) && (filters[FILTER_FRONT_BRAKE] && samples[i].brake_front == 0) && (filters[FILTER_REAR_BRAKE] && samples[i].brake_rear == 0);
        
        // filtering out gear-change events:
        gearChange = detectGC(&data, i);
        if (gearChange || checkFutureGC(&data, i))
        {
            int t_delta = data.time[i] - data.time[i - 1];
            if (gearChange > t_delta) gearChange -= t_delta;
            else gearChange = 0;
			continue; // TODO: log an error - gear change detected, sample rejected
        }

        // Check yaw rate from all sensors (convert rad/s to deg/s for consistency)
        // Reject if ANY sensor shows excessive yaw rate
        if (filters[FILTER_YAW] && (fabs(samples[i].gyro_z) > YAW_RATE_MAX
            || fabs(samples[i].yaw_rate_front * RAD_TO_DEG) > YAW_RATE_MAX
            || fabs(samples[i].yaw_rate_rear * RAD_TO_DEG) > YAW_RATE_MAX))
			continue; // TODO: log an error - excessive yaw rate, sample rejected

        // samples:
        if (isWOT) {
			double fx = (*Car).getMass() * samples[i].ax + (*Car).calcTotalDrag(samples[i].v); // CONSULT: should drag be added to or subtracted from the longitudinal force?
            (*Car).addWOTSample(samples[i].SL, samples[i].SR, rr, samples[i].v, samples[i].ax, fx, fzR);
        } 
        if (ENABLE_BRAKE_SLIP_ANALYSIS)
        {
			brakeSlipAnalysis(&samples, &filters, i, &brakeEventState, rr, rf, fzR, fzF);
        }
        if (isCoast && ADD_COASTDOWN_SAMPLES)
        {
            (*Car).addCoastdownSample(samples[i].v, (*Car).getMass() * samples[i].ax);
        }
    }
}
