#include "file_analysis.h"

double file_analysis::detectGC(FileContent* data, size_t i)
{
    if (GEAR_CHANGE_FILTER_MODE == 0) return -1;

	double shift_time = data->gear_change_time[i];

	bool is_gear_change = (isfinite(shift_time) && shift_time > 0.0 && shift_time != NO_GEAR_CHANGE);
    
	if (!is_gear_change) return -1;

	if (GEAR_CHANGE_FILTER_MODE == 2 && is_gear_change)
		return MS_TO_SEC(shift_time) + GEAR_CHANGE_POST_SHIFT_FILTER_SEC;

    return GEAR_CHANGE_POST_SHIFT_FILTER_SEC;
}

bool file_analysis::checkFutureGC(FileContent* data, size_t i)
{
    // TODO: iterate through [GEAR_CHANGE_PRE_SHIFT_FILTER_SEC * 1000] time after i and check for gear change; if found -> true
    if (GEAR_CHANGE_FILTER_MODE == 0)
        return false;

    double t_end = data->time[i] + GEAR_CHANGE_PRE_SHIFT_FILTER_SEC;
	if (t_end > data->time.back()) t_end = data->time.back();
    for (size_t j = i; j < data->time.size() && data->time[j] <= t_end; j++)
        if (detectGC(data, j) >= 0) return true;
    return false;
}

bool file_analysis::isBrakingTyre(tyre tyre, state_sample* sample)
{
    axle axle = getAxle(tyre);
    bool pressure_on = (axle == FRONT) ? (sample->brake_front >= BRAKE_PRESSURE_ON_THRESHOLD) : (sample->brake_rear >= BRAKE_PRESSURE_ON_THRESHOLD);
    return pressure_on && sample->v >= SPEED_BRAKE_MIN;
}

void file_analysis::brakeSlipAnalysis(vector<state_sample>* samples, vector<bool>* filters, int n, vector<brakeState>* brakeEventState, double radius_rear, double radius_front, double Fz_rear, double Fz_front)
{
    if (n == 0) return;
    double dt = (*samples)[n].time - (*samples)[n - 1].time;

    double expected_dt = HZ_TO_S(sourceFile.getSampleRateHz());

    if (!isfinite(dt) || dt <= 0.0 || dt > expected_dt * 1.5)
    {
        for (auto& state : *brakeEventState) state.isBraking = false;
        return;
    }
    
    for (int i = FRONT_LEFT; i <= REAR_RIGHT; i++)
    {
        if ((!(*filters)[FILTER_FRONT_SPEEDS] && (i == FRONT_LEFT || i == FRONT_RIGHT)) || (!(*filters)[FILTER_REAR_SPEEDS] && (i == REAR_LEFT || i == REAR_RIGHT))) continue;
        tyre current_tyre = static_cast<tyre>(i);
        size_t tyreIndex = static_cast<size_t>(current_tyre);
        brakeState& state = (*brakeEventState)[tyreIndex];

        

        if (isBrakingTyre(current_tyre, &(*samples)[n]))
        {
            axle axle = getAxle(current_tyre);
            double radius = (axle == FRONT) ? radius_front : radius_rear;
            double wheel_speed = 0.0, last_omega = 0.0;
            switch (current_tyre) {
            case FRONT_LEFT:
                wheel_speed = (*samples)[n].vFL;
                last_omega = (*samples)[n - 1].omega_fl;
                break;
            case FRONT_RIGHT:
                wheel_speed = (*samples)[n].vFR;
                last_omega = (*samples)[n - 1].omega_fr;
                break;
            case REAR_LEFT:
                wheel_speed = (*samples)[n].vRL;
                last_omega = (*samples)[n - 1].omega_rl;
                break;
            case REAR_RIGHT:
                wheel_speed = (*samples)[n].vRR;
                last_omega = (*samples)[n - 1].omega_rr;
                break;
            }
            double wheel_omega = (wheel_speed * KPH_TO_MPS) / R_NOMINAL_M;
            if (!isfinite(wheel_omega) || !isfinite(last_omega)) continue;
            double fz_wheel = (axle == FRONT) ? Fz_front * 0.5 : Fz_rear * 0.5;
            double b_pressure = (axle == FRONT) ? (*samples)[n].brake_front : (*samples)[n].brake_rear;
            double mu_direct = direct_mu(fz_wheel, radius, wheel_omega, last_omega, b_pressure, axle, dt);
            double fx_direct = mu_direct * fz_wheel;

            if (!state.isBraking)
            {
                state.brakeEvent++;
                state.isBraking = true;

                state.rls.addSample(BRAKE_RLS_INITIAL_MU, BRAKE_RLS_INITIAL_P0);
            }

            if (!isfinite(mu_direct))
            {
                state.isBraking = false;
                continue;
            }
            
            state.rls.addSample(fz_wheel, state.rls.mu_hat, radius, axle, state.rls.P, wheel_omega, last_omega, b_pressure, dt);

            if (!isfinite(state.rls.mu_hat) || !isfinite(state.rls.P))
            {
                state.isBraking = false;
                continue;
            }

            double SL, SR;
            if ((*samples)[n].v != 0.0)
            {
                SL = (wheel_speed / (*samples)[n].v) - 1;
				SR = ((wheel_omega * radius) / ((*samples)[n].v * KPH_TO_MPS)) - 1;
            }
            else SL = 0, SR = 0;

            if (SL <= -1 || SR <= -1)
            {
				state.isBraking = false;
				continue;
            }

            (*Car).addBrakeSample(state.brakeEvent, (*samples)[n].time, SL, SR, radius, (*samples)[n].v, wheel_speed, wheel_omega, (*samples)[n].ax, fz_wheel, b_pressure, current_tyre, state.rls, fx_direct, mu_direct);
        }
        else if (state.isBraking)
            state.isBraking = false;
    }
}

void file_analysis::exportLog()
{
	ofstream logFile(logFilePath());
	if (!logFile.is_open()) {
		cerr << "Error opening log file for writing: " << logFilePath() << endl;
		return;
	}
	logFile << "File Analysis Log for " << sourceFile.getFilename() << ", Car: " << (*Car).getName() << "\n";
	logFile << ERROR_NEGATIVE_FZ << " - Negative Vertical Load (Fz <= 0)\n";
	logFile << ERROR_GEAR_CHANGE << " - Gear Change Detected\n";
	logFile << ERROR_EXCESSIVE_YAW << " - Excessive Yaw Rate\n";
	logFile << ERROR_NO_REAR_WHEEL_SPEED << " - No Rear Wheel Speed\n";
	logFile << ERROR_NO_VEHICLE_SPEED << " - No Vehicle Speed\n";
    logFile << "-----\n";
	logFile << "Error Type,Count,Example Timestamps (ms)\n";
	for (int i = 0; i < ERROR_TYPES_COUNT; i++) {
		logFile << i << "," << logLines[i][0] << ",";
		for (size_t j = 1; j < logLines[i].size(); j++) {
			logFile << logLines[i][j] << ",";
		}
		logFile << "\n";
	}
	logFile.close();
}

void file_analysis::stateGateway()
{
	FileContent data = sourceFile.getFileContent();
	vector<bool> filters = sourceFile.getFilters();
    vector<state_sample> samples;
    double gearChange = 0;
	vector<brakeState> brakeEventState(4);
    int sample_idx = -1;

    for (size_t i = 0; i < data.time.size(); i++)
    {
        // ----- state read: -----

        state_sample sample;
        if (!sample.addSample(data, i, filters, logLines)) continue;
        samples.push_back(sample);
        sample_idx++;

        // ----- state compute: -----
        double F_down_front = 0.0, F_down_rear = 0.0, F_drag = 0.0;
        if ((*Car).hasDownforce()) {
            F_down_front = (*Car).calcDownForce(samples[sample_idx].v, FRONT);
            F_down_rear = (*Car).calcDownForce(samples[sample_idx].v, REAR);
        }
        double fz_total = (*Car).getMass() * G_MPS2; // TODO: car fx
        double fzF = (*Car).getMass() * G_MPS2 * ((*Car).getCgDistToRearM() / (*Car).getWheelbase()) - (*Car).getMass() * samples[sample_idx].ax * ((*Car).getCgHeight() / (*Car).getWheelbase()) + F_down_front;
        double fzR = (*Car).getMass() * G_MPS2 * ((*Car).getCgDistToFrontM() / (*Car).getWheelbase()) + (*Car).getMass() * samples[sample_idx].ax * ((*Car).getCgHeight() / (*Car).getWheelbase()) + F_down_rear;

        if (fzF <= 0.0) {
            fzF = 0;
            logLines[ERROR_NEGATIVE_FZ][0]++;
            logLines[ERROR_NEGATIVE_FZ].push_back(sample.time);
            for (auto& state : brakeEventState)
                state.isBraking = false;
            continue;
        }
        if (fzR <= 0.0) {
            fzR = 0;
            logLines[ERROR_NEGATIVE_FZ][0]++;
            logLines[ERROR_NEGATIVE_FZ].push_back(sample.time);
            for (auto& state : brakeEventState)
                state.isBraking = false;
            continue;
        }

        double rf = (*Car).calcLoadedRadius(fzF * 0.5);
        double rr = (*Car).calcLoadedRadius(fzR * 0.5);

        double omega_front = (samples[sample_idx].omega_fl + samples[sample_idx].omega_fr) * 0.5;
        double omega_rear = (samples[sample_idx].omega_rl + samples[sample_idx].omega_rr) * 0.5;

        if (samples[sample_idx].v != 0)
            samples[sample_idx].SL = (samples[sample_idx].vR / samples[sample_idx].v) - 1; // TODO: check effective radius definition
        if (!filters[FILTER_FRONT_SPEEDS] ? samples[sample_idx].v != 0 : omega_front != 0)
            samples[sample_idx].SR = (omega_rear * rr) / ((!filters[FILTER_FRONT_SPEEDS] ? samples[sample_idx].v * KPH_TO_MPS : omega_front * rf)) - 1;

        // ----- state read: -----
        bool isWOT = (filters[FILTER_TPS] && samples[sample_idx].tps >= TPS_WOT_MIN) && (samples[sample_idx].v >= SPEED_WOT_MIN) && (samples[sample_idx].ax >= ACCEL_WOT_MIN);
        bool isCoast = !isWOT && (samples[sample_idx].v >= SPEED_COAST_MIN && samples[sample_idx].tps <= TPS_COAST_MAX && samples[sample_idx].ax >= DECEL_COAST_MIN && samples[sample_idx].ax <= DECEL_COAST_MAX) && (filters[FILTER_FRONT_BRAKE] && samples[sample_idx].brake_front == 0) && (filters[FILTER_REAR_BRAKE] && samples[sample_idx].brake_rear == 0);

        // filtering out gear-change events:
        if (filters[FILTER_GEAR]) 
        {
            double t_delta = 0.0;

            if (i > 0) t_delta = data.time[i] - data.time[i - 1];

            gearChange = max(0.0, gearChange - t_delta);

            double detectedGC = detectGC(&data, i);

            gearChange = max(gearChange, detectedGC);

            if (gearChange > 0.0 || checkFutureGC(&data, i))
            {
                logLines[ERROR_GEAR_CHANGE][0]++;
                logLines[ERROR_GEAR_CHANGE].push_back(sample.time);

                for (auto& state : brakeEventState)
                    state.isBraking = false;

                continue;
            }
        }

        // Check yaw rate from all sensors (convert rad/s to deg/s for consistency)
        // Reject if ANY sensor shows excessive yaw rate

        if (filters[FILTER_YAW] && (fabs(samples[sample_idx].gyro_z) > YAW_RATE_MAX
            || fabs(samples[sample_idx].yaw_rate_front * RAD_TO_DEG) > YAW_RATE_MAX
            || fabs(samples[sample_idx].yaw_rate_rear * RAD_TO_DEG) > YAW_RATE_MAX))
        {
			logLines[ERROR_EXCESSIVE_YAW][0]++;
			logLines[ERROR_EXCESSIVE_YAW].push_back(sample.time);

            for (auto& state : brakeEventState)
                state.isBraking = false;
            continue;
        }
			
            
        // samples:
        if (isWOT) {
			double fx_tyre = (*Car).getMass() * samples[sample_idx].ax /* * G_MPS2 + (*Car).calcTotalDrag(samples[sample_idx].v)*/; // CONSULT: should drag be added to the longitudinal force? yes
            (*Car).addWOTSample(samples[sample_idx].SL, samples[sample_idx].SR, rr, samples[sample_idx].v, samples[sample_idx].ax, fx_tyre, fzR);
        } 
        if (ENABLE_BRAKE_SLIP_ANALYSIS)
        {
			brakeSlipAnalysis(&samples, &filters, sample_idx, &brakeEventState, rr, rf, fzR, fzF);
        }
        if (isCoast && ADD_COASTDOWN_SAMPLES)
        {
            (*Car).addCoastdownSample(samples[sample_idx].v, (*Car).getMass() * samples[sample_idx].ax);
        }
    }
	exportLog();
}
