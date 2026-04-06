#include "file_analysis.h"

void file_analysis::stateGateway()
{
	FileContent data = sourceFile.getFileContent();
	vector<bool> filters = sourceFile.getFilters();

	for (size_t i = 0; i < data.time.size(); i++)
	{
        // ----- state read: -----

		double ax = data.a_x[i];
		double v = 0, vF = 0, vR = 0, vFL = 0, vFR = 0, vRL = 0, vRR = 0;
        double omega_rear = 0, omega_front = 0;
        double slipRel = NAN, slipRL = NAN;

        if (filters[FILTER_REAR_SPEEDS]) {
			vRR = data.rear_right_speed[i];
			vRL = data.rear_left_speed[i];
            vR = 0.5 * (vRR + vRL);  // rear axle mean
            double omega_rear = (vR * KPH_TO_MPS) / R_NOMINAL_M;   // rad/s
        }
        else // TODO: log an error - rear wheels must exist for the program to function
            continue ;

        double brake_front = 0.0, brake_rear = 0.0;
        if (filters[FILTER_FRONT_BRAKE]) {
            brake_front = data.front_brake_pressure[i];
        }
        if (filters[FILTER_REAR_BRAKE]) {
            brake_rear = data.rear_brake_pressure[i];
        }

        if (filters[FILTER_FRONT_SPEEDS]) {
			vFR = data.front_right_speed[i];
			vFL = data.front_left_speed[i];
            vF = 0.5 * (vFR + vFL);  // front axle mean
            double omega_front = (vF * KPH_TO_MPS) / R_NOMINAL_M;  // rad/s
            if (brake_front == 0.0 && brake_rear == 0.0)
                v = vF;
        }
        if (!filters[FILTER_FRONT_SPEEDS] || ENABLE_BRAKE_SLIP_ANALYSIS) {
            if (USE_RACEBOX_GPS_SPEED) {
                if (filters[FILTER_RACEBOX_SPEED]) {
					v = data.speed_racebox[i];
                }
                else if (filters[FILTER_GPS_SPEED]) {
					v = data.speed_gps[i];
                }
                else if (filters[FILTER_REF_SPEED]) {
					v = data.speed_ref[i];
                }
				else // TODO: log an error - some reference speed must exist for the program to function
                    continue;
            }
            else {
                if (filters[FILTER_GPS_SPEED]) {
                    v = data.speed_gps[i];
                }
                else if (filters[FILTER_RACEBOX_SPEED]) {
                    v = data.speed_racebox[i];
                }
                else if (filters[FILTER_REF_SPEED]) {
                    v = data.speed_ref[i];
                }
                else // TODO: log an error - some reference speed must exist for the program to function
					continue;
            }
        }

        // ----- state compute: -----
		double F_down_front = 0.0, F_down_rear = 0.0, F_drag = 0.0;
        if (Car.hasDownforce()) {
            F_down_front = Car.calcDownForce(v, FRONT);
            F_down_rear = Car.calcDownForce(v, REAR);
        }
        double fzF = Car.getMass() * G_MPS2 * (Car.getCgDistToRearM() / Car.getWheelbase())
                - Car.getMass() * ax * (Car.getCgHeight() / Car.getWheelbase()) + F_down_front;
        double fzR = Car.getMass() * G_MPS2 * (Car.getCgDistToFrontM() / Car.getWheelbase())
                + Car.getMass() * ax * (Car.getCgHeight() / Car.getWheelbase()) + F_down_rear;

        // TODO: log an error if any fz <= 0
        if (fzF <= 0.0) {
            fzF = 0;
        }
        if (fzR <= 0.0) {
            fzR = 0;
        }

        double rf = Car.calcEffectiveRadius(fzF * 0.5);
        double rr = Car.calcEffectiveRadius(fzR * 0.5);

        slipRel = (vR / v) - 1;
		slipRL = (omega_rear * rr) / ((filters[FILTER_FRONT_SPEEDS] ? v : omega_front * rf)) - 1;
	
        // ----- state read: -----
		bool isWOT = (filters[FILTER_TPS] && data.tps[i] >= TPS_WOT_MIN) && (v >= SPEED_WOT_MIN) && (ax >= ACCEL_WOT_MIN);
		bool isBraking = false;
        if (ENABLE_BRAKE_SLIP_ANALYSIS)
            isBraking = (brake_front >= BRAKE_PRESSURE_ON_THRESHOLD) || (brake_rear >= BRAKE_PRESSURE_ON_THRESHOLD) && v >= SPEED_BRAKE_MIN;
        
        if (isWOT) {
			double fx = 0.0; // TODO: compute longitudinal force
            // TODO: before adding a sample go through [before_gc_time_filter] time and check whether gear change happens close enough in the future to reject the sample
            Car.addWOTSample(slipRel, slipRL, v, ax, fx, fzR);
        }
        if (isBraking) {
            // TODO: enter RLS kiencke braking state for each tyre
		}
    }
}
