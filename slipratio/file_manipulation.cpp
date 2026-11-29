#include "file_manipulation.h"
#include "constants.cpp"

inline string file_manipulation::stripBOM(const string& s) {
    if (s.size() >= 3 && (unsigned char)s[0] == 0xEF && (unsigned char)s[1] == 0xBB && (unsigned char)s[2] == 0xBF)
        return s.substr(3);
    return s;
}

int file_manipulation::findColByKey(const vector<string>& header, const vector<string>& keys)
{
    for (size_t i = 0; i < header.size(); i++) {
        for (const string& k : keys) {
            if (header[i].find(k) != string::npos) return (int)i;
        }
    }
    return -1;
}

vector<string> file_manipulation::parseCSVLine(const string& line) {
    vector<string> out;
    string cur;
    bool inQuotes = false;

    for (size_t i = 0; i < line.size(); i++) {
        char c = line[i];
        if (c == '"') {
            if (inQuotes && i + 1 < line.size() && line[i + 1] == '"') {
                cur.push_back('"');
                i++;
            }
            else {
                inQuotes = !inQuotes;
            }
        }
        else if (c == ',' && !inQuotes) {
            out.push_back(cur);
            cur.clear();
        }
        else {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

double file_manipulation::getSampleRate(vector<SparseChannel>& channels)
{
    double sampleRate = INTERPOLATION_SAMPLE_RATE_HZ;
    if (AUTO_DETECT_SAMPLE_RATE) 
    {
        // Use median delta from the channel with most samples
        vector<double> deltas;
        for (int ch = 0; ch < channels.size(); ch++) {
            if (ch == SPARSE_GEAR_CHANGE_TIME || ch == SPARSE_GEAR)
                continue;

            if (!channels[ch].empty() && channels[ch].times.size() > 1) 
            {
                for (size_t i = 1; i < channels[ch].times.size(); i++) 
                {
                    double dt = channels[ch].times[i] - channels[ch].times[i - 1];
                    if (dt > 0) deltas.push_back(dt);
                }

            }
		}

        if (!deltas.empty()) {
            sort(deltas.begin(), deltas.end());
            double medianDt = deltas[deltas.size() / 2];
            sampleRate = 1.0 / medianDt;
        }
    }
	return sampleRate;
}

vector<double> file_manipulation::generateUniformTimeGrid(double tStart, double tEnd, double sampleRateHz)
{
    vector<double> times;
    double dt = 1.0 / sampleRateHz;
    for (double t = tStart; t <= tEnd; t += dt) {
        times.push_back(t);
    }
    return times;
}

double computeLagCorrelation(const vector<double>& ref, const vector<double>& target, int lag,
    bool skipSpeedGate = false,
    const vector<bool>* cleanMask = nullptr) {
    if (ref.empty() || target.empty()) return -1e300;

    double sumRef = 0.0, sumTarget = 0.0;
    int count = 0;

    for (int i = 0; i < (int)ref.size(); i++) {
        int j = i + lag;
        if (j < 0 || j >= (int)target.size()) continue;

        // Skip samples flagged as unclean (braking, large yaw, etc.)
        if (cleanMask && i < (int)cleanMask->size() && !(*cleanMask)[i]) continue;

        double r = ref[i];
        double t = target[j];

        if (!isfinite(r) || !isfinite(t)) continue;
        if (!skipSpeedGate && (r < GPS_DELAY_MIN_SPEED_KPH || t < GPS_DELAY_MIN_SPEED_KPH)) continue;

        sumRef += r;
        sumTarget += t;
        count++;
    }

    if (count < GPS_DELAY_MIN_SAMPLES) return -1e300;

    double meanRef = sumRef / count;
    double meanTarget = sumTarget / count;

    double num = 0.0, denRef = 0.0, denTarget = 0.0;
    for (int i = 0; i < (int)ref.size(); i++) {
        int j = i + lag;
        if (j < 0 || j >= (int)target.size()) continue;

        if (cleanMask && i < (int)cleanMask->size() && !(*cleanMask)[i]) continue;

        double r = ref[i];
        double t = target[j];

        if (!isfinite(r) || !isfinite(t)) continue;
        if (!skipSpeedGate && (r < GPS_DELAY_MIN_SPEED_KPH || t < GPS_DELAY_MIN_SPEED_KPH)) continue;

        double dr = r - meanRef;
        double dt = t - meanTarget;
        num += dr * dt;
        denRef += dr * dr;
        denTarget += dt * dt;
    }

    if (denRef <= 0.0 || denTarget <= 0.0) return -1e300;

    return num / sqrt(denRef * denTarget);
}

vector<double> interpolateSparseChannel(const SparseChannel& sparse, const vector<double>& targetTimes, double defaultValue = 0.0) {
    vector<double> result(targetTimes.size(), defaultValue);

    if (sparse.empty()) {
        return result;
    }
    // TODO: review conditions - some should be NaN instead of holding a value
    
    // If only one sample, fill all with that value
    if (sparse.times.size() == 1) {
        fill(result.begin(), result.end(), sparse.values[0]);
        return result;
    }

    size_t srcIdx = 0;
    double lastValue = sparse.values[0];

    for (size_t i = 0; i < targetTimes.size(); i++) {
        double t = targetTimes[i];

        // Advance source index to find surrounding samples
        while (srcIdx < sparse.times.size() - 1 && sparse.times[srcIdx + 1] <= t) {
            srcIdx++;
            lastValue = sparse.values[srcIdx];
        }

        if (t <= sparse.times.front()) {
            // Before first sample - use first value
            result[i] = sparse.values.front();
        }
        else if (t >= sparse.times.back()) {
            // After last sample - use last value
            result[i] = sparse.values.back();
        }
        else if (srcIdx < sparse.times.size() - 1) {
            // Between samples - check for gap before interpolating
            double t0 = sparse.times[srcIdx];
            double t1 = sparse.times[srcIdx + 1];
            double v0 = sparse.values[srcIdx];
            double v1 = sparse.values[srcIdx + 1];

            if (t1 - t0 > MAX_INTERPOLATION_GAP_SEC) {
                // Gap too large: mark as invalid rather than hallucinating data
                result[i] = NAN;
            }
            else if (INTERPOLATION_METHOD_LINEAR) {
                double frac = (t - t0) / (t1 - t0);
                result[i] = v0 + frac * (v1 - v0);
            }
            else {
                // Nearest neighbor / sample-and-hold
                result[i] = v0;
            }
        }
        else {
            result[i] = lastValue;
        }
    }

    return result;
}

int file_manipulation::estimateGpsDelaySamples(const vector<double>& wheelSpeed,
    const vector<double>& gpsSpeed,
    const vector<double>& ax_mps2,
    double sampleRate,
    const vector<bool>& cleanMask = {}) {
    if (gpsSpeed.size() < GPS_DELAY_MIN_SAMPLES) return 0;

    int maxLagSamples = (int)round(GPS_DELAY_MAX_SEC * sampleRate);
    if (maxLagSamples <= 0) return 0;

    const vector<bool>* maskPtr = cleanMask.empty() ? nullptr : &cleanMask;

    double bestCorr = -1e300;
    int bestLag = 0;

    // Primary method: correlate with wheel speed (clean segments only)
    if (!wheelSpeed.empty() && wheelSpeed.size() == gpsSpeed.size()) {
        for (int lag = -maxLagSamples; lag <= maxLagSamples; lag++) {
            double corr = computeLagCorrelation(wheelSpeed, gpsSpeed, lag, false, maskPtr);
            if (corr > bestCorr) {
                bestCorr = corr;
                bestLag = lag;
            }
        }
    }
    // Fallback: correlate GPS derivative with acceleration (clean segments only)
    else if (!ax_mps2.empty() && ax_mps2.size() == gpsSpeed.size()) {
        // Compute GPS acceleration (derivative)
        vector<double> gpsAccel(gpsSpeed.size(), 0.0);
        for (size_t i = 1; i < gpsSpeed.size(); i++) {
            double dv_mps = (gpsSpeed[i] - gpsSpeed[i - 1]) * KPH_TO_MPS;
            gpsAccel[i] = dv_mps * sampleRate;
        }

        // Convert ax to km/h/s for comparison
        vector<double> axKph(ax_mps2.size(), 0.0);
        for (size_t i = 0; i < ax_mps2.size(); i++) {
            axKph[i] = ax_mps2[i] * MPS_TO_KPH;
        }

        for (int lag = -maxLagSamples; lag <= maxLagSamples; lag++) {
            double corr = computeLagCorrelation(axKph, gpsAccel, lag, true, maskPtr);
            if (corr > bestCorr) {
                bestCorr = corr;
                bestLag = lag;
            }
        }
    }

    return bestLag;
}

SparseChannel file_manipulation::correctGpsDelay(double* tMin, double* tMax, double sampleRate, int channel)
{
    // Build reference signals at uniform intervals for correlation
    vector<double> testTimeGrid = generateUniformTimeGrid(*tMin, *tMax, sampleRate);

    // Interpolate signals to uniform grid for correlation
    vector<double> wheelRef, axRef, gpsTest;

    if ((Filters[FILTER_FRONT_SPEEDS] && Filters[FILTER_REAR_SPEEDS]) && !SparseChannels[SPARSE_FL].empty() && !SparseChannels[SPARSE_FR].empty()) {
        // Primary: use front wheel speed as reference
        vector<double> fl = interpolateSparseChannel(SparseChannels[SPARSE_FL], testTimeGrid, 0.0);
        vector<double> fr = interpolateSparseChannel(SparseChannels[SPARSE_FR], testTimeGrid, 0.0);
        wheelRef.resize(testTimeGrid.size());
        for (size_t i = 0; i < testTimeGrid.size(); i++) {
            wheelRef[i] = 0.5 * (fl[i] + fr[i]);
        }
    }

    if (!SparseChannels[SPARSE_AX].empty()) {
        axRef = interpolateSparseChannel(SparseChannels[SPARSE_AX], testTimeGrid, 0.0);
    }

    gpsTest = interpolateSparseChannel(SparseChannels[channel], testTimeGrid, 0.0);

    // Build clean-segment mask: exclude braking events so the correlation is
    // not biased by wheel-speed drop (the very phenomenon we're measuring).
    // Mask is true for "clean" samples: no braking on either axle.
    vector<bool> cleanMask(testTimeGrid.size(), true);
    if (Filters[FILTER_FRONT_BRAKE] || Filters[FILTER_REAR_BRAKE]) {
        vector<double> bfInterp = interpolateSparseChannel(SparseChannels[SPARSE_BRAKE_FRONT], testTimeGrid, 0.0);
        vector<double> brInterp = interpolateSparseChannel(SparseChannels[SPARSE_BRAKE_REAR], testTimeGrid, 0.0);
        for (size_t mi = 0; mi < testTimeGrid.size(); mi++) {
            if (bfInterp[mi] > BRAKE_PRESSURE_ON_THRESHOLD ||
                brInterp[mi] > BRAKE_PRESSURE_ON_THRESHOLD) {
                cleanMask[mi] = false;
            }
        }
    }

    // Estimate delay using clean (non-braking) segments only
    int delaySamples = estimateGpsDelaySamples(wheelRef, gpsTest, axRef, sampleRate, cleanMask);
    double delaySeconds = delaySamples / sampleRate;

    cout << "Detected GPS delay: " << fixed << setprecision(3) << delaySeconds << " s ("
        << delaySamples << " samples @ " << setprecision(1) << sampleRate << " Hz)\n";

    if (fabs(delaySeconds) >= 0.01) {  // Only apply if significant (>10ms)
        // Shift GPS timestamps to compensate for delay
        // Positive delay means GPS is lagging -> shift timestamps BACK (subtract delay)
        for (size_t i = 0; i < SparseChannels[channel].times.size(); i++) {
            SparseChannels[channel].times[i] -= delaySeconds;
        }

        cout << "[OK] GPS timestamps shifted by " << setprecision(3) << -delaySeconds
            << " s to compensate\n";

        // Update time bounds if GPS data extends beyond previous range
        if (!SparseChannels[channel].times.empty()) {
            *tMin = min(*tMin, SparseChannels[channel].times.front());
            *tMax = max(*tMax, SparseChannels[channel].times.back());
        }
    }
    else {
        cout << "[OK] GPS delay negligible, no correction needed\n";
    }

    cout << "\n";
    return SparseChannels[channel];
}

FileContent file_manipulation::readFile()
{
    FileContent emptyContent;
    // ---- Read header ----
    ifstream in(INPUT_FILES_DIR + string("\\") + filename);
    if (!in.is_open()) {
        cerr << "Error: Cannot open file: " << filename << "\n";
        return emptyContent;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "Error: Empty file\n";
        return emptyContent;
    }

    vector<string> header = parseCSVLine(stripBOM(line));

    int cTime = findColByKey(header, { "Time" });
    int cAx = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax", "imu_rear_acceleration_x", "imu_rear_acceleration_x_trend" });
    int cFL = findColByKey(header, { "front_left_speed" });
    int cFR = findColByKey(header, { "front_right_speed" });
    int cRL = findColByKey(header, { "rear_left_speed" });
    int cRR = findColByKey(header, { "rear_right_speed" });
    int cGPSSpeed = findColByKey(header, { "speed_gps", "gps_speed" });
    int cRaceboxSpeed = findColByKey(header, { "speed_racebox" });
    int cBrakeFront = findColByKey(header, { "front_brake_pressure", "brake_front" });
    int cBrakeRear = findColByKey(header, { "rear_brake_pressure", "brake_rear" });
    int cRefSpeed = findColByKey(header, { "speed_ref_kph" });
	int cGyroZ = findColByKey(header, { "gyro_z", "gyroscope_racebox_z", "imu_rear_yaw_rate_z" });
	int cYawRateFront = findColByKey(header, { "yaw_rate_front", "yawrate_front" });
	int cYawRateRear = findColByKey(header, { "yaw_rate_rear", "yawrate_rear" });
	int cRPM = findColByKey(header, { "rpm" });
	int cTPS = findColByKey(header, { "throttle", "tps" });
	int cGear = findColByKey(header, { "gear" });
	int cGearChangeTime = findColByKey(header, { "gear_change_time" });

    // Input file integrity validation:
    if (cTime < 0) {
        cerr << "Error: Missing Time column\n";
        return emptyContent;
    }
    if (cAx < 0) {
        cerr << "Error: Missing accelerometer column (required for KF)\n";
        return emptyContent;
    }

    Filters[FILTER_FRONT_SPEEDS] = (cFL >= 0 && cFR >= 0);
    Filters[FILTER_REAR_SPEEDS] = (cRL >= 0 && cRR >= 0);
    Filters[FILTER_GPS_SPEED] = (cGPSSpeed >= 0);
    Filters[FILTER_RACEBOX_SPEED] = (cRaceboxSpeed >= 0);
    Filters[FILTER_FRONT_BRAKE] = (cBrakeFront >= 0);
    Filters[FILTER_REAR_BRAKE] = (cBrakeRear >= 0);
    Filters[FILTER_REF_SPEED] = (cRefSpeed >= 0);
    Filters[FILTER_YAW] = (cGyroZ >= 0 && cYawRateFront >= 0 && cYawRateRear >= 0);
    Filters[FILTER_RPM] = (cRPM >= 0);
    Filters[FILTER_TPS] = (cTPS >= 0);
    Filters[FILTER_GEAR] = (cGear >= 0 && cGearChangeTime >= 0);

    // TODO: make filters below functional (impact sth, e.g. save analysis scope or const analysis scope)

    // WOT data:
    if ((!Filters[FILTER_FRONT_SPEEDS] || !(Filters[FILTER_GPS_SPEED] || Filters[FILTER_RACEBOX_SPEED] || Filters[FILTER_REF_SPEED])) || !Filters[FILTER_TPS])
    {
        cerr << "Error: No reference speed for WOT event (either front wheels or Racebox/GPS) or TPS column not found\n";
        return emptyContent;
    }
	// braking data:
    if (!(Filters[FILTER_FRONT_SPEEDS] && Filters[FILTER_FRONT_BRAKE]) && !(Filters[FILTER_REAR_SPEEDS] && Filters[FILTER_REAR_BRAKE]) && !(Filters[FILTER_GPS_SPEED] || Filters[FILTER_RACEBOX_SPEED] || Filters[FILTER_REF_SPEED]))
    {
		cerr << "Error: No neccessary brake/wheel speed pairs or no reference speed for brake event\n";
        return emptyContent;
    }

	// ---- Read data rows ----
    double t0_ms = 0.0;
    bool haveT0 = false;
    double tMin = 1e30, tMax = -1e30;

    while (getline(in, line)) {
        if (line.empty()) continue;
        vector<string> row = parseCSVLine(line);

        if (cTime >= (int)row.size()) continue;
        double timeVal = stod(row[cTime]);

        if (!haveT0) { t0_ms = timeVal; haveT0 = true; }
        double tsec = (timeVal - t0_ms) / 1000.0;
        tMin = min(tMin, tsec);
        tMax = max(tMax, tsec);

        if (cAx < (int)row.size() && row[cAx] != "") {
            double axVal = stod(row[cAx]);
            SparseChannels[SPARSE_AX].addSample(tsec, axVal);
        }
        if (Filters[FILTER_FRONT_SPEEDS])
        {
            if (cFL >= 0 && cFL < (int)row.size() && row[cFL] != "")
                SparseChannels[SPARSE_FL].addSample(tsec, stod(row[cFL]));
            if (cFR >= 0 && cFR < (int)row.size() && row[cFR] != "")
                SparseChannels[SPARSE_FR].addSample(tsec, stod(row[cFR]));
        }
        if (Filters[FILTER_REAR_SPEEDS])
        {
            if (cRL >= 0 && cRL < (int)row.size() && row[cRL] != "")
                SparseChannels[SPARSE_RL].addSample(tsec, stod(row[cRL]));
            if (cRR >= 0 && cRR < (int)row.size() && row[cRR] != "")
                SparseChannels[SPARSE_RR].addSample(tsec, stod(row[cRR]));
        }
        if (Filters[FILTER_GPS_SPEED] && cGPSSpeed < (int)row.size() && row[cGPSSpeed] != "")
            SparseChannels[SPARSE_GPSSPEED].addSample(tsec, stod(row[cGPSSpeed]));
        if (Filters[FILTER_RACEBOX_SPEED] && cRaceboxSpeed < (int)row.size() && row[cRaceboxSpeed] != "")
            SparseChannels[SPARSE_RACEBOXSPEED].addSample(tsec, stod(row[cRaceboxSpeed]));
        if (Filters[FILTER_REF_SPEED] && cRefSpeed < (int)row.size() && row[cRefSpeed] != "")
            SparseChannels[SPARSE_REFSPEED].addSample(tsec, stod(row[cRefSpeed]));
        if (Filters[FILTER_FRONT_BRAKE] && cBrakeFront < (int)row.size() && row[cBrakeFront] != "")
            SparseChannels[SPARSE_BRAKE_FRONT].addSample(tsec, stod(row[cBrakeFront]));
        if (Filters[FILTER_REAR_BRAKE] && cBrakeRear < (int)row.size() && row[cBrakeRear] != "")
            SparseChannels[SPARSE_BRAKE_REAR].addSample(tsec, stod(row[cBrakeRear]));
        if (Filters[FILTER_GEAR])
        {
            if (cGear < (int)row.size() && row[cGear] != "")
                SparseChannels[SPARSE_GEAR].addSample(tsec, (int)round(stod(row[cGear])));
            if (cGearChangeTime < (int)row.size() && row[cGearChangeTime] != "")
                SparseChannels[SPARSE_GEAR_CHANGE_TIME].addSample(tsec, stod(row[cGearChangeTime]));
        }
        if (Filters[FILTER_RPM] && cRPM < (int)row.size() && row[cRPM] != "")
            SparseChannels[SPARSE_RPM].addSample(tsec, stod(row[cRPM]));
        if (Filters[FILTER_TPS] && cTPS < (int)row.size() && row[cTPS] != "")
            SparseChannels[SPARSE_TPS].addSample(tsec, stod(row[cTPS]));
        if (Filters[FILTER_YAW])
        {
            if (cGyroZ < (int)row.size() && row[cGyroZ] != "")
                SparseChannels[SPARSE_GYROZ].addSample(tsec, stod(row[cGyroZ]));
            if (cYawRateFront < (int)row.size() && row[cYawRateFront] != "")
                SparseChannels[SPARSE_YAWRATE_FRONT].addSample(tsec, stod(row[cYawRateFront]));  // In rad/s
            if (cYawRateRear < (int)row.size() && row[cYawRateRear] != "")
                SparseChannels[SPARSE_YAWRATE_REAR].addSample(tsec, stod(row[cYawRateRear]));  // In rad/s
        }
    }
    in.close();

	sampleRateHz = getSampleRate(SparseChannels);

	// ---- GPS delay auto-correction ----
    if (ENABLE_GPS_DELAY_AUTO_SYNC && Filters[FILTER_GPS_SPEED] && !SparseChannels[SPARSE_GPSSPEED].empty() && SparseChannels[SPARSE_GPSSPEED].times.size() >= GPS_DELAY_MIN_SAMPLES)
		SparseChannels[SPARSE_GPSSPEED] = correctGpsDelay(&tMin, &tMax, sampleRateHz, SPARSE_GPSSPEED);
    if (ENABLE_GPS_DELAY_AUTO_SYNC && Filters[FILTER_RACEBOX_SPEED] && !SparseChannels[SPARSE_RACEBOXSPEED].empty() && SparseChannels[SPARSE_RACEBOXSPEED].times.size() >= GPS_DELAY_MIN_SAMPLES)
        SparseChannels[SPARSE_RACEBOXSPEED] = correctGpsDelay(&tMin, &tMax, sampleRateHz, SPARSE_RACEBOXSPEED);
       
    // =========================
    // Interpolate sparse channels to uniform time grid
    // =========================
    
    // Generate uniform time grid
    vector<double> uniformTime = generateUniformTimeGrid(tMin, tMax, sampleRateHz);

    if (uniformTime.empty()) {
        cerr << "Failed to generate time grid for " << filename << "\n";
        return emptyContent; // TODO: emptyContent handling
    }

    FileContent fc;
    fc.time = uniformTime;
    fc.a_x = interpolateSparseChannel(SparseChannels[SPARSE_AX], uniformTime, 0.0);

    if (Filters[FILTER_FRONT_SPEEDS])
    {
        fc.front_left_speed = interpolateSparseChannel(SparseChannels[SPARSE_FL], uniformTime, 0.0);
		fc.front_right_speed = interpolateSparseChannel(SparseChannels[SPARSE_FR], uniformTime, 0.0);
    }
    if (Filters[FILTER_REAR_SPEEDS])
    {
		fc.rear_left_speed = interpolateSparseChannel(SparseChannels[SPARSE_RL], uniformTime, 0.0);
        fc.rear_right_speed = interpolateSparseChannel(SparseChannels[SPARSE_RR], uniformTime, 0.0);
    }
    if (Filters[FILTER_GPS_SPEED])
        fc.speed_gps = interpolateSparseChannel(SparseChannels[SPARSE_GPSSPEED], uniformTime, 0.0);
    if (Filters[FILTER_RACEBOX_SPEED])
		fc.speed_racebox = interpolateSparseChannel(SparseChannels[SPARSE_RACEBOXSPEED], uniformTime, 0.0);
    if (Filters[FILTER_REF_SPEED])
        fc.speed_ref = interpolateSparseChannel(SparseChannels[SPARSE_REFSPEED], uniformTime, 0.0);
    if (Filters[FILTER_FRONT_BRAKE])
        fc.front_brake_pressure = interpolateSparseChannel(SparseChannels[SPARSE_BRAKE_FRONT], uniformTime, 0.0);
    if (Filters[FILTER_REAR_BRAKE])
        fc.rear_brake_pressure = interpolateSparseChannel(SparseChannels[SPARSE_BRAKE_REAR], uniformTime, 0.0);
    if (Filters[FILTER_YAW])
    {
        fc.gyro_z = interpolateSparseChannel(SparseChannels[SPARSE_GYROZ], uniformTime, 0.0);
        fc.yaw_rate_front = interpolateSparseChannel(SparseChannels[SPARSE_YAWRATE_FRONT], uniformTime, 0.0);
        fc.yaw_rate_rear = interpolateSparseChannel(SparseChannels[SPARSE_YAWRATE_REAR], uniformTime, 0.0);
    }
    if (Filters[FILTER_RPM])
        fc.rpm = interpolateSparseChannel(SparseChannels[SPARSE_RPM], uniformTime, 0.0);
    if (Filters[FILTER_TPS])
        fc.tps = interpolateSparseChannel(SparseChannels[SPARSE_TPS], uniformTime, 0.0);
    if (Filters[FILTER_GEAR])
    {
        fc.gear_change_time = vector<double>(uniformTime.size(), 0.0);
        for (size_t si = 0; si < SparseChannels[SPARSE_GEAR_CHANGE_TIME].times.size(); si++) {
            // Find closest uniform time index for this sparse event
            double eventTime = SparseChannels[SPARSE_GEAR_CHANGE_TIME].times[si];
            double eventValue = SparseChannels[SPARSE_GEAR_CHANGE_TIME].values[si];

            // Binary search for closest index
            auto it = lower_bound(uniformTime.begin(), uniformTime.end(), eventTime);
            size_t idx = (it == uniformTime.end()) ? uniformTime.size() - 1 : distance(uniformTime.begin(), it);

            // Check if previous index is closer
            if (idx > 0 && (eventTime - uniformTime[idx - 1]) < (uniformTime[idx] - eventTime)) {
                idx--;
            }

            fc.gear_change_time[idx] = eventValue;
        }
        fc.gear = interpolateSparseChannel(SparseChannels[SPARSE_GEAR], uniformTime, 0.0);
    }
    return fc;
}

file_manipulation::file_manipulation(string newfilename)
{
    filename = newfilename;
    SparseChannels.assign(SPARSE_CHANNELS, SparseChannel{});
    Filters.assign(CHANNEL_FILTERS, false);
	data = readFile();
}

file_manipulation::~file_manipulation()
{
    SparseChannels.clear();
    Filters.clear();

    cout << "[Destructor] Cleaned up file: " << filename << "\n";
}

