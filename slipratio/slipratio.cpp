#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>

using namespace std;

// =========================
// USER CONSTANTS (EDIT THESE)
// =========================

// Input units
#define SPEED_INPUT_IS_KPH 1          // 1 if wheel speed channels are in km/h, 0 if already m/s
#define ACCEL_INPUT_IS_G   1          // 1 if accelerometer_racebox_x is in g, 0 if m/s^2

// Vehicle parameters (set these!)
#define VEHICLE_MASS_KG    280.0 // 210 car + 70 driver
#define WHEELBASE_M        1.528
#define CG_HEIGHT_M        0.33
#define CG_TO_FRONT_M      0.9015       // distance from CG to front axle (Lf)
#define CG_TO_REAR_M       (WHEELBASE_M - CG_TO_FRONT_M) // Lr

// Rotational inertia equivalence (simple)
// m_eq = m * (1 + ROT_MASS_FRAC)
#define ROT_MASS_FRAC      0.03

// Tire effective rolling radius model: R_eff(Fz) = R_EFF_A * Fz_wheel + R_EFF_B
// Empirical fit: R_eff = 2e-5 * Fz + 0.211
#define R_EFF_A            2.0e-5     // slope (m/N)
#define R_EFF_B            0.211      // intercept (m)
#define R_MIN_M            0.150      // clamp so you don't create unrealistic radii

// Slip computation guards
#define EPS_SPEED_KPH      1        // below this vehicle speed we avoid slip ratio explosion
#define MIN_SPEED_FOR_FX   5        // only compute Fx/slip curves above this speed (km/h)

// Segment detection thresholds
#define TPS_WOT_MIN        90.0       // WOT segment definition
#define TPS_COAST_MAX      2.0        // coastdown detection threshold
#define COAST_MIN_SPEED    5.0       // only trust coastdown above this speed (km/h) 
#define COAST_MIN_DECEL    -0.05      // must be decelerating at least a little (m/s^2)
#define COAST_MAX_DECEL    -5.0       // ignore huge braking events (m/s^2), keep it "coast-ish"

// Binning settings
#define SLIP_REL_BIN_W     0.01       // slip ratio bin width
#define SLIP_REL_MIN       -0.20
#define SLIP_REL_MAX       1.00

#define SLIP_DIFF_BIN_W    0.75       // (km/h) bin width for differential slip
#define SLIP_DIFF_MIN      -100.0      // km/h 
#define SLIP_DIFF_MAX      120.0      // km/h

#define SPEED_BIN_W        5.0        // (km/h) speed bin width for optimal slip map
#define SPEED_MIN_BIN      0.0
#define SPEED_MAX_BIN      220.0      // km/h

// Output filenames (predefined)
#define OUT_SAMPLES_FILE           "out_samples_with_fx_and_slip.csv"
#define OUT_FX_VS_SLIP_REL_FILE    "out_fx_vs_slip_relative_bins.csv"
#define OUT_FX_VS_SLIP_DIFF_FILE   "out_fx_vs_slip_differential_bins.csv"
#define OUT_OPT_SLIP_VS_SPEED_FILE "out_optimal_slip_vs_speed_bins.csv"

// Gravity
#define G_MPS2 9.80665

// Unit conversion
#define MPS_TO_KPH 3.6
#define KPH_TO_MPS (1.0 / 3.6)

// =========================
// Tire radius helper
// =========================

// Compute effective rolling radius from wheel vertical load (N)
// R_eff(Fz) = R_EFF_A * Fz + R_EFF_B
static inline double calcEffectiveRadius(double Fz_wheel) {
    double r = R_EFF_A * Fz_wheel + R_EFF_B;
    return max(R_MIN_M, r);
}

// =========================
// CSV parsing helpers
// =========================

static inline string stripBOM(const string& s) {
    if (s.size() >= 3 && (unsigned char)s[0] == 0xEF && (unsigned char)s[1] == 0xBB && (unsigned char)s[2] == 0xBF)
        return s.substr(3);
    return s;
}

static vector<string> parseCSVLine(const string& line) {
    vector<string> out;
    string cur;
    bool inQuotes = false;

    for (size_t i = 0; i < line.size(); i++) {
        char c = line[i];
        if (c == '"') {
            // handle escaped quotes ""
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

static bool toDouble(const string& s, double& v) {
    string t = s;
    // trim spaces
    while (!t.empty() && isspace((unsigned char)t.front())) t.erase(t.begin());
    while (!t.empty() && isspace((unsigned char)t.back())) t.pop_back();
    if (t.empty()) return false;
    try {
        v = stod(t);
        return true;
    }
    catch (...) {
        return false;
    }
}

static int findColByKey(const vector<string>& header, const vector<string>& keys) {
    // Try to find by substring match (works for your "value {key="..."}" headers)
    for (size_t i = 0; i < header.size(); i++) {
        for (const string& k : keys) {
            if (header[i].find(k) != string::npos) return (int)i;
        }
    }
    return -1;
}

// =========================
// Simple 3x3 solver (Gaussian elimination)
// =========================

static bool solve3x3(double A[3][3], double b[3], double x[3]) {
    // Augmented matrix
    double M[3][4];
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) M[r][c] = A[r][c];
        M[r][3] = b[r];
    }

    for (int col = 0; col < 3; col++) {
        // pivot
        int pivot = col;
        for (int r = col + 1; r < 3; r++) {
            if (fabs(M[r][col]) > fabs(M[pivot][col])) pivot = r;
        }
        if (fabs(M[pivot][col]) < 1e-12) return false;
        if (pivot != col) {
            for (int c = col; c < 4; c++) swap(M[col][c], M[pivot][c]);
        }

        // normalize
        double div = M[col][col];
        for (int c = col; c < 4; c++) M[col][c] /= div;

        // eliminate
        for (int r = 0; r < 3; r++) {
            if (r == col) continue;
            double factor = M[r][col];
            for (int c = col; c < 4; c++) M[r][c] -= factor * M[col][c];
        }
    }

    x[0] = M[0][3];
    x[1] = M[1][3];
    x[2] = M[2][3];
    return true;
}

// Fit road load coefficients for F = A + B*v + C*v^2 from coastdown points
// Note: v is in km/h, coefficients are adjusted accordingly
static bool fitRoadLoadABC(const vector<double>& v_kph, const vector<double>& F, double& A0, double& B0, double& C0) {
    if (v_kph.size() < 12) return false;

    // Normal equations for quadratic regression
    double S0 = 0, S1 = 0, S2 = 0, S3 = 0, S4 = 0;
    double T0 = 0, T1 = 0, T2 = 0;

    for (size_t i = 0; i < v_kph.size(); i++) {
        double x = v_kph[i];
        double y = F[i];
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

    A0 = xx[0];
    B0 = xx[1];
    C0 = xx[2];
    return true;
}

// =========================
// Main
// =========================

int main() {
    // =========================
    // INPUT FILE IMPORT (uncomment ONE line at a time)
    // Template:
    // ifstream in("path/to/your_export.csv");  // <-- uncomment only one import line at a time
    // =========================

    // ifstream in("my_run_export.csv");
    ifstream in("telemetry10_1537.csv");
    // ifstream in("telemetry25_1736.csv");
    // ifstream in("telemetry_04-10.csv");
    // ifstream in("telemetry_08-13.csv");
    // ifstream in("telemetr_02-08.csv");
    // ifstream in("another_run_export.csv");

    if (!in.is_open()) {
        cerr << "Failed to open input CSV. Check filename/path.\n";
        return 1;
    }

    // Outputs (predefined)
    ofstream outSamples(OUT_SAMPLES_FILE);
    ofstream outSlipRelBins(OUT_FX_VS_SLIP_REL_FILE);
    ofstream outSlipDiffBins(OUT_FX_VS_SLIP_DIFF_FILE);
    ofstream outOptSlipSpeed(OUT_OPT_SLIP_VS_SPEED_FILE);

    if (!outSamples.is_open() || !outSlipRelBins.is_open() || !outSlipDiffBins.is_open() || !outOptSlipSpeed.is_open()) {
        cerr << "Failed to open one of the output files.\n";
        return 1;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "Empty file.\n";
        return 1;
    }

    vector<string> header = parseCSVLine(stripBOM(line));

    // Column discovery by key substring
    int cTime = findColByKey(header, { "Time" });
    int cAx = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax" });
    int cFL = findColByKey(header, { "front_left_speed" });
    int cFR = findColByKey(header, { "front_right_speed" });
    int cRL = findColByKey(header, { "rear_left_speed" });
    int cRR = findColByKey(header, { "rear_right_speed" });
    int cTPS = findColByKey(header, { "tps", "throttle" });

    if (cTime < 0 || cAx < 0 || cFL < 0 || cFR < 0 || cRL < 0 || cRR < 0 || cTPS < 0) {
        cerr << "Could not find required columns.\n";
        cerr << "Need: Time, accelerometer_racebox_x, front_left_speed, front_right_speed, rear_left_speed, rear_right_speed, tps\n";
        return 1;
    }

    // Read all rows
    // Note: wheel speeds stored as angular velocity (rad/s) for internal calculations
    vector<double> t_s, ax_mps2, wfl_rads, wfr_rads, wrl_rads, wrr_rads, tps;
    t_s.reserve(10000);

    double t0_ms = 0.0;
    bool haveT0 = false;

    while (getline(in, line)) {
        if (line.empty()) continue;
        vector<string> row = parseCSVLine(line);
        if ((int)row.size() <= max({ cTime, cAx, cFL, cFR, cRL, cRR, cTPS })) continue;

        double timeVal = 0, axVal = 0, fl = 0, fr = 0, rl = 0, rr = 0, tp = 0;
        if (!toDouble(row[cTime], timeVal)) continue;
        if (!toDouble(row[cAx], axVal)) continue;
        if (!toDouble(row[cFL], fl)) continue;
        if (!toDouble(row[cFR], fr)) continue;
        if (!toDouble(row[cRL], rl)) continue;
        if (!toDouble(row[cRR], rr)) continue;
        if (!toDouble(row[cTPS], tp)) continue;

        if (!haveT0) { t0_ms = timeVal; haveT0 = true; }

        double tsec = (timeVal - t0_ms) / 1000.0;

        double ax = axVal;
        if (ACCEL_INPUT_IS_G) ax *= G_MPS2;

        // Convert wheel speeds to rad/s
        auto toRads = [](double s) -> double {
            if (SPEED_INPUT_IS_KPH) {
                // Input is km/h linear speed; convert to rad/s using reference radius
                return (s * KPH_TO_MPS) / R_EFF_B;
            }
            return s / R_EFF_B; // assume m/s, convert to rad/s
            };

        t_s.push_back(tsec);
        ax_mps2.push_back(ax);
        wfl_rads.push_back(toRads(fl));
        wfr_rads.push_back(toRads(fr));
        wrl_rads.push_back(toRads(rl));
        wrr_rads.push_back(toRads(rr));
        tps.push_back(tp);
    }

    if (t_s.size() < 10) {
        cerr << "Not enough usable rows.\n";
        return 1;
    }

    // Precompute constants
    const double m = VEHICLE_MASS_KG;
    const double m_eq = m * (1.0 + ROT_MASS_FRAC);

    // Coastdown extraction for road load fitting
    vector<double> coastV;
    vector<double> coastF;
    coastV.reserve(t_s.size());
    coastF.reserve(t_s.size());

    // First pass: compute corrected speeds + vehicle speed proxy + coastdown points
    vector<double> vFront(t_s.size()), vRear(t_s.size());  // in km/h
    vector<double> slipRel(t_s.size()), slipDiff(t_s.size());
    vector<double> FzF(t_s.size()), FzR(t_s.size());
    vector<double> rF(t_s.size()), rR(t_s.size());

    for (size_t i = 0; i < t_s.size(); i++) {
        double ax = ax_mps2[i];

        // Axle normal loads with longitudinal load transfer
        double fzF = m * G_MPS2 * (CG_TO_REAR_M / WHEELBASE_M) - m * ax * (CG_HEIGHT_M / WHEELBASE_M);
        double fzR = m * G_MPS2 * (CG_TO_FRONT_M / WHEELBASE_M) + m * ax * (CG_HEIGHT_M / WHEELBASE_M);

        // clamp to avoid negative loads from noisy accel
        fzF = max(0.0, fzF);
        fzR = max(0.0, fzR);

        FzF[i] = fzF;
        FzR[i] = fzR;

        // Per-wheel load = axle load / 2
        double fzFWheel = fzF * 0.5;
        double fzRWheel = fzR * 0.5;

        // Effective rolling radius per wheel
        double rf = calcEffectiveRadius(fzFWheel);
        double rr_eff = calcEffectiveRadius(fzRWheel);

        rF[i] = rf;
        rR[i] = rr_eff;

        // Compute wheel linear speeds in km/h: v = omega * R_eff * 3.6
        double vfl = wfl_rads[i] * rf * MPS_TO_KPH;
        double vfr = wfr_rads[i] * rf * MPS_TO_KPH;
        double vrl = wrl_rads[i] * rr_eff * MPS_TO_KPH;
        double vrr = wrr_rads[i] * rr_eff * MPS_TO_KPH;

        double vF = 0.5 * (vfl + vfr); // undriven (assumed front)
        double vR = 0.5 * (vrl + vrr); // driven (assumed rear)

        vFront[i] = vF;
        vRear[i] = vR;

        // Slip formats
        if (vF > EPS_SPEED_KPH) slipRel[i] = (vR / vF) - 1.0;
        else slipRel[i] = NAN;

        slipDiff[i] = (vR - vF);  // km/h

        // Coastdown points for road-load fitting
        if (tps[i] <= TPS_COAST_MAX && vF >= COAST_MIN_SPEED && ax <= COAST_MIN_DECEL && ax >= COAST_MAX_DECEL) {
            double Froad = -m_eq * ax;
            if (Froad > 0.0 && isfinite(Froad)) {
                coastV.push_back(vF);  // km/h
                coastF.push_back(Froad);
            }
        }
    }

    // Fit road load coefficients (using km/h)
    double A = 0.0, B = 0.0, C = 0.0;
    bool fitOK = fitRoadLoadABC(coastV, coastF, A, B, C);

    if (!fitOK) {
        cerr << "WARNING: Not enough/usable coastdown points to fit road load. Using A=B=C=0.\n";
        cerr << "Coast points found: " << coastV.size() << "\n";
    }
    else {
        cerr << "Road load fit: F_road = A + B*v + C*v^2  (v in km/h)\n";
        cerr << "A=" << A << "  B=" << B << "  C=" << C << "\n";
        cerr << "Coast points used: " << coastV.size() << "\n";
    }

    // Output samples file header
    outSamples
        << "t_s,"
        << "tps,"
        << "ax_g,"
        << "v_front_kph,"
        << "v_rear_kph,"
        << "slip_relative,"
        << "slip_differential_kph,"
        << "Fz_front_N,"
        << "Fz_rear_N,"
        << "R_eff_front_m,"
        << "R_eff_rear_m,"
        << "F_road_N,"
        << "Fx_est_N\n";

    // Collect WOT samples for curves/maps
    vector<double> wotSlipRel, wotSlipDiff, wotFx, wotSpeed;
    wotSlipRel.reserve(t_s.size());
    wotSlipDiff.reserve(t_s.size());
    wotFx.reserve(t_s.size());
    wotSpeed.reserve(t_s.size());

    for (size_t i = 0; i < t_s.size(); i++) {
        double v = vFront[i]; // km/h
        double ax = ax_mps2[i];

        double Froad = A + B * v + C * v * v;
        double Fx = m_eq * ax + Froad;

        outSamples
            << t_s[i] << ","
            << tps[i] << ","
            << (ax / G_MPS2) << ","  // output as g
            << vFront[i] << ","
            << vRear[i] << ","
            << slipRel[i] << ","
            << slipDiff[i] << ","
            << FzF[i] << ","
            << FzR[i] << ","
            << rF[i] << ","
            << rR[i] << ","
            << Froad << ","
            << Fx << "\n";

        // WOT selection for Fx-slip curve
        if (tps[i] >= TPS_WOT_MIN && v >= MIN_SPEED_FOR_FX && isfinite(Fx)) {
            if (isfinite(slipRel[i])) {
                wotSlipRel.push_back(slipRel[i]);
                wotFx.push_back(Fx);
                wotSpeed.push_back(v);
            }
            wotSlipDiff.push_back(slipDiff[i]);
        }
    }

    // =========================
    // Bin Fx vs slip (relative)
    // =========================
    int nRelBins = (int)ceil((SLIP_REL_MAX - SLIP_REL_MIN) / SLIP_REL_BIN_W);
    vector<double> relSumFx(nRelBins, 0.0), relSumFx2(nRelBins, 0.0);
    vector<int>    relCount(nRelBins, 0);

    for (size_t i = 0; i < wotSlipRel.size(); i++) {
        double s = wotSlipRel[i];
        double Fx = wotFx[i];
        if (!isfinite(s)) continue;
        if (s < SLIP_REL_MIN || s >= SLIP_REL_MAX) continue;
        int b = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
        if (b < 0 || b >= nRelBins) continue;
        relSumFx[b] += Fx;
        relSumFx2[b] += Fx * Fx;
        relCount[b]++;
    }

    outSlipRelBins << "slip_rel_bin_center,mean_Fx_N,std_Fx_N,count\n";
    for (int b = 0; b < nRelBins; b++) {
        double center = SLIP_REL_MIN + (b + 0.5) * SLIP_REL_BIN_W;
        if (relCount[b] == 0) {
            outSlipRelBins << center << ",,,0\n";
            continue;
        }
        double mean = relSumFx[b] / relCount[b];
        double var = max(0.0, relSumFx2[b] / relCount[b] - mean * mean);
        double sd = sqrt(var);
        outSlipRelBins << center << "," << mean << "," << sd << "," << relCount[b] << "\n";
    }

    // =========================
    // Bin Fx vs slip (differential) - now in km/h
    // =========================
    int nDiffBins = (int)ceil((SLIP_DIFF_MAX - SLIP_DIFF_MIN) / SLIP_DIFF_BIN_W);
    vector<double> diffSumFx(nDiffBins, 0.0), diffSumFx2(nDiffBins, 0.0);
    vector<int>    diffCount(nDiffBins, 0);

    for (size_t i = 0; i < wotSlipRel.size(); i++) {
        double sdif = wotSlipDiff[i];
        double Fx = wotFx[i];
        if (!isfinite(sdif)) continue;
        if (sdif < SLIP_DIFF_MIN || sdif >= SLIP_DIFF_MAX) continue;
        int b = (int)floor((sdif - SLIP_DIFF_MIN) / SLIP_DIFF_BIN_W);
        if (b < 0 || b >= nDiffBins) continue;
        diffSumFx[b] += Fx;
        diffSumFx2[b] += Fx * Fx;
        diffCount[b]++;
    }

    outSlipDiffBins << "slip_diff_bin_center_kph,mean_Fx_N,std_Fx_N,count\n";
    for (int b = 0; b < nDiffBins; b++) {
        double center = SLIP_DIFF_MIN + (b + 0.5) * SLIP_DIFF_BIN_W;
        if (diffCount[b] == 0) {
            outSlipDiffBins << center << ",,,0\n";
            continue;
        }
        double mean = diffSumFx[b] / diffCount[b];
        double var = max(0.0, diffSumFx2[b] / diffCount[b] - mean * mean);
        double sd = sqrt(var);
        outSlipDiffBins << center << "," << mean << "," << sd << "," << diffCount[b] << "\n";
    }

    // =========================
    // Optimal slip vs speed bin - now in km/h
    // =========================
    int nSpeedBins = (int)ceil((SPEED_MAX_BIN - SPEED_MIN_BIN) / SPEED_BIN_W);
    vector<vector<double>> sumFx(nSpeedBins, vector<double>(nRelBins, 0.0));
    vector<vector<int>>    cntFx(nSpeedBins, vector<int>(nRelBins, 0));

    for (size_t i = 0; i < wotSlipRel.size(); i++) {
        double v = wotSpeed[i];
        double s = wotSlipRel[i];
        double Fx = wotFx[i];
        if (!isfinite(v) || !isfinite(s) || !isfinite(Fx)) continue;
        if (v < SPEED_MIN_BIN || v >= SPEED_MAX_BIN) continue;
        if (s < SLIP_REL_MIN || s >= SLIP_REL_MAX) continue;

        int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
        int sb = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
        if (vb < 0 || vb >= nSpeedBins) continue;
        if (sb < 0 || sb >= nRelBins) continue;

        sumFx[vb][sb] += Fx;
        cntFx[vb][sb] += 1;
    }

    outOptSlipSpeed << "speed_bin_center_kph,optimal_slip_rel,mean_Fx_at_opt_N,count_at_opt\n";
    for (int vb = 0; vb < nSpeedBins; vb++) {
        double vCenter = SPEED_MIN_BIN + (vb + 0.5) * SPEED_BIN_W;

        double bestMean = -1e100;
        double bestSlip = NAN;
        int bestCount = 0;

        for (int sb = 0; sb < nRelBins; sb++) {
            if (cntFx[vb][sb] == 0) continue;
            double mean = sumFx[vb][sb] / cntFx[vb][sb];
            if (mean > bestMean) {
                bestMean = mean;
                bestSlip = SLIP_REL_MIN + (sb + 0.5) * SLIP_REL_BIN_W;
                bestCount = cntFx[vb][sb];
            }
        }

        if (!isfinite(bestSlip)) {
            outOptSlipSpeed << vCenter << ",,,0\n";
        }
        else {
            outOptSlipSpeed << vCenter << "," << bestSlip << "," << bestMean << "," << bestCount << "\n";
        }
    }

    cerr << "Done.\n";
    cerr << "Wrote:\n";
    cerr << " - " << OUT_SAMPLES_FILE << "\n";
    cerr << " - " << OUT_FX_VS_SLIP_REL_FILE << "\n";
    cerr << " - " << OUT_FX_VS_SLIP_DIFF_FILE << "\n";
    cerr << " - " << OUT_OPT_SLIP_VS_SPEED_FILE << "\n";

    return 0;
}
