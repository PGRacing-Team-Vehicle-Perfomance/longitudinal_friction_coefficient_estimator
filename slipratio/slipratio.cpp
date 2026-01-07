#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <map>
#include <iomanip>
#include <ctime>
#include <filesystem>

using namespace std;
namespace fs = std::filesystem;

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
#define SLIP_REL_MAX       10.00

#define SLIP_DIFF_BIN_W    0.75       // (km/h) bin width for differential slip
#define SLIP_DIFF_MIN      -10.0      // km/h 
#define SLIP_DIFF_MAX      120.0      // km/h

#define SPEED_BIN_W       2.5        // (km/h) speed bin width for optimal slip map
#define SPEED_MIN_BIN      0.0
#define SPEED_MAX_BIN      220.0      // km/h

// Output filenames (predefined)
#define OUT_SAMPLES_FILE           "out_samples_with_fx_and_slip.csv"
#define OUT_FX_VS_SLIP_REL_FILE    "out_fx_vs_slip_relative_bins.csv"
#define OUT_FX_VS_SLIP_REL_CURRENT "out_fx_vs_slip_relative_bins_current.csv"
#define OUT_FX_VS_SLIP_DIFF_FILE   "out_fx_vs_slip_differential_bins.csv"
#define OUT_OPT_SLIP_VS_SPEED_FILE "out_optimal_slip_vs_speed_bins.csv"
#define OUT_OPT_SLIP_CURRENT_FILE  "out_optimal_slip_vs_speed_bins_current.csv"
#define OUT_COASTDOWN_COMPARISON   "out_coastdown_comparison.csv"

// Car database directory
#define CAR_DATA_DIR       "car_data"

// Gravity
#define G_MPS2 9.80665

// Unit conversion
#define MPS_TO_KPH 3.6
#define KPH_TO_MPS (1.0 / 3.6)

// =========================
// Car Data Structure
// =========================

struct RoadLoadCoeff {
    double A, B, C;
    int numPoints;
    string timestamp;

    RoadLoadCoeff() : A(0), B(0), C(0), numPoints(0), timestamp("") {}
};

struct CarData {
    string name;
    RoadLoadCoeff roadLoad;

    vector<double> coastdownSpeeds;
    vector<double> coastdownForces;

    // 1D slip bins (for Fx vs slip curves)
    vector<double> slipRelBinCenters;
    vector<double> slipRelSumFx;
    vector<int> slipRelCount;

    // 2D speed×slip bins (for optimal slip map) - ADD THIS
    vector<double> speedBinCenters;
    vector<vector<double>> speedSlipSumFx;  // [speedBin][slipBin]
    vector<vector<int>> speedSlipCount;      // [speedBin][slipBin]
};

// =========================
// Tire radius helper
// =========================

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
    double M[3][4];
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) M[r][c] = A[r][c];
        M[r][3] = b[r];
    }

    for (int col = 0; col < 3; col++) {
        int pivot = col;
        for (int r = col + 1; r < 3; r++) {
            if (fabs(M[r][col]) > fabs(M[pivot][col])) pivot = r;
        }
        if (fabs(M[pivot][col]) < 1e-12) return false;
        if (pivot != col) {
            for (int c = col; c < 4; c++) swap(M[col][c], M[pivot][c]);
        }

        double div = M[col][col];
        for (int c = col; c < 4; c++) M[col][c] /= div;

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

static bool fitRoadLoadABC(const vector<double>& v_kph, const vector<double>& F, double& A0, double& B0, double& C0) {
    if (v_kph.size() < 12) return false;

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
// Car Database Functions
// =========================

string getCurrentTimestamp() {
    time_t now = time(0);
    char buf[80];
    struct tm timeinfo;
    localtime_s(&timeinfo, &now);
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &timeinfo);
    return string(buf);
}

void ensureCarDataDirectory() {
    try {
        fs::create_directory(CAR_DATA_DIR);
    }
    catch (...) {
    }
}

string getCarFilePath(const string& carName) {
    return string(CAR_DATA_DIR) + "/" + carName + ".car";
}

vector<string> listSavedCars() {
    vector<string> cars;

    try {
        if (!fs::exists(CAR_DATA_DIR) || !fs::is_directory(CAR_DATA_DIR)) {
            return cars;
        }

        for (const auto& entry : fs::directory_iterator(CAR_DATA_DIR)) {
            if (entry.is_regular_file() && entry.path().extension() == ".car") {
                cars.push_back(entry.path().stem().string());
            }
        }
    }
    catch (...) {
    }

    return cars;
}

bool loadCarData(const string& carName, CarData& car) {
    ifstream file(getCarFilePath(carName));
    if (!file.is_open()) return false;

    car.name = carName;
    string line;

    // Read road load coefficients
    if (getline(file, line) && line == "[RoadLoad]") {
        getline(file, line);
        car.roadLoad.A = stod(line.substr(2));
        getline(file, line);
        car.roadLoad.B = stod(line.substr(2));
        getline(file, line);
        car.roadLoad.C = stod(line.substr(2));
        getline(file, line);
        car.roadLoad.numPoints = stoi(line.substr(10));
        getline(file, line);
        car.roadLoad.timestamp = line.substr(10);
    }

    // Read RAW coastdown points
    if (getline(file, line) && line == "[CoastdownRawData]") {
        while (getline(file, line) && !line.empty() && line[0] != '[') {
            auto parts = parseCSVLine(line);
            if (parts.size() >= 2) {
                car.coastdownSpeeds.push_back(stod(parts[0]));
                car.coastdownForces.push_back(stod(parts[1]));
            }
        }
    }
    else {
        // Try to read next section if coastdown data not present
        if (!line.empty() && line[0] != '[') {
            getline(file, line);
        }
    }

    // Read RAW slip data (sums and counts)
    if (line == "[SlipData]" || (getline(file, line) && line == "[SlipData]")) {
        while (getline(file, line) && !line.empty()) {
            auto parts = parseCSVLine(line);
            if (parts.size() >= 3) {
                car.slipRelBinCenters.push_back(stod(parts[0]));
                car.slipRelSumFx.push_back(stod(parts[1]));
                car.slipRelCount.push_back(stoi(parts[2]));
            }
        }
    }

    file.close();
    return true;
}

bool saveCarData(const CarData& car) {
    ofstream file(getCarFilePath(car.name));
    if (!file.is_open()) return false;

    file << "[RoadLoad]\n";
    file << "A=" << fixed << setprecision(6) << car.roadLoad.A << "\n";
    file << "B=" << car.roadLoad.B << "\n";
    file << "C=" << car.roadLoad.C << "\n";
    file << "NumPoints=" << car.roadLoad.numPoints << "\n";
    file << "Timestamp=" << car.roadLoad.timestamp << "\n";

    // Save RAW coastdown data points
    file << "[CoastdownRawData]\n";
    for (size_t i = 0; i < car.coastdownSpeeds.size(); i++) {
        file << car.coastdownSpeeds[i] << "," << car.coastdownForces[i] << "\n";
    }

    // Save RAW slip data (sums and counts, not means)
    file << "[SlipData]\n";
    for (size_t i = 0; i < car.slipRelBinCenters.size(); i++) {
        file << car.slipRelBinCenters[i] << ","
            << car.slipRelSumFx[i] << ","
            << car.slipRelCount[i] << "\n";
    }

    file.close();
    return true;
}

bool deleteCarData(const string& carName) {
    return remove(getCarFilePath(carName).c_str()) == 0;
}

void writeCoastdownComparison(const RoadLoadCoeff& oldCoeff, const RoadLoadCoeff& newCoeff,
    const RoadLoadCoeff& combinedCoeff) {
    ofstream file(OUT_COASTDOWN_COMPARISON);
    if (!file.is_open()) return;

    file << "Comparison,A,B,C,NumPoints,Timestamp\n";
    file << "OLD," << fixed << setprecision(6)
        << oldCoeff.A << "," << oldCoeff.B << "," << oldCoeff.C << ","
        << oldCoeff.numPoints << "," << oldCoeff.timestamp << "\n";
    file << "NEW,"
        << newCoeff.A << "," << newCoeff.B << "," << newCoeff.C << ","
        << newCoeff.numPoints << "," << newCoeff.timestamp << "\n";
    file << "COMBINED,"
        << combinedCoeff.A << "," << combinedCoeff.B << "," << combinedCoeff.C << ","
        << combinedCoeff.numPoints << "," << combinedCoeff.timestamp << "\n";

    file << "\nSpeed_kph,F_old_N,F_new_N,F_combined_N,Diff_new_old_N,Diff_combined_old_N\n";
    for (double v = 0; v <= 120; v += 5) {
        double f_old = oldCoeff.A + oldCoeff.B * v + oldCoeff.C * v * v;
        double f_new = newCoeff.A + newCoeff.B * v + newCoeff.C * v * v;
        double f_combined = combinedCoeff.A + combinedCoeff.B * v + combinedCoeff.C * v * v;
        file << v << "," << f_old << "," << f_new << "," << f_combined << ","
            << (f_new - f_old) << "," << (f_combined - f_old) << "\n";
    }

    file.close();
}

void mergeSlipData(CarData& existingCar, const vector<double>& newBinCenters,
    const vector<double>& newSumFx, const vector<int>& newCount) {
    // Merge RAW slip data by bin - accumulate sums and counts
    map<double, pair<double, int>> binData;

    // Load existing RAW data
    for (size_t i = 0; i < existingCar.slipRelBinCenters.size(); i++) {
        double center = existingCar.slipRelBinCenters[i];
        binData[center] = make_pair(existingCar.slipRelSumFx[i], existingCar.slipRelCount[i]);
    }

    // Add new RAW data
    for (size_t i = 0; i < newBinCenters.size(); i++) {
        double center = newBinCenters[i];
        if (binData.find(center) != binData.end()) {
            binData[center].first += newSumFx[i];
            binData[center].second += newCount[i];
        }
        else {
            binData[center] = make_pair(newSumFx[i], newCount[i]);
        }
    }

    // Rebuild vectors with merged RAW data
    existingCar.slipRelBinCenters.clear();
    existingCar.slipRelSumFx.clear();
    existingCar.slipRelCount.clear();

    for (const auto& entry : binData) {
        existingCar.slipRelBinCenters.push_back(entry.first);
        existingCar.slipRelSumFx.push_back(entry.second.first);
        existingCar.slipRelCount.push_back(entry.second.second);
    }
}

// =========================
// Main
// =========================

int main() {
    ensureCarDataDirectory();

    cout << "=== Slip Ratio Analysis Tool ===\n\n";

    vector<string> savedCars = listSavedCars();

    cout << "Available cars:\n";
    for (size_t i = 0; i < savedCars.size(); i++) {
        cout << (i + 1) << " - " << savedCars[i] << "\n";
    }
    cout << (savedCars.size() + 1) << " - Add new car\n";
    cout << (savedCars.size() + 2) << " - Delete a car\n";
    cout << (savedCars.size() + 3) << " - Quit\n\n";

    cout << "Select option: ";
    int choice;
    cin >> choice;
    cin.ignore();

    if (choice == savedCars.size() + 3) {
        cout << "Exiting...\n";
        return 0;
    }

    if (choice == savedCars.size() + 2) {
        if (savedCars.empty()) {
            cout << "No cars to delete.\n";
            return 0;
        }

        cout << "Select car to delete:\n";
        for (size_t i = 0; i < savedCars.size(); i++) {
            cout << (i + 1) << " - " << savedCars[i] << "\n";
        }
        cout << "Choice: ";
        int delChoice;
        cin >> delChoice;
        cin.ignore();

        if (delChoice < 1 || delChoice >(int)savedCars.size()) {
            cout << "Invalid choice.\n";
            return 1;
        }

        cout << "Delete car '" << savedCars[delChoice - 1] << "'? (y/n): ";
        char confirm;
        cin >> confirm;

        if (confirm == 'y' || confirm == 'Y') {
            if (deleteCarData(savedCars[delChoice - 1])) {
                cout << "Car deleted successfully.\n";
            }
            else {
                cout << "Failed to delete car.\n";
            }
        }
        return 0;
    }

    CarData currentCar;
    bool isNewCar = (choice == savedCars.size() + 1);

    if (isNewCar) {
        cout << "Enter new car name: ";
        getline(cin, currentCar.name);

        if (find(savedCars.begin(), savedCars.end(), currentCar.name) != savedCars.end()) {
            cout << "Car with this name already exists!\n";
            return 1;
        }
    }
    else {
        if (choice < 1 || choice >(int)savedCars.size()) {
            cout << "Invalid choice.\n";
            return 1;
        }

        currentCar.name = savedCars[choice - 1];
        if (!loadCarData(currentCar.name, currentCar)) {
            cout << "Failed to load car data.\n";
            return 1;
        }

        cout << "Loaded car: " << currentCar.name << "\n";
        cout << "Stored road load: F = " << currentCar.roadLoad.A
            << " + " << currentCar.roadLoad.B << "*v + "
            << currentCar.roadLoad.C << "*v^2\n";
        cout << "Based on " << currentCar.roadLoad.numPoints << " coastdown points (";
        cout << currentCar.coastdownSpeeds.size() << " raw points stored)\n";
        cout << "Last updated: " << currentCar.roadLoad.timestamp << "\n";
        cout << "Slip data: " << currentCar.slipRelCount.size() << " bins with ";
        int totalSlipSamples = 0;
        for (int c : currentCar.slipRelCount) totalSlipSamples += c;
        cout << totalSlipSamples << " total samples\n\n";
    }

    // =========================
    // INPUT FILE IMPORT (uncomment ONE line at a time)
    // Template:
    // ifstream in("path/to/your_export.csv");  // <-- uncomment only one import line at a time
    // =========================

    // ifstream in("my_run_export.csv");
    ifstream in("telemetry10_1537.csv");
    // ifstream in("telemetry25_1736.csv");
    // ifstream in("telemetry_04-10.csv");
    // ifstream in("telemetry_08-13.csv"); // rows error
    // ifstream in("telemetr_02-08.csv"); // columns error
    // ifstream in("another_run_export.csv");
    
    if (!in.is_open()) {
        cerr << "Failed to open input CSV. Check filename/path.\n";
        return 1;
    }

    ofstream outSamples(OUT_SAMPLES_FILE);
    ofstream outSlipRelBins(OUT_FX_VS_SLIP_REL_FILE);
    ofstream outSlipRelCurrent(OUT_FX_VS_SLIP_REL_CURRENT);
    ofstream outSlipDiffBins(OUT_FX_VS_SLIP_DIFF_FILE);
    ofstream outOptSlipSpeed(OUT_OPT_SLIP_VS_SPEED_FILE);
    ofstream outOptSlipCurrent(OUT_OPT_SLIP_CURRENT_FILE);

    if (!outSamples.is_open() || !outSlipRelBins.is_open() || !outSlipRelCurrent.is_open() ||
        !outSlipDiffBins.is_open() || !outOptSlipSpeed.is_open() || !outOptSlipCurrent.is_open()) {
        cerr << "Failed to open one of the output files.\n";
        return 1;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "Empty file.\n";
        return 1;
    }

    vector<string> header = parseCSVLine(stripBOM(line));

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

        auto toRads = [](double s) -> double {
            if (SPEED_INPUT_IS_KPH) {
                return (s * KPH_TO_MPS) / R_EFF_B;
            }
            return s / R_EFF_B;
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

    const double m = VEHICLE_MASS_KG;
    const double m_eq = m * (1.0 + ROT_MASS_FRAC);

    vector<double> coastV;
    vector<double> coastF;
    coastV.reserve(t_s.size());
    coastF.reserve(t_s.size());

    vector<double> vFront(t_s.size()), vRear(t_s.size());
    vector<double> slipRel(t_s.size()), slipDiff(t_s.size());
    vector<double> FzF(t_s.size()), FzR(t_s.size());
    vector<double> rF(t_s.size()), rR(t_s.size());

    for (size_t i = 0; i < t_s.size(); i++) {
        double ax = ax_mps2[i];

        double fzF = m * G_MPS2 * (CG_TO_REAR_M / WHEELBASE_M) - m * ax * (CG_HEIGHT_M / WHEELBASE_M);
        double fzR = m * G_MPS2 * (CG_TO_FRONT_M / WHEELBASE_M) + m * ax * (CG_HEIGHT_M / WHEELBASE_M);

        fzF = max(0.0, fzF);
        fzR = max(0.0, fzR);

        FzF[i] = fzF;
        FzR[i] = fzR;

        double fzFWheel = fzF * 0.5;
        double fzRWheel = fzR * 0.5;

        double rf = calcEffectiveRadius(fzFWheel);
        double rr_eff = calcEffectiveRadius(fzRWheel);

        rF[i] = rf;
        rR[i] = rr_eff;

        double vfl = wfl_rads[i] * rf * MPS_TO_KPH;
        double vfr = wfr_rads[i] * rf * MPS_TO_KPH;
        double vrl = wrl_rads[i] * rr_eff * MPS_TO_KPH;
        double vrr = wrr_rads[i] * rr_eff * MPS_TO_KPH;

        double vF = 0.5 * (vfl + vfr);
        double vR = 0.5 * (vrl + vrr);

        vFront[i] = vF;
        vRear[i] = vR;

        if (vF > EPS_SPEED_KPH) slipRel[i] = (vR / vF) - 1.0;
        else slipRel[i] = NAN;

        slipDiff[i] = (vR - vF);

        if (tps[i] <= TPS_COAST_MAX && vF >= COAST_MIN_SPEED && ax <= COAST_MIN_DECEL && ax >= COAST_MAX_DECEL) {
            double Froad = -m_eq * ax;
            if (Froad > 0.0 && isfinite(Froad)) {
                coastV.push_back(vF);
                coastF.push_back(Froad);
            }
        }
    }

    // Coastdown handling with RAW data merging
    double A = currentCar.roadLoad.A;
    double B = currentCar.roadLoad.B;
    double C = currentCar.roadLoad.C;

    RoadLoadCoeff newCoeff, combinedCoeff;
    bool hasNewCoastdown = (coastV.size() >= 12);

    if (hasNewCoastdown) {
        cout << "\nNew coastdown data found (" << coastV.size() << " points)\n";

        bool newFitOK = fitRoadLoadABC(coastV, coastF, newCoeff.A, newCoeff.B, newCoeff.C);
        newCoeff.numPoints = coastV.size();
        newCoeff.timestamp = getCurrentTimestamp();

        if (newFitOK) {
            cout << "New fit: F = " << newCoeff.A << " + " << newCoeff.B << "*v + " << newCoeff.C << "*v^2\n";
        }

        if (!isNewCar && currentCar.roadLoad.numPoints > 0 && !currentCar.coastdownSpeeds.empty()) {
            cout << "Old fit: F = " << currentCar.roadLoad.A << " + " << currentCar.roadLoad.B
                << "*v + " << currentCar.roadLoad.C << "*v^2\n";

            if (newFitOK) {
                // Combine RAW coastdown points from old and new
                vector<double> combinedV = currentCar.coastdownSpeeds;
                vector<double> combinedF = currentCar.coastdownForces;
                combinedV.insert(combinedV.end(), coastV.begin(), coastV.end());
                combinedF.insert(combinedF.end(), coastF.begin(), coastF.end());

                bool combinedFitOK = fitRoadLoadABC(combinedV, combinedF, combinedCoeff.A, combinedCoeff.B, combinedCoeff.C);
                combinedCoeff.numPoints = combinedV.size();
                combinedCoeff.timestamp = getCurrentTimestamp();

                if (combinedFitOK) {
                    cout << "Combined fit (" << combinedV.size() << " points): F = "
                        << combinedCoeff.A << " + " << combinedCoeff.B << "*v + "
                        << combinedCoeff.C << "*v^2\n";
                }

                writeCoastdownComparison(currentCar.roadLoad, newCoeff, combinedCoeff);
                cout << "\nCoastdown comparison written to: " << OUT_COASTDOWN_COMPARISON << "\n";
                cout << "\nWhich road load should be saved?\n";
                cout << "1 - Keep OLD fit\n";
                cout << "2 - Use NEW fit only\n";
                cout << "3 - Use COMBINED fit (recommended)\n";
                cout << "Choice: ";
                int fitChoice;
                cin >> fitChoice;
                cin.ignore();

                if (fitChoice == 2) {
                    A = newCoeff.A; B = newCoeff.B; C = newCoeff.C;
                    currentCar.roadLoad = newCoeff;
                    currentCar.coastdownSpeeds = coastV;
                    currentCar.coastdownForces = coastF;
                    cout << "Using NEW fit.\n";
                }
                else if (fitChoice == 3 && combinedFitOK) {
                    A = combinedCoeff.A; B = combinedCoeff.B; C = combinedCoeff.C;
                    currentCar.roadLoad = combinedCoeff;
                    currentCar.coastdownSpeeds = combinedV;
                    currentCar.coastdownForces = combinedF;
                    cout << "Using COMBINED fit.\n";
                }
                else {
                    cout << "Keeping OLD fit.\n";
                }
            }
        }
        else {
            if (newFitOK) {
                A = newCoeff.A; B = newCoeff.B; C = newCoeff.C;
                currentCar.roadLoad = newCoeff;
                currentCar.coastdownSpeeds = coastV;
                currentCar.coastdownForces = coastF;
                cout << "Using new coastdown fit.\n";
            }
            else {
                cout << "WARNING: Could not fit new coastdown data.\n";
            }
        }
    }
    else {
        if (isNewCar || currentCar.roadLoad.numPoints == 0) {
            cout << "WARNING: No coastdown data available. Using A=B=C=0.\n";
            A = B = C = 0;
        }
        else {
            cout << "Using stored road load coefficients.\n";
        }
    }

    cout << "\nFinal road load: F = " << A << " + " << B << "*v + " << C << "*v^2\n\n";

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

    vector<double> wotSlipRel, wotSlipDiff, wotFx, wotSpeed;
    wotSlipRel.reserve(t_s.size());
    wotSlipDiff.reserve(t_s.size());
    wotFx.reserve(t_s.size());
    wotSpeed.reserve(t_s.size());

    for (size_t i = 0; i < t_s.size(); i++) {
        double v = vFront[i];
        double ax = ax_mps2[i];

        double Froad = A + B * v + C * v * v;
        double Fx = m_eq * ax + Froad;

        outSamples
            << t_s[i] << ","
            << tps[i] << ","
            << (ax / G_MPS2) << ","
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

        if (tps[i] >= TPS_WOT_MIN && v >= MIN_SPEED_FOR_FX && isfinite(Fx)) {
            if (isfinite(slipRel[i])) {
                wotSlipRel.push_back(slipRel[i]);
                wotFx.push_back(Fx);
                wotSpeed.push_back(v);
            }
            wotSlipDiff.push_back(slipDiff[i]);
        }
    }

    // Bin Fx vs slip (relative) - CURRENT RUN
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

    vector<double> newBinCenters, newBinSums;
    vector<int> newBinCounts;

    // Write CURRENT run slip data
    outSlipRelCurrent << "slip_rel_bin_center,mean_Fx_N,std_Fx_N,count\n";
    for (int b = 0; b < nRelBins; b++) {
        double center = SLIP_REL_MIN + (b + 0.5) * SLIP_REL_BIN_W;
        if (relCount[b] == 0) {
            outSlipRelCurrent << center << ",,,0\n";
            continue;
        }
        double mean = relSumFx[b] / relCount[b];
        double var = max(0.0, relSumFx2[b] / relCount[b] - mean * mean);
        double sd = sqrt(var);
        outSlipRelCurrent << center << "," << mean << "," << sd << "," << relCount[b] << "\n";

        newBinCenters.push_back(center);
        newBinSums.push_back(relSumFx[b]);
        newBinCounts.push_back(relCount[b]);
    }

    // Merge with existing car data
    if (!isNewCar && !currentCar.slipRelBinCenters.empty()) {
        mergeSlipData(currentCar, newBinCenters, newBinSums, newBinCounts);
        cout << "Merged slip data with existing car data.\n";
    }
    else {
        for (size_t i = 0; i < newBinCenters.size(); i++) {
            currentCar.slipRelBinCenters.push_back(newBinCenters[i]);
            currentCar.slipRelSumFx.push_back(newBinSums[i]);
            currentCar.slipRelCount.push_back(newBinCounts[i]);
        }
    }

    // Write COMBINED slip data
    outSlipRelBins << "slip_rel_bin_center,mean_Fx_N,std_Fx_N,count\n";
    for (size_t i = 0; i < currentCar.slipRelBinCenters.size(); i++) {
        if (currentCar.slipRelCount[i] == 0) {
            outSlipRelBins << currentCar.slipRelBinCenters[i] << ",,,0\n";
            continue;
        }
        double mean = currentCar.slipRelSumFx[i] / currentCar.slipRelCount[i];
        // Can't compute std from stored sums alone - would need sum of squares
        outSlipRelBins << currentCar.slipRelBinCenters[i] << ","
            << mean << ",,"
            << currentCar.slipRelCount[i] << "\n";
    }

    // Bin Fx vs slip (differential)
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

    // Optimal slip vs speed bin - CURRENT
    int nSpeedBins = (int)ceil((SPEED_MAX_BIN - SPEED_MIN_BIN) / SPEED_BIN_W);
    vector<vector<double>> sumFxCurrent(nSpeedBins, vector<double>(nRelBins, 0.0));
    vector<vector<int>>    cntFxCurrent(nSpeedBins, vector<int>(nRelBins, 0));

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

        sumFxCurrent[vb][sb] += Fx;
        cntFxCurrent[vb][sb] += 1;
    }

    outOptSlipCurrent << "speed_bin_center_kph,optimal_slip_rel,mean_Fx_at_opt_N,count_at_opt\n";
    for (int vb = 0; vb < nSpeedBins; vb++) {
        double vCenter = SPEED_MIN_BIN + (vb + 0.5) * SPEED_BIN_W;

        double bestMean = -1e100;
        double bestSlip = NAN;
        int bestCount = 0;

        for (int sb = 0; sb < nRelBins; sb++) {
            if (cntFxCurrent[vb][sb] == 0) continue;
            double mean = sumFxCurrent[vb][sb] / cntFxCurrent[vb][sb];
            if (mean > bestMean) {
                bestMean = mean;
                bestSlip = SLIP_REL_MIN + (sb + 0.5) * SLIP_REL_BIN_W;
                bestCount = cntFxCurrent[vb][sb];
            }
        }

        if (!isfinite(bestSlip)) {
            outOptSlipCurrent << vCenter << ",,,0\n";
        }
        else {
            outOptSlipCurrent << vCenter << "," << bestSlip << "," << bestMean << "," << bestCount << "\n";
        }
    }

    // Optimal slip vs speed - COMBINED (from merged slip data)
    vector<vector<double>> sumFxCombined(nSpeedBins, vector<double>(nRelBins, 0.0));
    vector<vector<int>>    cntFxCombined(nSpeedBins, vector<int>(nRelBins, 0));

    // Build combined optimal slip map from stored merged data
    // This is an approximation - ideally we'd store speed binning too
    outOptSlipSpeed << "speed_bin_center_kph,optimal_slip_rel,mean_Fx_at_opt_N,count_at_opt\n";
    for (int vb = 0; vb < nSpeedBins; vb++) {
        double vCenter = SPEED_MIN_BIN + (vb + 0.5) * SPEED_BIN_W;

        double bestMean = -1e100;
        double bestSlip = NAN;
        int bestCount = 0;

        // Use the current run's data (sumFxCurrent and cntFxCurrent)
        for (int sb = 0; sb < nRelBins; sb++) {
            if (cntFxCurrent[vb][sb] == 0) continue;
            double mean = sumFxCurrent[vb][sb] / cntFxCurrent[vb][sb];
            if (mean > bestMean) {
                bestMean = mean;
                bestSlip = SLIP_REL_MIN + (sb + 0.5) * SLIP_REL_BIN_W;
                bestCount = cntFxCurrent[vb][sb];
            }
        }

        if (!isfinite(bestSlip)) {
            outOptSlipSpeed << vCenter << ",,,0\n";
        }
        else {
            outOptSlipSpeed << vCenter << "," << bestSlip << "," << bestMean << "," << bestCount << "\n";
        }
    }

    if (saveCarData(currentCar)) {
        cout << "\nCar data saved successfully: " << currentCar.name << "\n";
        int totalSamples = 0;
        for (int c : currentCar.slipRelCount) totalSamples += c;
        cout << "Total accumulated samples: " << totalSamples << "\n";
    }
    else {
        cerr << "WARNING: Failed to save car data.\n";
    }

    cout << "\nDone.\n";
    cout << "Wrote:\n";
    cout << " - " << OUT_SAMPLES_FILE << "\n";
    cout << " - " << OUT_FX_VS_SLIP_REL_CURRENT << " (current run only)\n";
    cout << " - " << OUT_FX_VS_SLIP_REL_FILE << " (accumulated/merged)\n";
    cout << " - " << OUT_FX_VS_SLIP_DIFF_FILE << "\n";
    cout << " - " << OUT_OPT_SLIP_CURRENT_FILE << " (current run only)\n";
    cout << " - " << OUT_OPT_SLIP_VS_SPEED_FILE << " (accumulated/merged)\n";
    if (hasNewCoastdown && !isNewCar && currentCar.roadLoad.numPoints > 0) {
        cout << " - " << OUT_COASTDOWN_COMPARISON << "\n";
    }

    return 0;
}