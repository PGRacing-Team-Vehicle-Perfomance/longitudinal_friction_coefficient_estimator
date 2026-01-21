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

#define SPEED_INPUT_IS_KPH 1          // 1 if wheel speed channels are in km/h, 0 if already m/s
#define ACCEL_INPUT_IS_G   1          // 1 if accelerometer_racebox_x is in g, 0 if m/s^2

#define VEHICLE_MASS_KG    280.0 // 210 car + 70 driver
#define WHEELBASE_M        1.528
#define CG_HEIGHT_M        0.33
#define CG_TO_FRONT_M      0.9015       // distance from CG to front axle (Lf)
#define CG_TO_REAR_M       (WHEELBASE_M - CG_TO_FRONT_M) // Lr

// Aerodynamics - DOWNFORCE (affects load transfer, not drag!)
#define USE_KNOWN_DOWNFORCE 1         // 1 = use known downforce formula, 0 = ignore downforce
#define AERO_CLA           4.0        // Lift coefficient * reference area in m² - DOWNFORCE
#define AERO_DIST          0.45       // Aerodynamic distribution to rear axle 
#define AIR_DENSITY        1.225      // kg/m³ (sea level, 15°C)

// Aerodynamics - DRAG (affects coastdown resistance)
#define USE_KNOWN_DRAG     0          // 1 = use known drag formula, 0 = fit from coastdown
#define AERO_CDA           0          // Drag coefficient × Area (m²) - total CdA of vehicle

// Unit conversion
#define MPS_TO_KPH 3.6
#define KPH_TO_MPS (1.0 / 3.6)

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

// OPTIONAL: Advanced coastdown filtering (0 = disabled, 1 = enabled)
#define USE_ADVANCED_COASTDOWN_FILTER 0

// Advanced coastdown filter weights (only used if USE_ADVANCED_COASTDOWN_FILTER = 1)
#define COASTDOWN_MIN_GEAR            5       // Minimum gear for coastdown
#define COASTDOWN_ALLOW_NEUTRAL       1       // 1 = accept neutral (gear=0)
#define COASTDOWN_GEAR_CHANGE_REJECT_TIME 2.0 // seconds after gear change to reject
#define COASTDOWN_RPM_IDLE_MIN        800.0   // RPM range for idle/neutral
#define COASTDOWN_RPM_IDLE_MAX        1200.0
// Weighted scoring: higher score = better coastdown point
#define COASTDOWN_WEIGHT_GEAR         0.4     // Weight for gear appropriateness
#define COASTDOWN_WEIGHT_DECEL        0.3     // Weight for deceleration consistency
#define COASTDOWN_WEIGHT_RPM          0.3     // Weight for RPM (lower = better)
#define COASTDOWN_MIN_SCORE           0.5     // Minimum weighted score to accept point

// OPTIONAL: Gear change filtering for WOT (0 = disabled, 1 = enabled)
#define USE_GEAR_CHANGE_FILTER_WOT 1
#define WOT_GEAR_CHANGE_REJECT_TIME 1.0       // seconds after gear change to reject WOT samples

// Binning settings
#define SLIP_REL_BIN_W     0.01       // slip ratio bin width
#define SLIP_REL_MIN       -0.20
#define SLIP_REL_MAX       10.00

#define SLIP_DIFF_BIN_W    0.75       // (km/h) bin width for differential slip
#define SLIP_DIFF_MIN      -0.5      // km/h 
#define SLIP_DIFF_MAX      120.0      // km/h

#define SPEED_BIN_W       2.5        // (km/h) speed bin width for optimal slip map
#define SPEED_MIN_BIN      0.0
#define SPEED_MAX_BIN      150.0      // km/h

// Output filenames (predefined)
#define OUT_SAMPLES_FILE           "out_samples_with_fx_and_slip.csv"
#define OUT_FX_VS_SLIP_REL_FILE    "out_fx_vs_slip_relative_bins.csv"
#define OUT_FX_VS_SLIP_REL_CURRENT "out_fx_vs_slip_relative_bins_current.csv"
#define OUT_FX_VS_SLIP_DIFF_FILE   "out_fx_vs_slip_differential_bins.csv"
#define OUT_FX_VS_SLIP_DIFF_CURRENT "out_fx_vs_slip_differential_bins_current.csv"
#define OUT_OPT_SLIP_VS_SPEED_FILE "out_optimal_slip_vs_speed_bins.csv"
#define OUT_OPT_SLIP_CURRENT_FILE  "out_optimal_slip_vs_speed_bins_current.csv"
#define OUT_COASTDOWN_COMPARISON   "out_coastdown_comparison.csv"

// Directories
#define CAR_DATA_DIR       "car_data"
#define INPUT_FILES_DIR    "input_files"

// Gravity
#define G_MPS2 9.80665

// =========================
// Car Data Structure (REFACTORED - stores raw data points)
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

    // RAW coastdown points (for recomputation)
    vector<double> coastdownSpeeds;
    vector<double> coastdownForces;

    // RAW slip data points (speed, slip, Fx) - stores individual samples for live computation
    vector<double> slipRelSamples_slip;    // slip ratio values
    vector<double> slipRelSamples_Fx;      // corresponding Fx values
    vector<double> slipRelSamples_speed;   // corresponding speed values
    
    // RAW differential slip data
    vector<double> slipDiffSamples_slip;   // slip diff values (km/h)
    vector<double> slipDiffSamples_Fx;     // corresponding Fx values
    vector<double> slipDiffSamples_speed;  // corresponding speed values
};

// =========================
// Helper: Compute weighted coastdown score
// =========================
double computeCoastdownScore(int gear, double ax_mps2, double rpm, bool hasGear, bool hasRPM) {
    if (!USE_ADVANCED_COASTDOWN_FILTER) return 1.0; // Always accept if filter disabled
    
    double gearScore = 0.0;
    double decelScore = 0.0;
    double rpmScore = 0.0;
    
    // Gear score
    if (hasGear) {
        if (COASTDOWN_ALLOW_NEUTRAL && gear == 0) {
            gearScore = 1.0; // Perfect: neutral
        } else if (gear >= COASTDOWN_MIN_GEAR) {
            gearScore = 0.8; // Good: high gear
        } else if (gear > 0) {
            gearScore = 0.3; // Poor: low gear (engine braking)
        } else {
            gearScore = 0.0; // Unknown gear
        }
    } else {
        gearScore = 0.5; // No gear data, neutral score
    }
    
    // Deceleration score (smoother decel = better)
    double decelMag = fabs(ax_mps2);
    if (decelMag >= fabs(COAST_MIN_DECEL) && decelMag <= fabs(COAST_MAX_DECEL)) {
        // Normalize: closer to gentle decel = higher score
        decelScore = 1.0 - (decelMag - fabs(COAST_MIN_DECEL)) / 
                           (fabs(COAST_MAX_DECEL) - fabs(COAST_MIN_DECEL));
    }
    
    // RPM score (lower RPM when in gear = less engine braking)
    if (hasRPM && rpm > 0) {
        if (rpm >= COASTDOWN_RPM_IDLE_MIN && rpm <= COASTDOWN_RPM_IDLE_MAX) {
            rpmScore = 1.0; // Idle RPM - perfect
        } else if (rpm < COASTDOWN_RPM_IDLE_MIN) {
            rpmScore = 0.9; // Below idle (impossible, but handle gracefully)
        } else {
            // Higher RPM = more engine braking = lower score
            // Assume linear decay from idle to 5000 RPM
            rpmScore = max(0.0, 1.0 - (rpm - COASTDOWN_RPM_IDLE_MAX) / 4000.0);
        }
    } else {
        rpmScore = 0.5; // No RPM data
    }
    
    // Weighted score
    double totalScore = COASTDOWN_WEIGHT_GEAR * gearScore +
                       COASTDOWN_WEIGHT_DECEL * decelScore +
                       COASTDOWN_WEIGHT_RPM * rpmScore;
    
    return totalScore;
}

// =========================
// Helper: Compute binned statistics with std dev
// =========================
struct BinStats {
    double center;
    double mean;
    double stdDev;
    int count;
};

vector<BinStats> computeBinnedStats(const vector<double>& values, const vector<double>& data,
                                     double minVal, double maxVal, double binWidth) {
    int nBins = (int)ceil((maxVal - minVal) / binWidth);
    vector<double> sumData(nBins, 0.0);
    vector<double> sumData2(nBins, 0.0);
    vector<int> counts(nBins, 0);
    
    for (size_t i = 0; i < values.size(); i++) {
        double v = values[i];
        double d = data[i];
        
        if (!isfinite(v) || !isfinite(d)) continue;
        if (v < minVal || v >= maxVal) continue;
        
        int b = (int)floor((v - minVal) / binWidth);
        if (b < 0 || b >= nBins) continue;
        
        sumData[b] += d;
        sumData2[b] += d * d;
        counts[b]++;
    }
    
    vector<BinStats> results;
    for (int b = 0; b < nBins; b++) {
        BinStats stat;
        stat.center = minVal + (b + 0.5) * binWidth;
        stat.count = counts[b];
        
        if (counts[b] > 0) {
            stat.mean = sumData[b] / counts[b];
            double variance = max(0.0, sumData2[b] / counts[b] - stat.mean * stat.mean);
            stat.stdDev = sqrt(variance);
        } else {
            stat.mean = NAN;
            stat.stdDev = NAN;
        }
        
        results.push_back(stat);
    }
    
    return results;
}

// =========================
// Tire radius helper
// =========================

static inline double calcEffectiveRadius(double Fz_wheel) {
    double r = R_EFF_A * (-1*Fz_wheel) + R_EFF_B;
    return max(R_MIN_M, r);
}

// =========================
// Aerodynamic force helpers
// =========================

// Downforce calculation (increases Fz on axles)
static inline double calcDownforceTotal(double v_kph) {
    if (!USE_KNOWN_DOWNFORCE) return 0.0;
    
    double v_mps = v_kph * KPH_TO_MPS;
    // F_downforce = 0.5 * CLA * rho * A_ref * v^2
    return 0.5 * AERO_CLA * AIR_DENSITY * v_mps * v_mps;
}

// Drag force calculation (adds to road load resistance)
static inline double calcDragForce(double v_kph) {
    if (!USE_KNOWN_DRAG) return 0.0;
    
    double v_mps = v_kph * KPH_TO_MPS;
    // F_drag = 0.5 * CdA * rho * v^2
    return 0.5 * AERO_CDA * AIR_DENSITY * v_mps * v_mps;
}

/*
static inline double calcAeroForce(double v_kph) {
    if (!USE_KNOWN_AERO) return 0.0;
    
    double v_mps = v_kph * KPH_TO_MPS;
    // F_aero = 0.5 * CLA * rho * v^2 * aero_dist
    return 0.5 * AERO_CLA * AIR_DENSITY * v_mps * v_mps * AERO_DIST;
}
*/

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
// Simple 2x2 solver (for rolling resistance only fit)
// =========================

static bool solve2x2(double A[2][2], double b[2], double x[2]) {
    double det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    if (fabs(det) < 1e-12) return false;
    
    x[0] = (b[0] * A[1][1] - b[1] * A[0][1]) / det;
    x[1] = (A[0][0] * b[1] - A[1][0] * b[0]) / det;
    return true;
}

static bool fitRoadLoadAB(const vector<double>& v_kph, const vector<double>& F, double& A0, double& B0) {
    if (v_kph.size() < 6) return false;
    
    // Subtract known drag force from measured force
    // F_rolling = F_total - F_drag
    // Fit: F_rolling = A + B*v
    
    double S0 = 0, S1 = 0, S2 = 0;
    double T0 = 0, T1 = 0;
    
    for (size_t i = 0; i < v_kph.size(); i++) {
        double x = v_kph[i];
        double F_drag = calcDragForce(x);
        double F_rolling = F[i] - F_drag;
        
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
    double bb[2] = {T0, T1};
    double xx[2];
    
    if (!solve2x2(M, bb, xx)) return false;
    
    A0 = xx[0];
    B0 = xx[1];
    return true;
}

// =========================
// Car Database Functions (REFACTORED for raw data)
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

vector<string> listInputFiles() {
    vector<string> files;

    try {
        if (!fs::exists(INPUT_FILES_DIR) || !fs::is_directory(INPUT_FILES_DIR)) {
            fs::create_directory(INPUT_FILES_DIR);
            return files;
        }

        for (const auto& entry : fs::directory_iterator(INPUT_FILES_DIR)) {
            if (entry.is_regular_file() && entry.path().extension() == ".csv") {
                files.push_back(entry.path().filename().string());
            }
        }

        sort(files.begin(), files.end());
    }
    catch (...) {
    }

    return files;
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
        if (!line.empty() && line[0] != '[') {
            getline(file, line);
        }
    }

    // Read RAW slip relative data (slip, Fx, speed triplets)
    if (line == "[SlipRelativeRawData]" || (getline(file, line) && line == "[SlipRelativeRawData]")) {
        while (getline(file, line) && !line.empty() && line[0] != '[') {
            auto parts = parseCSVLine(line);
            if (parts.size() >= 3) {
                car.slipRelSamples_slip.push_back(stod(parts[0]));
                car.slipRelSamples_Fx.push_back(stod(parts[1]));
                car.slipRelSamples_speed.push_back(stod(parts[2]));
            }
        }
    }
    else {
        if (!line.empty() && line[0] != '[') {
            getline(file, line);
        }
    }

    // Read RAW slip differential data
    if (line == "[SlipDifferentialRawData]" || (getline(file, line) && line == "[SlipDifferentialRawData]")) {
        while (getline(file, line) && !line.empty()) {
            auto parts = parseCSVLine(line);
            if (parts.size() >= 3) {
                car.slipDiffSamples_slip.push_back(stod(parts[0]));
                car.slipDiffSamples_Fx.push_back(stod(parts[1]));
                car.slipDiffSamples_speed.push_back(stod(parts[2]));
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

    // Save RAW slip relative data (slip, Fx, speed)
    file << "[SlipRelativeRawData]\n";
    for (size_t i = 0; i < car.slipRelSamples_slip.size(); i++) {
        file << car.slipRelSamples_slip[i] << ","
            << car.slipRelSamples_Fx[i] << ","
            << car.slipRelSamples_speed[i] << "\n";
    }

    // Save RAW slip differential data
    file << "[SlipDifferentialRawData]\n";
    for (size_t i = 0; i < car.slipDiffSamples_slip.size(); i++) {
        file << car.slipDiffSamples_slip[i] << ","
            << car.slipDiffSamples_Fx[i] << ","
            << car.slipDiffSamples_speed[i] << "\n";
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

    if (USE_KNOWN_DRAG) {
        file << "\nNote: Using known aerodynamic drag - C coefficient is zero, drag force calculated separately\n";
        file << "F_drag = 0.5 * CdA * rho * v^2 = 0.5 * " << AERO_CDA << " * " << AIR_DENSITY << " * v^2\n";
    }
    
    if (USE_KNOWN_DOWNFORCE) {
        file << "\nNote: Using known aerodynamic downforce (affects load transfer, not drag)\n";
        file << "F_downforce = 0.5 * CLA * rho * A_ref * v^2 = 0.5 * " << AERO_CLA << " * " 
             << AIR_DENSITY << " * v^2\n";
        file << "Front: " << (1.0 - AERO_DIST) * 100 << "%, Rear: " << AERO_DIST * 100 << "%\n";
    }

    file << "\nSpeed_kph,F_old_N,F_new_N,F_combined_N,Diff_new_old_N,Diff_combined_old_N\n";
    for (double v = 0; v <= 120; v += 5) {
        double f_old = oldCoeff.A + oldCoeff.B * v + oldCoeff.C * v * v;
        double f_new = newCoeff.A + newCoeff.B * v + newCoeff.C * v * v;
        double f_combined = combinedCoeff.A + combinedCoeff.B * v + combinedCoeff.C * v * v;
        
        // Add drag force if using known drag model
        if (USE_KNOWN_DRAG) {
            double f_drag = calcDragForce(v);
            f_new += f_drag;
            f_combined += f_drag;
        }
        
        file << v << "," << f_old << "," << f_new << "," << f_combined << ","
            << (f_new - f_old) << "," << (f_combined - f_old) << "\n";
    }

    file.close();
}

void mergeSlipData(CarData& existingCar, 
                   const vector<double>& newSlip, const vector<double>& newFx, const vector<double>& newSpeed) {
    // Simply append new raw data points to existing ones
    existingCar.slipRelSamples_slip.insert(existingCar.slipRelSamples_slip.end(), 
                                           newSlip.begin(), newSlip.end());
    existingCar.slipRelSamples_Fx.insert(existingCar.slipRelSamples_Fx.end(), 
                                         newFx.begin(), newFx.end());
    existingCar.slipRelSamples_speed.insert(existingCar.slipRelSamples_speed.end(), 
                                            newSpeed.begin(), newSpeed.end());
}

void mergeSlipDiffData(CarData& existingCar,
                       const vector<double>& newSlipDiff, const vector<double>& newFx, const vector<double>& newSpeed) {
    existingCar.slipDiffSamples_slip.insert(existingCar.slipDiffSamples_slip.end(),
                                            newSlipDiff.begin(), newSlipDiff.end());
    existingCar.slipDiffSamples_Fx.insert(existingCar.slipDiffSamples_Fx.end(),
                                          newFx.begin(), newFx.end());
    existingCar.slipDiffSamples_speed.insert(existingCar.slipDiffSamples_speed.end(),
                                             newSpeed.begin(), newSpeed.end());
}

// =========================
// ASCII Plot Helper
// =========================

void plotFxVsSlipAtSpeed(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                         int nSpeedBins, int nRelBins, double targetSpeed) {
    // Find closest speed bin
    int targetSpeedBin = (int)round((targetSpeed - SPEED_MIN_BIN) / SPEED_BIN_W);
    
    if (targetSpeedBin < 0 || targetSpeedBin >= nSpeedBins) {
        cout << "Error: Speed " << targetSpeed << " km/h is out of range (" 
             << SPEED_MIN_BIN << "-" << SPEED_MAX_BIN << " km/h)\n";
        return;
    }
    
    double actualSpeed = SPEED_MIN_BIN + (targetSpeedBin + 0.5) * SPEED_BIN_W;
    
    // Collect data for this speed bin
    vector<double> slipValues;
    vector<double> fxValues;
    
    for (int sb = 0; sb < nRelBins; sb++) {
        if (cntFx[targetSpeedBin][sb] > 0) {
            double slip = SLIP_REL_MIN + (sb + 0.5) * SLIP_REL_BIN_W;
            double fx = sumFx[targetSpeedBin][sb] / cntFx[targetSpeedBin][sb];
            slipValues.push_back(slip);
            fxValues.push_back(fx);
        }
    }
    
    if (slipValues.empty()) {
        cout << "No data available for speed ~" << actualSpeed << " km/h\n";
        return;
    }
    
    // Find Fx range
    double minFx = *min_element(fxValues.begin(), fxValues.end());
    double maxFx = *max_element(fxValues.begin(), fxValues.end());
    double fxRange = maxFx - minFx;
    
    if (fxRange < 1.0) fxRange = 1.0; // Prevent division by zero
    
    cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
    cout << "║  Fx vs Slip Ratio at Speed ≈ " << fixed << setprecision(1) << actualSpeed << " km/h" 
         << string(28 - to_string((int)actualSpeed).length(), ' ') << "║\n";
    cout << "╠════════════════════════════════════════════════════════════════════╣\n";
    
    // ASCII plot (30 rows)
    const int plotHeight = 25;
    const int plotWidth = 60;
    
    for (int row = 0; row < plotHeight; row++) {
        double fx = maxFx - (row * fxRange / (plotHeight - 1));
        
        cout << "║ " << setw(6) << (int)fx << " N │";
        
        for (int col = 0; col < plotWidth; col++) {
            bool hasPoint = false;
            
            for (size_t i = 0; i < slipValues.size(); i++) {
                double slip = slipValues[i];
                double pointFx = fxValues[i];
                
                // Map slip to column
                double slipMin = *min_element(slipValues.begin(), slipValues.end());
                double slipMax = *max_element(slipValues.begin(), slipValues.end());
                double slipRange = slipMax - slipMin;
                if (slipRange < 0.01) slipRange = 0.01;
                
                int pointCol = (int)((slip - slipMin) / slipRange * (plotWidth - 1));
                
                if (pointCol == col && fabs(pointFx - fx) < fxRange / plotHeight) {
                    hasPoint = true;
                    break;
                }
            }
            
            cout << (hasPoint ? "●" : " ");
        }
        
        cout << "│║\n";
    }
    
    cout << "║        └";
    for (int i = 0; i < plotWidth; i++) cout << "─";
    cout << "┘║\n";
    
    cout << "║          ";
    double slipMin = *min_element(slipValues.begin(), slipValues.end());
    double slipMax = *max_element(slipValues.begin(), slipValues.end());
    cout << fixed << setprecision(2) << slipMin << string(plotWidth - 15, ' ') 
         << slipMax << " (slip ratio)  ║\n";
    
    cout << "╠════════════════════════════════════════════════════════════════════╣\n";
    cout << "║  Data points: " << slipValues.size() << string(52 - to_string(slipValues.size()).length(), ' ') << "║\n";
    
    // Find peak Fx
    auto maxIt = max_element(fxValues.begin(), fxValues.end());
    size_t maxIdx = distance(fxValues.begin(), maxIt);
    cout << "║  Peak Fx: " << (int)*maxIt << " N at slip ratio " << setprecision(3) 
         << slipValues[maxIdx] << string(24 - to_string((int)*maxIt).length(), ' ') << "║\n";
    
    cout << "╚════════════════════════════════════════════════════════════════════╝\n";
    
    // Write detailed CSV for this speed
    string filename = "plot_fx_vs_slip_" + to_string((int)actualSpeed) + "kph.csv";
    ofstream outPlot(filename);
    if (outPlot.is_open()) {
        outPlot << "slip_ratio,Fx_N,sample_count,speed_kph\n";
        for (size_t i = 0; i < slipValues.size(); i++) {
            int sb = (int)floor((slipValues[i] - SLIP_REL_MIN) / SLIP_REL_BIN_W);
            outPlot << slipValues[i] << "," << fxValues[i] << "," 
                    << cntFx[targetSpeedBin][sb] << "," << actualSpeed << "\n";
        }
        outPlot.close();
        cout << "\nDetailed data saved to: " << filename << "\n";
    }
}

// =========================
// Python Plot Script Generator
// =========================

void generatePythonPlotScript(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                              int nSpeedBins, int nRelBins, double targetSpeed, const string& carName) {
    // Find closest speed bin
    int targetSpeedBin = (int)round((targetSpeed - SPEED_MIN_BIN) / SPEED_BIN_W);
    
    if (targetSpeedBin < 0 || targetSpeedBin >= nSpeedBins) {
        cout << "Error: Speed " << targetSpeed << " km/h is out of range (" 
             << SPEED_MIN_BIN << "-" << SPEED_MAX_BIN << " km/h)\n";
        return;
    }
    
    double actualSpeed = SPEED_MIN_BIN + (targetSpeedBin + 0.5) * SPEED_BIN_W;
    
    // Collect data for this speed bin
    vector<double> slipValues;
    vector<double> fxValues;
    vector<int> counts;
    
    for (int sb = 0; sb < nRelBins; sb++) {
        if (cntFx[targetSpeedBin][sb] > 0) {
            double slip = SLIP_REL_MIN + (sb + 0.5) * SLIP_REL_BIN_W;
            double fx = sumFx[targetSpeedBin][sb] / cntFx[targetSpeedBin][sb];
            slipValues.push_back(slip);
            fxValues.push_back(fx);
            counts.push_back(cntFx[targetSpeedBin][sb]);
        }
    }
    
    if (slipValues.empty()) {
        cout << "No data available for speed ~" << actualSpeed << " km/h\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_fx_vs_slip_" + to_string((int)actualSpeed) + "kph.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "# Data\n";
    pyScript << "slip_ratio = [";
    for (size_t i = 0; i < slipValues.size(); i++) {
        pyScript << slipValues[i];
        if (i < slipValues.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "fx_N = [";
    for (size_t i = 0; i < fxValues.size(); i++) {
        pyScript << fxValues[i];
        if (i < fxValues.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "sample_count = [";
    for (size_t i = 0; i < counts.size(); i++) {
        pyScript << counts[i];
        if (i < counts.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    // Find peak
    auto maxIt = max_element(fxValues.begin(), fxValues.end());
    size_t maxIdx = distance(fxValues.begin(), maxIt);
    
    pyScript << "# Create figure with two subplots\n";
    pyScript << "fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))\n\n";
    
    pyScript << "# Main plot: Fx vs Slip Ratio\n";
    pyScript << "ax1.plot(slip_ratio, fx_N, 'b-', linewidth=2, marker='o', markersize=6, label='Longitudinal Force')\n";
    pyScript << "ax1.axvline(x=" << slipValues[maxIdx] << ", color='r', linestyle='--', alpha=0.7, label='Peak Fx')\n";
    pyScript << "ax1.axhline(y=" << *maxIt << ", color='r', linestyle='--', alpha=0.7)\n";
    pyScript << "ax1.grid(True, alpha=0.3)\n";
    pyScript << "ax1.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_title('Fx vs Slip Ratio at " << fixed << setprecision(1) << actualSpeed 
             << " km/h - " << carName << "', fontsize=14, fontweight='bold')\n";
    pyScript << "ax1.legend(fontsize=10)\n";
    pyScript << "ax1.text(0.02, 0.98, f'Peak: {" << *maxIt << ":.0f} N @ slip ratio {" 
             << slipValues[maxIdx] << ":.3f}', transform=ax1.transAxes, fontsize=10, verticalalignment='top', "
             << "bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))\n\n";
    
    pyScript << "# Secondary plot: Sample count per bin\n";
    pyScript << "ax2.bar(slip_ratio, sample_count, width=" << SLIP_REL_BIN_W * 0.8 
             << ", color='steelblue', alpha=0.7, edgecolor='black')\n";
    pyScript << "ax2.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.set_ylabel('Sample Count', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.set_title('Data Point Distribution', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.grid(True, alpha=0.3, axis='y')\n\n";
    
    pyScript << "plt.tight_layout()\n";
    
    // Save to file
    string imageName = "plot_3d_surface_fx_speed_slip.png";
    pyScript << "plt.savefig('" << imageName << "', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: " << imageName << "')\n\n";
    
    pyScript << "# Display the plot\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    cout << "✓ Plot will be saved as: " << imageName << "\n\n";
    
    // Try to execute Python script
    cout << "Attempting to generate plot...\n";
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script (Python may not be in PATH).\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Surface Plot (Fx vs Speed vs Slip)
// =========================

void generate3DSurfacePlot(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                           int nSpeedBins, int nRelBins, const string& carName) {
    string scriptName = "plot_3d_surface_fx_speed_slip.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create 3D Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "# Generate data grid\n";
    pyScript << "speed_bins = np.linspace(" << SPEED_MIN_BIN << ", " << SPEED_MAX_BIN << ", " << nSpeedBins << ")\n";
    pyScript << "slip_bins = np.linspace(" << SLIP_REL_MIN << ", " << SLIP_REL_MAX << ", " << nRelBins << ")\n";
    pyScript << "Speed, Slip = np.meshgrid(speed_bins, slip_bins)\n\n";
    
    pyScript << "# Fx data (transposed for meshgrid)\n";
    pyScript << "Fx = np.array([\n";
    for (int sb = 0; sb < nRelBins; sb++) {
        pyScript << "    [";
        for (int vb = 0; vb < nSpeedBins; vb++) {
            if (cntFx[vb][sb] > 0) {
                double fx = sumFx[vb][sb] / cntFx[vb][sb];
                pyScript << fx;
            } else {
                pyScript << "np.nan";
            }
            if (vb < nSpeedBins - 1) pyScript << ", ";
        }
        pyScript << "]";
        if (sb < nRelBins - 1) pyScript << ",\n";
        else pyScript << "\n";
    }
    pyScript << "])\n\n";
    
    pyScript << "# Create 3D surface plot\n";
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "# Plot surface (mask NaN values)\n";
    pyScript << "surf = ax.plot_surface(Speed, Slip, Fx, cmap='viridis', alpha=0.8, "
             << "edgecolor='none', antialiased=True)\n\n";
    
    pyScript << "# Add contour projection on bottom\n";
    pyScript << "ax.contourf(Speed, Slip, Fx, zdir='z', offset=np.nanmin(Fx)-100, cmap='viridis', alpha=0.5)\n\n";
    
    pyScript << "# Labels and title\n";
    pyScript << "ax.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Slip Ratio', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title('3D Surface: Fx vs Speed vs Slip Ratio - " << carName 
             << "', fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "# Color bar\n";
    pyScript << "fig.colorbar(surf, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')\n\n";
    
    pyScript << "# Adjust viewing angle\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_surface_fx_speed_slip.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('3D surface plot saved as: plot_3d_surface_fx_speed_slip.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ 3D surface plot script generated: " << scriptName << "\n";
    cout << "Generating 3D plot...\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Interactive Plot Menu (Updated)
// =========================

void interactivePlotMenu(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                         int nSpeedBins, int nRelBins, const string& carName) {
    while (true) {
        cout << "\n╔════════════════════════════════════════════════════════════╗\n";
        cout << "║          Interactive Fx vs Slip Plotter                   ║\n";
        cout << "╠════════════════════════════════════════════════════════════╣\n";
        cout << "║  Options:                                                  ║\n";
        cout << "║  1. Plot Fx vs Slip at specific speed                     ║\n";
        cout << "║  2. Generate 3D surface plot (Fx vs Speed vs Slip)        ║\n";
        cout << "║  0. Exit plotter                                           ║\n";
        cout << "╚════════════════════════════════════════════════════════════╝\n";
        cout << "Choice: ";
        
        int menuChoice;
        cin >> menuChoice;
        
        if (cin.fail()) {
            cin.clear();
            cin.ignore(10000, '\n');
            cout << "Invalid input. Please enter a number.\n";
            continue;
        }
        
        if (menuChoice == 0) {
            cout << "Exiting plotter.\n";
            break;
        }
        
        if (menuChoice == 1) {
            cout << "\nEnter speed in km/h (valid range: " << SPEED_MIN_BIN << " - " << SPEED_MAX_BIN << " km/h): ";
            double querySpeed;
            cin >> querySpeed;
            
            if (cin.fail()) {
                cin.clear();
                cin.ignore(10000, '\n');
                cout << "Invalid input.\n";
                continue;
            }
            
            generatePythonPlotScript(sumFx, cntFx, nSpeedBins, nRelBins, querySpeed, carName);
        }
        else if (menuChoice == 2) {
            generate3DSurfacePlot(sumFx, cntFx, nSpeedBins, nRelBins, carName);
        }
        else {
            cout << "Invalid choice.\n";
        }
        
        cout << "\nPress Enter to continue...";
        cin.ignore(10000, '\n');
        cin.get();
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
        cout << "Slip relative data: " << currentCar.slipRelSamples_slip.size() << " raw samples\n";
        cout << "Slip differential data: " << currentCar.slipDiffSamples_slip.size() << " raw samples\n\n";
    }

    // =========================
    // INPUT FILE SELECTION
    // =========================

    vector<string> inputFiles = listInputFiles();

    if (inputFiles.empty()) {
        cerr << "No input files found in '" << INPUT_FILES_DIR << "/' folder.\n";
        cerr << "Please add CSV files to the '" << INPUT_FILES_DIR << "' directory.\n";
        return 1;
    }

    cout << "\nAvailable input files:\n";
    for (size_t i = 0; i < inputFiles.size(); i++) {
        cout << (i + 1) << " - " << inputFiles[i] << "\n";
    }
    cout << "\nSelect input file: ";

    int fileChoice;
    cin >> fileChoice;
    cin.ignore();

    if (fileChoice < 1 || fileChoice > (int)inputFiles.size()) {
        cout << "Invalid choice.\n";
        return 1;
    }

    string selectedFile = string(INPUT_FILES_DIR) + "/" + inputFiles[fileChoice - 1];
    cout << "Opening: " << selectedFile << "\n\n";

    ifstream in(selectedFile);

    if (!in.is_open()) {
        cerr << "Failed to open input CSV: " << selectedFile << "\n";
        return 1;
    }

    ofstream outSamples(OUT_SAMPLES_FILE);
    ofstream outSlipRelBins(OUT_FX_VS_SLIP_REL_FILE);
    ofstream outSlipRelCurrent(OUT_FX_VS_SLIP_REL_CURRENT);
    ofstream outSlipDiffBins(OUT_FX_VS_SLIP_DIFF_FILE);
    ofstream outSlipDiffCurrent(OUT_FX_VS_SLIP_DIFF_CURRENT);
    ofstream outOptSlipSpeed(OUT_OPT_SLIP_VS_SPEED_FILE);
    ofstream outOptSlipCurrent(OUT_OPT_SLIP_CURRENT_FILE);

    if (!outSamples.is_open() || !outSlipRelBins.is_open() || !outSlipRelCurrent.is_open() ||
        !outSlipDiffBins.is_open() || !outSlipDiffCurrent.is_open() || 
        !outOptSlipSpeed.is_open() || !outOptSlipCurrent.is_open()) {
        cerr << "Failed to open one of the output files.\n";
        return 1;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "Empty file.\n";
        return 1;
    }

    vector<string> header = parseCSVLine(stripBOM(line));

    // Find required columns
    int cTime = findColByKey(header, { "Time" });
    int cAx = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax" });
    int cFL = findColByKey(header, { "front_left_speed" });
    int cFR = findColByKey(header, { "front_right_speed" });
    int cRL = findColByKey(header, { "rear_left_speed" });
    int cRR = findColByKey(header, { "rear_right_speed" });
    int cTPS = findColByKey(header, { "tps", "throttle" });

// Fallback: GPS speed if wheel speeds not available
int cGPSSpeed = findColByKey(header, { "speed_gps", "gps_speed", "speed" });

// Optional columns for advanced filtering
int cGear = findColByKey(header, { "gear", "gear_ecumaster" });
int cRPM = findColByKey(header, { "rpm", "engine_rpm", "engine_speed" });
int cGearChangeTime = findColByKey(header, { "gear_change_time" });

bool hasGear = (cGear >= 0);
bool hasRPM = (cRPM >= 0);
bool hasGearChangeTime = (cGearChangeTime >= 0);

// Check data source availability
bool hasWheelSpeeds = (cFL >= 0 && cFR >= 0 && cRL >= 0 && cRR >= 0);
bool hasGPSSpeed = (cGPSSpeed >= 0);

if (!hasWheelSpeeds && !hasGPSSpeed) {
    cerr << "Error: No speed data found!\n";
    cerr << "Need either:\n";
    cerr << "  - All wheel speeds (front_left_speed, front_right_speed, rear_left_speed, rear_right_speed)\n";
    cerr << "  - OR GPS speed (speed_gps)\n";
    return 1;
}

// Check other required columns
vector<int> requiredCols = {cTime, cAx, cTPS};
bool missingRequired = false;
for (int col : requiredCols) {
    if (col < 0) {
        missingRequired = true;
        break;
    }
}

if (missingRequired) {
    cerr << "Could not find required columns.\n";
    cerr << "Need: Time, accelerometer_racebox_x (or accel_x/ax), tps (or throttle)\n";
    return 1;
}

// Display data source info
if (hasWheelSpeeds) {
    cout << "✓ Using individual wheel speed sensors\n";
    cout << "  - Slip ratio calculation: ENABLED\n";
} else {
    cout << "⚠ Using GPS speed (wheel speed sensors not found)\n";
    cout << "  - Slip ratio calculation: DISABLED (requires individual wheel speeds)\n";
}

// Info about optional columns
if (USE_ADVANCED_COASTDOWN_FILTER) {
    if (hasGear) cout << "✓ Gear data detected - advanced coastdown filtering enabled\n";
    else cout << "⚠ Gear data not found - using basic coastdown filtering\n";
    
    if (hasRPM) cout << "✓ RPM data detected - will be used in coastdown scoring\n";
    else cout << "⚠ RPM data not found - coastdown scoring will not include RPM\n";
}

if (USE_GEAR_CHANGE_FILTER_WOT) {
    if (hasGear) cout << "✓ Gear change filtering for WOT enabled\n";
    else cout << "⚠ Gear data not found - gear change filtering disabled\n";
}

cout << "\nReading CSV data...\n";

vector<double> t_s, ax_mps2, wfl_rads, wfr_rads, wrl_rads, wrr_rads, gps_speed_kph, tps;
vector<int> gear;
vector<double> rpm;
vector<double> gearChangeTime;

t_s.reserve(10000);

double t0_ms = 0.0;
bool haveT0 = false;

int rowCount = 0;
int skippedIncompleteRows = 0;
int rejectedEmptyLine = 0;
int rejectedTimeConversion = 0;
int rejectedAxConversion = 0;
int rejectedFLConversion = 0;
int rejectedFRConversion = 0;
int rejectedRLConversion = 0;
int rejectedRRConversion = 0;
int rejectedGPSConversion = 0;
int rejectedTPSConversion = 0;

while (getline(in, line)) {
    if (line.empty()) {
        rejectedEmptyLine++;
        continue;
    }
    rowCount++;
    
    vector<string> row = parseCSVLine(line);
    
    // Check if row has required columns
    bool rowComplete = (cTime < (int)row.size() && cAx < (int)row.size() && cTPS < (int)row.size());
    
    // Check data source columns
    if (hasWheelSpeeds) {
        rowComplete = rowComplete && (cFL < (int)row.size() && cFR < (int)row.size() && 
                                     cRL < (int)row.size() && cRR < (int)row.size());
    } else {
        rowComplete = rowComplete && (cGPSSpeed < (int)row.size());
    }
    
    if (!rowComplete) {
        skippedIncompleteRows++;
        continue;
    }

    double timeVal = 0, axVal = 0, fl = 0, fr = 0, rl = 0, rr = 0, gpsSpeed = 0, tp = 0;
    
    if (!toDouble(row[cTime], timeVal)) {
        rejectedTimeConversion++;
        continue;
    }
    if (!toDouble(row[cAx], axVal)) {
        rejectedAxConversion++;
        continue;
    }
    
    // Read speed data based on available source
    if (hasWheelSpeeds) {
        if (!toDouble(row[cFL], fl)) {
            rejectedFLConversion++;
            continue;
        }
        if (!toDouble(row[cFR], fr)) {
            rejectedFRConversion++;
            continue;
        }
        if (!toDouble(row[cRL], rl)) {
            rejectedRLConversion++;
            continue;
        }
        if (!toDouble(row[cRR], rr)) {
            rejectedRRConversion++;
            continue;
        }
    } else {
        if (!toDouble(row[cGPSSpeed], gpsSpeed)) {
            rejectedGPSConversion++;
            continue;
        }
    }
    
    if (!toDouble(row[cTPS], tp)) {
        rejectedTPSConversion++;
        continue;
    }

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
    
    if (hasWheelSpeeds) {
        wfl_rads.push_back(toRads(fl));
        wfr_rads.push_back(toRads(fr));
        wrl_rads.push_back(toRads(rl));
        wrr_rads.push_back(toRads(rr));
        gps_speed_kph.push_back(0); // Not used
    } else {
        // GPS speed mode - store GPS speed, wheel speeds are invalid
        wfl_rads.push_back(0);
        wfr_rads.push_back(0);
        wrl_rads.push_back(0);
        wrr_rads.push_back(0);
        gps_speed_kph.push_back(gpsSpeed); // GPS speed is already in km/h typically
    }
    
    tps.push_back(tp);
    
    // Read optional columns
    if (hasGear && cGear < (int)row.size()) {
        double gearVal = 0;
        if (toDouble(row[cGear], gearVal)) {
            gear.push_back((int)round(gearVal));
        } else {
            gear.push_back(-1);
        }
    } else {
        gear.push_back(-1);
    }
    
    if (hasRPM && cRPM < (int)row.size()) {
        double rpmVal = 0;
        if (toDouble(row[cRPM], rpmVal)) {
            rpm.push_back(rpmVal);
        } else {
            rpm.push_back(0);
        }
    } else {
        rpm.push_back(0);
    }
    
    if (hasGearChangeTime && cGearChangeTime < (int)row.size()) {
        double gctVal = 0;
        if (toDouble(row[cGearChangeTime], gctVal)) {
            gearChangeTime.push_back(gctVal);
        } else {
            gearChangeTime.push_back(0);
        }
    } else {
        gearChangeTime.push_back(0);
    }
}

if (skippedIncompleteRows > 0) {
    cout << "Skipped " << skippedIncompleteRows << " incomplete rows (missing required columns)\n";
}

if (t_s.size() < 10) {
    cerr << "Not enough usable rows.\n";
    return 1;
}

cout << "Read " << t_s.size() << " valid samples from " << rowCount << " rows\n";

// Print detailed rejection reasons
int totalRejected = rejectedEmptyLine + skippedIncompleteRows + rejectedTimeConversion + 
                    rejectedAxConversion + rejectedFLConversion + rejectedFRConversion + 
                    rejectedRLConversion + rejectedRRConversion + rejectedGPSConversion + 
                    rejectedTPSConversion;

if (totalRejected > 0) {
    cout << "\n=== CSV Row Rejection Summary ===\n";
    cout << "Total rows processed: " << rowCount + rejectedEmptyLine << "\n";
    cout << "Total rows rejected: " << totalRejected << "\n";
    cout << "\nRejection reasons:\n";
    if (rejectedEmptyLine > 0)
        cout << "  Empty lines: " << rejectedEmptyLine << "\n";
    if (skippedIncompleteRows > 0)
        cout << "  Missing required columns: " << skippedIncompleteRows << "\n";
    if (rejectedTimeConversion > 0)
        cout << "  Time conversion failed: " << rejectedTimeConversion << "\n";
    if (rejectedAxConversion > 0)
        cout << "  Accelerometer conversion failed: " << rejectedAxConversion << "\n";
    if (hasWheelSpeeds) {
        if (rejectedFLConversion > 0)
            cout << "  Front left speed conversion failed: " << rejectedFLConversion << "\n";
        if (rejectedFRConversion > 0)
            cout << "  Front right speed conversion failed: " << rejectedFRConversion << "\n";
        if (rejectedRLConversion > 0)
            cout << "  Rear left speed conversion failed: " << rejectedRLConversion << "\n";
        if (rejectedRRConversion > 0)
            cout << "  Rear right speed conversion failed: " << rejectedRRConversion << "\n";
    } else {
        if (rejectedGPSConversion > 0)
            cout << "  GPS speed conversion failed: " << rejectedGPSConversion << "\n";
    }
    if (rejectedTPSConversion > 0)
        cout << "  TPS conversion failed: " << rejectedTPSConversion << "\n";
    cout << "\n";
}

const double m = VEHICLE_MASS_KG;
const double m_eq = m * (1.0 + ROT_MASS_FRAC);

// Compute gear change times (for filtering)
vector<double> lastGearChangeTime(t_s.size(), -999.0);
if (hasGear) {
    for (size_t i = 1; i < t_s.size(); i++) {
        if (gear[i] != gear[i-1] && gear[i] > 0 && gear[i-1] > 0) {
            lastGearChangeTime[i] = t_s[i];
        } else {
            lastGearChangeTime[i] = lastGearChangeTime[i-1];
        }
    }
}

// Compute vehicle dynamics
vector<double> coastV, coastF;
coastV.reserve(t_s.size());
coastF.reserve(t_s.size());

vector<double> vFront(t_s.size()), vRear(t_s.size());
vector<double> slipRel(t_s.size()), slipDiff(t_s.size());
vector<double> FzF(t_s.size()), FzR(t_s.size());
vector<double> rF(t_s.size()), rR(t_s.size());

int coastdownRejectedGear = 0;
int coastdownRejectedScore = 0;
int coastdownAccepted = 0;

// NEW: Additional coastdown rejection tracking
int coastdownRejectedTPS = 0;
int coastdownRejectedSpeed = 0;
int coastdownRejectedAccel = 0;
int coastdownRejectedNegativeForce = 0;
int coastdownRejectedNonFinite = 0;

for (size_t i = 0; i < t_s.size(); i++) {
    double ax = ax_mps2[i];
    double v = 0; // Vehicle speed in km/h
    
    if (hasWheelSpeeds) {
        // Calculate from wheel speeds
        v = 0.5 * ((wfl_rads[i] + wfr_rads[i]) * R_EFF_B + 
                   (wrl_rads[i] + wrr_rads[i]) * R_EFF_B) * MPS_TO_KPH;
    } else {
        // Use GPS speed directly
        v = gps_speed_kph[i];
    }

    // Calculate total downforce
    double F_downforce = calcDownforceTotal(v);
    
    // Distribute downforce between axles
    double F_down_front = F_downforce * (1.0 - AERO_DIST);
    double F_down_rear = F_downforce * AERO_DIST;

    // Load transfer with aerodynamic downforce
    double fzF = m * G_MPS2 * (CG_TO_REAR_M / WHEELBASE_M) 
                 - m * ax * (CG_HEIGHT_M / WHEELBASE_M)
                 + F_down_front;
    double fzR = m * G_MPS2 * (CG_TO_FRONT_M / WHEELBASE_M) 
                 + m * ax * (CG_HEIGHT_M / WHEELBASE_M)
                 + F_down_rear;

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

    double vF = 0, vR = 0;
    
    if (hasWheelSpeeds) {
        double vfl = wfl_rads[i] * rf * MPS_TO_KPH;
        double vfr = wfr_rads[i] * rf * MPS_TO_KPH;
        double vrl = wrl_rads[i] * rr_eff * MPS_TO_KPH;
        double vrr = wrr_rads[i] * rr_eff * MPS_TO_KPH;

        vF = 0.5 * (vfl + vfr);
        vR = 0.5 * (vrl + vrr);

        vFront[i] = vF;
        vRear[i] = vR;

        if (vF > EPS_SPEED_KPH) slipRel[i] = (vR / vF) - 1.0;
        else slipRel[i] = NAN;

        slipDiff[i] = (vR - vF);
    } else {
        // GPS mode - cannot calculate slip ratio
        vF = v;
        vR = v;
        vFront[i] = v;
        vRear[i] = v;
        slipRel[i] = NAN;
        slipDiff[i] = NAN;
    }

    // Coastdown detection with optional advanced filtering
    // Check basic conditions first
    if (tps[i] > TPS_COAST_MAX) {
        continue; // Not coastdown - don't count
    }
    
    if (vF < COAST_MIN_SPEED) {
        coastdownRejectedSpeed++;
        continue;
    }
    
    if (ax > COAST_MIN_DECEL) {
        coastdownRejectedAccel++;
        continue;
    }
    
    if (ax < COAST_MAX_DECEL) {
        coastdownRejectedAccel++;
        continue;
    }
    
    // Passed basic coastdown criteria
    bool accept = true;
    
    // Check gear change time filter
    if (USE_ADVANCED_COASTDOWN_FILTER && hasGear) {
        if ((t_s[i] - lastGearChangeTime[i]) <= COASTDOWN_GEAR_CHANGE_REJECT_TIME) {
            accept = false;
            coastdownRejectedGear++;
        }
        
        // Check active gear changing
        if (hasGearChangeTime && gearChangeTime[i] > 0.1) {
            accept = false;
            coastdownRejectedGear++;
        }
    }
    
    // Weighted score filter
    if (accept && USE_ADVANCED_COASTDOWN_FILTER) {
        double score = computeCoastdownScore(gear[i], ax, rpm[i], hasGear, hasRPM);
        if (score < COASTDOWN_MIN_SCORE) {
            accept = false;
            coastdownRejectedScore++;
        }
    }
    
    if (accept) {
        double Froad = -m_eq * ax;
        if (Froad <= 0.0) {
            coastdownRejectedNegativeForce++;
        } else if (!isfinite(Froad)) {
            coastdownRejectedNonFinite++;
        } else {
            coastV.push_back(vF);
            coastF.push_back(Froad);
            coastdownAccepted++;
        }
    }
}
    
cout << "\n=== Coastdown Detection Summary ===\n";
cout << "Total samples analyzed: " << t_s.size() << "\n";
cout << "Coastdown candidates (TPS <= " << TPS_COAST_MAX << "): " 
     << (coastdownAccepted + coastdownRejectedSpeed + coastdownRejectedAccel + 
         coastdownRejectedGear + coastdownRejectedScore + coastdownRejectedNegativeForce + 
         coastdownRejectedNonFinite) << "\n";
cout << "\nCoastdown rejection breakdown:\n";
if (coastdownRejectedSpeed > 0)
    cout << "  Speed too low (< " << COAST_MIN_SPEED << " km/h): " << coastdownRejectedSpeed << "\n";
if (coastdownRejectedAccel > 0)
    cout << "  Acceleration out of range (" << COAST_MAX_DECEL << " to " << COAST_MIN_DECEL << " m/s²): " 
         << coastdownRejectedAccel << "\n";
if (coastdownRejectedGear > 0)
    cout << "  Gear change filter: " << coastdownRejectedGear << "\n";
if (coastdownRejectedScore > 0)
    cout << "  Low quality score (< " << COASTDOWN_MIN_SCORE << "): " << coastdownRejectedScore << "\n";
if (coastdownRejectedNegativeForce > 0)
    cout << "  Negative/zero force: " << coastdownRejectedNegativeForce << "\n";
if (coastdownRejectedNonFinite > 0)
    cout << "  Non-finite force: " << coastdownRejectedNonFinite << "\n";
cout << "  ✓ ACCEPTED: " << coastdownAccepted << "\n";

// =========================
// COASTDOWN PROCESSING
// =========================
    
double A = currentCar.roadLoad.A;
double B = currentCar.roadLoad.B;
double C = currentCar.roadLoad.C;

RoadLoadCoeff newCoeff, combinedCoeff;
bool hasNewCoastdown = (coastV.size() >= 12);

if (hasNewCoastdown) {
    cout << "\nNew coastdown data found (" << coastV.size() << " points)\n";

    bool newFitOK;
    if (USE_KNOWN_DRAG) {
        // Fit only rolling resistance (A, B), drag is known
        newFitOK = fitRoadLoadAB(coastV, coastF, newCoeff.A, newCoeff.B);
        newCoeff.C = 0.0; // C is handled by drag formula
        cout << "Using known aerodynamic drag: F_drag = 0.5 * " << AERO_CDA << " * " << AIR_DENSITY 
             << " * v^2\n";
    } else {
        newFitOK = fitRoadLoadABC(coastV, coastF, newCoeff.A, newCoeff.B, newCoeff.C);
    }
    
    newCoeff.numPoints = coastV.size();
    newCoeff.timestamp = getCurrentTimestamp();

    if (newFitOK) {
        if (USE_KNOWN_DRAG) {
            cout << "Rolling resistance fit: F_roll = " << newCoeff.A << " + " << newCoeff.B << "*v\n";
            cout << "Total road load: F = " << newCoeff.A << " + " << newCoeff.B 
                 << "*v + F_drag(v)\n";
        } else {
            cout << "Empirical fit: F = " << newCoeff.A << " + " << newCoeff.B 
                 << "*v + " << newCoeff.C << "*v^2\n";
        }
    }
    
    // Check if we have old data to combine
    if (!isNewCar && currentCar.roadLoad.numPoints > 0 && !currentCar.coastdownSpeeds.empty()) {
        cout << "Old fit: F = " << currentCar.roadLoad.A << " + " << currentCar.roadLoad.B
            << "*v + " << currentCar.roadLoad.C << "*v^2\n";

        if (newFitOK) {
            // Combine RAW coastdown points from old and new
            vector<double> combinedV = currentCar.coastdownSpeeds;
            vector<double> combinedF = currentCar.coastdownForces;
            combinedV.insert(combinedV.end(), coastV.begin(), coastV.end());
            combinedF.insert(combinedF.end(), coastF.begin(), coastF.end());

            bool combinedFitOK;
            if (USE_KNOWN_DRAG) {
                combinedFitOK = fitRoadLoadAB(combinedV, combinedF, combinedCoeff.A, combinedCoeff.B);
                combinedCoeff.C = 0.0;
            } else {
                combinedFitOK = fitRoadLoadABC(combinedV, combinedF, combinedCoeff.A, combinedCoeff.B, combinedCoeff.C);
            }
            combinedCoeff.numPoints = combinedV.size();
            combinedCoeff.timestamp = getCurrentTimestamp();

            if (combinedFitOK) {
                if (USE_KNOWN_DRAG) {
                    cout << "Combined rolling resistance fit (" << combinedV.size() << " points): F_roll = "
                        << combinedCoeff.A << " + " << combinedCoeff.B << "*v\n";
                    cout << "Total road load: F = " << combinedCoeff.A << " + " << combinedCoeff.B 
                         << "*v + F_drag(v)\n";
                } else {
                    cout << "Combined fit (" << combinedV.size() << " points): F = "
                        << combinedCoeff.A << " + " << combinedCoeff.B << "*v + "
                        << combinedCoeff.C << "*v^2\n";
                }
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
        // NEW CAR or no old coastdown data - use NEW fit automatically
        if (newFitOK) {
            A = newCoeff.A;
            B = newCoeff.B;
            C = newCoeff.C;
            currentCar.roadLoad = newCoeff;
            currentCar.coastdownSpeeds = coastV;
            currentCar.coastdownForces = coastF;
            cout << "No previous data - automatically using NEW fit.\n";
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

// =========================
// COMPUTE Fx AND WRITE SAMPLE OUTPUT
// =========================
    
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
    
int wotRejectedGearChange = 0;
int wotRejectedTPS = 0;
int wotRejectedSpeed = 0;
int wotRejectedNonFiniteFx = 0;
int wotRejectedNonFiniteSlip = 0;
int wotAccepted = 0;
int wotCandidates = 0;

for (size_t i = 0; i < t_s.size(); i++) {
    double v = vFront[i];
    double ax = ax_mps2[i];

    double Froad;
    if (USE_KNOWN_DRAG) {
        double F_drag = calcDragForce(v);
        Froad = A + B * v + F_drag;
    } else {
        Froad = A + B * v + C * v * v;
    }
    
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

    // WOT filtering with optional gear change rejection
    if (tps[i] < TPS_WOT_MIN) {
        continue;
    }
    
    wotCandidates++;
    
    if (v < MIN_SPEED_FOR_FX) {
        wotRejectedSpeed++;
        continue;
    }
    
    if (!isfinite(Fx)) {
        wotRejectedNonFiniteFx++;
        continue;
    }
    
    bool acceptWOT = true;
    
    // Gear change filter
    if (USE_GEAR_CHANGE_FILTER_WOT && hasGear) {
        if ((t_s[i] - lastGearChangeTime[i]) <= WOT_GEAR_CHANGE_REJECT_TIME) {
            acceptWOT = false;
        }
        
        // Check active gear changing
        if (hasGearChangeTime && gearChangeTime[i] > 0.1) {
            acceptWOT = false;
        }
    }
    
    if (acceptWOT) {
        if (isfinite(slipRel[i])) {
            wotSlipRel.push_back(slipRel[i]);
            wotFx.push_back(Fx);
            wotSpeed.push_back(v);
            wotAccepted++;
        } else {
            wotRejectedNonFiniteSlip++;
        }
        if (isfinite(slipDiff[i])) {
            wotSlipDiff.push_back(slipDiff[i]);
        }
    }
}
    
cout << "\n=== WOT Detection Summary ===\n";
cout << "Total samples analyzed: " << t_s.size() << "\n";
cout << "WOT candidates (TPS >= " << TPS_WOT_MIN << "): " << wotCandidates << "\n";
cout << "\nWOT rejection breakdown:\n";
if (wotRejectedSpeed > 0)
    cout << "  Speed too low (< " << MIN_SPEED_FOR_FX << " km/h): " << wotRejectedSpeed << "\n";
if (wotRejectedNonFiniteFx > 0)
    cout << "  Non-finite Fx: " << wotRejectedNonFiniteFx << "\n";
if (wotRejectedGearChange > 0)
    cout << "  Gear change filter: " << wotRejectedGearChange << "\n";
if (wotRejectedNonFiniteSlip > 0)
    cout << "  Non-finite slip ratio: " << wotRejectedNonFiniteSlip << "\n";
cout << "  ✓ ACCEPTED: " << wotAccepted << "\n\n";

// =========================
// COMPUTE AND WRITE CURRENT SLIP RELATIVE BINS
// =========================
    
cout << "Computing slip relative bins (current run)...\n";
    
int slipRelRejectedNonFinite = 0;
int slipRelRejectedOutOfRange = 0;
int slipRelBinned = 0;
    
for (size_t i = 0; i < wotSlipRel.size(); i++) {
    double v = wotSlipRel[i];
    double d = wotFx[i];
        
    if (!isfinite(v) || !isfinite(d)) {
        slipRelRejectedNonFinite++;
        continue;
    }
    if (v < SLIP_REL_MIN || v >= SLIP_REL_MAX) {
        slipRelRejectedOutOfRange++;
        continue;
    }
    slipRelBinned++;
}
    
cout << "  Slip relative samples for binning: " << wotSlipRel.size() << "\n";
if (slipRelRejectedNonFinite > 0)
    cout << "    Rejected (non-finite): " << slipRelRejectedNonFinite << "\n";
if (slipRelRejectedOutOfRange > 0)
    cout << "    Rejected (out of range " << SLIP_REL_MIN << " to " << SLIP_REL_MAX << "): " 
         << slipRelRejectedOutOfRange << "\n";
cout << "    ✓ Binned successfully: " << slipRelBinned << "\n\n";
    
vector<BinStats> slipRelStatsCurrent = computeBinnedStats(wotSlipRel, wotFx, 
                                                           SLIP_REL_MIN, SLIP_REL_MAX, SLIP_REL_BIN_W);
    
outSlipRelCurrent << "slip_rel_bin_center,mean_Fx_N,std_Fx_N,count\n";
for (const auto& stat : slipRelStatsCurrent) {
    if (stat.count == 0) {
        outSlipRelCurrent << stat.center << ",,,0\n";
    } else {
        outSlipRelCurrent << stat.center << "," << stat.mean << "," << stat.stdDev << "," << stat.count << "\n";
    }
}

// =========================
// MERGE AND COMPUTE COMBINED SLIP RELATIVE BINS
// =========================
    
// Combine current data with existing
mergeSlipData(currentCar, wotSlipRel, wotFx, wotSpeed);
    
cout << "Computing slip relative bins (combined)...\n";
vector<BinStats> slipRelStatsCombined = computeBinnedStats(currentCar.slipRelSamples_slip, 
                                                            currentCar.slipRelSamples_Fx,
                                                            SLIP_REL_MIN, SLIP_REL_MAX, SLIP_REL_BIN_W);
   
outSlipRelBins << "slip_rel_bin_center,mean_Fx_N,std_Fx_N,count\n";
for (const auto& stat : slipRelStatsCombined) {
    if (stat.count == 0) {
        outSlipRelBins << stat.center << ",,,0\n";
    } else {
        outSlipRelBins << stat.center << "," << stat.mean << "," << stat.stdDev << "," << stat.count << "\n";
    }
}

// =========================
// COMPUTE AND WRITE CURRENT SLIP DIFFERENTIAL BINS
// =========================
    
cout << "Computing slip differential bins (current run)...\n";
    
// Need to align wotSlipDiff with wotFx (filter again for differential slip)
vector<double> wotSlipDiffAligned, wotFxDiffAligned, wotSpeedDiffAligned;
for (size_t i = 0; i < t_s.size(); i++) {
    if (tps[i] >= TPS_WOT_MIN && vFront[i] >= MIN_SPEED_FOR_FX) {
        double Froad = A + B * vFront[i] + C * vFront[i] * vFront[i];
        double Fx = m_eq * ax_mps2[i] + Froad;
        
        bool acceptWOT = true;
        if (USE_GEAR_CHANGE_FILTER_WOT && hasGear) {
            if ((t_s[i] - lastGearChangeTime[i]) <= WOT_GEAR_CHANGE_REJECT_TIME) {
                acceptWOT = false;
            }
            if (hasGearChangeTime && gearChangeTime[i] > 0.1) {
                acceptWOT = false;
            }
        }
        
        if (acceptWOT && isfinite(slipDiff[i]) && isfinite(Fx)) {
            wotSlipDiffAligned.push_back(slipDiff[i]);
            wotFxDiffAligned.push_back(Fx);
            wotSpeedDiffAligned.push_back(vFront[i]);
        }
    }
}
    
vector<BinStats> slipDiffStatsCurrent = computeBinnedStats(wotSlipDiffAligned, wotFxDiffAligned,
                                                            SLIP_DIFF_MIN, SLIP_DIFF_MAX, SLIP_DIFF_BIN_W);
    
outSlipDiffCurrent << "slip_diff_bin_center_kph,mean_Fx_N,std_Fx_N,count\n";
for (const auto& stat : slipDiffStatsCurrent) {
    if (stat.count == 0) {
        outSlipDiffCurrent << stat.center << ",,,0\n";
    } else {
        outSlipDiffCurrent << stat.center << "," << stat.mean << "," << stat.stdDev << "," << stat.count << "\n";
    }
}

// =========================
// MERGE AND COMPUTE COMBINED SLIP DIFFERENTIAL BINS
// =========================
    
mergeSlipDiffData(currentCar, wotSlipDiffAligned, wotFxDiffAligned, wotSpeedDiffAligned);
    
cout << "Computing slip differential bins (combined)...\n";
vector<BinStats> slipDiffStatsCombined = computeBinnedStats(currentCar.slipDiffSamples_slip,
                                                             currentCar.slipDiffSamples_Fx,
                                                             SLIP_DIFF_MIN, SLIP_DIFF_MAX, SLIP_DIFF_BIN_W);
    
outSlipDiffBins << "slip_diff_bin_center_kph,mean_Fx_N,std_Fx_N,count\n";
for (const auto& stat : slipDiffStatsCombined) {
    if (stat.count == 0) {
        outSlipDiffBins << stat.center << ",,,0\n";
    } else {
        outSlipDiffBins << stat.center << "," << stat.mean << "," << stat.stdDev << "," << stat.count << "\n";
    }
}

// =========================
// OPTIMAL SLIP VS SPEED (3D MAPPING) - CURRENT RUN
// =========================
    
cout << "Computing optimal slip vs speed (current run)...\n";
    
int nSpeedBins = (int)ceil((SPEED_MAX_BIN - SPEED_MIN_BIN) / SPEED_BIN_W);
int nRelBins = (int)ceil((SLIP_REL_MAX - SLIP_REL_MIN) / SLIP_REL_BIN_W);
    
vector<vector<double>> sumFxCurrent(nSpeedBins, vector<double>(nRelBins, 0.0));
vector<vector<int>> cntFxCurrent(nSpeedBins, vector<int>(nRelBins, 0));

int optimalRejectedNonFinite = 0;
int optimalRejectedSpeedRange = 0;
int optimalRejectedSlipRange = 0;
int optimalBinned = 0;
    
// Build 2D map: speed × slip → Fx
for (size_t i = 0; i < wotSlipRel.size(); i++) {
    double v = wotSpeed[i];
    double s = wotSlipRel[i];
    double Fx = wotFx[i];
        
    if (!isfinite(v) || !isfinite(s) || !isfinite(Fx)) {
        optimalRejectedNonFinite++;
        continue;
    }
    if (v < SPEED_MIN_BIN || v >= SPEED_MAX_BIN) {
        optimalRejectedSpeedRange++;
        continue;
    }
    if (s < SLIP_REL_MIN || s >= SLIP_REL_MAX) {
        optimalRejectedSlipRange++;
        continue;
    }

    int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
    int sb = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
        
    if (vb < 0 || vb >= nSpeedBins) continue;
    if (sb < 0 || sb >= nRelBins) continue;

    sumFxCurrent[vb][sb] += Fx;
    cntFxCurrent[vb][sb] += 1;
    optimalBinned++;
}
    
cout << "  3D mapping samples: " << wotSlipRel.size() << "\n";
if (optimalRejectedNonFinite > 0)
    cout << "    Rejected (non-finite): " << optimalRejectedNonFinite << "\n";
if (optimalRejectedSpeedRange > 0)
    cout << "    Rejected (speed out of range " << SPEED_MIN_BIN << "-" << SPEED_MAX_BIN << " km/h): " 
         << optimalRejectedSpeedRange << "\n";
if (optimalRejectedSlipRange > 0)
    cout << "    Rejected (slip out of range " << SLIP_REL_MIN << "-" << SLIP_REL_MAX << "): " 
         << optimalRejectedSlipRange << "\n";
cout << "    ✓ Mapped to 2D grid: " << optimalBinned << "\n\n";

vector<vector<double>> sumFxCombined(nSpeedBins, vector<double>(nRelBins, 0.0));
vector<vector<int>> cntFxCombined(nSpeedBins, vector<int>(nRelBins, 0));

// Build 2D map from ALL stored raw data
for (size_t i = 0; i < currentCar.slipRelSamples_slip.size(); i++) {
    double v = currentCar.slipRelSamples_speed[i];
    double s = currentCar.slipRelSamples_slip[i];
    double Fx = currentCar.slipRelSamples_Fx[i];
        
    if (!isfinite(v) || !isfinite(s) || !isfinite(Fx)) continue;
    if (v < SPEED_MIN_BIN || v >= SPEED_MAX_BIN) continue;
    if (s < SLIP_REL_MIN || s >= SLIP_REL_MAX) continue;

    int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
    int sb = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
        
    if (vb < 0 || vb >= nSpeedBins) continue;
    if (sb < 0 || sb >= nRelBins) continue;

    sumFxCombined[vb][sb] += Fx;
    cntFxCombined[vb][sb] += 1;
}

outOptSlipSpeed << "speed_bin_center_kph,optimal_slip_rel,mean_Fx_at_opt_N,count_at_opt\n";
for (int vb = 0; vb < nSpeedBins; vb++) {
    double vCenter = SPEED_MIN_BIN + (vb + 0.5) * SPEED_BIN_W;

    double bestMean = -1e100;
    double bestSlip = NAN;
    int bestCount = 0;

    for (int sb = 0; sb < nRelBins; sb++) {
        if (cntFxCombined[vb][sb] == 0) continue;
        double mean = sumFxCombined[vb][sb] / cntFxCombined[vb][sb];
        if (mean > bestMean) {
            bestMean = mean;
            bestSlip = SLIP_REL_MIN + (sb + 0.5) * SLIP_REL_BIN_W;
            bestCount = cntFxCombined[vb][sb];
        }
    }

    if (!isfinite(bestSlip)) {
        outOptSlipSpeed << vCenter << ",,,0\n";
    } else {
        outOptSlipSpeed << vCenter << "," << bestSlip << "," << bestMean << "," << bestCount << "\n";
    }
}
    
// Close output files before interactive menu
outSamples.close();
outSlipRelBins.close();
outSlipRelCurrent.close();
outSlipDiffBins.close();
outSlipDiffCurrent.close();
outOptSlipSpeed.close();
outOptSlipCurrent.close();

 // =========================
    // INTERACTIVE PLOT MENU
    // =========================
    
cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
cout << "║  All analysis complete! Would you like to plot Fx vs Slip Ratio?  ║\n";
cout << "╚════════════════════════════════════════════════════════════════════╝\n";
cout << "Enter interactive plotter? (y/n): ";
    
char plotChoice;
cin >> plotChoice;
cin.ignore();
    
if (plotChoice == 'y' || plotChoice == 'Y') {
    interactivePlotMenu(sumFxCombined, cntFxCombined, nSpeedBins, nRelBins, currentCar.name);
}

// =========================
// SAVE CAR DATA
// =========================
    
if (saveCarData(currentCar)) {
    cout << "Car data saved successfully.\n";
} else {
    cout << "Failed to save car data.\n";
}

    return 0;
}