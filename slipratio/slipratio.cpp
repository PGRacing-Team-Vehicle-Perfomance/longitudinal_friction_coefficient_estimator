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
#include <deque>  // DODANE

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
#define CG_DIST_FRONT      0.48
#define CG_TO_FRONT_M      (WHEELBASE_M * (1 - CG_DIST_FRONT)) // distance from CG to front axle (Lf)
#define CG_TO_REAR_M       (WHEELBASE_M - CG_TO_FRONT_M) // Lr

// Aerodynamics - DOWNFORCE (affects load transfer, not drag!)
#define USE_KNOWN_DOWNFORCE 1         // 1 = use known downforce formula, 0 = ignore downforce
#define AERO_CLA           3.73        // Lift coefficient * reference area in m² - DOWNFORCE
#define AERO_DIST_FRONT    0.51
#define AERO_DIST          (1 - AERO_DIST_FRONT)       // Aerodynamic distribution to rear axle 
#define AIR_DENSITY        1.225      // kg/m³ (sea level, 15°C)

// Aerodynamics - DRAG (affects coastdown resistance)
#define USE_KNOWN_DRAG     0          // 1 = use known drag formula, 0 = fit from coastdown
#define AERO_CDA           1.56          // Drag coefficient × Area (m²) - total CdA of vehicle

// PREDEFINED ROAD LOAD
#define USE_PREDEFINED_ROAD_LOAD  1   // 1 = use predefined A,B,C below, 0 = fit from data

#define PREDEFINED_ROAD_LOAD_A    0 // 152.249    // Constant term [N] (rolling resistance base)
#define PREDEFINED_ROAD_LOAD_B    0 // 10.7115     // Linear term [N/(km/h)] (speed-dependent rolling)
#define PREDEFINED_ROAD_LOAD_C    0    // Quadratic term [N/(km/h)²] (aero drag if USE_KNOWN_DRAG=0)

// Unit conversion
#define MPS_TO_KPH 3.6
#define KPH_TO_MPS (1.0 / 3.6)

// =========================
// Rotational Inertia Configuration
// =========================
// Rotating components (wheels, drivetrain) add effective mass during acceleration/deceleration
// m_eq = m * (1 + ROT_MASS_FRAC)
//
// CHOOSE ONE:
//   USE_ROTATIONAL_INERTIA = 1: Accurate physics, use m_eq everywhere (coastdown + WOT)
//   USE_ROTATIONAL_INERTIA = 0: Simplified model, use m everywhere (ignore rotating mass)
//
// CRITICAL: This flag affects BOTH coastdown and WOT calculations for consistency!
#define USE_ROTATIONAL_INERTIA      1      // 1 = include rotational inertia, 0 = ignore (simplification)
#define ROT_MASS_FRAC               0.03   // Typical value: 3% additional equivalent mass (only used if enabled)

// Tire effective rolling radius model: R_eff(Fz) = R_EFF_A * Fz_wheel + R_EFF_B
// Empirical fit: R_eff = 2e-5 * Fz + 0.211
#define R_EFF_A            2.0e-5     // slope (m/N)
#define R_EFF_B            0.211      // intercept (m)
#define R_MIN_M            0.150      // clamp so you don't create unrealistic radii

// NEW: Nominal tire radius for omega calculation (unloaded/free rolling radius)
#define R_NOMINAL_M        0.2057      // Nominal tire radius in meters (used for v = omega * R)

// Slip computation guards
#define EPS_SPEED_KPH      10        // below this vehicle speed we avoid slip ratio explosion
#define MIN_SPEED_FOR_FX   10        // only compute Fx/slip curves above this speed (km/h)

// Segment detection thresholds
#define TPS_WOT_MIN        100.0       // WOT segment definition
#define TPS_COAST_MAX      0.0        // coastdown detection threshold
#define COAST_MIN_SPEED    5.0       // only trust coastdown above this speed (km/h) 
#define COAST_MIN_DECEL    -0.05      // must be decelerating at least a little (m/s^2)
#define COAST_MAX_DECEL    -5.0       // ignore huge braking events (m/s^2), keep it "coast-ish"

// OPTIONAL: Coastdown filtering with brake and yaw detection
#define USE_COASTDOWN_BRAKE_YAW_FILTER 1      // 1 = enable brake and yaw filtering

// Brake filter thresholds
#define COASTDOWN_MAX_BRAKE_PRESSURE   0.0    // Maximum brake pressure bar to accept

// Yaw rate filter thresholds
#define COASTDOWN_MAX_YAW_RATE         0.5    // Maximum yaw rate (deg/s) to accept
#define COASTDOWN_MAX_ABS_YAW_RATE     0.5    // Maximum absolute yaw rate (deg/s)

// OPTIONAL: Input data interpolation (0 = disabled, 1 = enabled)
#define USE_DATA_INTERPOLATION        1          // 1 = interpolate input data to uniform sample rate
#define AUTO_DETECT_SAMPLE_RATE       1          // 1 = auto-detect sample rate from input data, 0 = use defined below
#define INTERPOLATION_SAMPLE_RATE_HZ  100        // Target sample rate in Hz (e.g., 100 = 10ms intervals)
#define INTERPOLATION_METHOD_LINEAR   1          // 1 = linear, 0 = nearest neighbor

// =========================
// Gear Change Filtering Configuration
// =========================
// Filter modes:
//   0 = disabled (no gear change filtering)
//   1 = manual (detect gear changes from gear column transitions)
//   2 = auto (use gear_change_time column - recommended if available)
#define GEAR_CHANGE_FILTER_MODE_WOT    2
#define GEAR_CHANGE_FILTER_MODE_COAST  2

// Retrospective filtering: when gear_change_time appears, reject samples from past
#define GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC  5.0   // Keep samples in buffer for retrospective rejection (seconds)

// Margins around gear change event (in seconds)
#define WOT_PRE_SHIFT_MARGIN           0.2   // Additional margin BEFORE shift starts for WOT
#define WOT_POST_SHIFT_MARGIN          0.2    // Additional margin AFTER shift completes for WOT
#define COAST_PRE_SHIFT_MARGIN         0.2    // Additional margin BEFORE shift starts for coastdown
#define COAST_POST_SHIFT_MARGIN        0.5    // Additional margin AFTER shift completes for coastdown

// Legacy manual mode settings (used when FILTER_MODE = 1)
#define WOT_GEAR_CHANGE_REJECT_TIME    0.3    // seconds after gear column changes
#define COASTDOWN_GEAR_CHANGE_REJECT_TIME 2.0 // seconds after gear column changes

// WOT acceleration filtering
#define WOT_MIN_ACCEL_MPS2     4.5    // Minimum acceleration for valid WOT sample (m/s²)

// Binning settings
#define SLIP_REL_BIN_W     0.01       // slip ratio bin width (OLD method)
#define SLIP_REL_MIN       -0.20
#define SLIP_REL_MAX       2.50

#define SLIP_RL_BIN_W      0.01       // slip ratio bin width (NEW loaded radius method)
#define SLIP_RL_MIN        -0.20
#define SLIP_RL_MAX        2.50

#define SPEED_BIN_W       5        // (km/h) speed bin width for optimal slip map
#define SPEED_MIN_BIN      0.0
#define SPEED_MAX_BIN      150.0      // km/h

// Output filenames (predefined)
#define OUT_SAMPLES_FILE           "out_samples_with_fx_and_slip.csv"
#define OUT_FX_VS_SLIP_REL_FILE    "out_fx_vs_slip_relative_bins.csv"
#define OUT_FX_VS_SLIP_REL_CURRENT "out_fx_vs_slip_relative_bins_current.csv"
#define OUT_FX_VS_SLIP_RL_FILE     "out_fx_vs_slip_loaded_radius_bins.csv"
#define OUT_FX_VS_SLIP_RL_CURRENT  "out_fx_vs_slip_loaded_radius_bins_current.csv"
#define OUT_OPT_SLIP_VS_SPEED_FILE "out_optimal_slip_vs_speed_bins.csv"
#define OUT_OPT_SLIP_CURRENT_FILE  "out_optimal_slip_vs_speed_bins_current.csv"
#define OUT_OPT_SLIP_RL_VS_SPEED_FILE "out_optimal_slip_loaded_radius_vs_speed_bins.csv"
#define OUT_OPT_SLIP_RL_CURRENT_FILE  "out_optimal_slip_loaded_radius_vs_speed_bins_current.csv"
#define OUT_COASTDOWN_COMPARISON   "out_coastdown_comparison.csv"
#define OUT_3D_PLOT_DATA_FILE      "out_3d_plot_data.csv"
#define OUT_3D_MU_PLOT_DATA_FILE   "out_3d_mu_plot_data.csv"
#define OUT_3D_PLOT_DATA_RL_FILE   "out_3d_plot_data_loaded_radius.csv"
#define OUT_3D_MU_PLOT_DATA_RL_FILE "out_3d_mu_plot_data_loaded_radius.csv"
#define OUT_3D_SLIP_FX_FZ_RL_FILE  "out_3d_slip_fx_fz_loaded_radius.csv"
#define OUT_3D_SLIP_MU_FZ_RL_FILE  "out_3d_slip_mu_fz_loaded_radius.csv"
#define OUT_3D_SLIP_FX_AX_RL_FILE  "out_3d_slip_fx_ax_loaded_radius.csv"
#define OUT_3D_SLIP_MU_AX_RL_FILE  "out_3d_slip_mu_ax_loaded_radius.csv"
#define OUT_3D_SLIP_SPEED_FZ_RL_FILE "out_3d_slip_speed_fz_loaded_radius.csv"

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

    // OLD METHOD: velocity-based slip ratio (v_rear/v_front - 1)
    vector<double> slipRelSamples_slip;    // slip ratio values
    vector<double> slipRelSamples_Fx;      // corresponding Fx values
    vector<double> slipRelSamples_speed;   // corresponding speed values
    vector<double> slipRelSamples_Fz;      // corresponding Fz values (rear axle)
    
    // NEW METHOD: loaded radius slip ratio (omega_rear*R_l_rear / omega_front*R_l_front - 1)
    vector<double> slipRLSamples_slip;     // slip ratio values (loaded radius method)
    vector<double> slipRLSamples_Fx;       // corresponding Fx values
    vector<double> slipRLSamples_speed;    // corresponding speed values
    vector<double> slipRLSamples_Fz;       // corresponding Fz values (rear axle)
    vector<double> slipRLSamples_ax;       // corresponding ax values (longitudinal acceleration)
};

// =========================
// Helper: Check brake and yaw for coastdown validity
// =========================
bool isValidCoastdownSample(double brakeFront, double brakeRear, double gyroZ_deg, 
                            double yawFront_rad, double yawRear_rad,
                            bool hasBrakeFront, bool hasBrakeRear, 
                            bool hasGyro, bool hasYawFront, bool hasYawRear) {
    if (!USE_COASTDOWN_BRAKE_YAW_FILTER) return true; // Always accept if filter disabled
    
    // Reject if ANY brake pressure exceeds threshold (most conservative)
    if (hasBrakeFront && brakeFront > COASTDOWN_MAX_BRAKE_PRESSURE) {
        return false;
    }
    if (hasBrakeRear && brakeRear > COASTDOWN_MAX_BRAKE_PRESSURE) {
        return false;
    }
    
    // Check yaw rate from all sensors (convert rad/s to deg/s for consistency)
    // Reject if ANY sensor shows excessive yaw rate
    const double RAD_TO_DEG = 180.0 / 3.14159265359;
    
    if (hasGyro && fabs(gyroZ_deg) > COASTDOWN_MAX_YAW_RATE) {
        return false;
    }
    if (hasYawFront && fabs(yawFront_rad * RAD_TO_DEG) > COASTDOWN_MAX_YAW_RATE) {
        return false;
    }
    if (hasYawRear && fabs(yawRear_rad * RAD_TO_DEG) > COASTDOWN_MAX_YAW_RATE) {
        return false;
    }
    
    return true;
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
// Gear Shift State Tracking (for auto mode)
// =========================
struct GearShiftState {
    bool isShifting;           // true if gear_change_time > threshold
    double shiftCompleteTime;  // timestamp when shift completed (gear_change_time dropped)

    GearShiftState() : isShifting(false), shiftCompleteTime(-999.0) {}
};

// =========================
// Retrospective Gear Change Filter with Fail-Safe (for auto mode + fallback)
// =========================
struct RetrospectiveGearFilter {
    struct BufferedSample {
        size_t originalIndex;
        double timestamp;
        bool rejected;
        
        BufferedSample(size_t idx, double t) : originalIndex(idx), timestamp(t), rejected(false) {}
    };
    
    deque<BufferedSample> buffer;
    double bufferDurationSec;
    double preShiftMargin;
    double postShiftMargin;
    double manualRejectTime;  // Time to reject after manual gear change detection
    
    // Fail-safe tracking
    int lastGear;
    vector<double> recentAutoModeEventTimes;  // Track recent gear_change_time events
    
    RetrospectiveGearFilter(double bufferSec, double preMargin, double postMargin, double manualReject) 
        : bufferDurationSec(bufferSec), preShiftMargin(preMargin), postShiftMargin(postMargin),
          manualRejectTime(manualReject), lastGear(-1) {}
    
    // Add sample and check for gear change events (auto mode + fail-safe)
    // Returns indices of samples that can now be released from buffer
    vector<size_t> addSampleAndGetReleased(size_t sampleIdx, double timestamp, 
                                            double gearChangeTimeMs, int currentGear) {
        // Add new sample to buffer
        buffer.push_back(BufferedSample(sampleIdx, timestamp));
        
        // PRIMARY: gear_change_time event (auto mode)
        if (gearChangeTimeMs > 0.0) {
            recentAutoModeEventTimes.push_back(timestamp);
            double shiftDurationSec = gearChangeTimeMs / 1000.0;
            
            // Retrospective rejection based on shift duration
            double rejectStartTime = timestamp - shiftDurationSec - preShiftMargin;
            double rejectEndTime = timestamp + postShiftMargin;
            
            for (auto& sample : buffer) {
                if (sample.timestamp >= rejectStartTime && sample.timestamp <= rejectEndTime) {
                    sample.rejected = true;
                }
            }
        }
        
        // FAIL-SAFE: detect gear value change
        if (currentGear != lastGear && lastGear > 0 && currentGear > 0) {
            // Check if this gear change was covered by a recent auto mode event
            bool coveredByAutoMode = false;
            for (double eventTime : recentAutoModeEventTimes) {
                // If auto mode event happened within 1.5 seconds of this gear change,
                // consider it "covered" (same gear change detected by both methods)
                if (fabs(eventTime - timestamp) < 1.5) {
                    coveredByAutoMode = true;
                    break;
                }
            }
            
            // If NOT covered by auto mode, apply manual-style filtering
            if (!coveredByAutoMode) {
                // Apply manual rejection window around the gear change
                double manualRejectStart = timestamp - 0.2;  // Small pre-margin
                double manualRejectEnd = timestamp + manualRejectTime;
                
                for (auto& sample : buffer) {
                    if (sample.timestamp >= manualRejectStart && sample.timestamp <= manualRejectEnd) {
                        sample.rejected = true;
                    }
                }
            }
        }
        
        lastGear = currentGear;
        
        // Clean up old auto mode event timestamps (keep only recent ones)
        auto it = recentAutoModeEventTimes.begin();
        while (it != recentAutoModeEventTimes.end()) {
            if (timestamp - *it > bufferDurationSec + 2.0) {
                it = recentAutoModeEventTimes.erase(it);
            } else {
                ++it;
            }
        }
        
        // Release samples older than buffer duration
        vector<size_t> releasedIndices;
        double cutoffTime = timestamp - bufferDurationSec;
        
        while (!buffer.empty() && buffer.front().timestamp < cutoffTime) {
            if (!buffer.front().rejected) {
                releasedIndices.push_back(buffer.front().originalIndex);
            }
            buffer.pop_front();
        }
        
        return releasedIndices;
    }
    
    // Flush remaining buffer at end of processing
    vector<size_t> flushRemaining() {
        vector<size_t> releasedIndices;
        for (const auto& sample : buffer) {
            if (!sample.rejected) {
                releasedIndices.push_back(sample.originalIndex);
            }
        }
        buffer.clear();
        return releasedIndices;
    }
};

// Helper function to determine if sample should be rejected due to gear change
static bool shouldRejectForGearChange(
    int filterMode,
    double currentTime,
    double gearChangeTimeMs,      // from gear_change_time column (ms)
    double lastGearChangeTime,    // from manual tracking (timestamp)
    double manualRejectTime,      // time to reject in manual mode
    bool hasGearChangeTimeCol,
    bool hasGear)
{
    if (filterMode == 0) {
        return false;  // Filtering disabled
    }

    if (filterMode == 2 && hasGearChangeTimeCol) {
        // AUTO MODE: Use retrospective filtering with RetrospectiveGearFilter class
        // This function is only used for simple real-time checks
        // Retrospective rejection is handled by the filter class
        return false;  // Handled by RetrospectiveGearFilter
    }

    if (filterMode == 1 && hasGear) {
        // MANUAL MODE: Use gear column transitions
        if ((currentTime - lastGearChangeTime) <= manualRejectTime) {
            return true;
        }
        return false;
    }

    // Fallback: no filtering if required data not available
    return false;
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

static string formatCSVField(const string& field) {
    // Check if field needs quoting (contains comma, quote, or newline)
    bool needsQuoting = false;
    for (size_t i = 0; i < field.size(); i++) {
        char c = field[i];
        if (c == ',' || c == '"' || c == '\n' || c == '\r') {
            needsQuoting = true;
            break;
        }
    }
    
    if (!needsQuoting) {
        return field;
    }
    
    // Escape quotes by doubling them and wrap in quotes
    string escaped = "\"";
    for (size_t i = 0; i < field.size(); i++) {
        char c = field[i];
        if (c == '"') {
            escaped += "\"\"";  // Double the quote
        } else {
            escaped += c;
        }
    }
    escaped += "\"";
    return escaped;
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

// Find ALL columns matching any of the keys (for multiple sensors)
static vector<int> findAllColsByKey(const vector<string>& header, const vector<string>& keys) {
    vector<int> cols;
    for (size_t i = 0; i < header.size(); i++) {
        for (const string& k : keys) {
            if (header[i].find(k) != string::npos) {
                cols.push_back((int)i);
                break;  // Don't add same column multiple times
            }
        }
    }
    return cols;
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

    // Read RAW slip relative data (OLD method: slip, Fx, speed, Fz)
    if (line == "[SlipRelativeRawData]" || (getline(file, line) && line == "[SlipRelativeRawData]")) {
        while (getline(file, line) && !line.empty() && line[0] != '[') {
            auto parts = parseCSVLine(line);
            if (parts.size() >= 3) {
                car.slipRelSamples_slip.push_back(stod(parts[0]));
                car.slipRelSamples_Fx.push_back(stod(parts[1]));
                car.slipRelSamples_speed.push_back(stod(parts[2]));
                // Fz is optional for backward compatibility
                if (parts.size() >= 4) {
                    car.slipRelSamples_Fz.push_back(stod(parts[3]));
                } else {
                    car.slipRelSamples_Fz.push_back(0.0);  // unknown Fz
                }
            }
        }
    }
    else {
        if (!line.empty() && line[0] != '[') {
            getline(file, line);
        }
    }

    // Read RAW slip loaded radius data (NEW method: slip, Fx, speed, Fz)
    if (line == "[SlipLoadedRadiusRawData]" || (getline(file, line) && line == "[SlipLoadedRadiusRawData]")) {
        while (getline(file, line) && !line.empty()) {
            auto parts = parseCSVLine(line);
            if (parts.size() >= 4) {
                car.slipRLSamples_slip.push_back(stod(parts[0]));
                car.slipRLSamples_Fx.push_back(stod(parts[1]));
                car.slipRLSamples_speed.push_back(stod(parts[2]));
                car.slipRLSamples_Fz.push_back(stod(parts[3]));
                // ax is optional for backward compatibility
                if (parts.size() >= 5) {
                    car.slipRLSamples_ax.push_back(stod(parts[4]));
                } else {
                    car.slipRLSamples_ax.push_back(0.0);  // unknown ax
                }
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

    // Save RAW slip relative data (OLD method: slip, Fx, speed, Fz)
    file << "[SlipRelativeRawData]\n";
    for (size_t i = 0; i < car.slipRelSamples_slip.size(); i++) {
        file << car.slipRelSamples_slip[i] << ","
            << car.slipRelSamples_Fx[i] << ","
            << car.slipRelSamples_speed[i] << ","
            << car.slipRelSamples_Fz[i] << "\n";
    }

    // Save RAW slip loaded radius data (NEW method: slip, Fx, speed, Fz, ax)
    file << "[SlipLoadedRadiusRawData]\n";
    for (size_t i = 0; i < car.slipRLSamples_slip.size(); i++) {
        file << car.slipRLSamples_slip[i] << ","
            << car.slipRLSamples_Fx[i] << ","
            << car.slipRLSamples_speed[i] << ","
            << car.slipRLSamples_Fz[i];
        // Only write ax if available
        if (i < car.slipRLSamples_ax.size()) {
            file << "," << car.slipRLSamples_ax[i];
        }
        file << "\n";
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
    
    file << "\nRotational inertia: ";
    if (USE_ROTATIONAL_INERTIA) {
        file << "Included in analysis (m_eq = " << VEHICLE_MASS_KG * (1.0 + ROT_MASS_FRAC) 
             << " kg, +" << (ROT_MASS_FRAC * 100) << "%)\n";
    } else {
        file << "Not included (using m = " << VEHICLE_MASS_KG << " kg)\n";
    }

    file << "\nSpeed_kph,F_old_N,F_new_N,F_combined_N,Diff_new_old_N,Diff_combined_old_N";
    
    // Add separate columns for rolling vs drag breakdown when using known drag
    if (USE_KNOWN_DRAG) {
        file << ",F_old_rolling_N,F_new_rolling_N,F_drag_N";
    }
    file << "\n";
    
    for (double v = 0; v <= 120; v += 5) {
        // Rolling resistance (A + B*v)
        double f_old_rolling = oldCoeff.A + oldCoeff.B * v + oldCoeff.C * v * v;
        double f_new_rolling = newCoeff.A + newCoeff.B * v + newCoeff.C * v * v;
        double f_combined_rolling = combinedCoeff.A + combinedCoeff.B * v + combinedCoeff.C * v * v;
        
        // Total force (rolling + drag if applicable)
        double f_old = f_old_rolling;
        double f_new = f_new_rolling;
        double f_combined = f_combined_rolling;
        double f_drag = 0.0;
        
        // CRITICAL FIX: Add drag force to ALL coefficients consistently
        if (USE_KNOWN_DRAG) {
            f_drag = calcDragForce(v);
            f_old += f_drag;      // ✓ Now OLD also includes drag
            f_new += f_drag;      // ✓ NEW includes drag
            f_combined += f_drag; // ✓ COMBINED includes drag
        }
        
        file << v << "," << f_old << "," << f_new << "," << f_combined << ","
            << (f_new - f_old) << "," << (f_combined - f_old);
        
        // Add breakdown columns if using known drag
        if (USE_KNOWN_DRAG) {
            file << "," << f_old_rolling << "," << f_new_rolling << "," << f_drag;
        }
        file << "\n";
    }

    file.close();
}

void mergeSlipData(CarData& existingCar, 
                   const vector<double>& newSlip, const vector<double>& newFx, 
                   const vector<double>& newSpeed, const vector<double>& newFz) {
    existingCar.slipRelSamples_slip.insert(existingCar.slipRelSamples_slip.end(), 
                                           newSlip.begin(), newSlip.end());
    existingCar.slipRelSamples_Fx.insert(existingCar.slipRelSamples_Fx.end(), 
                                         newFx.begin(), newFx.end());
    existingCar.slipRelSamples_speed.insert(existingCar.slipRelSamples_speed.end(), 
                                            newSpeed.begin(), newSpeed.end());
    existingCar.slipRelSamples_Fz.insert(existingCar.slipRelSamples_Fz.end(),
                                         newFz.begin(), newFz.end());
}

void mergeSlipRLData(CarData& existingCar,
                     const vector<double>& newSlipRL, const vector<double>& newFx,
                     const vector<double>& newSpeed, const vector<double>& newFz,
                     const vector<double>& newAx) {
    existingCar.slipRLSamples_slip.insert(existingCar.slipRLSamples_slip.end(),
                                          newSlipRL.begin(), newSlipRL.end());
    existingCar.slipRLSamples_Fx.insert(existingCar.slipRLSamples_Fx.end(),
                                        newFx.begin(), newFx.end());
    existingCar.slipRLSamples_speed.insert(existingCar.slipRLSamples_speed.end(),
                                           newSpeed.begin(), newSpeed.end());
    existingCar.slipRLSamples_Fz.insert(existingCar.slipRLSamples_Fz.end(),
                                        newFz.begin(), newFz.end());
    existingCar.slipRLSamples_ax.insert(existingCar.slipRLSamples_ax.end(),
                                        newAx.begin(), newAx.end());
}

// Add this interpolation helper function before the FileData struct (around line 720)

// =========================
// Data Interpolation Helper
// =========================

struct InterpolatedData {
    vector<double> t_s;
    vector<double> ax_mps2;
    vector<double> tps;
    vector<double> wfl_kph, wfr_kph, wrl_kph, wrr_kph;
    vector<double> gps_speed_kph;
    vector<int> gear;
    vector<double> rpm;
    vector<double> gearChangeTime;
};

// Linear interpolation helper
static inline double lerp(double a, double b, double t) {
    return a + t * (b - a);
}

// Find index for interpolation (binary search)
static size_t findIntervalIndex(const vector<double>& times, double t) {
    if (t <= times.front()) return 0;
    if (t >= times.back()) return times.size() - 2;

    size_t lo = 0, hi = times.size() - 1;
    while (hi - lo > 1) {
        size_t mid = (lo + hi) / 2;
        if (times[mid] <= t) lo = mid;
        else hi = mid;
    }
    return lo;
}

// Interpolate a double vector
static vector<double> interpolateVector(const vector<double>& srcTimes, const vector<double>& srcValues,
    const vector<double>& dstTimes, bool useLinear = true) {
    vector<double> result(dstTimes.size());

    for (size_t i = 0; i < dstTimes.size(); i++) {
        double t = dstTimes[i];

        if (t <= srcTimes.front()) {
            result[i] = srcValues.front();
        }
        else if (t >= srcTimes.back()) {
            result[i] = srcValues.back();
        }
        else {
            size_t idx = findIntervalIndex(srcTimes, t);

            if (useLinear && INTERPOLATION_METHOD_LINEAR) {
                double t0 = srcTimes[idx];
                double t1 = srcTimes[idx + 1];
                double frac = (t - t0) / (t1 - t0);
                result[i] = ::lerp(srcValues[idx], srcValues[idx + 1], frac);
            }
            else {
                // Nearest neighbor
                double dt0 = t - srcTimes[idx];
                double dt1 = srcTimes[idx + 1] - t;
                result[i] = (dt0 <= dt1) ? srcValues[idx] : srcValues[idx + 1];
            }
        }
    }

    return result;
}

// Interpolate an integer vector (always nearest neighbor)
static vector<int> interpolateVectorInt(const vector<double>& srcTimes, const vector<int>& srcValues,
    const vector<double>& dstTimes) {
    vector<int> result(dstTimes.size());

    for (size_t i = 0; i < dstTimes.size(); i++) {
        double t = dstTimes[i];

        if (t <= srcTimes.front()) {
            result[i] = srcValues.front();
        }
        else if (t >= srcTimes.back()) {
            result[i] = srcValues.back();
        }
        else {
            size_t idx = findIntervalIndex(srcTimes, t);
            double dt0 = t - srcTimes[idx];
            double dt1 = srcTimes[idx + 1] - t;
            result[i] = (dt0 <= dt1) ? srcValues[idx] : srcValues[idx + 1];
        }
    }

    return result;
}

// =========================
// Sparse Data Channel Structure (NEW)
// =========================

// Configuration for gap detection
#define MAX_INTERPOLATION_GAP_SEC  2.0  // Mark as invalid if gap > 2 seconds

struct SparseChannel {
    vector<double> times;
    vector<double> values;
    
    void addSample(double t, double v) {
        times.push_back(t);
        values.push_back(v);
    }
    
    bool empty() const { return times.empty(); }
    
    double getFirst() const { return values.empty() ? 0.0 : values.front(); }
    
    // Get time coverage range
    double getStartTime() const { return times.empty() ? 0.0 : times.front(); }
    double getEndTime() const { return times.empty() ? 0.0 : times.back(); }
};

struct SparseChannelInt {
    vector<double> times;
    vector<int> values;
    
    void addSample(double t, int v) {
        times.push_back(t);
        values.push_back(v);
    }
    
    bool empty() const { return times.empty(); }
    
    int getFirst() const { return values.empty() ? 0 : values.front(); }
};

// =========================
// Sparse-aware Interpolation (NEW)
// =========================

// Interpolate a sparse channel to uniform time grid
static vector<double> interpolateSparseChannel(const SparseChannel& sparse, 
                                                const vector<double>& targetTimes,
                                                double defaultValue = 0.0) {
    vector<double> result(targetTimes.size(), defaultValue);
    
    if (sparse.empty()) {
        return result;
    }
    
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
            // Between samples - interpolate or use last value
            double t0 = sparse.times[srcIdx];
            double t1 = sparse.times[srcIdx + 1];
            double v0 = sparse.values[srcIdx];
            double v1 = sparse.values[srcIdx + 1];
            
            if (INTERPOLATION_METHOD_LINEAR) {
                double frac = (t - t0) / (t1 - t0);
                result[i] = v0 + frac * (v1 - v0);
            } else {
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

// Interpolate a sparse integer channel (always nearest/hold, no linear interp)
static vector<int> interpolateSparseChannelInt(const SparseChannelInt& sparse,
                                                const vector<double>& targetTimes,
                                                int defaultValue = 0) {
    vector<int> result(targetTimes.size(), defaultValue);
    
    if (sparse.empty()) {
        return result;
    }
    
    size_t srcIdx = 0;
    int lastValue = sparse.values[0];
    
    for (size_t i = 0; i < targetTimes.size(); i++) {
        double t = targetTimes[i];
        
        while (srcIdx < sparse.times.size() - 1 && sparse.times[srcIdx + 1] <= t) {
            srcIdx++;
            lastValue = sparse.values[srcIdx];
        }
        
        if (t <= sparse.times.front()) {
            result[i] = sparse.values.front();
        }
        else if (t >= sparse.times.back()) {
            result[i] = sparse.values.back();
        }
        else {
            result[i] = lastValue;  // Sample-and-hold for integers
        }
    }
    
    return result;
}

// Generate uniform time grid from sparse data
static vector<double> generateUniformTimeGrid(double tStart, double tEnd, double sampleRateHz) {
    vector<double> times;
    double dt = 1.0 / sampleRateHz;
    for (double t = tStart; t <= tEnd; t += dt) {
        times.push_back(t);
    }
    return times;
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
// Generate Comparison Coastdown Plot (Two Cars)
// =========================

void compareCoastdownPlot(const CarData& car1, const CarData& car2) {
    if (car1.coastdownSpeeds.empty() && car2.coastdownSpeeds.empty()) {
        cout << "\nError: No coastdown data available for either car.\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_coastdown_comparison.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    // Export Car 1 data
    pyScript << "# Car 1: " << car1.name << "\n";
    pyScript << "speeds1 = [";
    for (size_t i = 0; i < car1.coastdownSpeeds.size(); i++) {
        pyScript << car1.coastdownSpeeds[i];
        if (i < car1.coastdownSpeeds.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "forces1 = [";
    for (size_t i = 0; i < car1.coastdownForces.size(); i++) {
        pyScript << car1.coastdownForces[i];
        if (i < car1.coastdownForces.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "A1 = " << car1.roadLoad.A << "\n";
    pyScript << "B1 = " << car1.roadLoad.B << "\n";
    pyScript << "C1 = " << car1.roadLoad.C << "\n\n";
    
    // Export Car 2 data
    pyScript << "# Car 2: " << car2.name << "\n";
    pyScript << "speeds2 = [";
    for (size_t i = 0; i < car2.coastdownSpeeds.size(); i++) {
        pyScript << car2.coastdownSpeeds[i];
        if (i < car2.coastdownSpeeds.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "forces2 = [";
    for (size_t i = 0; i < car2.coastdownForces.size(); i++) {
        pyScript << car2.coastdownForces[i];
        if (i < car2.coastdownForces.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "A2 = " << car2.roadLoad.A << "\n";
    pyScript << "B2 = " << car2.roadLoad.B << "\n";
    pyScript << "C2 = " << car2.roadLoad.C << "\n\n";
    
    // Aero parameters
    pyScript << "USE_KNOWN_DRAG = " << USE_KNOWN_DRAG << "\n";
    pyScript << "AERO_CDA = " << AERO_CDA << "\n";
    pyScript << "AIR_DENSITY = " << AIR_DENSITY << "\n";
    pyScript << "KPH_TO_MPS = " << KPH_TO_MPS << "\n\n";
    
    // Generate curves
    pyScript << "# Generate fitted curves\n";
    pyScript << "v_min = 0\n";
    pyScript << "v_max = 120\n";
    pyScript << "if speeds1:\n";
    pyScript << "    v_min = min(v_min, min(speeds1))\n";
    pyScript << "    v_max = max(v_max, max(speeds1))\n";
    pyScript << "if speeds2:\n";
    pyScript << "    v_min = min(v_min, min(speeds2))\n";
    pyScript << "    v_max = max(v_max, max(speeds2))\n\n";
    
    pyScript << "v_curve = np.linspace(v_min, v_max, 200)\n\n";
    
    pyScript << "if USE_KNOWN_DRAG:\n";
    pyScript << "    def calc_drag(v_kph):\n";
    pyScript << "        v_mps = v_kph * KPH_TO_MPS\n";
    pyScript << "        return 0.5 * AERO_CDA * AIR_DENSITY * v_mps * v_mps\n";
    pyScript << "    F_curve1 = A1 + B1 * v_curve + np.vectorize(calc_drag)(v_curve)\n";
    pyScript << "    F_curve2 = A2 + B2 * v_curve + np.vectorize(calc_drag)(v_curve)\n";
    pyScript << "else:\n";
    pyScript << "    F_curve1 = A1 + B1 * v_curve + C1 * v_curve**2\n";
    pyScript << "    F_curve2 = A2 + B2 * v_curve + C2 * v_curve**2\n\n";
    
    // Create plot
    pyScript << "fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))\n\n";
    
    pyScript << "# Main plot\n";
    pyScript << "ax1.scatter(speeds1, forces1, c='blue', s=20, alpha=0.6, label='" << car1.name << " data')\n";
    pyScript << "ax1.plot(v_curve, F_curve1, 'b-', linewidth=2, label='" << car1.name << " fit')\n";
    pyScript << "ax1.scatter(speeds2, forces2, c='red', s=20, alpha=0.6, label='" << car2.name << " data')\n";
    pyScript << "ax1.plot(v_curve, F_curve2, 'r-', linewidth=2, label='" << car2.name << " fit')\n";
    pyScript << "ax1.grid(True, alpha=0.3)\n";
    pyScript << "ax1.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_ylabel('Road Load Force [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_title('Coastdown Comparison', fontsize=14, fontweight='bold')\n";
    pyScript << "ax1.legend(fontsize=10)\n\n";
    
    pyScript << "# Difference plot\n";
    pyScript << "diff_curve = F_curve2 - F_curve1\n";
    pyScript << "ax2.plot(v_curve, diff_curve, 'g-', linewidth=2)\n";
    pyScript << "ax2.axhline(y=0, color='k', linestyle='--', alpha=0.5)\n";
    pyScript << "ax2.grid(True, alpha=0.3)\n";
    pyScript << "ax2.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.set_ylabel('Force Difference [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.set_title('" << car2.name << " - " << car1.name << "', fontsize=12, fontweight='bold')\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_coastdown_comparison.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_coastdown_comparison.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate Coastdown Data Plot with Fitted Curve
// =========================

void generateCoastdownPlot(const CarData& car) {
    if (car.coastdownSpeeds.empty()) {
        cout << "\nError: No coastdown data available for this car.\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_coastdown_data.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    // Export data points
    pyScript << "# Coastdown data points\n";
    pyScript << "speeds = [";
    for (size_t i = 0; i < car.coastdownSpeeds.size(); i++) {
        pyScript << car.coastdownSpeeds[i];
        if (i < car.coastdownSpeeds.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "forces = [";
    for (size_t i = 0; i < car.coastdownForces.size(); i++) {
        pyScript << car.coastdownForces[i];
        if (i < car.coastdownForces.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    // Road load coefficients
    pyScript << "# Road load coefficients\n";
    pyScript << "A = " << car.roadLoad.A << "\n";
    pyScript << "B = " << car.roadLoad.B << "\n";
    pyScript << "C = " << car.roadLoad.C << "\n";
    pyScript << "num_points = " << car.roadLoad.numPoints << "\n";
    pyScript << "timestamp = '" << car.roadLoad.timestamp << "'\n\n";
    
    // Aero parameters
    pyScript << "# Aerodynamic parameters\n";
    pyScript << "USE_KNOWN_DRAG = " << USE_KNOWN_DRAG << "\n";
    pyScript << "AERO_CDA = " << AERO_CDA << "\n";
    pyScript << "AIR_DENSITY = " << AIR_DENSITY << "\n";
    pyScript << "KPH_TO_MPS = " << KPH_TO_MPS << "\n\n";
    
    // Generate curve
    pyScript << "# Generate fitted curve\n";
    pyScript << "if speeds:\n";
    pyScript << "    v_min = min(min(speeds), 0)\n";
    pyScript << "    v_max = max(max(speeds), 120)\n";
    pyScript << "else:\n";
    pyScript << "    v_min, v_max = 0, 120\n\n";
    
    pyScript << "v_curve = np.linspace(v_min, v_max, 200)\n\n";
    
    // CRITICAL: Drag is added to the fitted curve here, just like in the comparison CSV
    pyScript << "if USE_KNOWN_DRAG:\n";
    pyScript << "    # Drag force calculation (consistent with comparison CSV)\n";
    pyScript << "    def calc_drag(v_kph):\n";
    pyScript << "        v_mps = v_kph * KPH_TO_MPS\n";
    pyScript << "        return 0.5 * AERO_CDA * AIR_DENSITY * v_mps * v_mps\n";
    pyScript << "    F_curve = A + B * v_curve + np.vectorize(calc_drag)(v_curve)\n";
    pyScript << "    curve_label = f'Fit: F = {A:.2f} + {B:.4f}*v + drag(v)'\n";
    pyScript << "else:\n";
    pyScript << "    F_curve = A + B * v_curve + C * v_curve**2\n";
    pyScript << "    curve_label = f'Fit: F = {A:.2f} + {B:.4f}*v + {C:.6f}*v²'\n\n";
    
    // Calculate residuals
    pyScript << "# Calculate residuals\n";
    pyScript << "if speeds and forces:\n";
    pyScript << "    residuals = []\n";
    pyScript << "    for i, v in enumerate(speeds):\n";
    pyScript << "        if USE_KNOWN_DRAG:\n";
    pyScript << "            F_fit = A + B * v + calc_drag(v)\n";
    pyScript << "        else:\n";
    pyScript << "            F_fit = A + B * v + C * v**2\n";
    pyScript << "        residuals.append(forces[i] - F_fit)\n";
    pyScript << "    rmse = np.sqrt(np.mean(np.array(residuals)**2))\n";
    pyScript << "    max_residual = max(abs(r) for r in residuals)\n";
    pyScript << "else:\n";
    pyScript << "    residuals = []\n";
    pyScript << "    rmse = 0\n";
    pyScript << "    max_residual = 0\n\n";
    
    // Create plot
    pyScript << "# Create figure with two subplots\n";
    pyScript << "fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))\n\n";
    
    pyScript << "# Main plot: Coastdown data and fitted curve\n";
    pyScript << "ax1.scatter(speeds, forces, c='blue', s=20, alpha=0.6, label=f'Data points ({len(speeds)})')\n";
    pyScript << "ax1.plot(v_curve, F_curve, 'r-', linewidth=2, label=curve_label)\n";
    pyScript << "ax1.grid(True, alpha=0.3)\n";
    pyScript << "ax1.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_ylabel('Road Load Force [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_title(f'Coastdown Data - " << car.name << "', fontsize=14, fontweight='bold')\n";
    pyScript << "ax1.legend(fontsize=10)\n\n";
    
    // Info box
    pyScript << "info_text = f'Points: {num_points}\\n'\n";
    pyScript << "info_text += f'RMSE: {rmse:.2f} N\\n'\n";
    pyScript << "info_text += f'Max residual: {max_residual:.2f} N\\n'\n";
    pyScript << "info_text += f'Updated: {timestamp}'\n";
    pyScript << "ax1.text(0.02, 0.98, info_text, transform=ax1.transAxes, fontsize=9,\n";
    pyScript << "         verticalalignment='top',\n";
    pyScript << "         bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))\n\n";
    
    pyScript << "# Secondary plot: Residuals\n";
    pyScript << "if residuals:\n";
    pyScript << "    ax2.scatter(speeds, residuals, c='green', s=20, alpha=0.6)\n";
    pyScript << "    ax2.axhline(y=0, color='r', linestyle='--', alpha=0.7)\n";
    pyScript << "    ax2.grid(True, alpha=0.3)\n";
    pyScript << "    ax2.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold')\n";
    pyScript << "    ax2.set_ylabel('Residual [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "    ax2.set_title('Fit Residuals (Measured - Fitted)', fontsize=12, fontweight='bold')\n";
    pyScript << "else:\n";
    pyScript << "    ax2.text(0.5, 0.5, 'No residuals to display', ha='center', va='center',\n";
    pyScript << "             transform=ax2.transAxes, fontsize=12)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_coastdown_data.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_coastdown_data.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    cout << "✓ Plot will be saved as: plot_coastdown_data.png\n\n";
    
    // Try to execute Python script
    cout << "Generating coastdown plot...\n";
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script (Python may not be in PATH).\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Compare Fx vs Slip - All Speeds (OLD Method)
// =========================

void compareFxVsSlipAllSpeeds(const CarData& car1, const CarData& car2) {
    if (car1.slipRelSamples_slip.empty() && car2.slipRelSamples_slip.empty()) {
        cout << "No data available for either car\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_fx_vs_slip_comparison_all_speeds.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    // Export car 1 data
    pyScript << "# " << car1.name << " data\n";
    pyScript << "slip1 = [";
    for (size_t i = 0; i < car1.slipRelSamples_slip.size(); i++) {
        pyScript << car1.slipRelSamples_slip[i];
        if (i < car1.slipRelSamples_slip.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nfx1 = [";
    for (size_t i = 0; i < car1.slipRelSamples_Fx.size(); i++) {
        pyScript << car1.slipRelSamples_Fx[i];
        if (i < car1.slipRelSamples_Fx.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    // Export car 2 data
    pyScript << "# " << car2.name << " data\n";
    pyScript << "slip2 = [";
    for (size_t i = 0; i < car2.slipRelSamples_slip.size(); i++) {
        pyScript << car2.slipRelSamples_slip[i];
        if (i < car2.slipRelSamples_slip.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nfx2 = [";
    for (size_t i = 0; i < car2.slipRelSamples_Fx.size(); i++) {
        pyScript << car2.slipRelSamples_Fx[i];
        if (i < car2.slipRelSamples_Fx.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "fig, ax = plt.subplots(figsize=(14, 10))\n\n";
    
    pyScript << "# Scatter plot with alpha for overlapping points\n";
    pyScript << "if slip1 and fx1:\n";
    pyScript << "    ax.scatter(slip1, fx1, c='blue', s=3, alpha=0.5, label='" 
             << car1.name << " (' + str(len(slip1)) + ' points)', edgecolors='none')\n";
    pyScript << "if slip2 and fx2:\n";
    pyScript << "    ax.scatter(slip2, fx2, c='red', s=3, alpha=0.5, label='" 
             << car2.name << " (' + str(len(slip2)) + ' points)', edgecolors='none')\n\n";
    
    pyScript << "ax.grid(True, alpha=0.3)\n";
    pyScript << "ax.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_title('Fx vs Slip Comparison - All Speeds', fontsize=14, fontweight='bold')\n";
    pyScript << "ax.legend(fontsize=10)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_fx_vs_slip_comparison_all_speeds.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_fx_vs_slip_comparison_all_speeds.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    cout << "  Car 1 (" << car1.name << "): " << car1.slipRelSamples_slip.size() << " points\n";
    cout << "  Car 2 (" << car2.name << "): " << car2.slipRelSamples_slip.size() << " points\n";
    
    string pythonCmd = "python " + scriptName;
    system(pythonCmd.c_str());
}

// =========================
// Compare Fx vs Slip - All Speeds (LOADED RADIUS Method)
// =========================

void compareFxVsSlipAllSpeedsRL(const CarData& car1, const CarData& car2) {
    if (car1.slipRLSamples_slip.empty() && car2.slipRLSamples_slip.empty()) {
        cout << "No data available for either car\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_fx_vs_slip_rl_comparison_all_speeds.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    // Export car 1 data
    pyScript << "# " << car1.name << " data (Loaded Radius Method)\n";
    pyScript << "slip1 = [";
    for (size_t i = 0; i < car1.slipRLSamples_slip.size(); i++) {
        pyScript << car1.slipRLSamples_slip[i];
        if (i < car1.slipRLSamples_slip.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nfx1 = [";
    for (size_t i = 0; i < car1.slipRLSamples_Fx.size(); i++) {
        pyScript << car1.slipRLSamples_Fx[i];
        if (i < car1.slipRLSamples_Fx.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    // Export car 2 data
    pyScript << "# " << car2.name << " data (Loaded Radius Method)\n";
    pyScript << "slip2 = [";
    for (size_t i = 0; i < car2.slipRLSamples_slip.size(); i++) {
        pyScript << car2.slipRLSamples_slip[i];
        if (i < car2.slipRLSamples_slip.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nfx2 = [";
    for (size_t i = 0; i < car2.slipRLSamples_Fx.size(); i++) {
        pyScript << car2.slipRLSamples_Fx[i];
        if (i < car2.slipRLSamples_Fx.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "fig, ax = plt.subplots(figsize=(14, 10))\n\n";
    
    pyScript << "# Scatter plot with alpha for overlapping points\n";
    pyScript << "if slip1 and fx1:\n";
    pyScript << "    ax.scatter(slip1, fx1, c='blue', s=3, alpha=0.5, label='" 
             << car1.name << " (' + str(len(slip1)) + ' points)', edgecolors='none')\n";
    pyScript << "if slip2 and fx2:\n";
    pyScript << "    ax.scatter(slip2, fx2, c='red', s=3, alpha=0.5, label='" 
             << car2.name << " (' + str(len(slip2)) + ' points)', edgecolors='none')\n\n";
    
    pyScript << "ax.grid(True, alpha=0.3)\n";
    pyScript << "ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_title('Fx vs Slip (Loaded Radius) Comparison - All Speeds', fontsize=14, fontweight='bold')\n";
    pyScript << "ax.legend(fontsize=10)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_fx_vs_slip_rl_comparison_all_speeds.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_fx_vs_slip_rl_comparison_all_speeds.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    cout << "  Car 1 (" << car1.name << "): " << car1.slipRLSamples_slip.size() << " points\n";
    cout << "  Car 2 (" << car2.name << "): " << car2.slipRLSamples_slip.size() << " points\n";
    
    string pythonCmd = "python " + scriptName;
    system(pythonCmd.c_str());
}

// =========================
// Compare μ vs Slip - All Speeds (OLD Method)
// =========================

void compareMuVsSlipAllSpeeds(const CarData& car1, const CarData& car2) {
    if ((car1.slipRelSamples_slip.empty() || car1.slipRelSamples_Fz.empty()) && 
        (car2.slipRelSamples_slip.empty() || car2.slipRelSamples_Fz.empty())) {
        cout << "No data available for either car\n";
        return;
    }
    
    // Calculate μ for car 1
    vector<double> mu1, slip1_filtered;
    for (size_t i = 0; i < car1.slipRelSamples_slip.size(); i++) {
        if (i >= car1.slipRelSamples_Fz.size()) break;
        double fz = car1.slipRelSamples_Fz[i];
        if (fz < 100.0 || !isfinite(fz)) continue;
        
        double fx = car1.slipRelSamples_Fx[i];
        double slip = car1.slipRelSamples_slip[i];
        if (!isfinite(fx) || !isfinite(slip)) continue;
        
        mu1.push_back(fx / fz);
        slip1_filtered.push_back(slip);
    }
    
    // Calculate μ for car 2
    vector<double> mu2, slip2_filtered;
    for (size_t i = 0; i < car2.slipRelSamples_slip.size(); i++) {
        if (i >= car2.slipRelSamples_Fz.size()) break;
        double fz = car2.slipRelSamples_Fz[i];
        if (fz < 100.0 || !isfinite(fz)) continue;
        
        double fx = car2.slipRelSamples_Fx[i];
        double slip = car2.slipRelSamples_slip[i];
        if (!isfinite(fx) || !isfinite(slip)) continue;
        
        mu2.push_back(fx / fz);
        slip2_filtered.push_back(slip);
    }
    
    if (mu1.empty() && mu2.empty()) {
        cout << "No valid μ data for either car\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_mu_vs_slip_comparison_all_speeds.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    // Export car 1 data
    pyScript << "# " << car1.name << " data\n";
    pyScript << "slip1 = [";
    for (size_t i = 0; i < slip1_filtered.size(); i++) {
        pyScript << slip1_filtered[i];
        if (i < slip1_filtered.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nmu1 = [";
    for (size_t i = 0; i < mu1.size(); i++) {
        pyScript << mu1[i];
        if (i < mu1.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    // Export car 2 data
    pyScript << "# " << car2.name << " data\n";
    pyScript << "slip2 = [";
    for (size_t i = 0; i < slip2_filtered.size(); i++) {
        pyScript << slip2_filtered[i];
        if (i < slip2_filtered.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nmu2 = [";
    for (size_t i = 0; i < mu2.size(); i++) {
        pyScript << mu2[i];
        if (i < mu2.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "fig, ax = plt.subplots(figsize=(14, 10))\n\n";
    
    pyScript << "# Scatter plot with alpha for overlapping points\n";
    pyScript << "if slip1 and mu1:\n";
    pyScript << "    ax.scatter(slip1, mu1, c='blue', s=3, alpha=0.5, label='" 
             << car1.name << " (' + str(len(slip1)) + ' points)', edgecolors='none')\n";
    pyScript << "if slip2 and mu2:\n";
    pyScript << "    ax.scatter(slip2, mu2, c='red', s=3, alpha=0.5, label='" 
             << car2.name << " (' + str(len(slip2)) + ' points)', edgecolors='none')\n\n";
    
    pyScript << "ax.grid(True, alpha=0.3)\n";
    pyScript << "ax.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_ylabel('Friction Coefficient μ [-]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_title('μ (Fx/Fz) vs Slip Comparison - All Speeds', fontsize=14, fontweight='bold')\n";
    pyScript << "ax.legend(fontsize=10)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_mu_vs_slip_comparison_all_speeds.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_mu_vs_slip_comparison_all_speeds.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    cout << "  Car 1 (" << car1.name << "): " << mu1.size() << " points\n";
    cout << "  Car 2 (" << car2.name << "): " << mu2.size() << " points\n";
    
    string pythonCmd = "python " + scriptName;
    system(pythonCmd.c_str());
}

// =========================
// Compare μ vs Slip - All Speeds (LOADED RADIUS Method)
// =========================

void compareMuVsSlipAllSpeedsRL(const CarData& car1, const CarData& car2) {
    if ((car1.slipRLSamples_slip.empty() || car1.slipRLSamples_Fz.empty()) && 
        (car2.slipRLSamples_slip.empty() || car2.slipRLSamples_Fz.empty())) {
        cout << "No data available for either car\n";
        return;
    }
    
    // Calculate μ for car 1
    vector<double> mu1, slip1_filtered;
    for (size_t i = 0; i < car1.slipRLSamples_slip.size(); i++) {
        if (i >= car1.slipRLSamples_Fz.size()) break;
        double fz = car1.slipRLSamples_Fz[i];
        if (fz < 100.0 || !isfinite(fz)) continue;
        
        double fx = car1.slipRLSamples_Fx[i];
        double slip = car1.slipRLSamples_slip[i];
        if (!isfinite(fx) || !isfinite(slip)) continue;
        
        mu1.push_back(fx / fz);
        slip1_filtered.push_back(slip);
    }
    
    // Calculate μ for car 2
    vector<double> mu2, slip2_filtered;
    for (size_t i = 0; i < car2.slipRLSamples_slip.size(); i++) {
        if (i >= car2.slipRLSamples_Fz.size()) break;
        double fz = car2.slipRLSamples_Fz[i];
        if (fz < 100.0 || !isfinite(fz)) continue;
        
        double fx = car2.slipRLSamples_Fx[i];
        double slip = car2.slipRLSamples_slip[i];
        if (!isfinite(fx) || !isfinite(slip)) continue;
        
        mu2.push_back(fx / fz);
        slip2_filtered.push_back(slip);
    }
    
    if (mu1.empty() && mu2.empty()) {
        cout << "No valid μ data for either car\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_mu_vs_slip_rl_comparison_all_speeds.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    // Export car 1 data
    pyScript << "# " << car1.name << " data (Loaded Radius Method)\n";
    pyScript << "slip1 = [";
    for (size_t i = 0; i < slip1_filtered.size(); i++) {
        pyScript << slip1_filtered[i];
        if (i < slip1_filtered.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nmu1 = [";
    for (size_t i = 0; i < mu1.size(); i++) {
        pyScript << mu1[i];
        if (i < mu1.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    // Export car 2 data
    pyScript << "# " << car2.name << " data (Loaded Radius Method)\n";
    pyScript << "slip2 = [";
    for (size_t i = 0; i < slip2_filtered.size(); i++) {
        pyScript << slip2_filtered[i];
        if (i < slip2_filtered.size() - 1) pyScript << ", ";
    }
    pyScript << "]\nmu2 = [";
    for (size_t i = 0; i < mu2.size(); i++) {
        pyScript << mu2[i];
        if (i < mu2.size() - 1) pyScript << ", ";
    }
    pyScript << "]\n\n";
    
    pyScript << "fig, ax = plt.subplots(figsize=(14, 10))\n\n";
    
    pyScript << "# Scatter plot with alpha for overlapping points\n";
    pyScript << "if slip1 and mu1:\n";
    pyScript << "    ax.scatter(slip1, mu1, c='blue', s=3, alpha=0.5, label='" 
             << car1.name << " (' + str(len(slip1)) + ' points)', edgecolors='none')\n";
    pyScript << "if slip2 and mu2:\n";
    pyScript << "    ax.scatter(slip2, mu2, c='red', s=3, alpha=0.5, label='" 
             << car2.name << " (' + str(len(slip2)) + ' points)', edgecolors='none')\n\n";
    
    pyScript << "ax.grid(True, alpha=0.3)\n";
    pyScript << "ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_ylabel('Friction Coefficient μ [-]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax.set_title('μ (Fx/Fz) vs Slip (Loaded Radius) Comparison - All Speeds', fontsize=14, fontweight='bold')\n";
    pyScript << "ax.legend(fontsize=10)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_mu_vs_slip_rl_comparison_all_speeds.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_mu_vs_slip_rl_comparison_all_speeds.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    cout << "  Car 1 (" << car1.name << "): " << mu1.size() << " points\n";
    cout << "  Car 2 (" << car2.name << "): " << mu2.size() << " points\n";
    
    string pythonCmd = "python " + scriptName;
    system(pythonCmd.c_str());
}

// =========================
// Telemetry Viewer Functions
// =========================

struct ChannelGroup {
    string groupName;
    vector<string> channelNames;
    vector<int> columnIndices;
    string unit;
    string ylabel;
};

vector<ChannelGroup> detectChannelGroups(const vector<string>& header) {
    vector<ChannelGroup> groups;
    
    // Group 1: Wheel speeds
    ChannelGroup speedGroup;
    speedGroup.groupName = "Wheel Speeds";
    speedGroup.unit = "km/h";
    speedGroup.ylabel = "Speed [km/h]";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h.find("speed") != string::npos && 
            (h.find("front") != string::npos || h.find("rear") != string::npos || 
             h.find("gps") != string::npos || h.find("v_front") != string::npos || 
             h.find("v_rear") != string::npos)) {
            speedGroup.channelNames.push_back(h);
            speedGroup.columnIndices.push_back(i);
        }
    }
    if (!speedGroup.channelNames.empty()) groups.push_back(speedGroup);
    
    // Group 2: Acceleration
    ChannelGroup accelGroup;
    accelGroup.groupName = "Acceleration";
    accelGroup.unit = "m/s² or g";
    accelGroup.ylabel = "Acceleration";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if ((h.find("accelerometer") != string::npos || h.find("accel") != string::npos ||
             h == "ax" || h.find("ax_") != string::npos) && 
            h.find("max") == string::npos) {
            accelGroup.channelNames.push_back(h);
            accelGroup.columnIndices.push_back(i);
        }
    }
    if (!accelGroup.channelNames.empty()) groups.push_back(accelGroup);
    
    // Group 3: Brake pressure
    ChannelGroup brakeGroup;
    brakeGroup.groupName = "Brake Pressure";
    brakeGroup.unit = "bar";
    brakeGroup.ylabel = "Pressure [bar]";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h.find("brake") != string::npos && h.find("pressure") != string::npos) {
            brakeGroup.channelNames.push_back(h);
            brakeGroup.columnIndices.push_back(i);
        }
    }
    if (!brakeGroup.channelNames.empty()) groups.push_back(brakeGroup);
    
    // Group 4: Yaw/Gyro
    ChannelGroup yawGroup;
    yawGroup.groupName = "Yaw Rate / Gyroscope";
    yawGroup.unit = "deg/s or rad/s";
    yawGroup.ylabel = "Angular Velocity";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h.find("yaw") != string::npos || h.find("gyro") != string::npos) {
            yawGroup.channelNames.push_back(h);
            yawGroup.columnIndices.push_back(i);
        }
    }
    if (!yawGroup.channelNames.empty()) groups.push_back(yawGroup);
    
    // Group 5: TPS/Throttle
    ChannelGroup tpsGroup;
    tpsGroup.groupName = "Throttle Position";
    tpsGroup.unit = "%";
    tpsGroup.ylabel = "TPS [%]";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h == "tps" || h.find("throttle") != string::npos) {
            tpsGroup.channelNames.push_back(h);
            tpsGroup.columnIndices.push_back(i);
        }
    }
    if (!tpsGroup.channelNames.empty()) groups.push_back(tpsGroup);
    
    // Group 6: Gear
    ChannelGroup gearGroup;
    gearGroup.groupName = "Gear";
    gearGroup.unit = "";
    gearGroup.ylabel = "Gear";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h == "gear" || h.find("gear") != string::npos) {
            gearGroup.channelNames.push_back(h);
            gearGroup.columnIndices.push_back(i);
        }
    }
    if (!gearGroup.channelNames.empty()) groups.push_back(gearGroup);
    
    // Group 7: RPM
    ChannelGroup rpmGroup;
    rpmGroup.groupName = "Engine RPM";
    rpmGroup.unit = "rpm";
    rpmGroup.ylabel = "RPM";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h == "rpm" || h.find("engine_rpm") != string::npos) {
            rpmGroup.channelNames.push_back(h);
            rpmGroup.columnIndices.push_back(i);
        }
    }
    if (!rpmGroup.channelNames.empty()) groups.push_back(rpmGroup);
    
    // Group 8: Slip ratios
    ChannelGroup slipGroup;
    slipGroup.groupName = "Slip Ratio";
    slipGroup.unit = "";
    slipGroup.ylabel = "Slip Ratio [-]";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h.find("slip") != string::npos && h.find("optimal") == string::npos) {
            slipGroup.channelNames.push_back(h);
            slipGroup.columnIndices.push_back(i);
        }
    }
    if (!slipGroup.channelNames.empty()) groups.push_back(slipGroup);
    
    // Group 9: Vertical forces (Fz)
    ChannelGroup fzGroup;
    fzGroup.groupName = "Vertical Load";
    fzGroup.unit = "N";
    fzGroup.ylabel = "Fz [N]";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if ((h.find("Fz") != string::npos || h.find("fz") != string::npos) && 
            h.find("_N") != string::npos) {
            fzGroup.channelNames.push_back(h);
            fzGroup.columnIndices.push_back(i);
        }
    }
    if (!fzGroup.channelNames.empty()) groups.push_back(fzGroup);
    
    // Group 10: Longitudinal forces (Fx)
    ChannelGroup fxGroup;
    fxGroup.groupName = "Longitudinal Force";
    fxGroup.unit = "N";
    fxGroup.ylabel = "Fx [N]";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if ((h.find("Fx") != string::npos || h.find("fx") != string::npos || 
             h.find("F_road") != string::npos) && h.find("_N") != string::npos) {
            fxGroup.channelNames.push_back(h);
            fxGroup.columnIndices.push_back(i);
        }
    }
    if (!fxGroup.channelNames.empty()) groups.push_back(fxGroup);
    
    // Group 11: Tire effective radius
    ChannelGroup radiusGroup;
    radiusGroup.groupName = "Tire Effective Radius";
    radiusGroup.unit = "m";
    radiusGroup.ylabel = "R_eff [m]";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if (h.find("R_eff") != string::npos) {
            radiusGroup.channelNames.push_back(h);
            radiusGroup.columnIndices.push_back(i);
        }
    }
    if (!radiusGroup.channelNames.empty()) groups.push_back(radiusGroup);
    
    return groups;
}

void generateTelemetryViewerScript(const string& csvFile1, const string& csvFile2 = "") {
    bool compareMode = !csvFile2.empty();
    
    cout << "\n=== Telemetry Viewer ===\n";
    if (compareMode) {
        cout << "Comparing:\n";
        cout << "  File 1: " << csvFile1 << "\n";
        cout << "  File 2: " << csvFile2 << "\n\n";
    } else {
        cout << "Viewing: " << csvFile1 << "\n\n";
    }
    
    // Read first file header
    ifstream in1(csvFile1);
    if (!in1.is_open()) {
        cerr << "Error: Cannot open file: " << csvFile1 << "\n";
        return;
    }
    
    string line;
    getline(in1, line);
    vector<string> header1 = parseCSVLine(stripBOM(line));
    in1.close();
    
    // Find time column
    int timeCol1 = -1;
    for (size_t i = 0; i < header1.size(); i++) {
        string h = header1[i];
        if (h == "Time" || h == "t_s" || h == "time") {
            timeCol1 = i;
            break;
        }
    }
    
    if (timeCol1 < 0) {
        cerr << "Error: No time column found in " << csvFile1 << "\n";
        return;
    }
    
    // Detect channel groups
    vector<ChannelGroup> groups = detectChannelGroups(header1);
    
    if (groups.empty()) {
        cout << "No plottable channels detected.\n";
        return;
    }
    
    cout << "Detected " << groups.size() << " channel groups:\n";
    for (const auto& g : groups) {
        cout << "  - " << g.groupName << ": " << g.channelNames.size() << " channels\n";
    }
    
    // Generate Python script
    string scriptName = "telemetry_viewer.py";
    ofstream py(scriptName);
    
    if (!py.is_open()) {
        cerr << "Error: Cannot create Python script\n";
        return;
    }
    
    py << "#!/usr/bin/env python3\n";
    py << "import pandas as pd\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "import numpy as np\n\n";
    
    py << "# Load data\n";
    py << "file1 = r'" << csvFile1 << "'\n";
    py << "df1 = pd.read_csv(file1)\n\n";
    
    if (compareMode) {
        py << "file2 = r'" << csvFile2 << "'\n";
        py << "df2 = pd.read_csv(file2)\n\n";
    }
    
    py << "# Extract time column and convert from milliseconds if needed\n";
    py << "time_col1 = df1.columns[" << timeCol1 << "]\n";
    py << "time1 = df1[time_col1].values\n";
    py << "# Convert from milliseconds to seconds if values are too large\n";
    py << "if time1.max() > 10000:  # Likely in milliseconds\n";
    py << "    time1 = time1 / 1000.0\n";
    py << "    print(f'Converted time from ms to seconds (range: {time1.min():.1f} - {time1.max():.1f} s)')\n";
    py << "\n";
    
    if (compareMode) {
        py << "time_col2 = df2.columns[" << timeCol1 << "]\n";
        py << "time2 = df2[time_col2].values\n";
        py << "if time2.max() > 10000:\n";
        py << "    time2 = time2 / 1000.0\n";
        py << "\n";
    }
    
    // Create subplots
    int nPlots = groups.size();
    py << "# Create figure with " << nPlots << " subplots\n";
    py << "fig, axes = plt.subplots(" << nPlots << ", 1, figsize=(20, " << (nPlots * 4) << "), sharex=True)\n";
    if (nPlots == 1) {
        py << "axes = [axes]  # Make it iterable\n";
    }
    py << "\n";
    
    // Plot each group
    for (size_t g = 0; g < groups.size(); g++) {
        const auto& group = groups[g];
        
        py << "# Plot: " << group.groupName << "\n";
        py << "ax = axes[" << g << "]\n";
        
        for (size_t ch = 0; ch < group.channelNames.size(); ch++) {
            string channelName = group.channelNames[ch];
            int colIdx = group.columnIndices[ch];
            
            py << "try:\n";
            py << "    col1 = df1.columns[" << colIdx << "]\n";
            py << "    data1 = df1[col1].values\n";
            py << "    # Filter out NaN and infinite values\n";
            py << "    mask1 = np.isfinite(data1)\n";
            py << "    if mask1.sum() > 0:  # Only plot if we have valid data\n";
            py << "        ax.plot(time1[mask1], data1[mask1], label='" << channelName;
            if (compareMode) py << " (file1)'";
            else py << "'";
            py << ", alpha=0.8, linewidth=1.5)\n";
            py << "    else:\n";
            py << "        print('Warning: No valid data for " << channelName << " from file 1')\n";
            py << "except Exception as e:\n";
            py << "    print('Warning: Could not plot " << channelName << " from file 1:', str(e))\n";
            
            if (compareMode) {
                py << "try:\n";
                py << "    col2 = df2.columns[" << colIdx << "]\n";
                py << "    data2 = df2[col2].values\n";
                py << "    mask2 = np.isfinite(data2)\n";
                py << "    if mask2.sum() > 0:\n";
                py << "        ax.plot(time2[mask2], data2[mask2], label='" << channelName << " (file2)', linestyle='--', alpha=0.8, linewidth=1.5)\n";
                py << "except Exception as e:\n";
                py << "    print('Warning: Could not plot " << channelName << " from file 2:', str(e))\n";
            }
        }
        
        py << "ax.set_ylabel('" << group.ylabel << "', fontweight='bold')\n";
        py << "ax.set_title('" << group.groupName << "', fontsize=10)\n";
        py << "ax.grid(True, alpha=0.3)\n";
        py << "ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)\n";
        py << "# Auto-scale y-axis based on actual data\n";
        py << "ax.relim()\n";
        py << "ax.autoscale_view()\n";
        py << "\n";
    }
    
    py << "# Set common X-axis label\n";
    py << "axes[-1].set_xlabel('Time [s]', fontweight='bold')\n\n";
    
    py << "# Main title\n";
    if (compareMode) {
        py << "fig.suptitle('Telemetry Comparison', fontsize=14, fontweight='bold', y=0.995)\n";
    } else {
        size_t lastSlash = csvFile1.find_last_of("/\\");
        string filename = (lastSlash != string::npos) ? csvFile1.substr(lastSlash + 1) : csvFile1;
        py << "fig.suptitle('Telemetry Viewer - " << filename << "', fontsize=14, fontweight='bold', y=0.995)\n";
    }
    py << "\n";
    
    py << "plt.tight_layout(rect=[0, 0, 1, 0.99])\n";
    py << "plt.savefig('telemetry_plot.png', dpi=150, bbox_inches='tight')\n";
    py << "print('Plot saved as: telemetry_plot.png')\n";
    py << "plt.show()\n";
    
    py.close();
    
    cout << "\n✓ Python script generated: " << scriptName << "\n";
    cout << "  Plot will be saved as: telemetry_plot.png\n\n";
    
    // Try to execute
    cout << "Generating telemetry plot...\n";
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

void telemetryViewerMenu() {
    while (true) {
        cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
        cout << "║                     Telemetry Viewer                               ║\n";
        cout << "╠════════════════════════════════════════════════════════════════════╣\n";
        cout << "║  1. View single input file                                         ║\n";
        cout << "║  2. View single output file (samples)                              ║\n";
        cout << "║  3. Compare two input files                                        ║\n";
        cout << "║  4. Compare two output files                                       ║\n";
        cout << "║  0. Back to main menu                                              ║\n";
        cout << "╚════════════════════════════════════════════════════════════════════╝\n";
        cout << "Choice: ";
        
        int choice;
        cin >> choice;
        cin.ignore();
        
        if (choice == 0) break;
        
        if (choice == 1) {
            // View single input file
            vector<string> inputFiles = listInputFiles();
            if (inputFiles.empty()) {
                cout << "No input files found.\n";
                continue;
            }
            
            cout << "\nAvailable input files:\n";
            for (size_t i = 0; i < inputFiles.size(); i++) {
                cout << (i + 1) << " - " << inputFiles[i] << "\n";
            }
            cout << "Choice: ";
            
            int fileChoice;
            cin >> fileChoice;
            cin.ignore();
            
            if (fileChoice < 1 || fileChoice > (int)inputFiles.size()) {
                cout << "Invalid choice.\n";
                continue;
            }
            
            string filePath = string(INPUT_FILES_DIR) + "/" + inputFiles[fileChoice - 1];
            generateTelemetryViewerScript(filePath);
        }
        else if (choice == 2) {
            // View output samples file
            if (!fs::exists(OUT_SAMPLES_FILE)) {
                cout << "Output samples file not found. Process data first.\n";
                continue;
            }
            
            generateTelemetryViewerScript(OUT_SAMPLES_FILE);
        }
        else if (choice == 3) {
            // Compare two input files
            vector<string> inputFiles = listInputFiles();
            if (inputFiles.size() < 2) {
                cout << "Need at least 2 input files to compare.\n";
                continue;
            }
            
            cout << "\nSelect first file:\n";
            for (size_t i = 0; i < inputFiles.size(); i++) {
                cout << (i + 1) << " - " << inputFiles[i] << "\n";
            }
            cout << "Choice: ";
            
            int file1Choice;
            cin >> file1Choice;
            cin.ignore();
            
            if (file1Choice < 1 || file1Choice > (int)inputFiles.size()) {
                cout << "Invalid choice.\n";
                continue;
            }
            
            cout << "\nSelect second file:\n";
            for (size_t i = 0; i < inputFiles.size(); i++) {
                if ((int)i + 1 == file1Choice) continue;
                cout << (i + 1) << " - " << inputFiles[i] << "\n";
            }
            cout << "Choice: ";
            
            int file2Choice;
            cin >> file2Choice;
            cin.ignore();
            
            if (file2Choice < 1 || file2Choice > (int)inputFiles.size() || file2Choice == file1Choice) {
                cout << "Invalid choice.\n";
                continue;
            }
            
            string file1 = string(INPUT_FILES_DIR) + "/" + inputFiles[file1Choice - 1];
            string file2 = string(INPUT_FILES_DIR) + "/" + inputFiles[file2Choice - 1];
            generateTelemetryViewerScript(file1, file2);
        }
        else if (choice == 4) {
            // Compare two output files - not implemented yet
            cout << "\nThis feature compares the main output file with itself at different times.\n";
            cout << "For now, you can only view the single output file.\n";
        }
        else {
            cout << "Invalid choice.\n";
        }
        
        cout << "\nPress Enter to continue...";
        cin.get();
    }
}

// =========================
// Manual Time Synchronization Function
// =========================

void fixInputFileTimeSynchronization(const string& inputFilePath) {
    cout << "\n=== Manual Time Synchronization Tool ===\n";
    cout << "File: " << inputFilePath << "\n\n";
    
    ifstream in(inputFilePath);
    if (!in.is_open()) {
        cerr << "Error: Cannot open file: " << inputFilePath << "\n";
        return;
    }
    
    string line;
    if (!getline(in, line)) {
        cerr << "Error: Empty file\n";
        return;
    }
    
    vector<string> header = parseCSVLine(stripBOM(line));
    
    // Find racebox columns that need to be shifted
    int cTime = findColByKey(header, { "Time" });
    int cAx = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax" });
    int cGyroZ = findColByKey(header, { "gyroscope_racebox_z", "gyro_z" });
    int cYawFront = findColByKey(header, { "yaw_rate_front" });
    int cYawRear = findColByKey(header, { "yaw_rate_rear" });
    
    if (cTime < 0) {
        cerr << "Error: Missing Time column\n";
        return;
    }
    
    if (cAx < 0 && cGyroZ < 0 && cYawFront < 0 && cYawRear < 0) {
        cerr << "Error: No racebox sensor columns found\n";
        return;
    }
    
    cout << "Found racebox columns:\n";
    if (cAx >= 0) cout << "  - Accelerometer X\n";
    if (cGyroZ >= 0) cout << "  - Gyroscope Z\n";
    if (cYawFront >= 0) cout << "  - Yaw Rate Front\n";
    if (cYawRear >= 0) cout << "  - Yaw Rate Rear\n";
    
    // Read all data
    vector<vector<string>> allRows;
    vector<double> times;
    
    double t0_ms = 0.0;
    bool haveT0 = false;
    
    while (getline(in, line)) {
        if (line.empty()) continue;
        
        vector<string> row = parseCSVLine(line);
        allRows.push_back(row);
        
        if (cTime >= (int)row.size()) continue;
        
        double timeVal = 0;
        if (!toDouble(row[cTime], timeVal)) continue;
        
        if (!haveT0) { t0_ms = timeVal; haveT0 = true; }
        double tsec = (timeVal - t0_ms) / 1000.0;
        times.push_back(tsec);
    }
    in.close();
    
    if (times.empty()) {
        cerr << "Error: No valid time data\n";
        return;
    }
    
    cout << "\nLoaded " << times.size() << " samples\n";
    
    // Calculate sample rate
    double sampleRate = (times.size() > 1) ? (1.0 / (times[1] - times[0])) : 100.0;
    cout << "Sample rate: " << fixed << setprecision(1) << sampleRate << " Hz\n";
    cout << "Duration: " << setprecision(2) << times.back() << " seconds\n";
    
    // Ask user for shift
    cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
    cout << "║  Enter time shift in MILLISECONDS:                                 ║\n";
    cout << "║  - POSITIVE value: racebox data moves FORWARD in time              ║\n";
    cout << "║  - NEGATIVE value: racebox data moves BACKWARD in time             ║\n";
    cout << "║                                                                    ║\n";
    cout << "║  Example: +100 ms means racebox data at t=0 becomes t=0.1         ║\n";
    cout << "║  Example: -100 ms means racebox data at t=0.1 becomes t=0         ║\n";
    cout << "╚════════════════════════════════════════════════════════════════════╝\n";
    cout << "\nShift [ms]: ";
    
    double shiftMs;
    cin >> shiftMs;
    cin.ignore();
    
    double shiftSec = shiftMs / 1000.0;
    double dt = (times.size() > 1) ? (times[1] - times[0]) : (1.0 / sampleRate);
    int shiftSamples = (int)round(shiftSec / dt);
    
    cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
    cout << "║  SHIFT CONFIRMATION                                                ║\n";
    cout << "╠════════════════════════════════════════════════════════════════════╣\n";
    cout << "║  Shift in milliseconds: " << fixed << setprecision(1) << setw(8) << shiftMs << " ms                             ║\n";
    cout << "║  Shift in seconds:      " << setprecision(4) << setw(8) << shiftSec << " s                              ║\n";
    cout << "║  Shift in samples:      " << setw(8) << shiftSamples << "                                   ║\n";
    cout << "╚════════════════════════════════════════════════════════════════════╝\n";
    
    
    cout << "╚════════════════════════════════════════════════════════════════════╝\n";
    
    cout << "\nProceed with this shift? (y/n): ";
    char confirm;
    cin >> confirm;
    cin.ignore();
    
    if (confirm != 'y' && confirm != 'Y') {
        cout << "Cancelled.\n";
        return;
    }
    
    // Generate output filename
    size_t lastSlash = inputFilePath.find_last_of("/\\");
    size_t lastDot = inputFilePath.find_last_of(".");
    string baseName = inputFilePath.substr(lastSlash + 1, lastDot - lastSlash - 1);
    string outputFilePath = string(INPUT_FILES_DIR) + "/" + baseName + "_corrected.csv";
    
    cout << "\nWriting corrected file: " << outputFilePath << "\n";
    
    // Write corrected CSV
    ofstream out(outputFilePath);
    if (!out.is_open()) {
        cerr << "Error: Cannot create output file\n";
        return;
    }
    
    // Write header (with proper CSV formatting)
    for (size_t i = 0; i < header.size(); i++) {
        out << formatCSVField(header[i]);
        if (i < header.size() - 1) out << ",";
    }
    out << "\n";
    
    // Write data with shifted racebox columns
    cout << "Applying time shift...\n";
    int linesWritten = 0;
    int linesShifted = 0;
    
    for (size_t i = 0; i < allRows.size(); i++) {
        vector<string> row = allRows[i];
        
        // Positive shift: racebox moves FORWARD (+shift samples in array index)
        // Negative shift: racebox moves BACKWARD (-shift samples in array index)
        // For writing at position i, we read from position (i - shiftSamples)
        int sourceIdx = (int)i - shiftSamples;
        bool useShiftedData = (sourceIdx >= 0 && sourceIdx < (int)allRows.size());
        
        for (size_t col = 0; col < row.size(); col++) {
            // Check if this column is a racebox sensor
            bool isRaceboxColumn = false;
            if ((int)col == cAx || (int)col == cGyroZ || 
                (int)col == cYawFront || (int)col == cYawRear) {
                isRaceboxColumn = true;
            }
            
            if (isRaceboxColumn && useShiftedData) {
                // Use value from shifted position (with proper CSV formatting)
                out << formatCSVField(allRows[sourceIdx][col]);
                if (i % 100 == 0) linesShifted++;
            } else if (isRaceboxColumn && !useShiftedData) {
                // Outside valid range - write empty (no formatting needed)
                out << "";
            } else {
                // Non-racebox column - use original value (with proper CSV formatting)
                out << formatCSVField(row[col]);
            }
            
            if (col < row.size() - 1) out << ",";
        }
        out << "\n";
        linesWritten++;
    }
    
    out.close();
    
    cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
    cout << "║  ✓ CORRECTED FILE SAVED SUCCESSFULLY                               ║\n";
    cout << "╠════════════════════════════════════════════════════════════════════╣\n";
    cout << "║  Original:  " << left << setw(55) << inputFilePath.substr(lastSlash + 1) << "║\n";
    cout << "║  Corrected: " << setw(55) << (baseName + "_corrected.csv") << "║\n";
    cout << "║  Shift:     " << setw(8) << shiftMs << " ms (" << shiftSamples << " samples)                         ║\n";
    cout << "║  Lines:     " << setw(55) << to_string(linesWritten) << "║\n";
    cout << "╚════════════════════════════════════════════════════════════════════╝\n\n";
}

// =========================
// Comparison Menu
// =========================

void comparisonMenu(const CarData& car1, const CarData& car2) {
    while (true) {
        cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
        cout << "║  Car Comparison: " << car1.name << " vs " << car2.name 
             << string(35 - car1.name.length() - car2.name.length(), ' ') << "║\n";
        cout << "╠════════════════════════════════════════════════════════════════════╣\n";
        cout << "║  1. Compare coastdown curves                                      ║\n";
        cout << "║  2. Compare Fx vs Slip - all speeds (OLD method)                  ║\n";
        cout << "║  3. Compare Fx vs Slip - all speeds (LOADED RADIUS)               ║\n";
        cout << "║  4. Compare μ vs Slip - all speeds (OLD method)                   ║\n";
        cout << "║  5. Compare μ vs Slip - all speeds (LOADED RADIUS)                ║\n";
        cout << "║  0. Quit                                                          ║\n";
        cout << "╚════════════════════════════════════════════════════════════════════╝\n";
        cout << "Choice: ";
        
        int choice;
        cin >> choice;
        cin.ignore();
        
        if (choice == 0) break;
        
        if (choice == 1) {
            compareCoastdownPlot(car1, car2);
        }
        else if (choice == 2) {
            compareFxVsSlipAllSpeeds(car1, car2);
        }
        else if (choice == 3) {
            if (car1.slipRLSamples_slip.empty() && car2.slipRLSamples_slip.empty()) {
                cout << "\nError: No loaded radius slip data available for either car.\n";
            } else {
                compareFxVsSlipAllSpeedsRL(car1, car2);
            }
        }
        else if (choice == 4) {
            if ((car1.slipRelSamples_Fz.empty() || car1.slipRelSamples_slip.empty()) &&
                (car2.slipRelSamples_Fz.empty() || car2.slipRelSamples_slip.empty())) {
                cout << "\nError: No Fz data available for either car (OLD method).\n";
            } else {
                compareMuVsSlipAllSpeeds(car1, car2);
            }
        }
        else if (choice == 5) {
            if ((car1.slipRLSamples_Fz.empty() || car1.slipRLSamples_slip.empty()) &&
                (car2.slipRLSamples_Fz.empty() || car2.slipRLSamples_slip.empty())) {
                cout << "\nError: No Fz data available for either car (LOADED RADIUS method).\n";
            } else {
                compareMuVsSlipAllSpeedsRL(car1, car2);
            }
        }
        else {
            cout << "Invalid choice.\n";
        }
        
        cout << "\nPress Enter to continue...";
        cin.get();
    }
}

// =========================
// Generate Python Plot Script for Loaded Radius Method at Specific Speed
// =========================

void generatePythonPlotScriptRL(const vector<vector<double>>& sumFxRL, const vector<vector<int>>& cntFxRL,
                                 int nSpeedBins, int nRLBins, double targetSpeed, const string& carName) {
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
    
    for (int sb = 0; sb < nRLBins; sb++) {
        if (cntFxRL[targetSpeedBin][sb] > 0) {
            double slip = SLIP_RL_MIN + (sb + 0.5) * SLIP_RL_BIN_W;
            double fx = sumFxRL[targetSpeedBin][sb] / cntFxRL[targetSpeedBin][sb];
            slipValues.push_back(slip);
            fxValues.push_back(fx);
            counts.push_back(cntFxRL[targetSpeedBin][sb]);
        }
    }
    
    if (slipValues.empty()) {
        cout << "No data available for speed ~" << actualSpeed << " km/h (loaded radius method)\n";
        return;
    }
    
    // Generate Python script
    string scriptName = "plot_fx_vs_slip_loaded_radius_" + to_string((int)actualSpeed) + "kph.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "# Data (Loaded Radius Method)\n";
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
    
    pyScript << "# Main plot: Fx vs Slip Ratio (Loaded Radius)\n";
    pyScript << "ax1.plot(slip_ratio, fx_N, 'b-', linewidth=2, marker='o', markersize=6, label='Longitudinal Force')\n";
    pyScript << "ax1.axvline(x=" << slipValues[maxIdx] << ", color='r', linestyle='--', alpha=0.7, label='Peak Fx')\n";
    pyScript << "ax1.axhline(y=" << *maxIt << ", color='r', linestyle='--', alpha=0.7)\n";
    pyScript << "ax1.grid(True, alpha=0.3)\n";
    pyScript << "ax1.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')\n";
    pyScript << "ax1.set_title('Fx vs Slip Ratio (Loaded Radius) at " << fixed << setprecision(1) << actualSpeed 
             << " km/h - " << carName << "', fontsize=14, fontweight='bold')\n";
    pyScript << "ax1.legend(fontsize=10)\n";
    pyScript << "ax1.text(0.02, 0.98, f'Peak: {" << *maxIt << ":.0f} N @ slip ratio {" 
             << slipValues[maxIdx] << ":.3f}', transform=ax1.transAxes, fontsize=10, verticalalignment='top', "
             << "bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))\n\n";
    
    pyScript << "# Secondary plot: Sample count per bin\n";
    pyScript << "ax2.bar(slip_ratio, sample_count, width=" << SLIP_RL_BIN_W * 0.8 
             << ", color='steelblue', alpha=0.7, edgecolor='black')\n";
    pyScript << "ax2.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.set_ylabel('Sample Count', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.set_title('Data Point Distribution', fontsize=12, fontweight='bold')\n";
    pyScript << "ax2.grid(True, alpha=0.3, axis='y')\n\n";
    
    pyScript << "plt.tight_layout()\n";
    
    // Save to file
    string imageName = "plot_fx_vs_slip_loaded_radius_" + to_string((int)actualSpeed) + "kph.png";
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
// Generate 3D Scatter Plot (Fx vs Speed vs Slip)
// =========================
void generate3DScatterPlot(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                           int nSpeedBins, int nRelBins, const string& carName,
                           const vector<double>& rawSpeeds, const vector<double>& rawSlips, 
                           const vector<double>& rawFx) {
    
    // =========================
    // Export raw data to CSV
    // =========================
    string csvFilename = OUT_3D_PLOT_DATA_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "speed_kph,slip_ratio,Fx_N\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSpeeds.size(); i++) {
        if (!isfinite(rawSpeeds[i]) || !isfinite(rawSlips[i]) || !isfinite(rawFx[i])) continue;
        
        csv << fixed << setprecision(6) 
            << rawSpeeds[i] << "," << rawSlips[i] << "," << rawFx[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ CSV data exported: " << csvFilename << " (" << validPoints << " points)\n";
    
    // =========================
    // Generate Python script that reads from CSV
    // =========================
    string scriptName = "plot_3d_scatter_fx_speed_slip.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Fx vs Speed vs Slip Ratio\n";
    pyScript << "Generated by slipratio analysis tool\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "# Configuration\n";
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "# Load data from CSV\n";
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    print('Please run the C++ analysis tool first to generate the data.')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "# Extract columns\n";
    pyScript << "speeds = df['speed_kph'].values\n";
    pyScript << "slips = df['slip_ratio'].values\n";
    pyScript << "fx = df['Fx_N'].values\n\n";
    
    pyScript << "# Print data statistics\n";
    pyScript << "print(f'Speed range: {speeds.min():.1f} - {speeds.max():.1f} km/h')\n";
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'Fx range: {fx.min():.0f} - {fx.max():.0f} N')\n\n";
    
    pyScript << "# Create 3D scatter plot\n";
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "# Scatter plot with color based on Fx value\n";
    pyScript << "scatter = ax.scatter(speeds, slips, fx, c=fx, cmap='viridis', "
             << "s=2, alpha=1.0, edgecolors='none')\n\n";
    
    pyScript << "# Labels and title\n";
    pyScript << "ax.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Slip Ratio', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: Fx vs Speed vs Slip Ratio - {CAR_NAME} ({len(df)} points)', "
             << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "# Color bar\n";
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')\n\n";
    
    pyScript << "# Adjust viewing angle\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_scatter_fx_speed_slip.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_scatter_fx_speed_slip.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    cout << "  Data source: " << csvFilename << "\n";
    
    // Optionally, execute the Python script automatically
    cout << "Generating 3D plot...\n";
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot (μ vs Speed vs Slip)
// =========================
void generate3DMuScatterPlot(const string& carName,
    const vector<double>& rawSpeeds, const vector<double>& rawSlips,
    const vector<double>& rawFx, const vector<double>& rawFz) {

    // =========================
    // Export μ data to CSV
    // =========================
    string csvFilename = OUT_3D_MU_PLOT_DATA_FILE;
    ofstream csv(csvFilename);

    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }

    csv << "speed_kph,slip_ratio,mu,Fx_N,Fz_N\n";

    size_t validPoints = 0;
    for (size_t i = 0; i < rawSpeeds.size(); i++) {
        if (!isfinite(rawSpeeds[i]) || !isfinite(rawSlips[i]) ||
            !isfinite(rawFx[i]) || !isfinite(rawFz[i])) continue;
        if (rawFz[i] < 100.0) continue;  // Skip invalid/too low Fz values

        double mu = rawFx[i] / rawFz[i];

        csv << fixed << setprecision(6)
            << rawSpeeds[i] << "," << rawSlips[i] << ","
            << mu << "," << rawFx[i] << "," << rawFz[i] << "\n";
        validPoints++;
    }

    csv.close();
    cout << "✓ μ CSV data exported: " << csvFilename << " (" << validPoints << " points)\n";

    // =========================
    // Generate Python script that reads from CSV
    // =========================
    string scriptName = "plot_3d_scatter_mu_speed_slip.py";
    ofstream pyScript(scriptName);

    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }

    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Friction Coefficient (mu) vs Speed vs Slip Ratio\n";
    pyScript << "Generated by slipratio analysis tool\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "mu = Fx / Fz (longitudinal friction coefficient)\n";
    pyScript << "\"\"\"\n\n";

    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";

    pyScript << "# Configuration\n";
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";

    pyScript << "# Load data from CSV\n";
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    print('Please run the C++ analysis tool first to generate the data.')\n";
    pyScript << "    exit(1)\n\n";

    pyScript << "# Extract columns\n";
    pyScript << "speeds = df['speed_kph'].values\n";
    pyScript << "slips = df['slip_ratio'].values\n";
    pyScript << "mu = df['mu'].values\n\n";

    pyScript << "# Print data statistics\n";
    pyScript << "print(f'Speed range: {speeds.min():.1f} - {speeds.max():.1f} km/h')\n";
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'μ range: {mu.min():.3f} - {mu.max():.3f}')\n";
    pyScript << "print(f'Mean μ: {mu.mean():.3f}, Std: {mu.std():.3f}')\n\n";

    pyScript << "# Create 3D scatter plot\n";
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";

    pyScript << "# Scatter plot with color based on μ value\n";
    pyScript << "scatter = ax.scatter(speeds, slips, mu, c=mu, cmap='plasma', "
        << "s=2, alpha=1.0, edgecolors='none')\n\n";

    pyScript << "# Labels and title\n";
    pyScript << "ax.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Slip Ratio', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Friction Coefficient μ [-]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: μ (Fx/Fz) vs Speed vs Slip Ratio - {CAR_NAME} ({len(df)} points)', "
        << "fontsize=14, fontweight='bold', pad=20)\n\n";

    pyScript << "# Color bar\n";
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='μ [-]')\n\n";

    pyScript << "# Adjust viewing angle\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";

    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_scatter_mu_speed_slip.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_scatter_mu_speed_slip.png')\n";
    pyScript << "plt.show()\n";

    pyScript.close();

    cout << "✓ Python script generated: " << scriptName << "\n";
    cout << "  Script reads data from: " << csvFilename << "\n";
    cout << "Generating 3D μ plot...\n";

    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());

    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot - LOADED RADIUS (Fx vs Speed vs Slip)
// =========================
void generate3DScatterPlotRL(const string& carName,
                              const vector<double>& rawSpeeds, const vector<double>& rawSlips,
                              const vector<double>& rawFx) {
    
    string csvFilename = OUT_3D_PLOT_DATA_RL_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "speed_kph,slip_ratio_loaded_radius,Fx_N\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSpeeds.size(); i++) {
        if (!isfinite(rawSpeeds[i]) || !isfinite(rawSlips[i]) || !isfinite(rawFx[i])) continue;
        
        csv << fixed << setprecision(6) 
            << rawSpeeds[i] << "," << rawSlips[i] << "," << rawFx[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ CSV data exported (loaded radius): " << csvFilename << " (" << validPoints << " points)\n";
    
    string scriptName = "plot_3d_scatter_fx_speed_slip_loaded_radius.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Fx vs Speed vs Slip Ratio (Loaded Radius Method)\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "Slip calculation: (omega_rear * R_l_rear) / (omega_front * R_l_front) - 1\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "speeds = df['speed_kph'].values\n";
    pyScript << "slips = df['slip_ratio_loaded_radius'].values\n";
    pyScript << "fx = df['Fx_N'].values\n\n";
    
    pyScript << "print(f'Speed range: {speeds.min():.1f} - {speeds.max():.1f} km/h')\n";
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'Fx range: {fx.min():.0f} - {fx.max():.0f} N')\n\n";
    
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "scatter = ax.scatter(speeds, slips, fx, c=fx, cmap='viridis', "
             << "s=2, alpha=1.0, edgecolors='none')\n\n";
    
    pyScript << "ax.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: Fx vs Speed vs Slip (Loaded Radius) - {CAR_NAME} ({len(df)} points)', "
             << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')\n\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_scatter_fx_speed_slip_loaded_radius.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_scatter_fx_speed_slip_loaded_radius.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot - LOADED RADIUS (μ vs Speed vs Slip)
// =========================
void generate3DMuScatterPlotRL(const string& carName,
                                const vector<double>& rawSpeeds, const vector<double>& rawSlips,
                                const vector<double>& rawFx, const vector<double>& rawFz) {
    
    string csvFilename = OUT_3D_MU_PLOT_DATA_RL_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "speed_kph,slip_ratio_loaded_radius,mu,Fx_N,Fz_N\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSpeeds.size(); i++) {
        if (!isfinite(rawSpeeds[i]) || !isfinite(rawSlips[i]) ||
            !isfinite(rawFx[i]) || !isfinite(rawFz[i])) continue;
        if (rawFz[i] < 100.0) continue;
        
        double mu = rawFx[i] / rawFz[i];
        
        csv << fixed << setprecision(6)
            << rawSpeeds[i] << "," << rawSlips[i] << ","
            << mu << "," << rawFx[i] << "," << rawFz[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ μ CSV data exported (loaded radius): " << csvFilename << " (" << validPoints << " points)\n";
    
    string scriptName = "plot_3d_scatter_mu_speed_slip_loaded_radius.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: μ vs Speed vs Slip (Loaded Radius Method)\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "speeds = df['speed_kph'].values\n";
    pyScript << "slips = df['slip_ratio_loaded_radius'].values\n";
    pyScript << "mu = df['mu'].values\n\n";
    
    pyScript << "print(f'Speed range: {speeds.min():.1f} - {speeds.max():.1f} km/h')\n";
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'μ range: {mu.min():.3f} - {mu.max():.3f}')\n\n";
    
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "scatter = ax.scatter(speeds, slips, mu, c=mu, cmap='plasma', "
        << "s=2, alpha=1.0, edgecolors='none')\n\n";
    
    pyScript << "ax.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Friction Coefficient μ [-]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: μ vs Speed vs Slip (Loaded Radius) - {CAR_NAME} ({len(df)} points)', "
        << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='μ [-]')\n\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_scatter_mu_speed_slip_loaded_radius.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_scatter_mu_speed_slip_loaded_radius.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " + scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot - Slip vs Fx vs Fz (LOADED RADIUS)
// =========================
void generate3DSlipFxFzRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawFz) {
    
    string csvFilename = OUT_3D_SLIP_FX_FZ_RL_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "slip_ratio_loaded_radius,Fx_N,Fz_N\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSlips.size(); i++) {
        if (i >= rawFz.size()) break;
        if (!isfinite(rawSlips[i]) || !isfinite(rawFx[i]) || !isfinite(rawFz[i])) continue;
        if (rawFz[i] < 100.0) continue;
        
        csv << fixed << setprecision(6) 
            << rawSlips[i] << "," << rawFx[i] << "," << rawFz[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ CSV data exported: " << csvFilename << " (" << validPoints << " points)\n";
    
    string scriptName = "plot_3d_slip_fx_fz_loaded_radius.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Slip Ratio vs Fx vs Fz (Loaded Radius Method)\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "slips = df['slip_ratio_loaded_radius'].values\n";
    pyScript << "fx = df['Fx_N'].values\n";
    pyScript << "fz = df['Fz_N'].values\n\n";
    
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'Fx range: {fx.min():.0f} - {fx.max():.0f} N')\n";
    pyScript << "print(f'Fz range: {fz.min():.0f} - {fz.max():.0f} N')\n\n";
    
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "scatter = ax.scatter(slips, fx, fz, c=fx, cmap='viridis', "
             << "s=2, alpha=0.6, edgecolors='none')\n\n";
    
    pyScript << "ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Vertical Load Fz [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: Slip vs Fx vs Fz (Loaded Radius) - {CAR_NAME} ({len(df)} points)', "
             << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')\n\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_slip_fx_fz_loaded_radius.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_slip_fx_fz_loaded_radius.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot - Slip vs μ vs Fz (LOADED RADIUS)
// =========================
void generate3DSlipMuFzRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawFz) {
    
    string csvFilename = OUT_3D_SLIP_MU_FZ_RL_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "slip_ratio_loaded_radius,mu,Fz_N\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSlips.size(); i++) {
        if (i >= rawFz.size()) break;
        if (!isfinite(rawSlips[i]) || !isfinite(rawFx[i]) || !isfinite(rawFz[i])) continue;
        if (rawFz[i] < 100.0) continue;
        
        double mu = rawFx[i] / rawFz[i];
        
        csv << fixed << setprecision(6) 
            << rawSlips[i] << "," << mu << "," << rawFz[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ CSV data exported: " << csvFilename << " (" << validPoints << " points)\n";
    
    string scriptName = "plot_3d_slip_mu_fz_loaded_radius.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Slip Ratio vs μ vs Fz (Loaded Radius Method)\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "slips = df['slip_ratio_loaded_radius'].values\n";
    pyScript << "mu = df['mu'].values\n";
    pyScript << "fz = df['Fz_N'].values\n\n";
    
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'μ range: {mu.min():.3f} - {mu.max():.3f}')\n";
    pyScript << "print(f'Fz range: {fz.min():.0f} - {fz.max():.0f} N')\n\n";
    
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "scatter = ax.scatter(slips, mu, fz, c=mu, cmap='plasma', "
             << "s=2, alpha=0.6, edgecolors='none')\n\n";
    
    pyScript << "ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Friction Coefficient μ [-]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Vertical Load Fz [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: Slip vs μ vs Fz (Loaded Radius) - {CAR_NAME} ({len(df)} points)', "
             << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='μ [-]')\n\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_slip_mu_fz_loaded_radius.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_slip_mu_fz_loaded_radius.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot - Slip vs Fx vs ax (LOADED RADIUS)
// =========================
void generate3DSlipFxAxRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawAx) {
    
    string csvFilename = OUT_3D_SLIP_FX_AX_RL_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "slip_ratio_loaded_radius,Fx_N,ax_mps2\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSlips.size(); i++) {
        if (i >= rawAx.size()) break;
        if (!isfinite(rawSlips[i]) || !isfinite(rawFx[i]) || !isfinite(rawAx[i])) continue;
        
        csv << fixed << setprecision(6) 
            << rawSlips[i] << "," << rawFx[i] << "," << rawAx[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ CSV data exported: " << csvFilename << " (" << validPoints << " points)\n";
    
    string scriptName = "plot_3d_slip_fx_ax_loaded_radius.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Slip Ratio vs Fx vs Acceleration (Loaded Radius Method)\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "slips = df['slip_ratio_loaded_radius'].values\n";
    pyScript << "fx = df['Fx_N'].values\n";
    pyScript << "ax_vals = df['ax_mps2'].values\n\n";
    
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'Fx range: {fx.min():.0f} - {fx.max():.0f} N')\n";
    pyScript << "print(f'ax range: {ax_vals.min():.2f} - {ax_vals.max():.2f} m/s²')\n\n";
    
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "scatter = ax.scatter(slips, fx, ax_vals, c=fx, cmap='viridis', "
             << "s=2, alpha=0.6, edgecolors='none')\n\n";
    
    pyScript << "ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Acceleration ax [m/s²]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: Slip vs Fx vs Acceleration (Loaded Radius) - {CAR_NAME} ({len(df)} points)', "
             << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')\n\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_slip_fx_ax_loaded_radius.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_slip_fx_ax_loaded_radius.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot - Slip vs μ vs ax (LOADED RADIUS)
// =========================
void generate3DSlipMuAxRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawFz, const vector<double>& rawAx) {
    
    string csvFilename = OUT_3D_SLIP_MU_AX_RL_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "slip_ratio_loaded_radius,mu,ax_mps2\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSlips.size(); i++) {
        if (i >= rawFz.size() || i >= rawAx.size()) break;
        if (!isfinite(rawSlips[i]) || !isfinite(rawFx[i]) || !isfinite(rawFz[i]) || !isfinite(rawAx[i])) continue;
        if (rawFz[i] < 100.0) continue;
        
        double mu = rawFx[i] / rawFz[i];
        
        csv << fixed << setprecision(6) 
            << rawSlips[i] << "," << mu << "," << rawAx[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ CSV data exported: " << csvFilename << " (" << validPoints << " points)\n";
    
    string scriptName = "plot_3d_slip_mu_ax_loaded_radius.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Slip Ratio vs μ vs Acceleration (Loaded Radius Method)\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "slips = df['slip_ratio_loaded_radius'].values\n";
    pyScript << "mu = df['mu'].values\n";
    pyScript << "ax_vals = df['ax_mps2'].values\n\n";
    
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'μ range: {mu.min():.3f} - {mu.max():.3f}')\n";
    pyScript << "print(f'ax range: {ax_vals.min():.2f} - {ax_vals.max():.2f} m/s²')\n\n";
    
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "scatter = ax.scatter(slips, mu, ax_vals, c=mu, cmap='plasma', "
             << "s=2, alpha=0.6, edgecolors='none')\n\n";
    
    pyScript << "ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Friction Coefficient μ [-]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Acceleration ax [m/s²]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: Slip vs μ vs Acceleration (Loaded Radius) - {CAR_NAME} ({len(df)} points)', "
             << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='μ [-]')\n\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_slip_mu_ax_loaded_radius.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_slip_mu_ax_loaded_radius.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "You can manually run: python " << scriptName << "\n";
    }
}

// =========================
// Generate 3D Scatter Plot - Slip vs Speed vs Fz (color: Fx) - LOADED RADIUS
// =========================
void generate3DSlipSpeedFzRL(const string& carName,
                              const vector<double>& rawSlips, const vector<double>& rawSpeeds,
                              const vector<double>& rawFz, const vector<double>& rawFx) {
    
    string csvFilename = OUT_3D_SLIP_SPEED_FZ_RL_FILE;
    ofstream csv(csvFilename);
    
    if (!csv.is_open()) {
        cerr << "Failed to create CSV file: " << csvFilename << "\n";
        return;
    }
    
    csv << "slip_ratio_loaded_radius,speed_kph,Fz_N,Fx_N\n";
    
    size_t validPoints = 0;
    for (size_t i = 0; i < rawSlips.size(); i++) {
        if (i >= rawFz.size() || i >= rawSpeeds.size()) break;
        if (!isfinite(rawSlips[i]) || !isfinite(rawSpeeds[i]) || 
            !isfinite(rawFz[i]) || !isfinite(rawFx[i])) continue;
        if (rawFz[i] < 100.0) continue;
        
        csv << fixed << setprecision(6) 
            << rawSlips[i] << "," << rawSpeeds[i] << "," 
            << rawFz[i] << "," << rawFx[i] << "\n";
        validPoints++;
    }
    
    csv.close();
    cout << "✓ CSV data exported: " << csvFilename << " (" << validPoints << " points)\n";
    
    string scriptName = "plot_3d_slip_speed_fz_loaded_radius.py";
    ofstream pyScript(scriptName);
    
    if (!pyScript.is_open()) {
        cerr << "Failed to create Python script.\n";
        return;
    }
    
    pyScript << "#!/usr/bin/env python3\n";
    pyScript << "\"\"\"\n";
    pyScript << "3D Scatter Plot: Slip Ratio vs Speed vs Fz (color: Fx) - Loaded Radius Method\n";
    pyScript << "Data source: " << csvFilename << "\n";
    pyScript << "\"\"\"\n\n";
    
    pyScript << "import pandas as pd\n";
    pyScript << "import matplotlib.pyplot as plt\n";
    pyScript << "from mpl_toolkits.mplot3d import Axes3D\n";
    pyScript << "import numpy as np\n\n";
    
    pyScript << "DATA_FILE = '" << csvFilename << "'\n";
    pyScript << "CAR_NAME = '" << carName << "'\n\n";
    
    pyScript << "try:\n";
    pyScript << "    df = pd.read_csv(DATA_FILE)\n";
    pyScript << "    print(f'Loaded {len(df)} data points from {DATA_FILE}')\n";
    pyScript << "except FileNotFoundError:\n";
    pyScript << "    print(f'Error: Data file {DATA_FILE} not found!')\n";
    pyScript << "    exit(1)\n\n";
    
    pyScript << "slips = df['slip_ratio_loaded_radius'].values\n";
    pyScript << "speeds = df['speed_kph'].values\n";
    pyScript << "fz = df['Fz_N'].values\n";
    pyScript << "fx = df['Fx_N'].values\n\n";
    
    pyScript << "print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')\n";
    pyScript << "print(f'Speed range: {speeds.min():.1f} - {speeds.max():.1f} km/h')\n";
    pyScript << "print(f'Fz range: {fz.min():.0f} - {fz.max():.0f} N')\n";
    pyScript << "print(f'Fx range: {fx.min():.0f} - {fx.max():.0f} N')\n\n";
    
    pyScript << "fig = plt.figure(figsize=(14, 10))\n";
    pyScript << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    pyScript << "scatter = ax.scatter(slips, speeds, fz, c=fx, cmap='viridis', "
             << "s=2, alpha=0.6, edgecolors='none')\n\n";
    
    pyScript << "ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_ylabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_zlabel('Vertical Load Fz [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    pyScript << "ax.set_title(f'3D Scatter: Slip vs Speed vs Fz (color: Fx) - {CAR_NAME} ({len(df)} points)', "
             << "fontsize=14, fontweight='bold', pad=20)\n\n";
    
    pyScript << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')\n\n";
    pyScript << "ax.view_init(elev=25, azim=45)\n\n";
    
    pyScript << "plt.tight_layout()\n";
    pyScript << "plt.savefig('plot_3d_slip_speed_fz_loaded_radius.png', dpi=300, bbox_inches='tight')\n";
    pyScript << "print('Plot saved as: plot_3d_slip_speed_fz_loaded_radius.png')\n";
    pyScript << "plt.show()\n";
    
    pyScript.close();
    
    cout << "✓ Python script generated: " << scriptName << "\n";
    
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
                         const vector<vector<double>>& sumFxRL, const vector<vector<int>>& cntFxRL,
                         int nSpeedBins, int nRelBins, int nRLBins, const CarData& car) {
    while (true) {
        cout << "\n╔════════════════════════════════════════════════════════════╗\n";
        cout << "║          Interactive Fx vs Slip Plotter                   ║\n";
        cout << "╠════════════════════════════════════════════════════════════╣\n";
        cout << "║  Options:                                                  ║\n";
        cout << "║  1. Plot Fx vs Slip at specific speed (OLD method)       ║\n";
        cout << "║  2. Plot Fx vs Slip at specific speed (LOADED RADIUS)    ║\n";
        cout << "║  3. Generate 3D scatter plot (Fx, OLD method)             ║\n";
        cout << "║  4. Generate 3D scatter plot (μ, OLD method)              ║\n";
        cout << "║  5. Generate 3D scatter plot (Fx, LOADED RADIUS)          ║\n";
        cout << "║  6. Generate 3D scatter plot (μ, LOADED RADIUS)           ║\n";
        cout << "║  7. View coastdown data and fitted curve                  ║\n";
        cout << "║  8. 3D: Slip vs Fx vs Fz (LOADED RADIUS)                  ║\n";
        cout << "║  9. 3D: Slip vs μ vs Fz (LOADED RADIUS)                   ║\n";
        cout << "║  10. 3D: Slip vs Fx vs ax (LOADED RADIUS)                 ║\n";
        cout << "║  11. 3D: Slip vs μ vs ax (LOADED RADIUS)                  ║\n";
        cout << "║  12. 3D: Slip vs Speed vs Fz, color: Fx (LOADED RADIUS)   ║\n";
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
            
            generatePythonPlotScript(sumFx, cntFx, nSpeedBins, nRelBins, querySpeed, car.name);
        }
        else if (menuChoice == 2) {
            if (car.slipRLSamples_slip.empty()) {
                cout << "\nError: No loaded radius slip data available. Please reprocess input files.\n";
            } else {
                cout << "\nEnter speed in km/h (valid range: " << SPEED_MIN_BIN << " - " << SPEED_MAX_BIN << " km/h): ";
                double querySpeed;
                cin >> querySpeed;
                
                if (cin.fail()) {
                    cin.clear();
                    cin.ignore(10000, '\n');
                    cout << "Invalid input.\n";
                    continue;
                }
                
                generatePythonPlotScriptRL(sumFxRL, cntFxRL, nSpeedBins, nRLBins, querySpeed, car.name);
            }
        }
        else if (menuChoice == 3) {
            generate3DScatterPlot(sumFx, cntFx, nSpeedBins, nRelBins, car.name, 
                                  car.slipRelSamples_speed, car.slipRelSamples_slip, car.slipRelSamples_Fx);
        }
        else if (menuChoice == 4) {
            if (car.slipRelSamples_Fz.empty()) {
                cout << "\nError: No Fz data available for OLD method.\n";
            } else {
                generate3DMuScatterPlot(car.name, 
                                        car.slipRelSamples_speed, car.slipRelSamples_slip, 
                                        car.slipRelSamples_Fx, car.slipRelSamples_Fz);
            }
        }
        else if (menuChoice == 5) {
            if (car.slipRLSamples_slip.empty()) {
                cout << "\nError: No loaded radius slip data available. Please reprocess input files.\n";
            } else {
                generate3DScatterPlotRL(car.name,
                                        car.slipRLSamples_speed, car.slipRLSamples_slip,
                                        car.slipRLSamples_Fx);
            }
        }
        else if (menuChoice == 6) {
            if (car.slipRLSamples_Fz.empty()) {
                cout << "\nError: No Fz data available for LOADED RADIUS method.\n";
            } else {
                generate3DMuScatterPlotRL(car.name,
                                          car.slipRLSamples_speed, car.slipRLSamples_slip,
                                          car.slipRLSamples_Fx, car.slipRLSamples_Fz);
            }
        }
        else if (menuChoice == 7) {
            generateCoastdownPlot(car);
        }
        else if (menuChoice == 8) {
            if (car.slipRLSamples_Fz.empty()) {
                cout << "\nError: No Fz data available for LOADED RADIUS method.\n";
            } else {
                generate3DSlipFxFzRL(car.name,
                                     car.slipRLSamples_slip, car.slipRLSamples_Fx,
                                     car.slipRLSamples_Fz);
            }
        }
        else if (menuChoice == 9) {
            if (car.slipRLSamples_Fz.empty()) {
                cout << "\nError: No Fz data available for LOADED RADIUS method.\n";
            } else {
                generate3DSlipMuFzRL(car.name,
                                     car.slipRLSamples_slip, car.slipRLSamples_Fx,
                                     car.slipRLSamples_Fz);
            }
        }
        else if (menuChoice == 10) {
            if (car.slipRLSamples_ax.empty()) {
                cout << "\nError: No acceleration data available. Please reprocess input files.\n";
            } else {
                generate3DSlipFxAxRL(car.name,
                                     car.slipRLSamples_slip, car.slipRLSamples_Fx,
                                     car.slipRLSamples_ax);
            }
        }
        else if (menuChoice == 11) {
            if (car.slipRLSamples_Fz.empty() || car.slipRLSamples_ax.empty()) {
                cout << "\nError: No Fz or acceleration data available. Please reprocess input files.\n";
            } else {
                generate3DSlipMuAxRL(car.name,
                                     car.slipRLSamples_slip, car.slipRLSamples_Fx,
                                     car.slipRLSamples_Fz, car.slipRLSamples_ax);
            }
        }
        else if (menuChoice == 12) {
            if (car.slipRLSamples_Fz.empty()) {
                cout << "\nError: No Fz data available for LOADED RADIUS method.\n";
            } else {
                generate3DSlipSpeedFzRL(car.name,
                                        car.slipRLSamples_slip, car.slipRLSamples_speed,
                                        car.slipRLSamples_Fz, car.slipRLSamples_Fx);
            }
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
cout << (savedCars.size() + 3) << " - Compare cars\n";
cout << (savedCars.size() + 4) << " - Fix input file time synchronization\n";
cout << (savedCars.size() + 5) << " - Telemetry Viewer\n";
cout << (savedCars.size() + 6) << " - Quit\n\n";

cout << "Select option: ";
int choice;
cin >> choice;
cin.ignore();

if (choice == savedCars.size() + 6) {
    cout << "Exiting...\n";
    return 0;
}

if (choice == savedCars.size() + 5) {
    // TELEMETRY VIEWER
    telemetryViewerMenu();
    return 0;
}

if (choice == savedCars.size() + 4) {
    // FIX INPUT FILE TIME SYNCHRONIZATION
    vector<string> inputFiles = listInputFiles();
    
    if (inputFiles.empty()) {
        cout << "No input files found in '" << INPUT_FILES_DIR << "/' folder.\n";
        cout << "Press Enter to continue...";
        cin.get();
        return 0;
    }
    
    cout << "\nSelect input file to fix:\n";
    for (size_t i = 0; i < inputFiles.size(); i++) {
        cout << (i + 1) << " - " << inputFiles[i] << "\n";
    }
    cout << "Choice: ";
    
    int fileChoice;
    cin >> fileChoice;
    cin.ignore();
    
    if (fileChoice < 1 || fileChoice > (int)inputFiles.size()) {
        cout << "Invalid choice.\n";
        return 1;
    }
    
    string selectedFile = string(INPUT_FILES_DIR) + "/" + inputFiles[fileChoice - 1];
    fixInputFileTimeSynchronization(selectedFile);
    
    cout << "\nPress Enter to continue...";
    cin.get();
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

if (choice == savedCars.size() + 3) {
    // COMPARE CARS
    if (savedCars.size() < 2) {
        cout << "Need at least 2 cars to compare.\n";
        return 0;
    }

    cout << "\nSelect first car:\n";
    for (size_t i = 0; i < savedCars.size(); i++) {
        cout << (i + 1) << " - " << savedCars[i] << "\n";
    }
    cout << "Choice: ";
    int car1Choice;
    cin >> car1Choice;
    cin.ignore();

    if (car1Choice < 1 || car1Choice > (int)savedCars.size()) {
        cout << "Invalid choice.\n";
        return 1;
    }

    cout << "\nSelect second car:\n";
    for (size_t i = 0; i < savedCars.size(); i++) {
        if ((int)i + 1 == car1Choice) continue;  // Skip already selected car
        cout << (i + 1) << " - " << savedCars[i] << "\n";
    }
    cout << "Choice: ";
    int car2Choice;
    cin >> car2Choice;
    cin.ignore();

    if (car2Choice < 1 || car2Choice > (int)savedCars.size() || car2Choice == car1Choice) {
        cout << "Invalid choice.\n";
        return 1;
    }

    CarData car1, car2;
    if (!loadCarData(savedCars[car1Choice - 1], car1)) {
        cout << "Failed to load first car.\n";
        return 1;
    }
    if (!loadCarData(savedCars[car2Choice - 1], car2)) {
        cout << "Failed to load second car.\n";
        return 1;
    }

    comparisonMenu(car1, car2);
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
        cout << "Slip relative data (OLD): " << currentCar.slipRelSamples_slip.size() << " raw samples\n";
        cout << "Slip loaded radius data (NEW): " << currentCar.slipRLSamples_slip.size() << " raw samples\n\n";

        // =========================
        // OPTION TO USE STORED DATA OR PROCESS NEW FILES
        // =========================
        
        bool hasStoredSlipData = (currentCar.slipRelSamples_slip.size() >= 50 || 
                                  currentCar.slipRLSamples_slip.size() >= 50);
        
        if (hasStoredSlipData) {
            cout << "╔════════════════════════════════════════════════════════════════════╗\n";
            cout << "║  Sufficient stored data found! What would you like to do?         ║\n";
            cout << "╠════════════════════════════════════════════════════════════════════╣\n";
            cout << "║  1 - Enter interactive plotter (use stored data)                  ║\n";
            cout << "║  2 - Process new input file(s)                                    ║\n";
            cout << "║  3 - Exit                                                         ║\n";
            cout << "╚════════════════════════════════════════════════════════════════════╝\n";
            cout << "Choice: ";
            
            int actionChoice;
            cin >> actionChoice;
            cin.ignore();
            
            if (actionChoice == 1) {
                // Build 2D grids from stored data and enter plotter
                int nSpeedBins = (int)ceil((SPEED_MAX_BIN - SPEED_MIN_BIN) / SPEED_BIN_W);
                int nRelBins = (int)ceil((SLIP_REL_MAX - SLIP_REL_MIN) / SLIP_REL_BIN_W);
                int nRLBins = (int)ceil((SLIP_RL_MAX - SLIP_RL_MIN) / SLIP_RL_BIN_W);
                
                vector<vector<double>> sumFxStored(nSpeedBins, vector<double>(nRelBins, 0.0));
                vector<vector<int>> cntFxStored(nSpeedBins, vector<int>(nRelBins, 0));
                
                vector<vector<double>> sumFxRLStored(nSpeedBins, vector<double>(nRLBins, 0.0));
                vector<vector<int>> cntFxRLStored(nSpeedBins, vector<int>(nRLBins, 0));
                
                // Build OLD method grid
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
                    
                    sumFxStored[vb][sb] += Fx;
                    cntFxStored[vb][sb] += 1;
                }
                
                // Build NEW loaded radius method grid
                for (size_t i = 0; i < currentCar.slipRLSamples_slip.size(); i++) {
                    double v = currentCar.slipRLSamples_speed[i];
                    double s = currentCar.slipRLSamples_slip[i];
                    double Fx = currentCar.slipRLSamples_Fx[i];
                    
                    if (!isfinite(v) || !isfinite(s) || !isfinite(Fx)) continue;
                    if (v < SPEED_MIN_BIN || v >= SPEED_MAX_BIN) continue;
                    if (s < SLIP_RL_MIN || s >= SLIP_RL_MAX) continue;
                    
                    int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
                    int sb = (int)floor((s - SLIP_RL_MIN) / SLIP_RL_BIN_W);
                    
                    if (vb < 0 || vb >= nSpeedBins) continue;
                    if (sb < 0 || sb >= nRLBins) continue;
                    
                    sumFxRLStored[vb][sb] += Fx;
                    cntFxRLStored[vb][sb] += 1;
                }
                
                cout << "\nBuilt 2D grids from stored samples:\n";
                cout << "  OLD method: " << currentCar.slipRelSamples_slip.size() << " samples\n";
                cout << "  NEW method: " << currentCar.slipRLSamples_slip.size() << " samples\n";
                
                interactivePlotMenu(sumFxStored, cntFxStored, sumFxRLStored, cntFxRLStored,
                                    nSpeedBins, nRelBins, nRLBins, currentCar);
                
                cout << "\nExiting...\n";
                return 0;
            }
            else if (actionChoice == 3) {
                cout << "Exiting...\n";
                return 0;
            }
            // If actionChoice == 2, continue to file selection below
        }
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
    cout << (inputFiles.size() + 1) << " - *** PROCESS ALL FILES ***\n";
    cout << "\nSelect input file (or all): ";

    int fileChoice;
    cin >> fileChoice;
    cin.ignore();

    bool processAllFiles = (fileChoice == (int)inputFiles.size() + 1);
    vector<string> filesToProcess;

    if (processAllFiles) {
        for (const auto& f : inputFiles) {
            filesToProcess.push_back(string(INPUT_FILES_DIR) + "/" + f);
        }
        cout << "\n=== PROCESSING ALL " << filesToProcess.size() << " FILES ===\n\n";
    } else {
        if (fileChoice < 1 || fileChoice > (int)inputFiles.size()) {
            cout << "Invalid choice.\n";
            return 1;
        }
        filesToProcess.push_back(string(INPUT_FILES_DIR) + "/" + inputFiles[fileChoice - 1]);
        cout << "Opening: " << filesToProcess[0] << "\n\n";
    }

    // =========================
    // PHASE 1: COLLECT ALL COASTDOWN DATA
    // =========================

    const double m = VEHICLE_MASS_KG;
    const double m_analysis = USE_ROTATIONAL_INERTIA ? (m * (1.0 + ROT_MASS_FRAC)) : m;

    // Storage for all-files mode
    vector<double> allFilesCoastV, allFilesCoastF;
    
    // Per-file temporary storage (for WOT reprocessing after coastdown fit)
    struct FileData {
        string filename;
        vector<double> t_s, ax_mps2, tps;
        vector<double> wfl_kph, wfr_kph, wrl_kph, wrr_kph;
        vector<double> gps_speed_kph;
        vector<int> gear;
        vector<double> rpm, gearChangeTime;
        vector<double> lastGearChangeTime;
        bool hasWheelSpeeds;
        bool hasGear, hasRPM, hasGearChangeTime;
        int validSamples;
        
        // Gear shift state tracking for auto mode
        GearShiftState wotShiftState;
        GearShiftState coastShiftState;
    };
    vector<FileData> allFileData;

    // First pass: read all files and collect coastdown data
    if (processAllFiles) {
        cout << "=== PHASE 1: Collecting coastdown data from all files ===\n\n";
    }

    for (size_t fileIdx = 0; fileIdx < filesToProcess.size(); fileIdx++) {
        const string& selectedFile = filesToProcess[fileIdx];
        
        if (processAllFiles) {
            cout << "Reading file " << (fileIdx + 1) << "/" << filesToProcess.size() 
                 << ": " << selectedFile << "\n";
        }

        ifstream in(selectedFile);
        if (!in.is_open()) {
            cerr << "Failed to open input CSV: " << selectedFile << "\n";
            if (!processAllFiles) return 1;
            continue;
        }

        string line;
        if (!getline(in, line)) {
            cerr << "Empty file: " << selectedFile << "\n";
            if (!processAllFiles) return 1;
            continue;
        }

        vector<string> header = parseCSVLine(stripBOM(line));

        int cTime = findColByKey(header, { "Time" });
        int cAx = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax" });
        int cFL = findColByKey(header, { "front_left_speed" });
        int cFR = findColByKey(header, { "front_right_speed" });
        int cRL = findColByKey(header, { "rear_left_speed" });
        int cRR = findColByKey(header, { "rear_right_speed" });
        int cTPS = findColByKey(header, { "tps", "throttle" });
        int cGPSSpeed = findColByKey(header, { "speed_gps", "gps_speed" });
        int cGear = findColByKey(header, { "gear", "gear_ecumaster" });
        int cRPM = findColByKey(header, { "rpm", "engine_rpm", "engine_speed" });
        int cGearChangeTimeCol = findColByKey(header, { "gear_change_time" });
        
        // Find brake columns (front and rear separately)
        int cBrakeFront = findColByKey(header, { "front_brake_pressure", "brake_front" });
        int cBrakeRear = findColByKey(header, { "rear_brake_pressure", "brake_rear" });
        
        // Find yaw/gyro columns (gyroscope is in deg/s, yaw_rate is in rad/s)
        int cGyroZ = findColByKey(header, { "gyroscope_racebox_z", "gyro_z" });
        int cYawFront = findColByKey(header, { "yaw_rate_front" });
        int cYawRear = findColByKey(header, { "yaw_rate_rear" });

        bool hasGear = (cGear >= 0);
        bool hasRPM = (cRPM >= 0);
        bool hasGearChangeTime = (cGearChangeTimeCol >= 0);
        bool hasWheelSpeeds = (cFL >= 0 && cFR >= 0 && cRL >= 0 && cRR >= 0);
        bool hasGPSSpeed = (cGPSSpeed >= 0);
        
        // Check which brake and yaw sensors are available
        bool hasBrakeFront = (cBrakeFront >= 0);
        bool hasBrakeRear = (cBrakeRear >= 0);
        bool hasGyroZ = (cGyroZ >= 0);
        bool hasYawFront = (cYawFront >= 0);
        bool hasYawRear = (cYawRear >= 0);

        if (!hasWheelSpeeds && !hasGPSSpeed) {
            cerr << "Error: No speed data in " << selectedFile << "\n";
            if (!processAllFiles) return 1;
            continue;
        }

        vector<int> requiredCols = {cTime, cAx, cTPS};
        bool missingRequired = false;
        for (int col : requiredCols) {
            if (col < 0) { missingRequired = true; break; }
        }
        if (missingRequired) {
            cerr << "Missing required columns in " << selectedFile << "\n";
            if (!processAllFiles) return 1;
            continue;
        }

        // =========================
        // Read SPARSE data from file - each channel separately
        // =========================
        
        SparseChannel sparseAx, sparseFL, sparseFR, sparseRL, sparseRR;
        SparseChannel sparseGpsSpeed, sparseTps, sparseRpm, sparseGct;
        SparseChannel sparseBrakeFront, sparseBrakeRear;
        SparseChannel sparseGyroZ, sparseYawFront, sparseYawRear;
        SparseChannelInt sparseGear;
        
        double t0_ms = 0.0;
        bool haveT0 = false;
        double tMin = 1e30, tMax = -1e30;

        while (getline(in, line)) {
            if (line.empty()) continue;
            
            vector<string> row = parseCSVLine(line);
            
            // Time column is required
            if (cTime < 0 || cTime >= (int)row.size()) continue;

            double timeVal = 0;
            if (!toDouble(row[cTime], timeVal)) continue;

            if (!haveT0) { t0_ms = timeVal; haveT0 = true; }
            double tsec = (timeVal - t0_ms) / 1000.0;
            
            tMin = min(tMin, tsec);
            tMax = max(tMax, tsec);

            // Read each channel ONLY if value exists (sparse-aware)
            double tmp;
            
            if (cAx >= 0 && cAx < (int)row.size() && toDouble(row[cAx], tmp)) {
                double ax = tmp;
                if (ACCEL_INPUT_IS_G) ax *= G_MPS2;
                sparseAx.addSample(tsec, ax);
            }
            
            if (cTPS >= 0 && cTPS < (int)row.size() && toDouble(row[cTPS], tmp)) {
                sparseTps.addSample(tsec, tmp);
            }
            
            if (hasWheelSpeeds) {
                auto toKph = [](double s) -> double {
                    return SPEED_INPUT_IS_KPH ? s : s * MPS_TO_KPH;
                };
                
                if (cFL >= 0 && cFL < (int)row.size() && toDouble(row[cFL], tmp)) {
                    sparseFL.addSample(tsec, toKph(tmp));
                }
                if (cFR >= 0 && cFR < (int)row.size() && toDouble(row[cFR], tmp)) {
                    sparseFR.addSample(tsec, toKph(tmp));
                }
                if (cRL >= 0 && cRL < (int)row.size() && toDouble(row[cRL], tmp)) {
                    sparseRL.addSample(tsec, toKph(tmp));
                }
                if (cRR >= 0 && cRR < (int)row.size() && toDouble(row[cRR], tmp)) {
                    sparseRR.addSample(tsec, toKph(tmp));
                }
            } else if (hasGPSSpeed) {
                if (cGPSSpeed >= 0 && cGPSSpeed < (int)row.size() && toDouble(row[cGPSSpeed], tmp)) {
                    sparseGpsSpeed.addSample(tsec, tmp);
                }
            }
            
            if (hasGear && cGear >= 0 && cGear < (int)row.size() && toDouble(row[cGear], tmp)) {
                sparseGear.addSample(tsec, (int)round(tmp));
            }
            
            if (hasRPM && cRPM >= 0 && cRPM < (int)row.size() && toDouble(row[cRPM], tmp)) {
                sparseRpm.addSample(tsec, tmp);
            }
            
            if (hasGearChangeTime && cGearChangeTimeCol >= 0 && cGearChangeTimeCol < (int)row.size() && toDouble(row[cGearChangeTimeCol], tmp)) {
                sparseGct.addSample(tsec, tmp);
            }
            
            // Read brake pressures (bar)
            if (hasBrakeFront && cBrakeFront >= 0 && cBrakeFront < (int)row.size() && toDouble(row[cBrakeFront], tmp)) {
                sparseBrakeFront.addSample(tsec, tmp);
            }
            if (hasBrakeRear && cBrakeRear >= 0 && cBrakeRear < (int)row.size() && toDouble(row[cBrakeRear], tmp)) {
                sparseBrakeRear.addSample(tsec, tmp);
            }
            
            // Read yaw/gyro sensors (gyro in deg/s, yaw_rate in rad/s)
            if (hasGyroZ && cGyroZ >= 0 && cGyroZ < (int)row.size() && toDouble(row[cGyroZ], tmp)) {
                sparseGyroZ.addSample(tsec, tmp);  // Already in deg/s
            }
            if (hasYawFront && cYawFront >= 0 && cYawFront < (int)row.size() && toDouble(row[cYawFront], tmp)) {
                sparseYawFront.addSample(tsec, tmp);  // In rad/s
            }
            if (hasYawRear && cYawRear >= 0 && cYawRear < (int)row.size() && toDouble(row[cYawRear], tmp)) {
                sparseYawRear.addSample(tsec, tmp);  // In rad/s
            }
        }
        in.close();

        // =========================
        // Interpolate sparse channels to uniform time grid
        // =========================
        
        if (tMax <= tMin) {
            cerr << "Invalid time range in " << selectedFile << "\n";
            if (!processAllFiles) return 1;
            continue;
        }
        
        // Determine sample rate
        double sampleRate = INTERPOLATION_SAMPLE_RATE_HZ;
        if (AUTO_DETECT_SAMPLE_RATE && !sparseAx.empty() && sparseAx.times.size() > 1) {
            // Use median delta from the channel with most samples
            vector<double> deltas;
            for (size_t i = 1; i < sparseAx.times.size(); i++) {
                double dt = sparseAx.times[i] - sparseAx.times[i-1];
                if (dt > 0) deltas.push_back(dt);
            }
            if (!deltas.empty()) {
                sort(deltas.begin(), deltas.end());
                double medianDt = deltas[deltas.size() / 2];
                sampleRate = 1.0 / medianDt;
            }
        }
        
        // Generate uniform time grid
        vector<double> uniformTime = generateUniformTimeGrid(tMin, tMax, sampleRate);
        
        if (uniformTime.empty()) {
            cerr << "Failed to generate time grid for " << selectedFile << "\n";
            if (!processAllFiles) return 1;
            continue;
        }
        
        // Interpolate each channel to uniform grid
        FileData fd;
        fd.filename = selectedFile;
        fd.hasWheelSpeeds = hasWheelSpeeds;
        fd.hasGear = hasGear;
        fd.hasRPM = hasRPM;
        fd.hasGearChangeTime = hasGearChangeTime;
        
        fd.t_s = uniformTime;
        fd.ax_mps2 = interpolateSparseChannel(sparseAx, uniformTime, 0.0);
        fd.tps = interpolateSparseChannel(sparseTps, uniformTime, 0.0);
        
        if (hasWheelSpeeds) {
            fd.wfl_kph = interpolateSparseChannel(sparseFL, uniformTime, 0.0);
            fd.wfr_kph = interpolateSparseChannel(sparseFR, uniformTime, 0.0);
            fd.wrl_kph = interpolateSparseChannel(sparseRL, uniformTime, 0.0);
            fd.wrr_kph = interpolateSparseChannel(sparseRR, uniformTime, 0.0);
            fd.gps_speed_kph = vector<double>(uniformTime.size(), 0.0);
        } else {
            fd.wfl_kph = vector<double>(uniformTime.size(), 0.0);
            fd.wfr_kph = vector<double>(uniformTime.size(), 0.0);
            fd.wrl_kph = vector<double>(uniformTime.size(), 0.0);
            fd.wrr_kph = vector<double>(uniformTime.size(), 0.0);
            fd.gps_speed_kph = interpolateSparseChannel(sparseGpsSpeed, uniformTime, 0.0);
        }
        
        fd.gear = interpolateSparseChannelInt(sparseGear, uniformTime, 0);
        fd.rpm = interpolateSparseChannel(sparseRpm, uniformTime, 0.0);
        
        // Interpolate brake signals (bar)
        vector<double> brake_front = interpolateSparseChannel(sparseBrakeFront, uniformTime, 0.0);
        vector<double> brake_rear = interpolateSparseChannel(sparseBrakeRear, uniformTime, 0.0);
        
        // Interpolate yaw/gyro signals
        vector<double> gyro_z_deg = interpolateSparseChannel(sparseGyroZ, uniformTime, 0.0);  // deg/s
        vector<double> yaw_front_rad = interpolateSparseChannel(sparseYawFront, uniformTime, 0.0);  // rad/s
        vector<double> yaw_rear_rad = interpolateSparseChannel(sparseYawRear, uniformTime, 0.0);  // rad/s
        
        // gearChangeTime: sparse event data - use 0.0 for samples without a value
        // (value only appears at timestamps when a gear change just completed)
        fd.gearChangeTime = vector<double>(uniformTime.size(), 0.0);
        for (size_t si = 0; si < sparseGct.times.size(); si++) {
            // Find closest uniform time index for this sparse event
            double eventTime = sparseGct.times[si];
            double eventValue = sparseGct.values[si];
            
            // Binary search for closest index
            auto it = lower_bound(uniformTime.begin(), uniformTime.end(), eventTime);
            size_t idx = (it == uniformTime.end()) ? uniformTime.size() - 1 : distance(uniformTime.begin(), it);
            
            // Check if previous index is closer
            if (idx > 0 && (eventTime - uniformTime[idx - 1]) < (uniformTime[idx] - eventTime)) {
                idx--;
            }
            
            fd.gearChangeTime[idx] = eventValue;
        }
        
        // lastGearChangeTime: track when gear column last changed (for manual mode)
        fd.lastGearChangeTime = vector<double>(uniformTime.size(), -999.0);
        if (hasGear && fd.gear.size() > 1) {
            int lastGear = fd.gear[0];
            double lastChangeTime = -999.0;
            for (size_t i = 0; i < fd.gear.size(); i++) {
                if (fd.gear[i] != lastGear) {
                    lastChangeTime = fd.t_s[i];
                    lastGear = fd.gear[i];
                }
                fd.lastGearChangeTime[i] = lastChangeTime;
            }
        }

        // =========================
        // COLLECT COASTDOWN DATA FROM THIS FILE (z retrospektywnym filtrowaniem)
        // =========================

        // Initialize retrospective filter for coastdown (with fail-safe)
        RetrospectiveGearFilter coastGearFilter(
            GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC,
            COAST_PRE_SHIFT_MARGIN,
            COAST_POST_SHIFT_MARGIN,
            COASTDOWN_GEAR_CHANGE_REJECT_TIME  // Manual mode fallback time
        );

        struct PotentialCoastSample {
            double speed;
            double force;
        };
        vector<PotentialCoastSample> potentialCoastSamples;

        for (size_t i = 0; i < fd.t_s.size(); i++) {
            // Coastdown detection: low throttle, decelerating
            if (fd.tps[i] > TPS_COAST_MAX) continue;
            
            double ax = fd.ax_mps2[i];
            if (ax > COAST_MIN_DECEL || ax < COAST_MAX_DECEL) continue;
            
            // Calculate vehicle speed
            double v_kph;
            if (fd.hasWheelSpeeds) {
                v_kph = 0.5 * (fd.wfl_kph[i] + fd.wfr_kph[i]);  // front axle (non-driven)
            } else {
                v_kph = fd.gps_speed_kph[i];
            }
            
            if (v_kph < COAST_MIN_SPEED) continue;
            
            // Check brake and yaw validity with all available sensors
            double brakeFrontVal = (i < brake_front.size()) ? brake_front[i] : 0.0;
            double brakeRearVal = (i < brake_rear.size()) ? brake_rear[i] : 0.0;
            double gyroZVal = (i < gyro_z_deg.size()) ? gyro_z_deg[i] : 0.0;
            double yawFrontVal = (i < yaw_front_rad.size()) ? yaw_front_rad[i] : 0.0;
            double yawRearVal = (i < yaw_rear_rad.size()) ? yaw_rear_rad[i] : 0.0;
            
            if (!isValidCoastdownSample(brakeFrontVal, brakeRearVal, gyroZVal, 
                                        yawFrontVal, yawRearVal,
                                        hasBrakeFront, hasBrakeRear,
                                        hasGyroZ, hasYawFront, hasYawRear)) {
                continue;  // Reject: braking or turning
            }
            
            // F_coast = m_analysis * |a| (force resisting motion)
            // Uses same mass as WOT for consistency
            double F_coast = m_analysis * fabs(ax);
            
            // Apply gear change filtering
            if (GEAR_CHANGE_FILTER_MODE_COAST == 2 && fd.hasGearChangeTime) {
                // AUTO MODE with FAIL-SAFE: Use retrospective filter
                size_t potentialIdx = potentialCoastSamples.size();
                
                PotentialCoastSample pcs;
                pcs.speed = v_kph;
                pcs.force = F_coast;
                potentialCoastSamples.push_back(pcs);
                
                // Get current gear (or -1 if not available)
                int currentGear = (fd.hasGear && i < fd.gear.size()) ? fd.gear[i] : -1;
                
                // Add to filter and get released indices (now with gear value for fail-safe)
                vector<size_t> released = coastGearFilter.addSampleAndGetReleased(
                    potentialIdx,
                    fd.t_s[i],
                    fd.gearChangeTime[i],
                    currentGear
                );
                
                // Process released samples
                for (size_t releasedIdx : released) {
                    const auto& releasedSample = potentialCoastSamples[releasedIdx];
                    allFilesCoastV.push_back(releasedSample.speed);
                    allFilesCoastF.push_back(releasedSample.force);
                }
            } else {
                // MANUAL MODE or no gear filtering
                bool rejectGear = shouldRejectForGearChange(
                    GEAR_CHANGE_FILTER_MODE_COAST,
                    fd.t_s[i],
                    fd.gearChangeTime[i],
                    fd.lastGearChangeTime[i],
                    COASTDOWN_GEAR_CHANGE_REJECT_TIME,  // manualRejectTime
                    fd.hasGearChangeTime,
                    fd.hasGear
                );
                
                if (!rejectGear) {
                    allFilesCoastV.push_back(v_kph);
                    allFilesCoastF.push_back(F_coast);
                }
            }
        }
        
        // Flush remaining buffered coastdown samples (at end of file)
        if (GEAR_CHANGE_FILTER_MODE_COAST == 2 && fd.hasGearChangeTime) {
            vector<size_t> remaining = coastGearFilter.flushRemaining();
            for (size_t idx : remaining) {
                const auto& sample = potentialCoastSamples[idx];
                allFilesCoastV.push_back(sample.speed);
                allFilesCoastF.push_back(sample.force);
            }
        }
        
        allFileData.push_back(fd);  // Save file data for WOT processing
    }  // ✅ ZAMKNIJ PĘTLĘ for (size_t fileIdx...)
    
    // =========================
    // PHASE 2: FIT COASTDOWN (or use predefined values)
    // =========================

    double A, B, C;

    // Check if using predefined road load (for debugging)
    if (USE_PREDEFINED_ROAD_LOAD) {
        A = PREDEFINED_ROAD_LOAD_A;
        B = PREDEFINED_ROAD_LOAD_B;
        
        if (USE_KNOWN_DRAG) {
            C = 0.0;  // C is calculated from drag formula
            cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
            cout << "║  USING PREDEFINED ROAD LOAD (DEBUG MODE)                          ║\n";
            cout << "╠════════════════════════════════════════════════════════════════════╣\n";
            cout << "║  Rolling resistance: F_roll = " << A << " + " << B << "*v             ║\n";
            cout << "║  Drag: calculated from CdA = " << AERO_CDA << "                       ║\n";
            cout << "╚════════════════════════════════════════════════════════════════════╝\n";
        } else {
            C = PREDEFINED_ROAD_LOAD_C;
            cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
            cout << "║  USING PREDEFINED ROAD LOAD (DEBUG MODE)                          ║\n";
            cout << "╠════════════════════════════════════════════════════════════════════╣\n";
            cout << "║  F_road = " << A << " + " << B << "*v + " << C << "*v²            ║\n";
            cout << "╚══════════════════════════════════════════════════════════════════════════════╝\n";
        }
        
        // Still collect coastdown data for potential future use, but don't fit
        cout << "Coastdown data collected but NOT used for fitting: " 
             << allFilesCoastV.size() << " points\n";
        
        // Optionally update car data with predefined values
        currentCar.roadLoad.A = A;
        currentCar.roadLoad.B = B;
        currentCar.roadLoad.C = C;
        currentCar.roadLoad.numPoints = 0;  // Mark as predefined
        currentCar.roadLoad.timestamp = getCurrentTimestamp() + " (PREDEFINED)";
        
    } else {
        // Original coastdown fitting logic
        A = currentCar.roadLoad.A;
        B = currentCar.roadLoad.B;
        C = currentCar.roadLoad.C;

        if (processAllFiles) {
            cout << "\n=== PHASE 2: Fitting combined coastdown from all files ===\n";
            cout << "Total coastdown points collected: " << allFilesCoastV.size() << "\n";
        }

        // Combine with existing stored data if available
        vector<double> combinedCoastV = currentCar.coastdownSpeeds;
        vector<double> combinedCoastF = currentCar.coastdownForces;
        combinedCoastV.insert(combinedCoastV.end(), allFilesCoastV.begin(), allFilesCoastV.end());
        combinedCoastF.insert(combinedCoastF.end(), allFilesCoastF.begin(), allFilesCoastF.end());

        RoadLoadCoeff newCoeff, combinedCoeff;
        bool hasNewCoastdown = (allFilesCoastV.size() >= 12);

        if (hasNewCoastdown) {
            bool newFitOK;
            if (USE_KNOWN_DRAG) {
                newFitOK = fitRoadLoadAB(allFilesCoastV, allFilesCoastF, newCoeff.A, newCoeff.B);
                newCoeff.C = 0.0;
            } else {
                newFitOK = fitRoadLoadABC(allFilesCoastV, allFilesCoastF, newCoeff.A, newCoeff.B, newCoeff.C);
            }
            newCoeff.numPoints = allFilesCoastV.size();
            newCoeff.timestamp = getCurrentTimestamp();

            if (newFitOK) {
                cout << "New fit from " << (processAllFiles ? "all files" : "file") << ": F = " 
                     << newCoeff.A << " + " << newCoeff.B << "*v + " << newCoeff.C << "*v^2\n";
            }

            if (!isNewCar && currentCar.roadLoad.numPoints > 0 && !currentCar.coastdownSpeeds.empty()) {
                bool combinedFitOK;
                if (USE_KNOWN_DRAG) {
                    combinedFitOK = fitRoadLoadAB(combinedCoastV, combinedCoastF, combinedCoeff.A, combinedCoeff.B);
                    combinedCoeff.C = 0.0;
                } else {
                    combinedFitOK = fitRoadLoadABC(combinedCoastV, combinedCoastF, 
                                                  combinedCoeff.A, combinedCoeff.B, combinedCoeff.C);
                }
                combinedCoeff.numPoints = combinedCoastV.size();
                combinedCoeff.timestamp = getCurrentTimestamp();

                if (combinedFitOK) {
                    cout << "Combined fit (" << combinedCoastV.size() << " points): F = "
                         << combinedCoeff.A << " + " << combinedCoeff.B << "*v + "
                         << combinedCoeff.C << "*v^2\n";
                }

                writeCoastdownComparison(currentCar.roadLoad, newCoeff, combinedCoeff);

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
                    currentCar.coastdownSpeeds = allFilesCoastV;
                    currentCar.coastdownForces = allFilesCoastF;
                } else if (fitChoice == 3 && combinedFitOK) {
                    A = combinedCoeff.A; B = combinedCoeff.B; C = combinedCoeff.C;
                    currentCar.roadLoad = combinedCoeff;
                    currentCar.coastdownSpeeds = combinedCoastV;
                    currentCar.coastdownForces = combinedCoastF;
                }
            } else {
                if (newFitOK) {
                    A = newCoeff.A; B = newCoeff.B; C = newCoeff.C;
                    currentCar.roadLoad = newCoeff;
                    currentCar.coastdownSpeeds = allFilesCoastV;
                    currentCar.coastdownForces = allFilesCoastF;
                }
            }
        } else {
            if (isNewCar || currentCar.roadLoad.numPoints == 0) {
                cout << "WARNING: Not enough coastdown data. Using A=B=C=0.\n";
                A = B = C = 0;
            } else {
                cout << "Using stored road load coefficients.\n";
            }
        }

        cout << "\nFinal road load: F = " << A << " + " << B << "*v + " << C << "*v^2\n";
        
        if (USE_ROTATIONAL_INERTIA) {
            cout << "Using equivalent mass m_eq = " << (VEHICLE_MASS_KG * (1.0 + ROT_MASS_FRAC)) 
                 << " kg (includes " << (ROT_MASS_FRAC * 100) << "% rotational inertia)\n";
        } else {
            cout << "Using vehicle mass m = " << VEHICLE_MASS_KG << " kg (rotational inertia ignored)\n";
        }
        cout << "\n";
        }
        // =========================
        // PHASE 3: PROCESS WOT DATA (using combined coastdown fit)
        // =========================

        if (processAllFiles) {
            cout << "=== PHASE 3: Processing WOT data from all files ===\n\n";
        }

        // m and m_analysis already defined in coastdown section above

        int nSpeedBins = (int)ceil((SPEED_MAX_BIN - SPEED_MIN_BIN) / SPEED_BIN_W);
        int nRelBins = (int)ceil((SLIP_REL_MAX - SLIP_REL_MIN) / SLIP_REL_BIN_W);
        int nRLBins = (int)ceil((SLIP_RL_MAX - SLIP_RL_MIN) / SLIP_RL_BIN_W);

        vector<vector<double>> sumFxCombined(nSpeedBins, vector<double>(nRelBins, 0.0));
        vector<vector<int>> cntFxCombined(nSpeedBins, vector<int>(nRelBins, 0));
        
        vector<vector<double>> sumFxRLCombined(nSpeedBins, vector<double>(nRLBins, 0.0));
        vector<vector<int>> cntFxRLCombined(nSpeedBins, vector<int>(nRLBins, 0));

        // Open output files
        ofstream outSamples(OUT_SAMPLES_FILE);
        ofstream outSlipRelBins(OUT_FX_VS_SLIP_REL_FILE);
        ofstream outSlipRLBins(OUT_FX_VS_SLIP_RL_FILE);
        ofstream outOptSlipSpeed(OUT_OPT_SLIP_VS_SPEED_FILE);
        ofstream outOptSlipRLSpeed(OUT_OPT_SLIP_RL_VS_SPEED_FILE);

        outSamples << "file,t_s,tps,ax_g,v_front_kph,v_rear_kph,slip_relative,slip_loaded_radius,"
                   << "Fz_front_N,Fz_rear_N,R_eff_front_m,R_eff_rear_m,F_road_N,Fx_est_N\n";

        int totalWotAccepted = 0;

        for (size_t fileIdx = 0; fileIdx < allFileData.size(); fileIdx++) {
            FileData& fd = allFileData[fileIdx];
            
            if (processAllFiles) {
                cout << "Processing WOT from: " << fd.filename << "\n";
            }

            // OLD method: velocity-based slip
            vector<double> fileWotSlipRel, fileWotFx, fileWotSpeed, fileWotFz, fileWotAx;
            
            // NEW method: loaded radius slip (separate arrays to prevent alignment issues)
            vector<double> fileWotSlipRL, fileWotFxRL, fileWotSpeedRL, fileWotFzRL, fileWotAxRL;

            // Initialize retrospective filter for WOT (with fail-safe)
            RetrospectiveGearFilter wotGearFilter(
                GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC,
                WOT_PRE_SHIFT_MARGIN,
                WOT_POST_SHIFT_MARGIN,
                WOT_GEAR_CHANGE_REJECT_TIME  // Manual mode fallback time
            );
            
            
            // Store potential WOT samples with their indices
            vector<size_t> potentialWotIndices;
            struct PotentialSample {
                double slipRel, slipRL, fx, speed, fz, ax;
                bool hasSlipRel, hasSlipRL;
            };
            vector<PotentialSample> potentialSamples;

            for (size_t i = 0; i < fd.t_s.size(); i++) {
                double ax = fd.ax_mps2[i];
                double v = 0, vF = 0, vR = 0;
                double slipRel = NAN, slipRL = NAN;

                // Calculate speeds from wheel speed inputs
                if (fd.hasWheelSpeeds) {
                    // Use original wheel speeds directly (km/h)
                    vF = 0.5 * (fd.wfl_kph[i] + fd.wfr_kph[i]);  // front axle mean
                    vR = 0.5 * (fd.wrl_kph[i] + fd.wrr_kph[i]);  // rear axle mean
                    
                    // Vehicle speed for aero = front wheels (non-driven)
                    v = vF;
                    
                    // OLD METHOD: Slip ratio = (v_rear / v_front) - 1
                    if (vF > EPS_SPEED_KPH) {
                        slipRel = (vR / vF) - 1.0;
                    }
                    
                } else {
                    v = fd.gps_speed_kph[i];
                    vF = v;
                    vR = v;
                    // No slip calculation possible without wheel speeds
                }

                // Calculate load transfer with downforce (used for both slip methods and Fx calculation)
                double F_downforce = calcDownforceTotal(v);
                double F_down_front = F_downforce * (1.0 - AERO_DIST);
                double F_down_rear = F_downforce * AERO_DIST;

                double fzF = m * G_MPS2 * (CG_TO_REAR_M / WHEELBASE_M) 
                           - m * ax * (CG_HEIGHT_M / WHEELBASE_M) + F_down_front;
                double fzR = m * G_MPS2 * (CG_TO_FRONT_M / WHEELBASE_M) 
                           + m * ax * (CG_HEIGHT_M / WHEELBASE_M) + F_down_rear;
                fzF = max(0.0, fzF);
                fzR = max(0.0, fzR);

                // Calculate effective (loaded) radii
                double rf = calcEffectiveRadius(fzF * 0.5);
                double rr = calcEffectiveRadius(fzR * 0.5);

                // NEW METHOD: Loaded radius slip ratio (only if we have wheel speeds)
                if (fd.hasWheelSpeeds) {
                    // Extract rotational velocities (omega = v / R_nominal)
                    double omega_front = (vF * KPH_TO_MPS) / R_NOMINAL_M;  // rad/s
                    double omega_rear = (vR * KPH_TO_MPS) / R_NOMINAL_M;   // rad/s
                    
                    // Calculate loaded radius slip ratio
                    if (omega_front > (EPS_SPEED_KPH * KPH_TO_MPS / R_NOMINAL_M)) {
                        slipRL = (omega_rear * rr) / (omega_front * rf) - 1.0;
                    }
                }

                // Calculate road load and longitudinal force
                double Froad;
                if (USE_KNOWN_DRAG) {
                    Froad = A + B * vF + calcDragForce(vF);
                } else {
                    Froad = A + B * vF + C * vF * vF;
                }
                double Fx = m_analysis * ax + Froad;

                // Write sample to output
                string shortFilename = fd.filename.substr(fd.filename.find_last_of("/\\") + 1);
                outSamples << shortFilename << "," << fd.t_s[i] << "," << fd.tps[i] << ","
                   << (ax / G_MPS2) << "," << vF << "," << vR << ","
                   << slipRel << "," << slipRL << ","
                   << fzF << "," << fzR << "," << rf << "," << rr << ","
                   << Froad << "," << Fx << "\n";

                // Check if sample meets basic WOT criteria
                bool meetsWotCriteria = (fd.tps[i] >= TPS_WOT_MIN) && 
                                (vF >= MIN_SPEED_FOR_FX) && 
                                (ax >= WOT_MIN_ACCEL_MPS2) && 
                                isfinite(Fx);

                if (meetsWotCriteria) {
                    // Apply gear change filtering
                    if (GEAR_CHANGE_FILTER_MODE_WOT == 2 && (fd.hasGearChangeTime || fd.hasGear)) {
                        // AUTO MODE with FAIL-SAFE: Use retrospective filter
                        size_t potentialIdx = potentialSamples.size();
                        
                        // Store sample temporarily
                        PotentialSample ps;
                        ps.slipRel = slipRel;
                        ps.slipRL = slipRL;
                        ps.fx = Fx;
                        ps.speed = vF;
                        ps.fz = fzR;
                        ps.ax = ax;
                        ps.hasSlipRel = isfinite(slipRel);
                        ps.hasSlipRL = isfinite(slipRL);
                        potentialSamples.push_back(ps);
                        
                        // Get current gear (or -1 if not available)
                        int currentGear = (fd.hasGear && i < fd.gear.size()) ? fd.gear[i] : -1;
                        
                        // Add to filter and get released indices (now with gear value for fail-safe)
                        vector<size_t> released = wotGearFilter.addSampleAndGetReleased(
                            potentialIdx,
                            fd.t_s[i],
                            fd.gearChangeTime[i],
                            currentGear
                        );
                        
                        // Process released samples
                        for (size_t releasedIdx : released) {
                            const auto& releasedSample = potentialSamples[releasedIdx];
                            
                            // OLD method
                            if (releasedSample.hasSlipRel) {
                                fileWotSlipRel.push_back(releasedSample.slipRel);
                                fileWotFx.push_back(releasedSample.fx);
                                fileWotSpeed.push_back(releasedSample.speed);
                                fileWotFz.push_back(releasedSample.fz);
                                fileWotAx.push_back(releasedSample.ax);
                                totalWotAccepted++;
                                
                                // Add to 2D grid - OLD method
                                double v = releasedSample.speed;
                                double s = releasedSample.slipRel;
                                if (v >= SPEED_MIN_BIN && v < SPEED_MAX_BIN &&
                                    s >= SLIP_REL_MIN && s < SLIP_REL_MAX) {
                                    int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
                                    int sb = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
                                    if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRelBins) {
                                        sumFxCombined[vb][sb] += releasedSample.fx;
                                        cntFxCombined[vb][sb] += 1;
                                    }
                                }
                            }
                            
                            // NEW loaded radius method - store complete sample data
                            if (releasedSample.hasSlipRL) {
                                fileWotSlipRL.push_back(releasedSample.slipRL);
                                fileWotFxRL.push_back(releasedSample.fx);
                                fileWotSpeedRL.push_back(releasedSample.speed);
                                fileWotFzRL.push_back(releasedSample.fz);
                                fileWotAxRL.push_back(releasedSample.ax);
                                
                                // Add to 2D grid - NEW method
                                double v = releasedSample.speed;
                                double s = releasedSample.slipRL;
                                if (v >= SPEED_MIN_BIN && v < SPEED_MAX_BIN &&
                                    s >= SLIP_RL_MIN && s < SLIP_RL_MAX) {
                                    int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
                                    int sb = (int)floor((s - SLIP_RL_MIN) / SLIP_RL_BIN_W);
                                    if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRLBins) {
                                        sumFxRLCombined[vb][sb] += releasedSample.fx;
                                        cntFxRLCombined[vb][sb] += 1;
                                    }
                                }
                            }
                        }
                        
                    } else {
                        // MANUAL MODE or no gear filtering
                        bool rejectGear = shouldRejectForGearChange(
                            GEAR_CHANGE_FILTER_MODE_WOT,
                            fd.t_s[i],
                            fd.gearChangeTime[i],
                            fd.lastGearChangeTime[i],
                            WOT_GEAR_CHANGE_REJECT_TIME,
                            fd.hasGearChangeTime,
                            fd.hasGear
                        );
                        
                        if (!rejectGear) {
                            // OLD method
                            if (isfinite(slipRel)) {
                                fileWotSlipRel.push_back(slipRel);
                                fileWotFx.push_back(Fx);
                                fileWotSpeed.push_back(vF);
                                fileWotFz.push_back(fzR);
                                fileWotAx.push_back(ax);
                                totalWotAccepted++;

                                // Add to combined 2D grid - OLD method
                                if (vF >= SPEED_MIN_BIN && vF < SPEED_MAX_BIN &&
                                    slipRel >= SLIP_REL_MIN && slipRel < SLIP_REL_MAX) {
                                    int vb = (int)floor((vF - SPEED_MIN_BIN) / SPEED_BIN_W);
                                    int sb = (int)floor((slipRel - SLIP_REL_MIN) / SLIP_REL_BIN_W);
                                    if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRelBins) {
                                        sumFxCombined[vb][sb] += Fx;
                                        cntFxCombined[vb][sb] += 1;
                                    }
                                }
                            }

                            // NEW loaded radius method - store complete sample data
                            if (isfinite(slipRL)) {
                                fileWotSlipRL.push_back(slipRL);
                                fileWotFxRL.push_back(Fx);
                                fileWotSpeedRL.push_back(vF);
                                fileWotFzRL.push_back(fzR);
                                fileWotAxRL.push_back(ax);
                                
                                // Add to combined 2D grid - NEW method
                                if (vF >= SPEED_MIN_BIN && vF < SPEED_MAX_BIN &&
                                    slipRL >= SLIP_RL_MIN && slipRL < SLIP_RL_MAX) {
                                    int vb = (int)floor((vF - SPEED_MIN_BIN) / SPEED_BIN_W);
                                    int sb = (int)floor((slipRL - SLIP_RL_MIN) / SLIP_RL_BIN_W);
                                    if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRLBins) {
                                        sumFxRLCombined[vb][sb] += Fx;
                                        cntFxRLCombined[vb][sb] += 1;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            
            // Flush remaining buffered samples (at end of file)
            if (GEAR_CHANGE_FILTER_MODE_WOT == 2 && fd.hasGearChangeTime) {
                vector<size_t> remaining = wotGearFilter.flushRemaining();
                for (size_t idx : remaining) {
                    const auto& sample = potentialSamples[idx];
                    
                    // OLD method
                    if (sample.hasSlipRel) {
                        fileWotSlipRel.push_back(sample.slipRel);
                        fileWotFx.push_back(sample.fx);
                        fileWotSpeed.push_back(sample.speed);
                        fileWotFz.push_back(sample.fz);
                        fileWotAx.push_back(sample.ax);
                        totalWotAccepted++;
                        
                        // Add to 2D grid - OLD method
                        double v = sample.speed;
                        double s = sample.slipRel;
                        if (v >= SPEED_MIN_BIN && v < SPEED_MAX_BIN &&
                            s >= SLIP_REL_MIN && s < SLIP_REL_MAX) {
                            int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
                            int sb = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
                            if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRelBins) {
                                sumFxCombined[vb][sb] += sample.fx;
                                cntFxCombined[vb][sb] += 1;
                            }
                        }
                    }
                    
                    // NEW loaded radius method - store complete sample data
                    if (sample.hasSlipRL) {
                        fileWotSlipRL.push_back(sample.slipRL);
                        fileWotFxRL.push_back(sample.fx);
                        fileWotSpeedRL.push_back(sample.speed);
                        fileWotFzRL.push_back(sample.fz);
                        fileWotAxRL.push_back(sample.ax);
                        
                        // Add to 2D grid - NEW method
                        double v = sample.speed;
                        double s = sample.slipRL;
                        if (v >= SPEED_MIN_BIN && v < SPEED_MAX_BIN &&
                            s >= SLIP_RL_MIN && s < SLIP_RL_MAX) {
                            int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
                            int sb = (int)floor((s - SLIP_RL_MIN) / SLIP_RL_BIN_W);
                            if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRLBins) {
                                sumFxRLCombined[vb][sb] += sample.fx;
                                cntFxRLCombined[vb][sb] += 1;
                            }
                        }
                    }
                }
            }

    // Merge into car data - OLD method
    mergeSlipData(currentCar, fileWotSlipRel, fileWotFx, fileWotSpeed, fileWotFz);
    
    // Merge into car data - NEW loaded radius method
    // Each method now has its own properly aligned arrays, no alignment needed
    mergeSlipRLData(currentCar, fileWotSlipRL, fileWotFxRL, fileWotSpeedRL, fileWotFzRL, fileWotAxRL);

    if (processAllFiles) {
        cout << "  -> " << fileWotSlipRel.size() << " WOT samples (OLD method)\n";
        cout << "  -> " << fileWotSlipRL.size() << " WOT samples (NEW loaded radius method)\n";
        
        // Sanity check: NEW method arrays should all have same size
        if (fileWotSlipRL.size() != fileWotFxRL.size() || 
            fileWotSlipRL.size() != fileWotSpeedRL.size() || 
            fileWotSlipRL.size() != fileWotFzRL.size() || 
            fileWotSlipRL.size() != fileWotAxRL.size()) {
            cerr << "ERROR: NEW method array size mismatch in " << fd.filename << "\n";
            cerr << "  slipRL: " << fileWotSlipRL.size() 
                 << ", FxRL: " << fileWotFxRL.size()
                 << ", speedRL: " << fileWotSpeedRL.size()
                 << ", FzRL: " << fileWotFzRL.size()
                 << ", axRL: " << fileWotAxRL.size() << "\n";
        }
    }
    }
    
    // =========================
    // REBUILD 2D GRIDS FROM COMPLETE DATASET
    // =========================
    // 
    // CRITICAL FIX: The 2D grids (sumFxCombined, cntFxCombined, etc.) were only
    // filled during the current file processing loop, so they only contain NEW data.
    // But currentCar.* vectors contain ALL accumulated samples (old + new).
    // 
    // This causes inconsistency:
    //   - Slip bins are computed from ALL samples (currentCar.*)
    //   - Optimal slip maps are computed from NEW-only samples (2D grids)
    // 
    // Fix: Rebuild grids from currentCar.* after merging to ensure consistency.
    
    cout << "\n=== Rebuilding 2D grids from complete dataset ===\n";
    cout << "This ensures slip bins and optimal slip maps use the same data.\n";
    
    // Clear existing grids (they only contain current-run data)
    for (int vb = 0; vb < nSpeedBins; vb++) {
        for (int sb = 0; sb < nRelBins; sb++) {
            sumFxCombined[vb][sb] = 0.0;
            cntFxCombined[vb][sb] = 0;
        }
        for (int sb = 0; sb < nRLBins; sb++) {
            sumFxRLCombined[vb][sb] = 0.0;
            cntFxRLCombined[vb][sb] = 0;
        }
    }
    
    // Rebuild OLD method grid from ALL stored samples
    int oldMethodSamples = 0;
    for (size_t i = 0; i < currentCar.slipRelSamples_slip.size(); i++) {
        double v = currentCar.slipRelSamples_speed[i];
        double s = currentCar.slipRelSamples_slip[i];
        double Fx = currentCar.slipRelSamples_Fx[i];
        
        if (!isfinite(v) || !isfinite(s) || !isfinite(Fx)) continue;
        if (v < SPEED_MIN_BIN || v >= SPEED_MAX_BIN) continue;
        if (s < SLIP_REL_MIN || s >= SLIP_REL_MAX) continue;
        
        int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
        int sb = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
        
        if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRelBins) {
            sumFxCombined[vb][sb] += Fx;
            cntFxCombined[vb][sb] += 1;
            oldMethodSamples++;
        }
    }
    
    // Rebuild NEW loaded radius method grid from ALL stored samples
    int newMethodSamples = 0;
    for (size_t i = 0; i < currentCar.slipRLSamples_slip.size(); i++) {
        double v = currentCar.slipRLSamples_speed[i];
        double s = currentCar.slipRLSamples_slip[i];
        double Fx = currentCar.slipRLSamples_Fx[i];
        
        if (!isfinite(v) || !isfinite(s) || !isfinite(Fx)) continue;
        if (v < SPEED_MIN_BIN || v >= SPEED_MAX_BIN) continue;
        if (s < SLIP_RL_MIN || s >= SLIP_RL_MAX) continue;
        
        int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
        int sb = (int)floor((s - SLIP_RL_MIN) / SLIP_RL_BIN_W);
        
        if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRLBins) {
            sumFxRLCombined[vb][sb] += Fx;
            cntFxRLCombined[vb][sb] += 1;
            newMethodSamples++;
        }
    }
    
    cout << "✓ Grid rebuild complete:\n";
    cout << "  OLD method: " << oldMethodSamples << " samples in 2D grid\n";
    cout << "  NEW method: " << newMethodSamples << " samples in 2D grid\n";
    cout << "  Both slip bins and optimal slip maps now use the same complete dataset.\n\n";
    
    // =========================
    // WRITE OUTPUT FILES
    // =========================

    // Slip relative bins (OLD method - combined)
    vector<BinStats> slipRelStatsCombined = computeBinnedStats(
        currentCar.slipRelSamples_slip, currentCar.slipRelSamples_Fx,
        SLIP_REL_MIN, SLIP_REL_MAX, SLIP_REL_BIN_W);

    outSlipRelBins << "slip_rel_bin_center,mean_Fx_N,std_Fx_N,count\n";
    for (const auto& stat : slipRelStatsCombined) {
        if (stat.count == 0) {
            outSlipRelBins << stat.center << ",,,0\n";
        } else {
            outSlipRelBins << stat.center << "," << stat.mean << "," << stat.stdDev << "," << stat.count << "\n";
        }
    }

    // Slip loaded radius bins (NEW method - combined)
    vector<BinStats> slipRLStatsCombined = computeBinnedStats(
        currentCar.slipRLSamples_slip, currentCar.slipRLSamples_Fx,
        SLIP_RL_MIN, SLIP_RL_MAX, SLIP_RL_BIN_W);

    outSlipRLBins << "slip_rl_bin_center,mean_Fx_N,std_Fx_N,count\n";
    for (const auto& stat : slipRLStatsCombined) {
        if (stat.count == 0) {
            outSlipRLBins << stat.center << ",,,0\n";
        } else {
            outSlipRLBins << stat.center << "," << stat.mean << "," << stat.stdDev << "," << stat.count << "\n";
        }
    }

    // Optimal slip vs speed (OLD method)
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
    
    // Optimal slip vs speed (NEW loaded radius method)
    outOptSlipRLSpeed << "speed_bin_center_kph,optimal_slip_rl,mean_Fx_at_opt_N,count_at_opt\n";
    for (int vb = 0; vb < nSpeedBins; vb++) {
        double vCenter = SPEED_MIN_BIN + (vb + 0.5) * SPEED_BIN_W;
        double bestMean = -1e100;
        double bestSlip = NAN;
        int bestCount = 0;

        for (int sb = 0; sb < nRLBins; sb++) {
            if (cntFxRLCombined[vb][sb] == 0) continue;
            double mean = sumFxRLCombined[vb][sb] / cntFxRLCombined[vb][sb];
            if (mean > bestMean) {
                bestMean = mean;
                bestSlip = SLIP_RL_MIN + (sb + 0.5) * SLIP_RL_BIN_W;
                bestCount = cntFxRLCombined[vb][sb];
            }
        }

        if (!isfinite(bestSlip)) {
            outOptSlipRLSpeed << vCenter << ",,,0\n";
        } else {
            outOptSlipRLSpeed << vCenter << "," << bestSlip << "," << bestMean << "," << bestCount << "\n";
        }
    }

    outSamples.close();
    outSlipRelBins.close();
    outSlipRLBins.close();
    outOptSlipSpeed.close();
    outOptSlipRLSpeed.close();

    // =========================
    // INTERACTIVE PLOT MENU (available after single file OR all-files)
    // =========================

    bool hasSufficientData = (currentCar.slipRelSamples_slip.size() >= 10 || 
                              currentCar.slipRLSamples_slip.size() >= 10);
    
    if (hasSufficientData) {
        cout << "\n╔════════════════════════════════════════════════════════════════════╗\n";
        cout << "║  Analysis complete!                                                ║\n";
        cout << "║  OLD method: " << currentCar.slipRelSamples_slip.size() 
             << " samples                                       ║\n";
        cout << "║  NEW method: " << currentCar.slipRLSamples_slip.size() 
             << " samples                                       ║\n";
        cout << "║  Would you like to enter the interactive plotter?                 ║\n";
        cout << "╚════════════════════════════════════════════════════════════════════╝\n";
        cout << "Enter interactive plotter? (y/n): ";
        
        char plotChoice;
        cin >> plotChoice;
        cin.ignore();
        
        if (plotChoice == 'y' || plotChoice == 'Y') {
            interactivePlotMenu(sumFxCombined, cntFxCombined, sumFxRLCombined, cntFxRLCombined,
                                nSpeedBins, nRelBins, nRLBins, currentCar);
        }
    } else {
        cout << "\nNot enough slip data for interactive plotting (need >= 10 samples).\n";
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