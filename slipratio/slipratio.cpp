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
#define AERO_CLA           3.73        // Lift coefficient * reference area in m2 - DOWNFORCE
#define AERO_DIST_FRONT    0.51
#define AERO_DIST          (1 - AERO_DIST_FRONT)       // Aerodynamic distribution to rear axle 
#define AIR_DENSITY        1.225      // kg/m3 (sea level, 15°C)

// Aerodynamics - DRAG (affects coastdown resistance)
#define USE_KNOWN_DRAG     0          // 1 = use known drag formula, 0 = fit from coastdown
#define AERO_CDA           1.56          // Drag coefficient x Area (m2) - total CdA of vehicle

// PREDEFINED TOTAL DRAG
#define USE_PREDEFINED_ROAD_LOAD  1   // 1 = use predefined A,B,C below, 0 = fit from data

#define PREDEFINED_ROAD_LOAD_A    0 // 152.249    // Constant term [N] (rolling resistance base)
#define PREDEFINED_ROAD_LOAD_B    0 // 10.7115     // Linear term [N/(km/h)] (speed-dependent rolling)
#define PREDEFINED_ROAD_LOAD_C    0    // Quadratic term [N/(km/h)2] (aero drag if USE_KNOWN_DRAG=0)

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

// =========================
// BRAKE SLIP ANALYSIS CONFIGURATION
// =========================
// Main switch: enable/disable entire brake slip analysis module
#define ENABLE_BRAKE_SLIP_ANALYSIS   1         // 1 = enable brake slip analysis, 0 = disable

// Wheel rotational inertia (kg*m2)
#define WHEEL_INERTIA_FRONT          0.35      // Front wheel rotational inertia IR (typical for racing)
#define WHEEL_INERTIA_REAR           0.35      // Rear wheel rotational inertia IR

// Brake system constants (for torque calculation)
#define BRAKE_MU_PAD                 0.5      // Brake pad friction coefficient
#define BRAKE_PISTON_AREA_FRONT      0.0019625    // Front brake piston area (m2)
#define BRAKE_PISTON_AREA_REAR       0.00098125    // Rear brake piston area (m2)
#define BRAKE_EFFECTIVE_RADIUS_FRONT 0.0755      // Front brake disc effective radius (m)
#define BRAKE_EFFECTIVE_RADIUS_REAR  0.072     // Rear brake disc effective radius (m)

// RLS algorithm initialization
#define RLS_INITIAL_MU               0.8       // Initial friction coefficient estimate
#define RLS_INITIAL_P                1.0       // Initial covariance
#define RLS_MIN_P                    1e-6      // Minimum covariance (prevent numerical issues)
#define RLS_MAX_P                    1e8       // Maximum covariance

// RLS convergence filtering (removes initial transient samples)
#define RLS_SKIP_INITIAL_SAMPLES     10        // Skip first N samples per event (unstable convergence)
#define RLS_USE_COVARIANCE_FILTER    1         // 1 = also require P < threshold for acceptance
#define RLS_COVARIANCE_THRESHOLD     1e3       // Accept samples only when P < this value

// Brake slip ratio binning
#define BRAKE_SLIP_BIN_W             0.05      // Brake slip ratio bin width
#define BRAKE_SLIP_MIN               -2.0      // Minimum brake slip ratio
#define BRAKE_SLIP_MAX               0.5       // Maximum brake slip ratio (1 = locked wheel)

// Brake event segmentation with state machine
#define MIN_BRAKE_EVENT_DURATION     2.0       // Minimum event duration (seconds) to be considered valid

// Brake event state machine thresholds
#define BRAKE_PRESSURE_ON_THRESHOLD  2.0       // Pressure to enter BrakeApply state (bar)
#define BRAKE_PRESSURE_OFF_THRESHOLD 0.1       // Pressure to end event (bar)
#define BRAKE_DPDT_ON_THRESHOLD      5.0       // dp/dt to detect apply phase (bar/s)
#define BRAKE_DPDT_OFF_THRESHOLD     -5.0      // dp/dt to detect release phase (bar/s)
#define BRAKE_DPDT_HOLD_BAND         3.0       // dp/dt band for hold detection (bar/s)
#define BRAKE_STATE_MIN_SPEED        15.0      // Minimum speed to continue event (km/h)

// Export options: which brake phases to include in analysis
// Bit flags: 0x1=Apply, 0x2=Hold, 0x4=Release (can combine, e.g., 0x3=Apply+Hold)
#define BRAKE_EXPORT_PHASES          0x3       // Default: export all phases (0x1 | 0x2 | 0x4)

// Reference speed filter for brake slip analysis
// OPTIONAL: Enable complementary filter (GPS + wheel + integrated accel) vs GPS-only
#define USE_BRAKE_REFERENCE_FILTER   1         // 1 = use complementary filter, 0 = use GPS only
#define BRAKE_FILTER_GPS_WEIGHT      0.5       // Weight for GPS (low freq truth)
#define BRAKE_FILTER_WHEEL_WEIGHT    0.1       // Weight for non-slipping wheel (when valid)
#define BRAKE_FILTER_ACCEL_WEIGHT    0.4       // Weight for integrated acceleration
#define BRAKE_FILTER_MAX_SLIP_TRUST  1.00      // Max slip ratio to trust wheel speed

// =========================
// Speed Estimation Options for Brake-Event Slip Ratio Analysis
// =========================
// The following options control how vehicle reference speed is obtained during brake analysis.
// Priority order (highest to lowest):
//
//   Option 1 (highest): speed_ref_kph column in input file
//                        Precomputed KF+RTS smoothed speed (from "Compute reference speed" menu).
//                        Detected automatically; no constant needed.
//
//   Option 2:            speed_est_kph column in input file
//                        Precomputed Method 3 wheel-differentiation speed (from "Compute speed
//                        estimation" menu). Detected automatically; no constant needed.
//
//   Option 3:            KF+RTS computed on-the-fly (ENABLE_KF_RTS_SPEED_ESTIMATION = 1)
//                        2-state Kalman filter + RTS smoother using GPS/Racebox + accelerometer.
//                        Runs when neither precomputed column is found. Default: enabled.
//
//   Option 4 (fallback): Delay-synchronized GPS/Racebox speed directly
//                        Used when all above options are unavailable or disabled.
//                        GPS/Racebox delay correction (ENABLE_GPS_DELAY_AUTO_SYNC) is always
//                        applied first, so the speed is properly time-synchronized.
//                        Activated when ENABLE_KF_RTS_SPEED_ESTIMATION = 0 and no precomputed column.

// Kalman filter + RTS smoother for brake reference speed (2-pass approach)
// State: x = [v (m/s), b_a (m/s²)] where b_a is accelerometer bias (gravity leakage + sensor bias)
#define ENABLE_KF_RTS_SPEED_ESTIMATION 1       // 1 = run KF+RTS for speed estimation when no speed_ref_kph column found
                                               // 0 = skip KF+RTS; falls back to Option 4 (synchronized GPS/Racebox)
#define KF_SPEED_PROCESS_NOISE_MPS2  0.5       // ax uncertainty σ_a (m/s²) – velocity process noise: Q_v = σ_a²·dt²
#define KF_ACCEL_BIAS_NOISE_DENS     0.005     // bias random-walk spectral density σ_b (m/s²/√Hz): Q_b = σ_b²·dt
#define KF_SPEED_MEAS_NOISE_MPS      0.3       // GPS/RaceBox speed noise (m/s) – sets R (base)
#define KF_SPEED_INITIAL_P           10.0      // Initial state covariance for v (m/s)²
#define KF_ACCEL_BIAS_INITIAL_P      0.01      // Initial state covariance for b_a (m/s²)²
// Adaptive R: inflate measurement noise during braking when innovation is suspicious
#define KF_ADAPTIVE_R_BRAKING_MULT   10.0      // R inflation multiplier when braking + large innovation
#define KF_ADAPTIVE_R_INNOV_GATE     3.0       // inflate R when |innovation| > gate * sqrt(S)
// Slip ratio denominator guard: use max(v_ref, v_min) to avoid numerical explosion at low speed
#define KF_VMIN_FOR_SLIP_MPS         2.0       // minimum speed for slip denominator (~2–3 m/s)
// Wheel lower-bound clamp: v_est must not fall below max wheel speed during braking
#define KF_WHEEL_CLAMP_MARGIN_MPS    0.1       // tolerance margin for wheel lower-bound clamp (m/s)

// =========================
// Method 3 Speed & Acceleration Estimation (SAE 2002-01-2229)
// =========================
// Estimates vehicle speed by differentiating the maximum wheel speed to obtain vehicle acceleration,
// then integrating from a known initial speed (GPS/Racebox anchor) to produce a continuous estimate.
// Produces both speed_est_kph and accel_est_mps2 columns in the output file.
#define ENABLE_WHEEL_DIFF_SPEED_EST  1         // 1 = enable Method 3 in "Compute speed estimation" menu
#define USE_ESTIMATED_ACCEL_IN_ANALYSIS 0      // 1 = use accel_est_mps2 instead of measured ax in analysis
                                               //     (only when accel_est_mps2 column is present in file)
                                               //     NOTE: speed estimation is always used when detected
#define WHEEL_DIFF_SMOOTHING_ALPHA   0.3       // EMA alpha for wheel-differentiation acceleration (0=no smooth,1=heavy)
#define WHEEL_DIFF_GPS_CORR_WEIGHT   0.05      // Weight for GPS speed correction per step (prevents drift)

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

// OPTIONAL: Auto-detect GPS speed delay and shift before interpolation
#define ENABLE_GPS_DELAY_AUTO_SYNC    1          // 1 = estimate GPS delay vs wheel/accel, 0 = disable
#define GPS_DELAY_MAX_SEC             2.0        // Max absolute delay to search (seconds)
#define GPS_DELAY_MIN_SPEED_KPH       5.0        // Minimum speed for correlation (km/h)
#define GPS_DELAY_MIN_SAMPLES         250         // Minimum samples for delay estimation

// Racebox speed configuration
// OPTIONAL: Use speed_racebox instead of GPS speed for brake reference velocity
// Both are delay-corrected and interpolated identically
#define USE_RACEBOX_SPEED_FOR_BRAKE_REF 1        // 1 = use speed_racebox for brake analysis, 0 = use GPS speed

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
#define WOT_MIN_ACCEL_MPS2     4.5    // Minimum acceleration for valid WOT sample (m/s2)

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
#define OUT_BRAKE_SAMPLES_FILE     "out_brake_slip_samples.csv"
#define OUT_BRAKE_SLIP_BINS_FILE   "out_brake_slip_bins.csv"
#define OUT_BRAKE_REJECTION_LOG    "out_brake_rejection_log.txt"

// All 3D plots now use unified_plot_data.csv (exported by custom plot system)
#define UNIFIED_DATA_FILE "unified_plot_data.csv"

// Directories
#define CAR_DATA_DIR       "car_data"
#define INPUT_FILES_DIR    "input_files"

// Gravity
#define G_MPS2 9.80665

// =========================
// Car Data Structure (REFACTORED - stores raw data points)
// =========================

struct TotalDragCoeff {
    double A, B, C;
    int numPoints;
    string timestamp;

    TotalDragCoeff() : A(0), B(0), C(0), numPoints(0), timestamp("") {}
};

struct CarData {
    string name;
    TotalDragCoeff totalDrag;

    // RAW coastdown points (for recomputation)
    vector<double> coastdownSpeeds;
    vector<double> coastdownForces;

    // OLD METHOD: velocity-based slip ratio (v_rear/v_front - 1)
    vector<double> slipRelSamples_slip;    // slip ratio values
    vector<double> slipRelSamples_Fx;      // corresponding Fx values (PER-TIRE, rear axle)
    vector<double> slipRelSamples_speed;   // corresponding speed values
    vector<double> slipRelSamples_Fz;      // corresponding Fz values (PER-TIRE, rear axle)

    // NEW METHOD: loaded radius slip ratio (omega_rear*R_l_rear / omega_front*R_l_front - 1)
    vector<double> slipRLSamples_slip;     // slip ratio values (loaded radius method)
    vector<double> slipRLSamples_Fx;       // corresponding Fx values (PER-TIRE, rear axle)
    vector<double> slipRLSamples_speed;    // corresponding speed values
    vector<double> slipRLSamples_Fz;       // corresponding Fz values (PER-TIRE, rear axle)
    vector<double> slipRLSamples_ax;       // corresponding ax values (longitudinal acceleration)

    // BRAKE SLIP ANALYSIS: per-wheel brake data
    // Format: [wheel][sample] where wheel: 0=FL, 1=FR, 2=RL, 3=RR
    vector<vector<double>> brakeSlipSamples_slip;       // brake slip ratio (4 wheels)
    vector<vector<double>> brakeSlipSamples_mu;         // estimated friction coefficient
    vector<vector<double>> brakeSlipSamples_Fx;         // longitudinal force
    vector<vector<double>> brakeSlipSamples_Fz;         // vertical load
    vector<vector<double>> brakeSlipSamples_speed;      // vehicle speed
    vector<vector<double>> brakeSlipSamples_pressure;   // brake pressure
    vector<vector<int>> brakeSlipSamples_wheelId;       // wheel identifier (0-3)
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
// Recursive Least Squares State (for brake slip analysis)
// =========================
struct RLSState {
    double mu;          // Current friction coefficient estimate
    double P;           // Current covariance
    double omega_prev;  // Previous wheel angular velocity (rad/s)
    bool initialized;   // Has the filter been initialized?

    RLSState() : mu(RLS_INITIAL_MU), P(RLS_INITIAL_P), omega_prev(0.0), initialized(false) {}

    void reset() {
        mu = RLS_INITIAL_MU;
        P = RLS_INITIAL_P;
        omega_prev = 0.0;
        initialized = false;
    }
};

// =========================
// Brake Event State Tracking (for event segmentation with state machine)
// =========================

enum BrakePhase {
    BRAKE_IDLE = 0,
    BRAKE_APPLY = 1,
    BRAKE_HOLD = 2,
    BRAKE_RELEASE = 3
};

struct BrakeEventState {
    bool wasBraking;           // Was braking in previous sample?
    double eventStartTime;     // Timestamp when current event started
    RLSState rls;              // RLS state for this wheel

    // State machine tracking
    BrakePhase currentPhase;
    double pressure_prev;      // Previous pressure for dp/dt calculation

    // RLS convergence tracking
    int samplesSinceEventStart;  // Counter for RLS convergence filter

    // Rejection counters (per-wheel, per-file)
    int rejConvergenceCount;   // Samples dropped inside addSample (initial period + high covariance)
    int rejShortEventCount;    // Events discarded because duration < MIN_BRAKE_EVENT_DURATION
    int rejShortEventSamples;  // Samples lost along with short events

    // Temporary buffer for current event (cleared when event ends)
    vector<double> eventSlip;
    vector<double> eventMu;
    vector<double> eventFx;
    vector<double> eventFz;
    vector<double> eventSpeed;
    vector<double> eventPressure;
    vector<int> eventPhase;    // NEW: track which phase each sample belongs to

    BrakeEventState() : wasBraking(false), eventStartTime(-999.0), 
                        currentPhase(BRAKE_IDLE), pressure_prev(0.0), 
                        samplesSinceEventStart(0),
                        rejConvergenceCount(0), rejShortEventCount(0),
                        rejShortEventSamples(0) {}

    // Start new braking event (reset RLS and clear buffer)
    void startNewEvent(double timestamp, double pressure) {
        rls.reset();
        eventStartTime = timestamp;
        wasBraking = true;
        currentPhase = BRAKE_APPLY;
        pressure_prev = pressure;
        samplesSinceEventStart = 0;  // Reset convergence counter

        // Clear event buffer
        eventSlip.clear();
        eventMu.clear();
        eventFx.clear();
        eventFz.clear();
        eventSpeed.clear();
        eventPressure.clear();
        eventPhase.clear();
    }

    // Update state machine based on pressure and dp/dt
    void updateStateMachine(double pressure, double dt) {
        if (dt <= 0 || dt > 0.2) return;  // Skip invalid dt

        double dpdt = (pressure - pressure_prev) / dt;
        pressure_prev = pressure;

        switch (currentPhase) {
            case BRAKE_IDLE:
                // Should not happen during event
                break;

            case BRAKE_APPLY:
                // Apply → Hold when pressure stabilizes
                if (fabs(dpdt) < BRAKE_DPDT_HOLD_BAND) {
                    currentPhase = BRAKE_HOLD;
                }
                break;

            case BRAKE_HOLD:
                // Hold → Release when pressure drops rapidly
                if (dpdt < BRAKE_DPDT_OFF_THRESHOLD) {
                    currentPhase = BRAKE_RELEASE;
                }
                // Hold → Apply if pressure increases again (re-apply)
                else if (dpdt > BRAKE_DPDT_ON_THRESHOLD) {
                    currentPhase = BRAKE_APPLY;
                }
                break;

            case BRAKE_RELEASE:
                // Stay in release until event ends
                break;
        }
    }

    // End current event and return samples if duration threshold met
    // Only export samples from phases specified in BRAKE_EXPORT_PHASES
    bool endEvent(double timestamp, double minDuration,
                  vector<double>& outSlip, vector<double>& outMu,
                  vector<double>& outFx, vector<double>& outFz,
                  vector<double>& outSpeed, vector<double>& outPressure) {
        wasBraking = false;
        currentPhase = BRAKE_IDLE;

        if (eventStartTime < 0) return false;  // No valid event

        double eventDuration = timestamp - eventStartTime;

        // Only accept events that meet minimum duration
        if (eventDuration >= minDuration && !eventSlip.empty()) {
            // Filter samples based on BRAKE_EXPORT_PHASES configuration
            for (size_t i = 0; i < eventSlip.size(); i++) {
                int phase = eventPhase[i];
                bool exportThisPhase = false;

                // Check if this phase should be exported
                if (phase == BRAKE_APPLY && (BRAKE_EXPORT_PHASES & 0x1)) exportThisPhase = true;
                if (phase == BRAKE_HOLD && (BRAKE_EXPORT_PHASES & 0x2)) exportThisPhase = true;
                if (phase == BRAKE_RELEASE && (BRAKE_EXPORT_PHASES & 0x4)) exportThisPhase = true;

                if (exportThisPhase) {
                    outSlip.push_back(eventSlip[i]);
                    outMu.push_back(eventMu[i]);
                    outFx.push_back(eventFx[i]);
                    outFz.push_back(eventFz[i]);
                    outSpeed.push_back(eventSpeed[i]);
                    outPressure.push_back(eventPressure[i]);
                }
            }

            // Clear buffers
            eventSlip.clear();
            eventMu.clear();
            eventFx.clear();
            eventFz.clear();
            eventSpeed.clear();
            eventPressure.clear();
            eventPhase.clear();

            return true;  // Event was valid and saved
        } else {
            // Event too short or empty - discard buffered samples
            rejShortEventCount++;
            rejShortEventSamples += (int)eventSlip.size();
            eventSlip.clear();
            eventMu.clear();
            eventFx.clear();
            eventFz.clear();
            eventSpeed.clear();
            eventPressure.clear();
            eventPhase.clear();

            return false;  // Event discarded
        }
    }

    // Add sample to current event buffer (with RLS convergence filtering)
    void addSample(double slip, double mu, double fx, double fz, double speed, double pressure) {
        samplesSinceEventStart++;

        // Skip initial samples (RLS convergence period)
        if (samplesSinceEventStart <= RLS_SKIP_INITIAL_SAMPLES) {
            rejConvergenceCount++;
            return;  // Don't store - still converging
        }

        // Optional: also check covariance (P) as convergence indicator
        if (RLS_USE_COVARIANCE_FILTER) {
            if (rls.P > RLS_COVARIANCE_THRESHOLD) {
                rejConvergenceCount++;
                return;  // Don't store - covariance still too high (not converged)
            }
        }

        // Sample passed convergence filters - store it
        eventSlip.push_back(slip);
        eventMu.push_back(mu);
        eventFx.push_back(fx);
        eventFz.push_back(fz);
        eventSpeed.push_back(speed);
        eventPressure.push_back(pressure);
        eventPhase.push_back((int)currentPhase);  // Store current phase
    }
};

// =========================
// Reference Speed Filter for Brake Slip Analysis
// =========================

struct ReferenceSpeedFilter {
    double vRef;           // Current reference speed estimate (m/s)
    double vIntegrated;    // Speed from integrated acceleration (m/s)
    bool initialized;

    ReferenceSpeedFilter() : vRef(0.0), vIntegrated(0.0), initialized(false) {}

    void reset() {
        vRef = 0.0;
        vIntegrated = 0.0;
        initialized = false;
    }

    // Update filter with new measurements
    // Returns reference speed in m/s
    double update(double vGPS_kph, double ax_mps2, double dt,
                  double vWheelFL_kph, double vWheelFR_kph,
                  double slipFL, double slipFR) {

        if (!USE_BRAKE_REFERENCE_FILTER) {
            // Simple mode: just use GPS
            vRef = vGPS_kph * KPH_TO_MPS;
            return vRef;
        }

        if (!initialized && vGPS_kph > 0.0) {
            vRef = vGPS_kph * KPH_TO_MPS;
            vIntegrated = vRef;
            initialized = true;
            return vRef;
        }

        if (!initialized) {
            return 0.0;
        }

        // Convert inputs to m/s
        double vGPS_mps = vGPS_kph * KPH_TO_MPS;

        // Update integrated speed
        if (dt > 0 && dt < 0.2) {
            vIntegrated += ax_mps2 * dt;
            vIntegrated = max(0.0, vIntegrated);  // Prevent negative speed
        }

        // Determine if front wheels can be trusted (low slip = not locked)
        bool wheelValid = false;
        double vWheel_mps = 0.0;

        if (isfinite(slipFL) && isfinite(slipFR)) {
            double avgSlip = 0.5 * (fabs(slipFL) + fabs(slipFR));
            if (avgSlip < BRAKE_FILTER_MAX_SLIP_TRUST) {
                wheelValid = true;
                vWheel_mps = 0.5 * (vWheelFL_kph + vWheelFR_kph) * KPH_TO_MPS;
            }
        }

        // Complementary filter: blend sources with adaptive weights
        double wGPS = BRAKE_FILTER_GPS_WEIGHT;
        double wWheel = wheelValid ? BRAKE_FILTER_WHEEL_WEIGHT : 0.0;
        double wAccel = BRAKE_FILTER_ACCEL_WEIGHT;

        // Normalize weights
        double wSum = wGPS + wWheel + wAccel;
        if (wSum > 0.0) {
            wGPS /= wSum;
            wWheel /= wSum;
            wAccel /= wSum;
        }

        // Blend sources
        vRef = wGPS * vGPS_mps + wWheel * vWheel_mps + wAccel * vIntegrated;

        // Clamp to reasonable bounds
        vRef = max(0.0, vRef);

        // Pull integrated speed back to filtered estimate (prevent drift)
        vIntegrated = 0.8 * vIntegrated + 0.2 * vRef;

        return vRef;
    }
};

// =========================
// Kalman Filter step storage + RTS backward smoother
// Used for 2-pass brake reference speed estimation
// 2-state system: x = [v (m/s), b_a (m/s²)]
// Symmetric 2×2 covariance stored as upper triangle: P00, P01, P11
// =========================

struct KFStep {
    double v_pred;           // predicted velocity (m/s)
    double b_pred;           // predicted accel bias (m/s²)
    double P00_pred, P01_pred, P11_pred;  // predicted covariance (upper triangle)
    double v_filt;           // filtered velocity (m/s)
    double b_filt;           // filtered accel bias (m/s²)
    double P00_filt, P01_filt, P11_filt;  // filtered covariance (upper triangle)
    double dt_used;          // timestep used in predict step (needed for RTS backward pass)
};

// Rauch-Tung-Striebel (RTS) fixed-interval backward smoother for 2-state system.
// State: x = [v, b_a],  F = [[1, -dt], [0, 1]]
// Processes forward-pass KF steps in reverse to produce lag-free smoothed velocity.
//
// Per step k = N-2 downto 0:
//   G_k = P_filt[k] * F^T * inv(P_pred[k+1])
//   x_s[k] = x_filt[k] + G_k * (x_s[k+1] - x_pred[k+1])
//   P_s[k] = P_filt[k] + G_k * (P_s[k+1] - P_pred[k+1]) * G_k^T
static void rtsSmooth(const vector<KFStep>& history, vector<double>& smoothed) {
    int N = (int)history.size();
    smoothed.resize(N, 0.0);
    if (N == 0) return;

    // Initialize backward pass with last filtered state
    smoothed[N - 1] = history[N - 1].v_filt;
    double vs = history[N - 1].v_filt;
    double bs = history[N - 1].b_filt;
    double Ps00 = history[N - 1].P00_filt;
    double Ps01 = history[N - 1].P01_filt;
    double Ps11 = history[N - 1].P11_filt;

    for (int k = N - 2; k >= 0; k--) {
        const KFStep& step     = history[k];
        const KFStep& stepNext = history[k + 1];

        double Pp00 = stepNext.P00_pred;
        double Pp01 = stepNext.P01_pred;
        double Pp11 = stepNext.P11_pred;
        double det  = Pp00 * Pp11 - Pp01 * Pp01;

        if (fabs(det) < 1e-12) {
            // Near-singular predicted covariance: fall back to filtered values
            smoothed[k] = step.v_filt;
            vs = step.v_filt;
            bs = step.b_filt;
            Ps00 = step.P00_filt;
            Ps01 = step.P01_filt;
            Ps11 = step.P11_filt;
            continue;
        }

        // Transition matrix used for this predict step: F = [[1, -dt], [0, 1]]
        double dt = stepNext.dt_used;

        // PfFt = P_filt[k] * F^T  where F^T = [[1, 0], [-dt, 1]]
        // PfFt[0][0] = P00 - P01*dt,  PfFt[0][1] = P01
        // PfFt[1][0] = P01 - P11*dt,  PfFt[1][1] = P11
        double pf00 = step.P00_filt, pf01 = step.P01_filt, pf11 = step.P11_filt;
        double a = pf00 - pf01 * dt, b = pf01;
        double c = pf01 - pf11 * dt, d = pf11;

        // G = PfFt * inv(Pp),  inv(Pp) = (1/det) * [[Pp11, -Pp01], [-Pp01, Pp00]]
        double G00 = ( a * Pp11 - b * Pp01) / det;
        double G01 = (-a * Pp01 + b * Pp00) / det;
        double G10 = ( c * Pp11 - d * Pp01) / det;
        double G11 = (-c * Pp01 + d * Pp00) / det;

        // Innovation in the smoothed state: x_s[k+1] - x_pred[k+1]
        double dv = vs - stepNext.v_pred;
        double db = bs - stepNext.b_pred;

        // Smoothed state: x_s[k] = x_filt[k] + G * dstate
        double vs_new = step.v_filt + G00 * dv + G01 * db;
        double bs_new = step.b_filt + G10 * dv + G11 * db;

        // Smoothed covariance: Ps[k] = Pf[k] + G * (Ps[k+1] - Pp[k+1]) * G^T
        double dP00 = Ps00 - Pp00, dP01 = Ps01 - Pp01, dP11 = Ps11 - Pp11;
        // G * dP
        double gdP00 = G00 * dP00 + G01 * dP01;
        double gdP01 = G00 * dP01 + G01 * dP11;
        double gdP10 = G10 * dP00 + G11 * dP01;
        double gdP11 = G10 * dP01 + G11 * dP11;
        // (G * dP) * G^T  – upper triangle of symmetric result
        double Ps00_new = pf00 + gdP00 * G00 + gdP01 * G01;
        double Ps01_new = pf01 + gdP00 * G10 + gdP01 * G11;
        double Ps11_new = pf11 + gdP10 * G10 + gdP11 * G11;

        // Floor diagonal to prevent numerical underflow
        Ps00_new = max(Ps00_new, 1e-6);
        Ps11_new = max(Ps11_new, 1e-6);

        vs = max(0.0, vs_new);
        bs = bs_new;
        Ps00 = Ps00_new;
        Ps01 = Ps01_new;
        Ps11 = Ps11_new;

        smoothed[k] = vs;
    }
}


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
// Brake torque calculation
// =========================

static inline double calcBrakeTorque(double pressure_bar, bool isFront) {
    // T_brake = mu_pad * piston_area * pressure * effective_radius * 100000 (bar to Pa)
    double pistonArea = isFront ? BRAKE_PISTON_AREA_FRONT : BRAKE_PISTON_AREA_REAR;
    double effectiveRadius = isFront ? BRAKE_EFFECTIVE_RADIUS_FRONT : BRAKE_EFFECTIVE_RADIUS_REAR;

    double pressure_pa = pressure_bar * 1e5;  // bar to Pa
    return BRAKE_MU_PAD * pistonArea * pressure_pa * effectiveRadius;
}

// =========================
// RLS Algorithm for Brake Slip Analysis
// =========================

static inline void updateRLS(RLSState& state, double omega_current, double dt, 
                              double brakePressure, double Fz_wheel, double Reff, 
                              double wheelInertia, bool isFront) {
    if (!state.initialized) {
        state.omega_prev = omega_current;
        state.initialized = true;
        return;  // Need at least two samples
    }

    if (dt <= 0 || dt > 0.1) {
        return;  // Invalid time step
    }

    // Calculate brake torque
    double T_brake = calcBrakeTorque(brakePressure, isFront);

    // Wheel angular acceleration: alpha = (omega - omega_prev) / dt
    double alpha = (omega_current - state.omega_prev) / dt;

    // CRITICAL FIX: Use passed Fz_wheel directly (already computed from axle loads)
    // Do NOT recompute or clamp here - trust the upstream calculation

    // Regressor: X = Fz_wheel * Reff / IR
    double X = (Fz_wheel * Reff) / wheelInertia;

    // Measurement: y(n) = alpha + (T_brake / IR)
    double y = alpha + (T_brake / wheelInertia);

    // RLS update
    // Prediction error: e = y - X*mu (using old mu for gain calculation)
    double e = y - X * state.mu;

    // Kalman gain: k = (P*X) / (1 + X^2*P)
    double k = (state.P * X) / (1.0 + X * X * state.P);

    // Update estimate: mu = mu + k*e
    state.mu = state.mu + k * e;

    // Update covariance: P = 10^8 * e_post^2
    // CRITICAL: Use post-update error (after mu update) as per paper Eq. 13
    double e_post = y - X * state.mu;
    state.P = 1e8 * e_post * e_post;

    // Clamp covariance to prevent numerical issues
    state.P = max(RLS_MIN_P, min(RLS_MAX_P, state.P));

    // Clamp mu to physically realistic range [0, 1.5]
    state.mu = max(0.0, min(1.5, state.mu));

    // Store current omega for next iteration
    state.omega_prev = omega_current;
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

static bool fitTotalDragABC(const vector<double>& v_kph, const vector<double>& F, double& A0, double& B0, double& C0) {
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

static bool fitTotalDragAB(const vector<double>& v_kph, const vector<double>& F, double& A0, double& B0) {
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

// Forward declarations for 3D plot functions (to avoid dependency order issues)
void exportUnifiedPlotData(const CarData& car);
void generate3DScatterPlot(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                           int nSpeedBins, int nRelBins, const string& carName,
                           const vector<double>& rawSpeeds, const vector<double>& rawSlips, 
                           const vector<double>& rawFx);
void customBrakePlotMenu(const CarData& car);
void generateCustomBrake2DPlot(const string& carName, const string& dataFile,
                               const string& xChannel, const string& yChannel, 
                               const string& colorChannel);
void generateCustomBrake3DPlot(const string& carName, const string& dataFile,
                               const string& xChannel, const string& yChannel,
                               const string& zChannel, const string& colorChannel);
void computeWheelDiffSpeedAndSave(const string& inputFilePath);

string getCurrentTimestamp() {
    time_t now = time(0);
    char buf[80];
    struct tm timeinfo;
#ifdef _WIN32
    localtime_s(&timeinfo, &now);
#else
    localtime_r(&now, &timeinfo);
#endif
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

    // Read total drag coefficients (backwards compatible with old [RoadLoad] name)
    if (getline(file, line) && (line == "[TotalDrag]" || line == "[RoadLoad]")) {
        getline(file, line);
        car.totalDrag.A = stod(line.substr(2));
        getline(file, line);
        car.totalDrag.B = stod(line.substr(2));
        getline(file, line);
        car.totalDrag.C = stod(line.substr(2));
        getline(file, line);
        car.totalDrag.numPoints = stoi(line.substr(10));
        getline(file, line);
        car.totalDrag.timestamp = line.substr(10);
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
        while (getline(file, line) && !line.empty() && line[0] != '[') {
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

    // Read BRAKE SLIP data (per-wheel)
    if (line == "[BrakeSlipRawData]" || (getline(file, line) && line == "[BrakeSlipRawData]")) {
        // Initialize 4 empty vectors for each wheel
        car.brakeSlipSamples_slip.resize(4);
        car.brakeSlipSamples_mu.resize(4);
        car.brakeSlipSamples_Fx.resize(4);
        car.brakeSlipSamples_Fz.resize(4);
        car.brakeSlipSamples_speed.resize(4);
        car.brakeSlipSamples_pressure.resize(4);
        car.brakeSlipSamples_wheelId.resize(4);

        while (getline(file, line) && !line.empty()) {
            auto parts = parseCSVLine(line);
            // Format: wheelId,slip,mu,Fx,Fz,speed,pressure
            if (parts.size() >= 7) {
                int wheelId = stoi(parts[0]);
                if (wheelId >= 0 && wheelId < 4) {
                    car.brakeSlipSamples_slip[wheelId].push_back(stod(parts[1]));
                    car.brakeSlipSamples_mu[wheelId].push_back(stod(parts[2]));
                    car.brakeSlipSamples_Fx[wheelId].push_back(stod(parts[3]));
                    car.brakeSlipSamples_Fz[wheelId].push_back(stod(parts[4]));
                    car.brakeSlipSamples_speed[wheelId].push_back(stod(parts[5]));
                    car.brakeSlipSamples_pressure[wheelId].push_back(stod(parts[6]));
                    car.brakeSlipSamples_wheelId[wheelId].push_back(wheelId);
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

    file << "[TotalDrag]\n";
    file << "A=" << fixed << setprecision(6) << car.totalDrag.A << "\n";
    file << "B=" << car.totalDrag.B << "\n";
    file << "C=" << car.totalDrag.C << "\n";
    file << "NumPoints=" << car.totalDrag.numPoints << "\n";
    file << "Timestamp=" << car.totalDrag.timestamp << "\n";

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

    // Save BRAKE SLIP data (per-wheel)
    file << "[BrakeSlipRawData]\n";
    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        for (size_t i = 0; i < car.brakeSlipSamples_slip[wheelId].size(); i++) {
            // Format: wheelId,slip,mu,Fx,Fz,speed,pressure
            file << wheelId << ","
                << car.brakeSlipSamples_slip[wheelId][i] << ","
                << car.brakeSlipSamples_mu[wheelId][i] << ","
                << car.brakeSlipSamples_Fx[wheelId][i] << ","
                << car.brakeSlipSamples_Fz[wheelId][i] << ","
                << car.brakeSlipSamples_speed[wheelId][i] << ","
                << car.brakeSlipSamples_pressure[wheelId][i] << "\n";
        }
    }

    file.close();
    return true;
}

bool deleteCarData(const string& carName) {
    return remove(getCarFilePath(carName).c_str()) == 0;
}

void writeCoastdownComparison(const TotalDragCoeff& oldCoeff, const TotalDragCoeff& newCoeff,
    const TotalDragCoeff& combinedCoeff) {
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

    file << "Speed_kph,F_old_N,F_new_N,F_combined_N,Diff_new_old_N,Diff_combined_old_N";
    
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
            f_old += f_drag;      // ? Now OLD also includes drag
            f_new += f_drag;      // ? NEW includes drag
            f_combined += f_drag; // ? COMBINED includes drag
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
// GPS Delay Estimation (Cross-correlation)
// cleanMask[i] = true means sample i is usable (no braking, no large yaw).
// When cleanMask is empty, all samples are used (backward-compatible).
// =========================

static double computeLagCorrelation(const vector<double>& ref, const vector<double>& target, int lag,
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

static int estimateGpsDelaySamples(const vector<double>& wheelSpeed,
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
            // Between samples - check for gap before interpolating
            double t0 = sparse.times[srcIdx];
            double t1 = sparse.times[srcIdx + 1];
            double v0 = sparse.values[srcIdx];
            double v1 = sparse.values[srcIdx + 1];

            if (t1 - t0 > MAX_INTERPOLATION_GAP_SEC) {
                // Gap too large: mark as invalid rather than hallucinating data
                result[i] = NAN;
            } else if (INTERPOLATION_METHOD_LINEAR) {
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
// Export Brake Slip Analysis Data
// =========================

// Helper function to safely write a double to Python script (handles NaN)
static inline void writePythonDouble(ofstream& py, double value) {
    if (isfinite(value)) {
        py << value;
    } else {
        py << "np.nan";
    }
}

// Helper function to convert vector to numpy array string
static string vectorToNumpyArray(const vector<double>& vec) {
    ostringstream oss;
    oss << "np.array([";
    for (size_t i = 0; i < vec.size(); i++) {
        if (isfinite(vec[i])) {
            oss << vec[i];
        } else {
            oss << "np.nan";
        }
        if (i < vec.size() - 1) oss << ", ";
    }
    oss << "])";
    return oss.str();
}

void exportBrakeSlipSamples(const CarData& car) {
    ofstream out(OUT_BRAKE_SAMPLES_FILE);
    if (!out.is_open()) {
        cerr << "Failed to create brake samples file\n";
        return;
    }

    out << "wheel_id,wheel_name,slip_ratio,mu_estimated,Fx_N,Fz_N,speed_kph,brake_pressure_bar\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};

    int totalSamples = 0;
    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        for (size_t i = 0; i < car.brakeSlipSamples_slip[wheelId].size(); i++) {
            out << wheelId << ","
                << wheelNames[wheelId] << ","
                << car.brakeSlipSamples_slip[wheelId][i] << ","
                << car.brakeSlipSamples_mu[wheelId][i] << ","
                << car.brakeSlipSamples_Fx[wheelId][i] << ","
                << car.brakeSlipSamples_Fz[wheelId][i] << ","
                << car.brakeSlipSamples_speed[wheelId][i] << ","
                << car.brakeSlipSamples_pressure[wheelId][i] << "\n";
            totalSamples++;
        }
    }

    out.close();
    cout << "[OK] Brake slip samples exported: " << OUT_BRAKE_SAMPLES_FILE 
         << " (" << totalSamples << " samples)\n";
}

void exportBrakeSlipBins(const CarData& car) {
    ofstream out(OUT_BRAKE_SLIP_BINS_FILE);
    if (!out.is_open()) {
        cerr << "Failed to create brake slip bins file\n";
        return;
    }

    out << "wheel_id,wheel_name,slip_bin_center,mean_mu,std_mu,mean_Fx_N,std_Fx_N,count\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        // Bin mu by slip ratio
        vector<BinStats> muStats = computeBinnedStats(
            car.brakeSlipSamples_slip[wheelId],
            car.brakeSlipSamples_mu[wheelId],
            BRAKE_SLIP_MIN, BRAKE_SLIP_MAX, BRAKE_SLIP_BIN_W
        );

        // Bin Fx by slip ratio
        vector<BinStats> fxStats = computeBinnedStats(
            car.brakeSlipSamples_slip[wheelId],
            car.brakeSlipSamples_Fx[wheelId],
            BRAKE_SLIP_MIN, BRAKE_SLIP_MAX, BRAKE_SLIP_BIN_W
        );

        for (size_t i = 0; i < muStats.size(); i++) {
            if (muStats[i].count > 0) {
                out << wheelId << ","
                    << wheelNames[wheelId] << ","
                    << muStats[i].center << ","
                    << muStats[i].mean << ","
                    << muStats[i].stdDev << ","
                    << fxStats[i].mean << ","
                    << fxStats[i].stdDev << ","
                    << muStats[i].count << "\n";
            }
        }
    }

    out.close();
    cout << "[OK] Brake slip bins exported: " << OUT_BRAKE_SLIP_BINS_FILE << "\n";
}

// =========================
// Brake Slip Plot: mu vs Slip Ratio (per wheel)
// =========================

void generateBrakeMuVsSlipPlot(const CarData& car) {
    // Check if we have brake data
    bool hasData = false;
    for (size_t i = 0; i < car.brakeSlipSamples_slip.size(); i++) {
        if (!car.brakeSlipSamples_slip[i].empty()) {
            hasData = true;
            break;
        }
    }

    if (!hasData) {
        cout << "No brake slip data available for plotting.\n";
        return;
    }

    string scriptName = "plot_brake_mu_vs_slip.py";
    ofstream py(scriptName);

    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }

    py << "#!/usr/bin/env python3\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "import numpy as np\n\n";

    py << "# Wheel data\n";
    py << "wheel_names = ['FL', 'FR', 'RL', 'RR']\n";
    py << "wheel_colors = ['blue', 'green', 'red', 'orange']\n\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        py << "# " << wheelNames[wheelId] << " wheel\n";
        py << "slip_" << wheelNames[wheelId] << " = [";
        for (size_t i = 0; i < car.brakeSlipSamples_slip[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_slip[wheelId][i]);
            if (i < car.brakeSlipSamples_slip[wheelId].size() - 1) py << ", ";
        }
        py << "]\n";

        py << "mu_" << wheelNames[wheelId] << " = [";
        for (size_t i = 0; i < car.brakeSlipSamples_mu[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_mu[wheelId][i]);
            if (i < car.brakeSlipSamples_mu[wheelId].size() - 1) py << ", ";
        }
        py << "]\n\n";
    }

    py << "fig, ax = plt.subplots(figsize=(12, 8))\n\n";

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        py << "if len(slip_" << wheelNames[wheelId] << ") > 0:\n";
        py << "    ax.scatter(slip_" << wheelNames[wheelId] << ", mu_" << wheelNames[wheelId] 
           << ", c=wheel_colors[" << wheelId << "], s=3, alpha=0.6, label=wheel_names[" 
           << wheelId << "] + ' (' + str(len(slip_" << wheelNames[wheelId] << ")) + ' pts)', edgecolors='none')\n";
    }

    py << "\nax.set_xlabel('Brake Slip Ratio', fontsize=12, fontweight='bold')\n";
    py << "ax.set_ylabel('Friction Coefficient mu', fontsize=12, fontweight='bold')\n";
    py << "ax.set_title('Brake Slip Analysis: mu vs Slip Ratio - " << car.name << "', fontsize=14, fontweight='bold')\n";
    py << "ax.grid(True, alpha=0.3)\n";
    py << "ax.legend(fontsize=10)\n";
    py << "plt.tight_layout()\n";
    py << "plt.savefig('plot_brake_mu_vs_slip.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_brake_mu_vs_slip.png')\n";
    py << "plt.show()\n";

    py.close();

    cout << "\n✓ Python script generated: " << scriptName << "\n";
    system(("python " + scriptName).c_str());
}

// =========================
// NEW: Brake Slip Plot - mu vs Slip colored by Pressure
// =========================
void generateBrakeMuVsSlipColoredByPressure(const CarData& car) {
    bool hasData = false;
    for (size_t i = 0; i < car.brakeSlipSamples_slip.size(); i++) {
        if (!car.brakeSlipSamples_slip[i].empty()) {
            hasData = true;
            break;
        }
    }

    if (!hasData) {
        cout << "No brake slip data available for plotting.\n";
        return;
    }

    string scriptName = "plot_brake_mu_vs_slip_pressure.py";
    ofstream py(scriptName);

    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }

    py << "#!/usr/bin/env python3\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "import numpy as np\n\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};

    py << "fig, axes = plt.subplots(2, 2, figsize=(16, 12))\n";
    py << "axes = axes.flatten()\n\n";

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        py << "# " << wheelNames[wheelId] << " wheel\n";
        py << "slip_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_slip[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_slip[wheelId][i]);
            if (i < car.brakeSlipSamples_slip[wheelId].size() - 1) py << ", ";
        }
        py << "])\n";

        py << "mu_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_mu[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_mu[wheelId][i]);
            if (i < car.brakeSlipSamples_mu[wheelId].size() - 1) py << ", ";
        }
        py << "])\n";

        py << "pressure_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_pressure[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_pressure[wheelId][i]);
            if (i < car.brakeSlipSamples_pressure[wheelId].size() - 1) py << ", ";
        }
        py << "])\n\n";

        py << "if len(slip_" << wheelNames[wheelId] << ") > 0:\n";
        py << "    scatter = axes[" << wheelId << "].scatter(slip_" << wheelNames[wheelId] 
           << ", mu_" << wheelNames[wheelId] << ", c=pressure_" << wheelNames[wheelId] 
           << ", cmap='plasma', s=3, alpha=0.7, edgecolors='none')\n";
        py << "    axes[" << wheelId << "].set_xlabel('Brake Slip Ratio', fontsize=10, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].set_ylabel('Friction Coefficient mu', fontsize=10, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].set_title('" << wheelNames[wheelId] 
           << " (' + str(len(slip_" << wheelNames[wheelId] << ")) + ' pts)', fontsize=11, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].grid(True, alpha=0.3)\n";
        py << "    cbar = plt.colorbar(scatter, ax=axes[" << wheelId << "])\n";
        py << "    cbar.set_label('Brake Pressure [bar]', fontsize=9)\n\n";
    }

    py << "fig.suptitle('Brake mu vs Slip Ratio (colored by Pressure) - " << car.name 
       << "', fontsize=14, fontweight='bold')\n";
    py << "plt.tight_layout(rect=[0, 0, 1, 0.97])\n";
    py << "plt.savefig('plot_brake_mu_vs_slip_pressure.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_brake_mu_vs_slip_pressure.png')\n";
    py << "plt.show()\n";

    py.close();

    cout << "\n✓ Python script generated: " << scriptName << "\n";
    system(("python " + scriptName).c_str());
}

// =========================
// NEW: Brake Slip Plot - mu vs Slip colored by Speed
// =========================
void generateBrakeMuVsSlipColoredBySpeed(const CarData& car) {
    bool hasData = false;
    for (size_t i = 0; i < car.brakeSlipSamples_slip.size(); i++) {
        if (!car.brakeSlipSamples_slip[i].empty()) {
            hasData = true;
            break;
        }
    }

    if (!hasData) {
        cout << "No brake slip data available for plotting.\n";
        return;
    }

    string scriptName = "plot_brake_mu_vs_slip_speed.py";
    ofstream py(scriptName);

    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }

    py << "#!/usr/bin/env python3\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "import numpy as np\n\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};

    py << "fig, axes = plt.subplots(2, 2, figsize=(16, 12))\n";
    py << "axes = axes.flatten()\n\n";

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        py << "# " << wheelNames[wheelId] << " wheel\n";
        py << "slip_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_slip[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_slip[wheelId][i]);
            if (i < car.brakeSlipSamples_slip[wheelId].size() - 1) py << ", ";
        }
        py << "])\n";

        py << "mu_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_mu[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_mu[wheelId][i]);
            if (i < car.brakeSlipSamples_mu[wheelId].size() - 1) py << ", ";
        }
        py << "])\n";

        py << "speed_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_speed[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_speed[wheelId][i]);
            if (i < car.brakeSlipSamples_speed[wheelId].size() - 1) py << ", ";
        }
        py << "])\n\n";

        py << "if len(slip_" << wheelNames[wheelId] << ") > 0:\n";
        py << "    scatter = axes[" << wheelId << "].scatter(slip_" << wheelNames[wheelId] 
           << ", mu_" << wheelNames[wheelId] << ", c=speed_" << wheelNames[wheelId] 
           << ", cmap='viridis', s=3, alpha=0.7, edgecolors='none')\n";
        py << "    axes[" << wheelId << "].set_xlabel('Brake Slip Ratio', fontsize=10, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].set_ylabel('Friction Coefficient mu', fontsize=10, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].set_title('" << wheelNames[wheelId] 
           << " (' + str(len(slip_" << wheelNames[wheelId] << ")) + ' pts)', fontsize=11, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].grid(True, alpha=0.3)\n";
        py << "    cbar = plt.colorbar(scatter, ax=axes[" << wheelId << "])\n";
        py << "    cbar.set_label('Vehicle Speed [km/h]', fontsize=9)\n\n";
    }

    py << "fig.suptitle('Brake mu vs Slip Ratio (colored by Speed) - " << car.name 
       << "', fontsize=14, fontweight='bold')\n";
    py << "plt.tight_layout(rect=[0, 0, 1, 0.97])\n";
    py << "plt.savefig('plot_brake_mu_vs_slip_speed.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_brake_mu_vs_slip_speed.png')\n";
    py << "plt.show()\n";

    py.close();

    cout << "\n✓ Python script generated: " << scriptName << "\n";
    system(("python " + scriptName).c_str());
}

// =========================
// NEW: Brake Slip Plot - Slip vs Pressure
// =========================
void generateBrakeSlipVsPressure(const CarData& car) {
    bool hasData = false;
    for (size_t i = 0; i < car.brakeSlipSamples_slip.size(); i++) {
        if (!car.brakeSlipSamples_slip[i].empty()) {
            hasData = true;
            break;
        }
    }

    if (!hasData) {
        cout << "No brake slip data available for plotting.\n";
        return;
    }

    string scriptName = "plot_brake_slip_vs_pressure.py";
    ofstream py(scriptName);

    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }

    py << "#!/usr/bin/env python3\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "import numpy as np\n\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};

    py << "fig, axes = plt.subplots(2, 2, figsize=(16, 12))\n";
    py << "axes = axes.flatten()\n\n";

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        py << "# " << wheelNames[wheelId] << " wheel\n";
        py << "slip_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_slip[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_slip[wheelId][i]);
            if (i < car.brakeSlipSamples_slip[wheelId].size() - 1) py << ", ";
        }
        py << "])\n";

        py << "pressure_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_pressure[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_pressure[wheelId][i]);
            if (i < car.brakeSlipSamples_pressure[wheelId].size() - 1) py << ", ";
        }
        py << "])\n";

        py << "mu_" << wheelNames[wheelId] << " = np.array([";
        for (size_t i = 0; i < car.brakeSlipSamples_mu[wheelId].size(); i++) {
            writePythonDouble(py, car.brakeSlipSamples_mu[wheelId][i]);
            if (i < car.brakeSlipSamples_mu[wheelId].size() - 1) py << ", ";
        }
        py << "])\n\n";

        py << "if len(slip_" << wheelNames[wheelId] << ") > 0:\n";
        py << "    scatter = axes[" << wheelId << "].scatter(pressure_" << wheelNames[wheelId] 
           << ", slip_" << wheelNames[wheelId] << ", c=mu_" << wheelNames[wheelId] 
           << ", cmap='coolwarm', s=3, alpha=0.7, edgecolors='none')\n";
        py << "    axes[" << wheelId << "].set_xlabel('Brake Pressure [bar]', fontsize=10, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].set_ylabel('Brake Slip Ratio', fontsize=10, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].set_title('" << wheelNames[wheelId] 
           << " (' + str(len(slip_" << wheelNames[wheelId] << ")) + ' pts)', fontsize=11, fontweight='bold')\n";
        py << "    axes[" << wheelId << "].grid(True, alpha=0.3)\n";
        py << "    cbar = plt.colorbar(scatter, ax=axes[" << wheelId << "])\n";
        py << "    cbar.set_label('Friction Coefficient mu', fontsize=9)\n\n";
    }

    py << "fig.suptitle('Brake Slip Ratio vs Pressure (colored by mu) - " << car.name 
       << "', fontsize=14, fontweight='bold')\n";
    py << "plt.tight_layout(rect=[0, 0, 1, 0.97])\n";
    py << "plt.savefig('plot_brake_slip_vs_pressure.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_brake_slip_vs_pressure.png')\n";
    py << "plt.show()\n";

    py.close();

    cout << "\n✓ Python script generated: " << scriptName << "\n";
    system(("python " + scriptName).c_str());
}

// =========================
// Brake Slip 3D Plot: Slip vs Fx vs Fz (per wheel)
// =========================

void generateBrakeSlipFxFzPlot(const CarData& car) {
    bool hasData = false;
    for (size_t i = 0; i < car.brakeSlipSamples_slip.size(); i++) {
        if (!car.brakeSlipSamples_slip[i].empty()) {
            hasData = true;
            break;
        }
    }

    if (!hasData) {
        cout << "No brake slip data available for plotting.\n";
        return;
    }

    string scriptName = "plot_brake_slip_fx_fz_3d.py";
    ofstream py(scriptName);

    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }

    py << "#!/usr/bin/env python3\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "from mpl_toolkits.mplot3d import Axes3D\n";
    py << "import numpy as np\n\n";

    py << "wheel_names = ['FL', 'FR', 'RL', 'RR']\n";
    py << "wheel_colors = ['blue', 'green', 'red', 'orange']\n\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        py << "# " << wheelNames[wheelId] << " wheel\n";
        py << "slip_" << wheelNames[wheelId] << " = " << vectorToNumpyArray(car.brakeSlipSamples_slip[wheelId]) << "\n";
        py << "fx_" << wheelNames[wheelId] << " = " << vectorToNumpyArray(car.brakeSlipSamples_Fx[wheelId]) << "\n";
        py << "fz_" << wheelNames[wheelId] << " = " << vectorToNumpyArray(car.brakeSlipSamples_Fz[wheelId]) << "\n\n";
    }

    py << "fig = plt.figure(figsize=(14, 10))\n";
    py << "ax = fig.add_subplot(111, projection='3d')\n\n";

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        if (car.brakeSlipSamples_slip[wheelId].empty()) continue;

        py << "if len(slip_" << wheelNames[wheelId] << ") > 0:\n";
        py << "    ax.scatter(slip_" << wheelNames[wheelId] << ", fx_" << wheelNames[wheelId] 
           << ", fz_" << wheelNames[wheelId] << ", c=wheel_colors[" << wheelId 
           << "], s=2, alpha=0.6, label=wheel_names[" << wheelId << "], edgecolors='none')\n";
    }

    py << "\nax.set_xlabel('Brake Slip Ratio', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_ylabel('Fx [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_zlabel('Fz [N]', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_title('Brake Slip: Slip vs Fx vs Fz - " << car.name << "', fontsize=14, fontweight='bold', pad=20)\n";
    py << "ax.legend(fontsize=10)\n";
    py << "ax.view_init(elev=25, azim=45)\n";
    py << "plt.tight_layout()\n";
    py << "plt.savefig('plot_brake_slip_fx_fz_3d.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_brake_slip_fx_fz_3d.png')\n";
    py << "plt.show()\n";

    py.close();

    cout << "\n✓ Python script generated: " << scriptName << "\n";
    system(("python " + scriptName).c_str());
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
    
    cout << "\n-====================================================================¬\n";
    cout << "|  Fx vs Slip Ratio at Speed   " << fixed << setprecision(1) << actualSpeed << " km/h" 
         << string(28 - to_string((int)actualSpeed).length(), ' ') << "|\n";
    cout << "|====================================================================|\n";
    
    // ASCII plot (30 rows)
    const int plotHeight = 25;
    const int plotWidth = 60;
    
    for (int row = 0; row < plotHeight; row++) {
        double fx = maxFx - (row * fxRange / (plotHeight - 1));
        
        cout << "| " << setw(6) << (int)fx << " N -";
        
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
            
            cout << (hasPoint ? "*" : " ");
        }
        
        cout << "-|\n";
    }
    
    cout << "|        L";
    for (int i = 0; i < plotWidth; i++) cout << "|";
    cout << "-|\n";
    
    cout << "|          ";
    double slipMin = *min_element(slipValues.begin(), slipValues.end());
    double slipMax = *max_element(slipValues.begin(), slipValues.end());
    cout << fixed << setprecision(2) << slipMin << string(plotWidth - 15, ' ') 
         << slipMax << " (slip ratio)  |\n";
    
    cout << "|====================================================================|\n";
    cout << "|  Data points: " << slipValues.size() << string(52 - to_string(slipValues.size()).length(), ' ') << "|\n";
    
    // Find peak Fx
    auto maxIt = max_element(fxValues.begin(), fxValues.end());
    size_t maxIdx = distance(fxValues.begin(), maxIt);
    cout << "|  Peak Fx: " << (int)*maxIt << " N at slip ratio " << setprecision(3) 
         << slipValues[maxIdx] << string(24 - to_string((int)*maxIt).length(), ' ') << "|\n";
    
    cout << "L====================================================================-\n";
    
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
    
    cout << "\n? Python script generated: " << scriptName << "\n";
    cout << "? Plot will be saved as: " << imageName << "\n\n";
    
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
    
    pyScript << "A1 = " << car1.totalDrag.A << "\n";
    pyScript << "B1 = " << car1.totalDrag.B << "\n";
    pyScript << "C1 = " << car1.totalDrag.C << "\n\n";
    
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
    
    pyScript << "A2 = " << car2.totalDrag.A << "\n";
    pyScript << "B2 = " << car2.totalDrag.B << "\n";
    pyScript << "C2 = " << car2.totalDrag.C << "\n\n";
    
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
    pyScript << "ax1.set_ylabel('Total Drag Force [N]', fontsize=12, fontweight='bold')\n";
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
    
    cout << "\n? Python script generated: " << scriptName << "\n";
    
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
    
    // Total drag coefficients
    pyScript << "# Total drag coefficients\n";
    pyScript << "A = " << car.totalDrag.A << "\n";
    pyScript << "B = " << car.totalDrag.B << "\n";
    pyScript << "C = " << car.totalDrag.C << "\n";
    pyScript << "num_points = " << car.totalDrag.numPoints << "\n";
    pyScript << "timestamp = '" << car.totalDrag.timestamp << "'\n\n";
    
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
    pyScript << "    curve_label = f'Fit: F = {A:.2f} + {B:.4f}*v + {C:.6f}*v2'\n\n";
    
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
    pyScript << "ax1.set_ylabel('Total Drag Force [N]', fontsize=12, fontweight='bold')\n";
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
    
    cout << "\n[OK] Python script generated: " << scriptName << "\n";
    cout << "     Plot will be saved as: plot_coastdown_data.png\n\n";
    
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
// UNIFIED Comparison Helper (eliminates ~300 lines of duplicate code)
// =========================

enum ComparisonMethod { OLD_METHOD, NEW_METHOD };
enum ComparisonType { FX_VS_SLIP, MU_VS_SLIP };

void generateComparisonPlot(const CarData& car1, const CarData& car2, 
                            ComparisonMethod method, ComparisonType type) {
    // Select data source based on method
    const auto& slip1_src = (method == OLD_METHOD) ? car1.slipRelSamples_slip : car1.slipRLSamples_slip;
    const auto& fx1_src = (method == OLD_METHOD) ? car1.slipRelSamples_Fx : car1.slipRLSamples_Fx;
    const auto& fz1_src = (method == OLD_METHOD) ? car1.slipRelSamples_Fz : car1.slipRLSamples_Fz;
    
    const auto& slip2_src = (method == OLD_METHOD) ? car2.slipRelSamples_slip : car2.slipRLSamples_slip;
    const auto& fx2_src = (method == OLD_METHOD) ? car2.slipRelSamples_Fx : car2.slipRLSamples_Fx;
    const auto& fz2_src = (method == OLD_METHOD) ? car2.slipRelSamples_Fz : car2.slipRLSamples_Fz;
    
    // Check data availability
    bool needsFz = (type == MU_VS_SLIP);
    if (slip1_src.empty() && slip2_src.empty()) {
        cout << "No data available for either car\n";
        return;
    }
    if (needsFz && ((fz1_src.empty() || slip1_src.empty()) && (fz2_src.empty() || slip2_src.empty()))) {
        cout << "No Fz data available for either car\n";
        return;
    }
    
    // Prepare data (Fx or mu)
    vector<double> data1, slip1_filtered, data2, slip2_filtered;
    
    // Car 1
    for (size_t i = 0; i < slip1_src.size(); i++) {
        double slip = slip1_src[i];
        double fx = (i < fx1_src.size()) ? fx1_src[i] : 0.0;
        double fz = (i < fz1_src.size()) ? fz1_src[i] : 0.0;
        
        if (!isfinite(slip) || !isfinite(fx)) continue;
        if (needsFz && (fz < 100.0 || !isfinite(fz))) continue;
        
        slip1_filtered.push_back(slip);
        data1.push_back((type == MU_VS_SLIP) ? (fx / fz) : fx);
    }
    
    // Car 2
    for (size_t i = 0; i < slip2_src.size(); i++) {
        double slip = slip2_src[i];
        double fx = (i < fx2_src.size()) ? fx2_src[i] : 0.0;
        double fz = (i < fz2_src.size()) ? fz2_src[i] : 0.0;
        
        if (!isfinite(slip) || !isfinite(fx)) continue;
        if (needsFz && (fz < 100.0 || !isfinite(fz))) continue;
        
        slip2_filtered.push_back(slip);
        data2.push_back((type == MU_VS_SLIP) ? (fx / fz) : fx);
    }
    
    if (data1.empty() && data2.empty()) {
        cout << "No valid data for either car\n";
        return;
    }
    
    // Generate file names and labels
    string methodStr = (method == OLD_METHOD) ? "" : "_rl";
    string typeStr = (type == MU_VS_SLIP) ? "mu" : "fx";
    string scriptName = "plot_" + typeStr + "_vs_slip" + methodStr + "_comparison_all_speeds.py";
    string outputFile = scriptName;
    outputFile.replace(outputFile.find(".py"), 3, ".png");
    
    string methodLabel = (method == OLD_METHOD) ? "" : " (Loaded Radius)";
    string yLabel = (type == MU_VS_SLIP) ? "Friction Coefficient mu [-]" : "Longitudinal Force Fx [N per tire]";
    string xLabel = "Slip Ratio" + methodLabel;
    string plotTitle = ((type == MU_VS_SLIP) ? "mu (Fx/Fz)" : "Fx") + string(" vs Slip") + methodLabel + " Comparison - All Speeds";
    
    // Generate Python script
    ofstream py(scriptName);
    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }
    
    py << "#!/usr/bin/env python3\\nimport matplotlib.pyplot as plt\\nimport numpy as np\\n\\n";
    py << "# " << car1.name << " data" << methodLabel << "\\n";
    py << "slip1 = [";
    for (size_t i = 0; i < slip1_filtered.size(); i++) {
        py << slip1_filtered[i];
        if (i < slip1_filtered.size() - 1) py << ", ";
    }
    py << "]\\n" << typeStr << "1 = [";
    for (size_t i = 0; i < data1.size(); i++) {
        py << data1[i];
        if (i < data1.size() - 1) py << ", ";
    }
    py << "]\\n\\n# " << car2.name << " data" << methodLabel << "\\n";
    py << "slip2 = [";
    for (size_t i = 0; i < slip2_filtered.size(); i++) {
        py << slip2_filtered[i];
        if (i < slip2_filtered.size() - 1) py << ", ";
    }
    py << "]\\n" << typeStr << "2 = [";
    for (size_t i = 0; i < data2.size(); i++) {
        py << data2[i];
        if (i < data2.size() - 1) py << ", ";
    }
    py << "]\\n\\nfig, ax = plt.subplots(figsize=(14, 10))\\n\\n";
    py << "if slip1 and " << typeStr << "1:\\n";
    py << "    ax.scatter(slip1, " << typeStr << "1, c='blue', s=3, alpha=0.5, label='" 
       << car1.name << " (' + str(len(slip1)) + ' points)', edgecolors='none')\\n";
    py << "if slip2 and " << typeStr << "2:\\n";
    py << "    ax.scatter(slip2, " << typeStr << "2, c='red', s=3, alpha=0.5, label='" 
       << car2.name << " (' + str(len(slip2)) + ' points)', edgecolors='none')\\n\\n";
    py << "ax.grid(True, alpha=0.3)\\n";
    py << "ax.set_xlabel('" << xLabel << "', fontsize=12, fontweight='bold')\\n";
    py << "ax.set_ylabel('" << yLabel << "', fontsize=12, fontweight='bold')\\n";
    py << "ax.set_title('" << plotTitle << "', fontsize=14, fontweight='bold')\\n";
    py << "ax.legend(fontsize=10)\\n\\n";
    py << "plt.tight_layout()\\nplt.savefig('" << outputFile << "', dpi=300, bbox_inches='tight')\\n";
    py << "print('Plot saved as: " << outputFile << "')\\nplt.show()\\n";
    py.close();
    
    cout << "\\n? Python script generated: " << scriptName << "\\n";
    cout << "  Car 1 (" << car1.name << "): " << data1.size() << " points\\n";
    cout << "  Car 2 (" << car2.name << "): " << data2.size() << " points\\n";
    
    system(("python " + scriptName).c_str());
}

// =========================
// Compare Fx vs Slip - All Speeds (OLD Method)
// =========================

void compareFxVsSlipAllSpeeds(const CarData& car1, const CarData& car2) {
    generateComparisonPlot(car1, car2, OLD_METHOD, FX_VS_SLIP);
}

// =========================
// Compare Fx vs Slip - All Speeds (LOADED RADIUS Method)
// =========================

void compareFxVsSlipAllSpeedsRL(const CarData& car1, const CarData& car2) {
    generateComparisonPlot(car1, car2, NEW_METHOD, FX_VS_SLIP);
}

// =========================
// Compare mu vs Slip - All Speeds (OLD Method)
// =========================

void compareMuVsSlipAllSpeeds(const CarData& car1, const CarData& car2) {
    generateComparisonPlot(car1, car2, OLD_METHOD, MU_VS_SLIP);
}

// =========================
// Compare mu vs Slip - All Speeds (LOADED RADIUS Method)
// =========================

void compareMuVsSlipAllSpeedsRL(const CarData& car1, const CarData& car2) {
    generateComparisonPlot(car1, car2, NEW_METHOD, MU_VS_SLIP);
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
             h.find("gps") != string::npos || h.find("racebox") != string::npos ||
             h.find("v_front") != string::npos || h.find("v_rear") != string::npos ||
             h == "speed_ref_kph" || h == "speed_est_kph")) {
            speedGroup.channelNames.push_back(h);
            speedGroup.columnIndices.push_back(i);
        }
    }
    if (!speedGroup.channelNames.empty()) groups.push_back(speedGroup);
    
    // Group 2: Acceleration
    ChannelGroup accelGroup;
    accelGroup.groupName = "Acceleration";
    accelGroup.unit = "m/s2 or g";
    accelGroup.ylabel = "Acceleration";
    for (size_t i = 0; i < header.size(); i++) {
        string h = header[i];
        if ((h.find("accelerometer") != string::npos || h.find("accel") != string::npos ||
             h == "ax" || h.find("ax_") != string::npos ||
             h == "accel_est_mps2") && 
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
    
    cout << "\n? Python script generated: " << scriptName << "\n";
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
        cout << "\n-====================================================================¬\n";
        cout << "|                     Telemetry Viewer                               |\n";
        cout << "|====================================================================|\n";
        cout << "|  1. View single input file                                         |\n";
        cout << "|  2. View single output file (samples)                              |\n";
        cout << "|  3. Compare two input files                                        |\n";
        cout << "|  4. Compare two output files                                       |\n";
        cout << "|  0. Back to main menu                                              |\n";
        cout << "L====================================================================-\n";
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
// Compute Reference Speed and Save to New File
// =========================
// Runs the 2-state KF + RTS smoother on the selected input file and writes a copy
// with an additional "speed_ref_kph" column containing the smoothed reference speed.
// The output file is saved as <basename>_with_ref_speed.csv in the input_files/ directory.

void computeReferenceSpeedAndSave(const string& inputFilePath) {
    cout << "\n=== Compute Reference Speed ===\n";
    cout << "File: " << inputFilePath << "\n\n";

    // ---- Read header ----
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

    int cTime       = findColByKey(header, { "Time" });
    int cAx         = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax" });
    int cFL         = findColByKey(header, { "front_left_speed" });
    int cFR         = findColByKey(header, { "front_right_speed" });
    int cRL         = findColByKey(header, { "rear_left_speed" });
    int cRR         = findColByKey(header, { "rear_right_speed" });
    int cGPSSpeed   = findColByKey(header, { "speed_gps", "gps_speed" });
    int cRaceboxSpeed = findColByKey(header, { "speed_racebox" });
    int cBrakeFront = findColByKey(header, { "front_brake_pressure", "brake_front" });
    int cBrakeRear  = findColByKey(header, { "rear_brake_pressure", "brake_rear" });
    int cRefSpeed   = findColByKey(header, { "speed_ref_kph" });

    if (cTime < 0) {
        cerr << "Error: Missing Time column\n";
        return;
    }
    if (cAx < 0) {
        cerr << "Error: Missing accelerometer column (required for KF)\n";
        return;
    }

    if (cRefSpeed >= 0) {
        cout << "[INFO] Column 'speed_ref_kph' already exists in this file.\n";
        cout << "       This file already has a precomputed reference speed.\n";
        cout << "       No action taken.\n";
        in.close();
        return;
    }

    bool hasWheelSpeeds = (cFL >= 0 && cFR >= 0 && cRL >= 0 && cRR >= 0);
    bool hasGPSSpeed    = (cGPSSpeed >= 0);
    bool hasRaceboxSpeed = (cRaceboxSpeed >= 0);
    bool hasBrakeFront  = (cBrakeFront >= 0);
    bool hasBrakeRear   = (cBrakeRear >= 0);

    if (!hasGPSSpeed && !hasRaceboxSpeed && !hasWheelSpeeds) {
        cerr << "Error: No speed measurement channel found (need GPS, racebox, or wheel speeds)\n";
        in.close();
        return;
    }

    // ---- Read all rows (raw strings for output) + sparse channels for KF ----
    vector<vector<string>> allRows;
    SparseChannel sparseAx, sparseFL, sparseFR, sparseRL, sparseRR;
    SparseChannel sparseGpsSpeed, sparseRaceboxSpeed;
    SparseChannel sparseBrakeFront, sparseBrakeRear;

    double t0_ms = 0.0;
    bool haveT0 = false;
    double tMin = 1e30, tMax = -1e30;

    while (getline(in, line)) {
        if (line.empty()) continue;
        vector<string> row = parseCSVLine(line);
        allRows.push_back(row);

        if (cTime >= (int)row.size()) continue;
        double timeVal = 0;
        if (!toDouble(row[cTime], timeVal)) continue;

        if (!haveT0) { t0_ms = timeVal; haveT0 = true; }
        double tsec = (timeVal - t0_ms) / 1000.0;
        tMin = min(tMin, tsec);
        tMax = max(tMax, tsec);

        double tmp;
        if (cAx >= 0 && cAx < (int)row.size() && toDouble(row[cAx], tmp)) {
            double ax = tmp;
            if (ACCEL_INPUT_IS_G) ax *= G_MPS2;
            sparseAx.addSample(tsec, ax);
        }
        if (hasWheelSpeeds) {
            auto toKph = [](double s) -> double {
                return SPEED_INPUT_IS_KPH ? s : s * MPS_TO_KPH;
            };
            if (cFL >= 0 && cFL < (int)row.size() && toDouble(row[cFL], tmp))
                sparseFL.addSample(tsec, toKph(tmp));
            if (cFR >= 0 && cFR < (int)row.size() && toDouble(row[cFR], tmp))
                sparseFR.addSample(tsec, toKph(tmp));
            if (cRL >= 0 && cRL < (int)row.size() && toDouble(row[cRL], tmp))
                sparseRL.addSample(tsec, toKph(tmp));
            if (cRR >= 0 && cRR < (int)row.size() && toDouble(row[cRR], tmp))
                sparseRR.addSample(tsec, toKph(tmp));
        }
        if (hasGPSSpeed && cGPSSpeed < (int)row.size() && toDouble(row[cGPSSpeed], tmp))
            sparseGpsSpeed.addSample(tsec, tmp);
        if (hasRaceboxSpeed && cRaceboxSpeed < (int)row.size() && toDouble(row[cRaceboxSpeed], tmp))
            sparseRaceboxSpeed.addSample(tsec, tmp);
        if (hasBrakeFront && cBrakeFront < (int)row.size() && toDouble(row[cBrakeFront], tmp))
            sparseBrakeFront.addSample(tsec, tmp);
        if (hasBrakeRear && cBrakeRear < (int)row.size() && toDouble(row[cBrakeRear], tmp))
            sparseBrakeRear.addSample(tsec, tmp);
    }
    in.close();

    if (allRows.empty() || tMax <= tMin) {
        cerr << "Error: No valid data in file\n";
        return;
    }

    cout << "Loaded " << allRows.size() << " rows.\n";

    // ---- Auto-detect sample rate ----
    double sampleRate = INTERPOLATION_SAMPLE_RATE_HZ;
    if (AUTO_DETECT_SAMPLE_RATE && !sparseAx.empty() && sparseAx.times.size() > 1) {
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
    cout << "Sample rate: " << fixed << setprecision(1) << sampleRate << " Hz\n";

    // ---- GPS / Racebox delay correction (same as main processing loop) ----
    if (ENABLE_GPS_DELAY_AUTO_SYNC && hasGPSSpeed && !sparseGpsSpeed.empty() &&
        sparseGpsSpeed.times.size() >= (size_t)GPS_DELAY_MIN_SAMPLES) {
        vector<double> testGrid = generateUniformTimeGrid(tMin, tMax, sampleRate);
        vector<double> wheelRef, axRef, gpsTest;
        if (hasWheelSpeeds && !sparseFL.empty() && !sparseFR.empty()) {
            auto fl = interpolateSparseChannel(sparseFL, testGrid, 0.0);
            auto fr = interpolateSparseChannel(sparseFR, testGrid, 0.0);
            wheelRef.resize(testGrid.size());
            for (size_t i = 0; i < testGrid.size(); i++) wheelRef[i] = 0.5 * (fl[i] + fr[i]);
        }
        if (!sparseAx.empty()) axRef = interpolateSparseChannel(sparseAx, testGrid, 0.0);
        gpsTest = interpolateSparseChannel(sparseGpsSpeed, testGrid, 0.0);

        vector<bool> cleanMask(testGrid.size(), true);
        if (hasBrakeFront || hasBrakeRear) {
            auto bfI = interpolateSparseChannel(sparseBrakeFront, testGrid, 0.0);
            auto brI = interpolateSparseChannel(sparseBrakeRear,  testGrid, 0.0);
            for (size_t i = 0; i < testGrid.size(); i++) {
                if (bfI[i] > BRAKE_PRESSURE_ON_THRESHOLD || brI[i] > BRAKE_PRESSURE_ON_THRESHOLD)
                    cleanMask[i] = false;
            }
        }
        int delaySamples = estimateGpsDelaySamples(wheelRef, gpsTest, axRef, sampleRate, cleanMask);
        double delaySeconds = delaySamples / sampleRate;
        if (fabs(delaySeconds) >= 0.01) {
            for (size_t i = 0; i < sparseGpsSpeed.times.size(); i++)
                sparseGpsSpeed.times[i] -= delaySeconds;
            cout << "[OK] GPS delay corrected: " << setprecision(3) << -delaySeconds << " s\n";
        }
    }

    if (ENABLE_GPS_DELAY_AUTO_SYNC && hasRaceboxSpeed && !sparseRaceboxSpeed.empty() &&
        sparseRaceboxSpeed.times.size() >= (size_t)GPS_DELAY_MIN_SAMPLES) {
        vector<double> testGrid = generateUniformTimeGrid(tMin, tMax, sampleRate);
        vector<double> wheelRef, axRef, raceboxTest;
        if (hasWheelSpeeds && !sparseFL.empty() && !sparseFR.empty()) {
            auto fl = interpolateSparseChannel(sparseFL, testGrid, 0.0);
            auto fr = interpolateSparseChannel(sparseFR, testGrid, 0.0);
            wheelRef.resize(testGrid.size());
            for (size_t i = 0; i < testGrid.size(); i++) wheelRef[i] = 0.5 * (fl[i] + fr[i]);
        }
        if (!sparseAx.empty()) axRef = interpolateSparseChannel(sparseAx, testGrid, 0.0);
        raceboxTest = interpolateSparseChannel(sparseRaceboxSpeed, testGrid, 0.0);

        vector<bool> cleanMask(testGrid.size(), true);
        if (hasBrakeFront || hasBrakeRear) {
            auto bfI = interpolateSparseChannel(sparseBrakeFront, testGrid, 0.0);
            auto brI = interpolateSparseChannel(sparseBrakeRear,  testGrid, 0.0);
            for (size_t i = 0; i < testGrid.size(); i++) {
                if (bfI[i] > BRAKE_PRESSURE_ON_THRESHOLD || brI[i] > BRAKE_PRESSURE_ON_THRESHOLD)
                    cleanMask[i] = false;
            }
        }
        int delaySamples = estimateGpsDelaySamples(wheelRef, raceboxTest, axRef, sampleRate, cleanMask);
        double delaySeconds = delaySamples / sampleRate;
        if (fabs(delaySeconds) >= 0.01) {
            for (size_t i = 0; i < sparseRaceboxSpeed.times.size(); i++)
                sparseRaceboxSpeed.times[i] -= delaySeconds;
            cout << "[OK] Racebox speed delay corrected: " << setprecision(3) << -delaySeconds << " s\n";
        }
    }

    // ---- Interpolate to uniform grid ----
    vector<double> uniformTime = generateUniformTimeGrid(tMin, tMax, sampleRate);
    vector<double> ax_mps2    = interpolateSparseChannel(sparseAx, uniformTime, 0.0);
    vector<double> wfl_kph    = hasWheelSpeeds ? interpolateSparseChannel(sparseFL, uniformTime, 0.0)
                                               : vector<double>(uniformTime.size(), 0.0);
    vector<double> wfr_kph    = hasWheelSpeeds ? interpolateSparseChannel(sparseFR, uniformTime, 0.0)
                                               : vector<double>(uniformTime.size(), 0.0);
    vector<double> wrl_kph    = hasWheelSpeeds ? interpolateSparseChannel(sparseRL, uniformTime, 0.0)
                                               : vector<double>(uniformTime.size(), 0.0);
    vector<double> wrr_kph    = hasWheelSpeeds ? interpolateSparseChannel(sparseRR, uniformTime, 0.0)
                                               : vector<double>(uniformTime.size(), 0.0);
    vector<double> gps_kph    = hasGPSSpeed    ? interpolateSparseChannel(sparseGpsSpeed, uniformTime, 0.0)
                                               : vector<double>(uniformTime.size(), 0.0);
    vector<double> racebox_kph = hasRaceboxSpeed ? interpolateSparseChannel(sparseRaceboxSpeed, uniformTime, 0.0)
                                                 : vector<double>(uniformTime.size(), 0.0);
    vector<double> brake_front = interpolateSparseChannel(sparseBrakeFront, uniformTime, 0.0);
    vector<double> brake_rear  = interpolateSparseChannel(sparseBrakeRear,  uniformTime, 0.0);

    // ---- KF + RTS smoother (2-state: [v, b_a]) ----
    cout << "Running KF + RTS smoother...\n";
    vector<KFStep> kfHistory;
    kfHistory.reserve(uniformTime.size());

    double kf_v   = 0.0, kf_b   = 0.0;
    double kf_P00 = KF_SPEED_INITIAL_P, kf_P01 = 0.0, kf_P11 = KF_ACCEL_BIAS_INITIAL_P;
    bool kf_initialized = false;
    const double R_base = KF_SPEED_MEAS_NOISE_MPS * KF_SPEED_MEAS_NOISE_MPS;

    for (size_t i = 0; i < uniformTime.size(); i++) {
        double dt_step = (i > 0) ? (uniformTime[i] - uniformTime[i-1])
                                 : (1.0 / sampleRate);
        double ax = isfinite(ax_mps2[i]) ? ax_mps2[i] : 0.0;

        bool isBrakingNow = (brake_front[i] > BRAKE_PRESSURE_ON_THRESHOLD ||
                             brake_rear[i]  > BRAKE_PRESSURE_ON_THRESHOLD);

        double vMeas_mps = 0.0;
        bool hasMeas = false;
        if (USE_RACEBOX_SPEED_FOR_BRAKE_REF && hasRaceboxSpeed &&
            i < racebox_kph.size() && isfinite(racebox_kph[i])) {
            vMeas_mps = racebox_kph[i] * KPH_TO_MPS;
            hasMeas = true;
        } else if (hasGPSSpeed && i < gps_kph.size() && isfinite(gps_kph[i])) {
            vMeas_mps = gps_kph[i] * KPH_TO_MPS;
            hasMeas = true;
        } else if (hasWheelSpeeds) {
            double vFront_kph = 0.5 * (wfl_kph[i] + wfr_kph[i]);
            double vRear_kph  = 0.5 * (wrl_kph[i] + wrr_kph[i]);
            if (isfinite(vFront_kph) && isfinite(vRear_kph)) {
                vMeas_mps = max(vFront_kph, vRear_kph) * KPH_TO_MPS;
                hasMeas = true;
            }
        }

        if (!kf_initialized && hasMeas && vMeas_mps > 0.0) {
            kf_v   = vMeas_mps;
            kf_b   = 0.0;
            kf_P00 = KF_SPEED_INITIAL_P;
            kf_P01 = 0.0;
            kf_P11 = KF_ACCEL_BIAS_INITIAL_P;
            kf_initialized = true;
        }

        KFStep step{};
        if (!kf_initialized) {
            step.v_pred  = 0.0; step.b_pred  = 0.0;
            step.P00_pred = KF_SPEED_INITIAL_P; step.P01_pred = 0.0;
            step.P11_pred = KF_ACCEL_BIAS_INITIAL_P;
            step.v_filt  = 0.0; step.b_filt  = 0.0;
            step.P00_filt = KF_SPEED_INITIAL_P; step.P01_filt = 0.0;
            step.P11_filt = KF_ACCEL_BIAS_INITIAL_P;
            step.dt_used  = 0.0;
            kfHistory.push_back(step);
            continue;
        }

        double pred_dt = (dt_step > 0 && dt_step < 0.2) ? dt_step : 0.0;
        step.dt_used = pred_dt;
        step.v_pred = max(0.0, kf_v + (ax - kf_b) * pred_dt);
        step.b_pred = kf_b;

        double dt2    = pred_dt * pred_dt;
        step.P00_pred = kf_P00 - 2.0 * kf_P01 * pred_dt + kf_P11 * dt2;
        step.P01_pred = kf_P01 - kf_P11 * pred_dt;
        step.P11_pred = kf_P11;
        double q_v    = KF_SPEED_PROCESS_NOISE_MPS2 * KF_SPEED_PROCESS_NOISE_MPS2 * dt2;
        double q_b    = KF_ACCEL_BIAS_NOISE_DENS * KF_ACCEL_BIAS_NOISE_DENS * pred_dt;
        step.P00_pred += q_v;
        step.P11_pred += q_b;
        step.P00_pred = max(step.P00_pred, 1e-6);
        step.P11_pred = max(step.P11_pred, 1e-6);

        if (hasMeas && isfinite(vMeas_mps)) {
            double innovation = vMeas_mps - step.v_pred;
            double S = step.P00_pred + R_base;
            double R_meas = R_base;
            if (isBrakingNow && fabs(innovation) > KF_ADAPTIVE_R_INNOV_GATE * sqrt(S)) {
                R_meas = R_base * KF_ADAPTIVE_R_BRAKING_MULT;
                S = step.P00_pred + R_meas;
            }
            double K0 = step.P00_pred / S;
            double K1 = step.P01_pred / S;
            step.v_filt = max(0.0, step.v_pred + K0 * innovation);
            step.b_filt = step.b_pred + K1 * innovation;
            step.P00_filt = (1.0 - K0) * step.P00_pred;
            step.P01_filt = (1.0 - K0) * step.P01_pred;
            step.P11_filt = step.P11_pred - K1 * step.P01_pred;
        } else {
            step.v_filt   = step.v_pred;
            step.b_filt   = step.b_pred;
            step.P00_filt = step.P00_pred;
            step.P01_filt = step.P01_pred;
            step.P11_filt = step.P11_pred;
        }
        step.P00_filt = max(step.P00_filt, 1e-6);
        step.P11_filt = max(step.P11_filt, 1e-6);

        kf_v   = step.v_filt;
        kf_b   = step.b_filt;
        kf_P00 = step.P00_filt;
        kf_P01 = step.P01_filt;
        kf_P11 = step.P11_filt;
        kfHistory.push_back(step);
    }

    // RTS backward smoother
    vector<double> vRefSmoothed_mps;
    rtsSmooth(kfHistory, vRefSmoothed_mps);

    // Wheel-speed lower-bound clamp
    for (size_t i = 0; i < uniformTime.size() && i < vRefSmoothed_mps.size(); i++) {
        if (hasWheelSpeeds) {
            double bfC = brake_front[i], brC = brake_rear[i];
            if (bfC > BRAKE_PRESSURE_ON_THRESHOLD || brC > BRAKE_PRESSURE_ON_THRESHOLD) {
                double vFrontKph = 0.5 * (wfl_kph[i] + wfr_kph[i]);
                double vRearKph  = 0.5 * (wrl_kph[i] + wrr_kph[i]);
                double vWheelMax = max(vFrontKph, vRearKph) * KPH_TO_MPS;
                if (isfinite(vWheelMax) &&
                    vRefSmoothed_mps[i] < vWheelMax - KF_WHEEL_CLAMP_MARGIN_MPS) {
                    vRefSmoothed_mps[i] = vWheelMax;
                }
            }
        }
    }

    // Convert to km/h (on uniform grid)
    vector<double> vRefKph(uniformTime.size());
    for (size_t i = 0; i < uniformTime.size(); i++) {
        vRefKph[i] = vRefSmoothed_mps[i] * MPS_TO_KPH;
    }

    cout << "KF+RTS complete. Interpolating back to original timestamps...\n";

    // ---- Map uniform-grid result back to original rows by nearest-neighbour ----
    // Original timestamps are recovered from allRows
    vector<double> origTimes(allRows.size(), 0.0);
    {
        double t0_orig = 0.0;
        bool gotT0 = false;
        for (size_t i = 0; i < allRows.size(); i++) {
            const auto& row = allRows[i];
            if (cTime >= (int)row.size()) continue;
            double tv = 0;
            if (!toDouble(row[cTime], tv)) continue;
            if (!gotT0) { t0_orig = tv; gotT0 = true; }
            origTimes[i] = (tv - t0_orig) / 1000.0;
        }
    }

    // Interpolate vRefKph from uniform grid to original timestamps
    SparseChannel sparseRef;
    for (size_t i = 0; i < uniformTime.size(); i++) {
        sparseRef.addSample(uniformTime[i], vRefKph[i]);
    }
    vector<double> refForRows = interpolateSparseChannel(sparseRef, origTimes, 0.0);

    // ---- Write output file ----
    size_t lastSlash = inputFilePath.find_last_of("/\\");
    size_t lastDot   = inputFilePath.find_last_of(".");
    string baseName  = inputFilePath.substr(lastSlash + 1, lastDot - lastSlash - 1);
    string outputFilePath = string(INPUT_FILES_DIR) + "/" + baseName + "_with_ref_speed.csv";

    cout << "Writing output file: " << outputFilePath << "\n";

    ofstream out(outputFilePath);
    if (!out.is_open()) {
        cerr << "Error: Cannot create output file: " << outputFilePath << "\n";
        return;
    }

    // Header: original columns + speed_ref_kph
    for (size_t i = 0; i < header.size(); i++) {
        out << formatCSVField(header[i]);
        if (i < header.size() - 1) out << ",";
    }
    out << ",speed_ref_kph\n";

    // Data rows
    for (size_t i = 0; i < allRows.size(); i++) {
        const auto& row = allRows[i];
        for (size_t col = 0; col < row.size(); col++) {
            out << formatCSVField(row[col]);
            if (col < row.size() - 1) out << ",";
        }
        // Append reference speed (6 decimal places for precision)
        double refVal = (i < refForRows.size()) ? refForRows[i] : 0.0;
        out << "," << fixed << setprecision(6) << refVal << "\n";
    }
    out.close();

    cout << "\n-====================================================================¬\n";
    cout << "|  REFERENCE SPEED FILE SAVED SUCCESSFULLY                           |\n";
    cout << "|====================================================================|\n";
    cout << "|  Original:  " << left << setw(55) << (baseName + inputFilePath.substr(lastDot)) << "|\n";
    cout << "|  Output:    " << setw(55) << (baseName + "_with_ref_speed.csv") << "|\n";
    cout << "|  Column:    speed_ref_kph (KF+RTS smoothed, km/h)                  |\n";
    cout << "|  Rows:      " << setw(55) << to_string(allRows.size()) << "|\n";
    cout << "L====================================================================-\n\n";
    cout << "Use the output file as input for brake slip analysis.\n";
    cout << "The program will detect 'speed_ref_kph' and skip re-computing the KF.\n";
}

// =========================
// Method 3 Speed & Acceleration Estimation (SAE 2002-01-2229)
// =========================
// Estimates vehicle speed by differentiating the fastest (non-locked) wheel speed to obtain
// vehicle acceleration, then integrating from GPS/Racebox anchor speed.
// Produces speed_est_kph and accel_est_mps2 columns.
// Output file: <basename>_with_speed_est.csv
void computeWheelDiffSpeedAndSave(const string& inputFilePath) {
    cout << "\n=== Method 3 Speed & Acceleration Estimation (SAE 2002-01-2229) ===\n";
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

    int cTime         = findColByKey(header, { "Time" });
    int cAx           = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax" });
    int cFL           = findColByKey(header, { "front_left_speed" });
    int cFR           = findColByKey(header, { "front_right_speed" });
    int cRL           = findColByKey(header, { "rear_left_speed" });
    int cRR           = findColByKey(header, { "rear_right_speed" });
    int cGPSSpeed     = findColByKey(header, { "speed_gps", "gps_speed" });
    int cRaceboxSpeed = findColByKey(header, { "speed_racebox" });
    int cBrakeFront   = findColByKey(header, { "front_brake_pressure", "brake_front" });
    int cBrakeRear    = findColByKey(header, { "rear_brake_pressure", "brake_rear" });
    int cSpeedEst     = findColByKey(header, { "speed_est_kph" });
    int cAccelEst     = findColByKey(header, { "accel_est_mps2" });

    if (cTime < 0) {
        cerr << "Error: Missing Time column\n";
        return;
    }

    bool hasWheelSpeeds  = (cFL >= 0 && cFR >= 0 && cRL >= 0 && cRR >= 0);
    bool hasGPSSpeed     = (cGPSSpeed >= 0);
    bool hasRaceboxSpeed = (cRaceboxSpeed >= 0);
    bool hasBrakeFront   = (cBrakeFront >= 0);
    bool hasBrakeRear    = (cBrakeRear >= 0);

    if (!hasWheelSpeeds && !hasGPSSpeed && !hasRaceboxSpeed) {
        cerr << "Error: No speed channel found (need wheel speeds or GPS/Racebox speed)\n";
        in.close();
        return;
    }

    if (cSpeedEst >= 0 || cAccelEst >= 0) {
        cout << "[INFO] Column 'speed_est_kph' or 'accel_est_mps2' already exists in this file.\n";
        cout << "       No action taken.\n";
        in.close();
        return;
    }

    // Read all rows
    vector<vector<string>> allRows;
    SparseChannel sparseAx, sparseFL, sparseFR, sparseRL, sparseRR;
    SparseChannel sparseGpsSpeed, sparseRaceboxSpeed;
    SparseChannel sparseBrakeFront, sparseBrakeRear;

    double t0_ms = 0.0;
    bool haveT0  = false;
    double tMin  = 1e30, tMax = -1e30;

    while (getline(in, line)) {
        if (line.empty()) continue;
        vector<string> row = parseCSVLine(line);
        allRows.push_back(row);

        if (cTime >= (int)row.size()) continue;
        double timeVal = 0;
        if (!toDouble(row[cTime], timeVal)) continue;

        if (!haveT0) { t0_ms = timeVal; haveT0 = true; }
        double tsec = (timeVal - t0_ms) / 1000.0;
        tMin = min(tMin, tsec);
        tMax = max(tMax, tsec);

        double tmp;
        auto toKph = [](double s) -> double {
            return SPEED_INPUT_IS_KPH ? s : s * MPS_TO_KPH;
        };
        if (cAx >= 0 && cAx < (int)row.size() && toDouble(row[cAx], tmp)) {
            double axVal = tmp;
            if (ACCEL_INPUT_IS_G) axVal *= G_MPS2;
            sparseAx.addSample(tsec, axVal);
        }
        if (hasWheelSpeeds) {
            if (cFL >= 0 && cFL < (int)row.size() && toDouble(row[cFL], tmp))
                sparseFL.addSample(tsec, toKph(tmp));
            if (cFR >= 0 && cFR < (int)row.size() && toDouble(row[cFR], tmp))
                sparseFR.addSample(tsec, toKph(tmp));
            if (cRL >= 0 && cRL < (int)row.size() && toDouble(row[cRL], tmp))
                sparseRL.addSample(tsec, toKph(tmp));
            if (cRR >= 0 && cRR < (int)row.size() && toDouble(row[cRR], tmp))
                sparseRR.addSample(tsec, toKph(tmp));
        }
        if (hasGPSSpeed && cGPSSpeed < (int)row.size() && toDouble(row[cGPSSpeed], tmp))
            sparseGpsSpeed.addSample(tsec, tmp);
        if (hasRaceboxSpeed && cRaceboxSpeed < (int)row.size() && toDouble(row[cRaceboxSpeed], tmp))
            sparseRaceboxSpeed.addSample(tsec, tmp);
        if (hasBrakeFront && cBrakeFront < (int)row.size() && toDouble(row[cBrakeFront], tmp))
            sparseBrakeFront.addSample(tsec, tmp);
        if (hasBrakeRear && cBrakeRear < (int)row.size() && toDouble(row[cBrakeRear], tmp))
            sparseBrakeRear.addSample(tsec, tmp);
    }
    in.close();

    if (allRows.empty() || tMax <= tMin) {
        cerr << "Error: No valid data in file\n";
        return;
    }

    cout << "Loaded " << allRows.size() << " rows.\n";

    // Auto-detect sample rate
    double sampleRate = INTERPOLATION_SAMPLE_RATE_HZ;
    {
        SparseChannel& ref = hasWheelSpeeds ? sparseFL : (hasGPSSpeed ? sparseGpsSpeed : sparseRaceboxSpeed);
        if (!ref.empty() && ref.times.size() > 1) {
            vector<double> deltas;
            for (size_t i = 1; i < ref.times.size(); i++) {
                double dt = ref.times[i] - ref.times[i-1];
                if (dt > 0) deltas.push_back(dt);
            }
            if (!deltas.empty()) {
                sort(deltas.begin(), deltas.end());
                sampleRate = 1.0 / deltas[deltas.size() / 2];
            }
        }
    }
    cout << "Sample rate: " << fixed << setprecision(1) << sampleRate << " Hz\n";

    // ---- GPS / Racebox delay correction (same as main processing loop and computeReferenceSpeedAndSave) ----
    // This ensures the GPS/Racebox anchor used in Method 3 is properly time-synchronized.
    if (ENABLE_GPS_DELAY_AUTO_SYNC && hasGPSSpeed && !sparseGpsSpeed.empty() &&
        sparseGpsSpeed.times.size() >= (size_t)GPS_DELAY_MIN_SAMPLES) {
        vector<double> testGrid = generateUniformTimeGrid(tMin, tMax, sampleRate);
        vector<double> wheelRef, axRef, gpsTest;
        if (hasWheelSpeeds && !sparseFL.empty() && !sparseFR.empty()) {
            auto fl = interpolateSparseChannel(sparseFL, testGrid, 0.0);
            auto fr = interpolateSparseChannel(sparseFR, testGrid, 0.0);
            wheelRef.resize(testGrid.size());
            for (size_t i = 0; i < testGrid.size(); i++) wheelRef[i] = 0.5 * (fl[i] + fr[i]);
        }
        if (!sparseAx.empty()) axRef = interpolateSparseChannel(sparseAx, testGrid, 0.0);
        gpsTest = interpolateSparseChannel(sparseGpsSpeed, testGrid, 0.0);
        vector<bool> cleanMask(testGrid.size(), true);
        if (hasBrakeFront || hasBrakeRear) {
            auto bfI = interpolateSparseChannel(sparseBrakeFront, testGrid, 0.0);
            auto brI = interpolateSparseChannel(sparseBrakeRear,  testGrid, 0.0);
            for (size_t i = 0; i < testGrid.size(); i++) {
                if (bfI[i] > BRAKE_PRESSURE_ON_THRESHOLD || brI[i] > BRAKE_PRESSURE_ON_THRESHOLD)
                    cleanMask[i] = false;
            }
        }
        int delaySamples = estimateGpsDelaySamples(wheelRef, gpsTest, axRef, sampleRate, cleanMask);
        double delaySeconds = delaySamples / sampleRate;
        if (fabs(delaySeconds) >= 0.01) {
            for (size_t i = 0; i < sparseGpsSpeed.times.size(); i++)
                sparseGpsSpeed.times[i] -= delaySeconds;
            cout << "[OK] GPS delay corrected: " << setprecision(3) << -delaySeconds << " s\n";
        }
    }

    if (ENABLE_GPS_DELAY_AUTO_SYNC && hasRaceboxSpeed && !sparseRaceboxSpeed.empty() &&
        sparseRaceboxSpeed.times.size() >= (size_t)GPS_DELAY_MIN_SAMPLES) {
        vector<double> testGrid = generateUniformTimeGrid(tMin, tMax, sampleRate);
        vector<double> wheelRef, axRef, raceboxTest;
        if (hasWheelSpeeds && !sparseFL.empty() && !sparseFR.empty()) {
            auto fl = interpolateSparseChannel(sparseFL, testGrid, 0.0);
            auto fr = interpolateSparseChannel(sparseFR, testGrid, 0.0);
            wheelRef.resize(testGrid.size());
            for (size_t i = 0; i < testGrid.size(); i++) wheelRef[i] = 0.5 * (fl[i] + fr[i]);
        }
        if (!sparseAx.empty()) axRef = interpolateSparseChannel(sparseAx, testGrid, 0.0);
        raceboxTest = interpolateSparseChannel(sparseRaceboxSpeed, testGrid, 0.0);
        vector<bool> cleanMask(testGrid.size(), true);
        if (hasBrakeFront || hasBrakeRear) {
            auto bfI = interpolateSparseChannel(sparseBrakeFront, testGrid, 0.0);
            auto brI = interpolateSparseChannel(sparseBrakeRear,  testGrid, 0.0);
            for (size_t i = 0; i < testGrid.size(); i++) {
                if (bfI[i] > BRAKE_PRESSURE_ON_THRESHOLD || brI[i] > BRAKE_PRESSURE_ON_THRESHOLD)
                    cleanMask[i] = false;
            }
        }
        int delaySamples = estimateGpsDelaySamples(wheelRef, raceboxTest, axRef, sampleRate, cleanMask);
        double delaySeconds = delaySamples / sampleRate;
        if (fabs(delaySeconds) >= 0.01) {
            for (size_t i = 0; i < sparseRaceboxSpeed.times.size(); i++)
                sparseRaceboxSpeed.times[i] -= delaySeconds;
            cout << "[OK] Racebox speed delay corrected: " << setprecision(3) << -delaySeconds << " s\n";
        }
    }

    // Interpolate to uniform grid (GPS/Racebox now delay-corrected)
    vector<double> uniformTime = generateUniformTimeGrid(tMin, tMax, sampleRate);
    vector<double> wfl_kph = hasWheelSpeeds ? interpolateSparseChannel(sparseFL, uniformTime, 0.0)
                                             : vector<double>(uniformTime.size(), 0.0);
    vector<double> wfr_kph = hasWheelSpeeds ? interpolateSparseChannel(sparseFR, uniformTime, 0.0)
                                             : vector<double>(uniformTime.size(), 0.0);
    vector<double> wrl_kph = hasWheelSpeeds ? interpolateSparseChannel(sparseRL, uniformTime, 0.0)
                                             : vector<double>(uniformTime.size(), 0.0);
    vector<double> wrr_kph = hasWheelSpeeds ? interpolateSparseChannel(sparseRR, uniformTime, 0.0)
                                             : vector<double>(uniformTime.size(), 0.0);
    vector<double> gps_kph    = hasGPSSpeed    ? interpolateSparseChannel(sparseGpsSpeed, uniformTime, 0.0)
                                               : vector<double>(uniformTime.size(), 0.0);
    vector<double> racebox_kph = hasRaceboxSpeed ? interpolateSparseChannel(sparseRaceboxSpeed, uniformTime, 0.0)
                                                 : vector<double>(uniformTime.size(), 0.0);
    vector<double> brake_front = interpolateSparseChannel(sparseBrakeFront, uniformTime, 0.0);
    vector<double> brake_rear  = interpolateSparseChannel(sparseBrakeRear, uniformTime, 0.0);

    // ---- Method 3: wheel differentiation + GPS-anchored integration ----
    // At each step:
    //   1. Compute max wheel speed (fastest wheel ≈ vehicle speed when some wheels unbraked)
    //   2. Differentiate max wheel speed to get estimated acceleration (EMA-smoothed)
    //   3. Integrate from GPS/Racebox anchor (delay-corrected); periodically correct to prevent drift
    cout << "Running Method 3 (wheel differentiation + integration)...\n";

    const size_t N = uniformTime.size();
    vector<double> accelEst_mps2(N, 0.0);
    vector<double> speedEst_kph(N, 0.0);

    double vEst_mps = 0.0;
    bool initialized = false;
    double accelEmaSmoothed = 0.0;
    double vMaxWheel_prev = 0.0;

    for (size_t i = 0; i < N; i++) {
        // Maximum wheel speed as approximation of vehicle speed
        double vMaxWheel_kph = 0.0;
        if (hasWheelSpeeds) {
            vMaxWheel_kph = max({wfl_kph[i], wfr_kph[i], wrl_kph[i], wrr_kph[i]});
        } else if (USE_RACEBOX_SPEED_FOR_BRAKE_REF && hasRaceboxSpeed) {
            vMaxWheel_kph = racebox_kph[i];
        } else if (hasGPSSpeed) {
            vMaxWheel_kph = gps_kph[i];
        }
        double vMaxWheel_mps = vMaxWheel_kph * KPH_TO_MPS;

        // GPS/Racebox anchor: use whichever is configured as primary reference
        double vAnchor_mps = 0.0;
        bool hasAnchor = false;
        if (USE_RACEBOX_SPEED_FOR_BRAKE_REF && hasRaceboxSpeed && isfinite(racebox_kph[i]) && racebox_kph[i] > 0.0) {
            vAnchor_mps = racebox_kph[i] * KPH_TO_MPS;
            hasAnchor = true;
        } else if (hasGPSSpeed && isfinite(gps_kph[i]) && gps_kph[i] > 0.0) {
            vAnchor_mps = gps_kph[i] * KPH_TO_MPS;
            hasAnchor = true;
        }

        // Initialize from anchor speed
        if (!initialized && hasAnchor && vAnchor_mps > 0.0) {
            vEst_mps = vAnchor_mps;
            vMaxWheel_prev = vMaxWheel_mps;
            initialized = true;
            accelEst_mps2[i] = 0.0;
            speedEst_kph[i] = vEst_mps * MPS_TO_KPH;
            continue;
        }
        if (!initialized) {
            accelEst_mps2[i] = 0.0;
            speedEst_kph[i] = 0.0;
            continue;
        }

        double dt = (i > 0) ? (uniformTime[i] - uniformTime[i-1]) : (1.0 / sampleRate);
        if (dt <= 0 || dt > 0.5) {
            // Large gap: re-anchor if possible
            if (hasAnchor) vEst_mps = vAnchor_mps;
            vMaxWheel_prev = vMaxWheel_mps;
            accelEst_mps2[i] = 0.0;
            speedEst_kph[i] = vEst_mps * MPS_TO_KPH;
            continue;
        }

        // Differentiate max wheel speed to estimate vehicle acceleration
        double rawAccel_mps2 = (vMaxWheel_mps - vMaxWheel_prev) / dt;
        vMaxWheel_prev = vMaxWheel_mps;

        // EMA smoothing of acceleration estimate
        double alpha = WHEEL_DIFF_SMOOTHING_ALPHA;
        accelEmaSmoothed = alpha * rawAccel_mps2 + (1.0 - alpha) * accelEmaSmoothed;
        accelEst_mps2[i] = accelEmaSmoothed;

        // Integrate speed
        vEst_mps += accelEmaSmoothed * dt;
        vEst_mps = max(0.0, vEst_mps);

        // Soft correction toward anchor speed to prevent long-term drift
        if (hasAnchor) {
            double w = WHEEL_DIFF_GPS_CORR_WEIGHT;
            vEst_mps = (1.0 - w) * vEst_mps + w * vAnchor_mps;
        }

        speedEst_kph[i] = vEst_mps * MPS_TO_KPH;
    }

    cout << "Method 3 complete. Interpolating back to original timestamps...\n";

    // Map uniform-grid results back to original row timestamps
    vector<double> origTimes(allRows.size(), 0.0);
    {
        double t0_orig = 0.0;
        bool gotT0 = false;
        for (size_t i = 0; i < allRows.size(); i++) {
            const auto& row = allRows[i];
            if (cTime >= (int)row.size()) continue;
            double tv = 0;
            if (!toDouble(row[cTime], tv)) continue;
            if (!gotT0) { t0_orig = tv; gotT0 = true; }
            origTimes[i] = (tv - t0_orig) / 1000.0;
        }
    }

    SparseChannel sparseSpeedEst, sparseAccelEst;
    for (size_t i = 0; i < uniformTime.size(); i++) {
        sparseSpeedEst.addSample(uniformTime[i], speedEst_kph[i]);
        sparseAccelEst.addSample(uniformTime[i], accelEst_mps2[i]);
    }
    vector<double> speedEstForRows = interpolateSparseChannel(sparseSpeedEst, origTimes, 0.0);
    vector<double> accelEstForRows = interpolateSparseChannel(sparseAccelEst, origTimes, 0.0);

    // Write output file
    size_t lastSlash = inputFilePath.find_last_of("/\\");
    size_t lastDot   = inputFilePath.find_last_of(".");
    // Guard against filenames without extension or without path separator
    if (lastSlash == string::npos) lastSlash = (size_t)-1;
    string baseName  = (lastDot != string::npos && lastDot > lastSlash + 1)
                     ? inputFilePath.substr(lastSlash + 1, lastDot - lastSlash - 1)
                     : inputFilePath.substr(lastSlash + 1);
    string inputExt  = (lastDot != string::npos) ? inputFilePath.substr(lastDot) : "";
    string outputFilePath = string(INPUT_FILES_DIR) + "/" + baseName + "_with_speed_est.csv";

    cout << "Writing output file: " << outputFilePath << "\n";

    ofstream out(outputFilePath);
    if (!out.is_open()) {
        cerr << "Error: Cannot create output file: " << outputFilePath << "\n";
        return;
    }

    // Header: original columns + speed_est_kph + accel_est_mps2
    for (size_t i = 0; i < header.size(); i++) {
        out << formatCSVField(header[i]);
        if (i < header.size() - 1) out << ",";
    }
    out << ",speed_est_kph,accel_est_mps2\n";

    // Data rows
    for (size_t i = 0; i < allRows.size(); i++) {
        const auto& row = allRows[i];
        for (size_t col = 0; col < row.size(); col++) {
            out << formatCSVField(row[col]);
            if (col < row.size() - 1) out << ",";
        }
        double sVal = (i < speedEstForRows.size()) ? speedEstForRows[i] : 0.0;
        double aVal = (i < accelEstForRows.size()) ? accelEstForRows[i] : 0.0;
        out << "," << fixed << setprecision(6) << sVal
            << "," << setprecision(6) << aVal << "\n";
    }
    out.close();

    cout << "\n-====================================================================¬\n";
    cout << "|  SPEED ESTIMATION FILE SAVED SUCCESSFULLY                          |\n";
    cout << "|====================================================================|\n";
    cout << "|  Original:  " << left << setw(55) << (baseName + inputExt) << "|\n";
    cout << "|  Output:    " << setw(55) << (baseName + "_with_speed_est.csv") << "|\n";
    cout << "|  Column 1:  speed_est_kph  (Method 3 integrated speed, km/h)       |\n";
    cout << "|  Column 2:  accel_est_mps2 (wheel-differentiation accel, m/s2)     |\n";
    cout << "|  Rows:      " << setw(55) << to_string(allRows.size()) << "|\n";
    cout << "L====================================================================-\n\n";
    cout << "Use the output file as input for analysis.\n";
    cout << "Set USE_ESTIMATED_ACCEL_IN_ANALYSIS=1 to use accel_est_mps2 instead of measured ax.\n";
    cout << "The program will always use speed_est_kph when detected for brake-event analysis.\n";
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

    // Find all potentially shiftable columns
    int cTime = findColByKey(header, { "Time" });
    int cAx = findColByKey(header, { "accelerometer_racebox_x", "accel_x", "ax" });
    int cGyroZ = findColByKey(header, { "gyroscope_racebox_z", "gyro_z" });
    int cYawFront = findColByKey(header, { "yaw_rate_front" });
    int cYawRear = findColByKey(header, { "yaw_rate_rear" });
    int cGPSSpeed = findColByKey(header, { "speed_gps", "gps_speed" });
    int cRaceboxSpeed = findColByKey(header, { "speed_racebox" });

    if (cTime < 0) {
        cerr << "Error: Missing Time column\n";
        return;
    }

    bool hasRaceboxSensors = (cAx >= 0 || cGyroZ >= 0 || cYawFront >= 0 || cYawRear >= 0);
    bool hasGPSSpeed = (cGPSSpeed >= 0);
    bool hasRaceboxSpeed = (cRaceboxSpeed >= 0);

    if (!hasRaceboxSensors && !hasGPSSpeed && !hasRaceboxSpeed) {
        cerr << "Error: No shiftable columns found (need racebox sensors, GPS speed, or racebox speed)\n";
        return;
    }

    // Display available columns
    cout << "Available channels for synchronization:\n\n";

    if (hasRaceboxSensors) {
        cout << "RACEBOX SENSORS:\n";
        if (cAx >= 0) cout << "  - Accelerometer X\n";
        if (cGyroZ >= 0) cout << "  - Gyroscope Z\n";
        if (cYawFront >= 0) cout << "  - Yaw Rate Front\n";
        if (cYawRear >= 0) cout << "  - Yaw Rate Rear\n";
    }

    if (hasRaceboxSpeed) {
        cout << "\nRACEBOX SPEED:\n";
        cout << "  - Racebox Speed\n";
    }

    if (hasGPSSpeed) {
        cout << "\nGPS CHANNELS:\n";
        cout << "  - GPS Speed\n";
    }

    // Channel selection menu
    cout << "\n-====================================================================¬\n";
    cout << "|  Which channels do you want to shift?                             |\n";
    cout << "|====================================================================|\n";
    if (hasRaceboxSensors) {
        cout << "|  1 - Racebox sensors (accel, gyro, yaw) - DEFAULT                 |\n";
    }
    if (hasRaceboxSpeed) {
        cout << "|  2 - Racebox speed only                                            |\n";
    }
    if (hasGPSSpeed) {
        cout << "|  3 - GPS speed only                                                |\n";
    }
    if (hasRaceboxSensors && hasRaceboxSpeed) {
        cout << "|  4 - All Racebox channels (sensors + speed)                        |\n";
    }
    cout << "|  0 - Cancel                                                        |\n";
    cout << "L====================================================================-\n";
    cout << "Choice: ";

    int channelChoice;
    cin >> channelChoice;
    cin.ignore();

    if (channelChoice == 0) {
        cout << "Cancelled.\n";
        return;
    }

    bool shiftRaceboxSensors = false;
    bool shiftRaceboxSpeed = false;
    bool shiftGPSSpeed = false;

    if (channelChoice == 1 && hasRaceboxSensors) {
        shiftRaceboxSensors = true;
    } else if (channelChoice == 2 && hasRaceboxSpeed) {
        shiftRaceboxSpeed = true;
    } else if (channelChoice == 3 && hasGPSSpeed) {
        shiftGPSSpeed = true;
    } else if (channelChoice == 4 && hasRaceboxSensors && hasRaceboxSpeed) {
        shiftRaceboxSensors = true;
        shiftRaceboxSpeed = true;
    } else {
        cerr << "Invalid choice.\n";
        return;
    }

    cout << "\nSelected mode: ";
    if (shiftRaceboxSensors && shiftRaceboxSpeed) {
        cout << "Shift ALL RACEBOX CHANNELS\n";
    } else if (shiftRaceboxSensors) {
        cout << "Shift RACEBOX SENSORS\n";
    } else if (shiftRaceboxSpeed) {
        cout << "Shift RACEBOX SPEED\n";
    } else if (shiftGPSSpeed) {
        cout << "Shift GPS SPEED\n";
    }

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
    cout << "\n-====================================================================¬\n";
    cout << "|  Enter time shift in MILLISECONDS:                                 |\n";
    cout << "|  - POSITIVE value: selected channels move FORWARD in time          |\n";
    cout << "|  - NEGATIVE value: selected channels move BACKWARD in time         |\n";
    cout << "|                                                                    |\n";
    if (shiftRaceboxSensors && shiftRaceboxSpeed) {
        cout << "|  Example: +100 ms means all racebox data at t=0 becomes t=0.1     |\n";
    } else if (shiftRaceboxSensors) {
        cout << "|  Example: +100 ms means racebox sensors at t=0 becomes t=0.1      |\n";
    } else if (shiftRaceboxSpeed) {
        cout << "|  Example: +100 ms means racebox speed at t=0 becomes t=0.1        |\n";
    } else if (shiftGPSSpeed) {
        cout << "|  Example: +100 ms means GPS speed at t=0 becomes t=0.1            |\n";
    }
    cout << "L====================================================================-\n";
    cout << "\nShift [ms]: ";

    double shiftMs;
    cin >> shiftMs;
    cin.ignore();

    double shiftSec = shiftMs / 1000.0;
    double dt = (times.size() > 1) ? (times[1] - times[0]) : (1.0 / sampleRate);
    int shiftSamples = (int)round(shiftSec / dt);

    cout << "\n-====================================================================¬\n";
    cout << "|  SHIFT CONFIRMATION                                                |\n";
    cout << "|====================================================================|\n";
    cout << "|  Shift in milliseconds: " << fixed << setprecision(1) << setw(8) << shiftMs << " ms                             |\n";
    cout << "|  Shift in seconds:      " << setprecision(4) << setw(8) << shiftSec << " s                              |\n";
    cout << "|  Shift in samples:      " << setw(8) << shiftSamples << "                                   |\n";
    if (shiftRaceboxSensors && shiftRaceboxSpeed) {
        cout << "|  Channels: All Racebox (sensors + speed)                          |\n";
    } else if (shiftRaceboxSensors) {
        cout << "|  Channels: Racebox sensors (accel, gyro, yaw)                     |\n";
    } else if (shiftRaceboxSpeed) {
        cout << "|  Channels: Racebox speed only                                      |\n";
    } else if (shiftGPSSpeed) {
        cout << "|  Channels: GPS speed only                                          |\n";
    }
    cout << "L====================================================================-\n";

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

    // Write data with shifted columns
    cout << "Applying time shift...\n";
    int linesWritten = 0;
    int linesShifted = 0;

    for (size_t i = 0; i < allRows.size(); i++) {
        vector<string> row = allRows[i];

        // Positive shift: data moves FORWARD (+shift samples in array index)
        // Negative shift: data moves BACKWARD (-shift samples in array index)
        // For writing at position i, we read from position (i - shiftSamples)
        int sourceIdx = (int)i - shiftSamples;
        bool useShiftedData = (sourceIdx >= 0 && sourceIdx < (int)allRows.size());

        for (size_t col = 0; col < row.size(); col++) {
            // Check if this column should be shifted
            bool isShiftableColumn = false;

            if (shiftRaceboxSensors) {
                // Shift racebox sensor columns
                if ((int)col == cAx || (int)col == cGyroZ || 
                    (int)col == cYawFront || (int)col == cYawRear) {
                    isShiftableColumn = true;
                }
            }

            if (shiftRaceboxSpeed) {
                // Shift racebox speed column
                if ((int)col == cRaceboxSpeed) {
                    isShiftableColumn = true;
                }
            }

            if (shiftGPSSpeed) {
                // Shift GPS speed column
                if ((int)col == cGPSSpeed) {
                    isShiftableColumn = true;
                }
            }

            if (isShiftableColumn && useShiftedData) {
                // Use value from shifted position (with proper CSV formatting)
                out << formatCSVField(allRows[sourceIdx][col]);
                if (i % 100 == 0) linesShifted++;
            } else if (isShiftableColumn && !useShiftedData) {
                // Outside valid range - write empty (no formatting needed)
                out << "";
            } else {
                // Non-shifted column - use original value (with proper CSV formatting)
                out << formatCSVField(row[col]);
            }

            if (col < row.size() - 1) out << ",";
        }
        out << "\n";
        linesWritten++;
    }

    out.close();

    string channelType;
    if (shiftRaceboxSensors && shiftRaceboxSpeed) {
        channelType = "All Racebox channels";
    } else if (shiftRaceboxSensors) {
        channelType = "Racebox sensors";
    } else if (shiftRaceboxSpeed) {
        channelType = "Racebox speed";
    } else if (shiftGPSSpeed) {
        channelType = "GPS speed";
    }

    cout << "\n-====================================================================¬\n";
    cout << "|  ✓ CORRECTED FILE SAVED SUCCESSFULLY                               |\n";
    cout << "|====================================================================|\n";
    cout << "|  Original:  " << left << setw(55) << inputFilePath.substr(lastSlash + 1) << "|\n";
    cout << "|  Corrected: " << setw(55) << (baseName + "_corrected.csv") << "|\n";
    cout << "|  Channels:  " << setw(55) << channelType << "|\n";
    cout << "|  Shift:     " << setw(8) << shiftMs << " ms (" << shiftSamples << " samples)                         |\n";
    cout << "|  Lines:     " << setw(55) << to_string(linesWritten) << "|\n";
    cout << "L====================================================================-\n\n";
}

// =========================
// Comparison Menu
// =========================

void comparisonMenu(const CarData& car1, const CarData& car2) {
    while (true) {
        cout << "\n-====================================================================¬\n";
        cout << "|  Car Comparison: " << car1.name << " vs " << car2.name 
             << string(35 - car1.name.length() - car2.name.length(), ' ') << "|\n";
        cout << "|====================================================================|\n";
        cout << "|  1. Compare coastdown curves                                      |\n";
        cout << "|  2. Compare Fx vs Slip - all speeds (OLD method)                  |\n";
        cout << "|  3. Compare Fx vs Slip - all speeds (LOADED RADIUS)               |\n";
        cout << "|  4. Compare mu vs Slip - all speeds (OLD method)                   |\n";
        cout << "|  5. Compare mu vs Slip - all speeds (LOADED RADIUS)                |\n";
        cout << "|  0. Quit                                                          |\n";
        cout << "L====================================================================-\n";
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
    
    cout << "\n? Python script generated: " << scriptName << "\n";
    cout << "? Plot will be saved as: " << imageName << "\n\n";
    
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
// Helper: Unified 3D Plot Creator (eliminates duplicate plot generation code)
// =========================

static void createUnified3DPlot(const string& scriptName, const string& plotTitle,
                                const string& filterMask, const string& xCol, const string& yCol,
                                const string& zCol, const string& colorCol, const string& outputFile,
                                const string& carName) {
    
    ofstream py(scriptName);
    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }
    
    py << "#!/usr/bin/env python3\n";
    py << "import pandas as pd\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "from mpl_toolkits.mplot3d import Axes3D\n";
    py << "import numpy as np\n\n";
    
    py << "# Load unified data\n";
    py << "df = pd.read_csv('" << UNIFIED_DATA_FILE << "')\n";
    py << "print(f'Loaded {len(df)} total data points')\n\n";
    
    py << "# Filter mask\n";
    py << filterMask << "\n";
    py << "x = df['" << xCol << "'][mask].values\n";
    py << "y = df['" << yCol << "'][mask].values\n";
    py << "z = df['" << zCol << "'][mask].values\n";
    py << "c = df['" << colorCol << "'][mask].values\n";
    py << "print(f'{mask.sum()} valid points for this plot')\n\n";
    
    py << "fig = plt.figure(figsize=(14, 10))\n";
    py << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    py << "scatter = ax.scatter(x, y, z, c=c, cmap='viridis', s=2, alpha=0.6, edgecolors='none')\n";
    py << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='" << colorCol << "')\n\n";
    
    py << "ax.set_xlabel('" << xCol << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_ylabel('" << yCol << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_zlabel('" << zCol << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_title('" << plotTitle << " - " << carName << "', fontsize=14, fontweight='bold', pad=20)\n";
    py << "ax.view_init(elev=25, azim=45)\n";
    py << "plt.tight_layout()\n";
    py << "plt.savefig('" << outputFile << "', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: " << outputFile << "')\n";
    py << "plt.show()\n";
    
    py.close();
    
    cout << "? Python script generated: " << scriptName << "\n";
    cout << "  Data source: " << UNIFIED_DATA_FILE << " (unified)\n";
    
    system(("python " + scriptName).c_str());
}

// =========================
// Generate 3D Scatter Plot (Fx vs Speed vs Slip) - Uses Unified Data
// =========================
void generate3DScatterPlot(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                           int nSpeedBins, int nRelBins, const string& carName,
                           const vector<double>& rawSpeeds, const vector<double>& rawSlips, 
                           const vector<double>& rawFx) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    cout << "Exporting unified data file...\n";
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRelSamples_slip = rawSlips;
    tempCar.slipRelSamples_Fx = rawFx;
    tempCar.slipRelSamples_speed = rawSpeeds;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_relative']) & np.isfinite(df['speed_kph']) & np.isfinite(df['Fx_N'])";
    createUnified3DPlot("plot_3d_scatter_fx_speed_slip.py",
                       "3D Scatter: Fx vs Speed vs Slip (OLD Method)",
                       filterMask, "speed_kph", "slip_relative", "Fx_N", "Fx_N",
                       "plot_3d_scatter_fx_speed_slip.png", carName);
}

// =========================
// =========================
// Generate 3D Scatter Plot (mu vs Speed vs Slip) - Uses Unified Data
// =========================
void generate3DMuScatterPlot(const string& carName,
    const vector<double>& rawSpeeds, const vector<double>& rawSlips,
    const vector<double>& rawFx, const vector<double>& rawFz) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    cout << "Exporting unified data file...\n";
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRelSamples_slip = rawSlips;
    tempCar.slipRelSamples_Fx = rawFx;
    tempCar.slipRelSamples_speed = rawSpeeds;
    tempCar.slipRelSamples_Fz = rawFz;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_relative']) & np.isfinite(df['mu']) & np.isfinite(df['speed_kph'])";
    createUnified3DPlot("plot_3d_scatter_mu_speed_slip.py",
                       "3D Scatter: mu vs Speed vs Slip (OLD Method)",
                       filterMask, "speed_kph", "slip_relative", "mu", "mu",
                       "plot_3d_scatter_mu_speed_slip.png", carName);
}

// =========================
// All remaining 3D plots updated to use UNIFIED DATA FILE
// This eliminates 6 separate CSV files!
// =========================

// Forward declarations
void exportUnifiedPlotData(const CarData& car);

// =========================
// Generate 3D Scatter Plot - LOADED RADIUS (Fx vs Speed vs Slip)
// =========================
void generate3DScatterPlotRL(const string& carName,
                              const vector<double>& rawSpeeds, const vector<double>& rawSlips,
                              const vector<double>& rawFx) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRLSamples_slip = rawSlips;
    tempCar.slipRLSamples_Fx = rawFx;
    tempCar.slipRLSamples_speed = rawSpeeds;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_loaded_radius']) & np.isfinite(df['speed_kph']) & np.isfinite(df['Fx_N'])";
    createUnified3DPlot("plot_3d_scatter_fx_speed_slip_loaded_radius.py",
                       "3D Scatter: Fx vs Speed vs Slip (Loaded Radius)",
                       filterMask, "speed_kph", "slip_loaded_radius", "Fx_N", "Fx_N",
                       "plot_3d_scatter_fx_speed_slip_loaded_radius.png", carName);
}

// =========================
// Generate 3D Scatter Plot - LOADED RADIUS (mu vs Speed vs Slip)
// =========================
void generate3DMuScatterPlotRL(const string& carName,
                                const vector<double>& rawSpeeds, const vector<double>& rawSlips,
                                const vector<double>& rawFx, const vector<double>& rawFz) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRLSamples_slip = rawSlips;
    tempCar.slipRLSamples_Fx = rawFx;
    tempCar.slipRLSamples_speed = rawSpeeds;
    tempCar.slipRLSamples_Fz = rawFz;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_loaded_radius']) & np.isfinite(df['mu']) & np.isfinite(df['speed_kph'])";
    createUnified3DPlot("plot_3d_scatter_mu_speed_slip_loaded_radius.py",
                       "3D Scatter: mu vs Speed vs Slip (Loaded Radius)",
                       filterMask, "speed_kph", "slip_loaded_radius", "mu", "mu",
                       "plot_3d_scatter_mu_speed_slip_loaded_radius.png", carName);
}

// =========================
// Generate 3D Scatter Plot - Slip vs Fx vs Fz (LOADED RADIUS)
// =========================
void generate3DSlipFxFzRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawFz) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRLSamples_slip = rawSlips;
    tempCar.slipRLSamples_Fx = rawFx;
    tempCar.slipRLSamples_Fz = rawFz;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_loaded_radius']) & np.isfinite(df['Fx_N']) & np.isfinite(df['Fz_N'])";
    createUnified3DPlot("plot_3d_slip_fx_fz_loaded_radius.py",
                       "3D Scatter: Slip vs Fx vs Fz (Loaded Radius)",
                       filterMask, "slip_loaded_radius", "Fx_N", "Fz_N", "Fx_N",
                       "plot_3d_slip_fx_fz_loaded_radius.png", carName);
}

// =========================
// Generate 3D Scatter Plot - Slip vs mu vs Fz (LOADED RADIUS)
// =========================
void generate3DSlipMuFzRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawFz) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRLSamples_slip = rawSlips;
    tempCar.slipRLSamples_Fx = rawFx;
    tempCar.slipRLSamples_Fz = rawFz;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_loaded_radius']) & np.isfinite(df['mu']) & np.isfinite(df['Fz_N'])";
    createUnified3DPlot("plot_3d_slip_mu_fz_loaded_radius.py",
                       "3D Scatter: Slip vs mu vs Fz (Loaded Radius)",
                       filterMask, "slip_loaded_radius", "mu", "Fz_N", "mu",
                       "plot_3d_slip_mu_fz_loaded_radius.png", carName);
}

// =========================
// Generate 3D Scatter Plot - Slip vs Fx vs ax (LOADED RADIUS)
// =========================
void generate3DSlipFxAxRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawAx) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRLSamples_slip = rawSlips;
    tempCar.slipRLSamples_Fx = rawFx;
    tempCar.slipRLSamples_ax = rawAx;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_loaded_radius']) & np.isfinite(df['Fx_N']) & np.isfinite(df['ax_mps2'])";
    createUnified3DPlot("plot_3d_slip_fx_ax_loaded_radius.py",
                       "3D Scatter: Slip vs Fx vs ax (Loaded Radius)",
                       filterMask, "slip_loaded_radius", "Fx_N", "ax_mps2", "Fx_N",
                       "plot_3d_slip_fx_ax_loaded_radius.png", carName);
}

// =========================
// Generate 3D Scatter Plot - Slip vs mu vs ax (LOADED RADIUS)
// =========================
void generate3DSlipMuAxRL(const string& carName,
                          const vector<double>& rawSlips, const vector<double>& rawFx, 
                          const vector<double>& rawFz, const vector<double>& rawAx) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRLSamples_slip = rawSlips;
    tempCar.slipRLSamples_Fx = rawFx;
    tempCar.slipRLSamples_Fz = rawFz;
    tempCar.slipRLSamples_ax = rawAx;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_loaded_radius']) & np.isfinite(df['mu']) & np.isfinite(df['ax_mps2'])";
    createUnified3DPlot("plot_3d_slip_mu_ax_loaded_radius.py",
                       "3D Scatter: Slip vs mu vs ax (Loaded Radius)",
                       filterMask, "slip_loaded_radius", "mu", "ax_mps2", "mu",
                       "plot_3d_slip_mu_ax_loaded_radius.png", carName);
}

// =========================
// Generate 3D Scatter Plot - Slip vs Speed vs Fz (color: Fx) - LOADED RADIUS
// =========================
void generate3DSlipSpeedFzRL(const string& carName,
                              const vector<double>& rawSlips, const vector<double>& rawSpeeds,
                              const vector<double>& rawFz, const vector<double>& rawFx) {

    // ALWAYS regenerate unified data to ensure fresh per-tire values
    CarData tempCar;
    tempCar.name = carName;
    tempCar.slipRLSamples_slip = rawSlips;
    tempCar.slipRLSamples_speed = rawSpeeds;
    tempCar.slipRLSamples_Fx = rawFx;
    tempCar.slipRLSamples_Fz = rawFz;
    exportUnifiedPlotData(tempCar);
    
    string filterMask = "mask = np.isfinite(df['slip_loaded_radius']) & np.isfinite(df['speed_kph']) & np.isfinite(df['Fz_N']) & np.isfinite(df['Fx_N'])";
    createUnified3DPlot("plot_3d_slip_speed_fz_loaded_radius.py",
                       "3D Scatter: Slip vs Speed vs Fz (color: Fx)",
                       filterMask, "slip_loaded_radius", "speed_kph", "Fz_N", "Fx_N",
                       "plot_3d_slip_speed_fz_loaded_radius.png", carName);
}

// =========================
// UNIFIED DATA EXPORT FOR CUSTOM PLOTS
// =========================

#define UNIFIED_DATA_FILE "unified_plot_data.csv"

struct DataChannel {
    string name;
    string unit;
    string description;
    
    DataChannel(const string& n, const string& u, const string& d) 
        : name(n), unit(u), description(d) {}
};

void exportUnifiedPlotData(const CarData& car) {
    cout << "\nExporting unified plot data...\n";
    
    ofstream csv(UNIFIED_DATA_FILE);
    if (!csv.is_open()) {
        cerr << "Failed to create unified data file\n";
        return;
    }
    
    // Write header with all available channels
    // Column documentation:
    //   speed_kph: vehicle speed (km/h)
    //   slip_relative: OLD method slip ratio = (v_rear/v_front - 1)
    //   slip_loaded_radius: NEW method slip ratio = (omega_rear*R_rear)/(omega_front*R_front) - 1
    //   Fx_N: longitudinal force per tire (N) - REAR AXLE, SINGLE TIRE
    //   Fz_N: vertical load per tire (N) - REAR AXLE, SINGLE TIRE
    //   ax_mps2: longitudinal acceleration (m/s^2)
    //   mu: friction coefficient = Fx/Fz (both per-tire, consistent units)
    //   omega_*: wheel angular velocities (rad/s)
    //   R_eff_*: effective tire radii under load (m)
    //   longitudinal_stiffness_N: tire longitudinal stiffness dFx/dslip (N per tire)
    csv << "speed_kph,slip_relative,slip_loaded_radius,Fx_N,Fz_N,ax_mps2,mu,";
    csv << "omega_front_rad_s,omega_rear_rad_s,R_eff_front_m,R_eff_rear_m,";
    csv << "longitudinal_stiffness_N\n";
    
    // Export OLD method data (velocity-based slip)
    size_t maxSamples = max(car.slipRelSamples_slip.size(), car.slipRLSamples_slip.size());
    
    // Count valid samples
    size_t validCount = 0;
    
    // First pass: OLD method samples
    for (size_t i = 0; i < car.slipRelSamples_slip.size(); i++) {
        // Bounds checking for all arrays
        double speed = (i < car.slipRelSamples_speed.size()) ? car.slipRelSamples_speed[i] : 0.0;
        double slip_rel = car.slipRelSamples_slip[i];
        double Fx = (i < car.slipRelSamples_Fx.size()) ? car.slipRelSamples_Fx[i] : 0.0;
        double Fz = (i < car.slipRelSamples_Fz.size()) ? car.slipRelSamples_Fz[i] : 0.0;
        
        if (!isfinite(speed) || !isfinite(slip_rel) || !isfinite(Fx)) continue;
        
        double mu = (Fz > 100.0 && isfinite(Fz)) ? (Fx / Fz) : 0.0;
        
        // Compute omega from slip (reverse calculation)
        double omega_front = (speed * KPH_TO_MPS) / R_NOMINAL_M;
        double omega_rear = omega_front * (1.0 + slip_rel);
        
        // Compute effective radii (estimate from Fz if available)
        double R_eff_front = R_NOMINAL_M;
        double R_eff_rear = R_NOMINAL_M;
        if (Fz > 100.0) {
            R_eff_rear = calcEffectiveRadius(Fz * 0.5);
        }
        
        // Longitudinal stiffness (simple finite difference if we have adjacent points)
        double long_stiffness = 0.0;
        if (i > 0 && i < car.slipRelSamples_slip.size() - 1) {
            double dslip = car.slipRelSamples_slip[i+1] - car.slipRelSamples_slip[i-1];
            double dFx = car.slipRelSamples_Fx[i+1] - car.slipRelSamples_Fx[i-1];
            if (fabs(dslip) > 0.001) {
                long_stiffness = dFx / dslip;
            }
        }
        
        csv << fixed << setprecision(6);
        csv << speed << "," << slip_rel << ",NaN," << Fx << "," << Fz << ",NaN,"
            << mu << "," << omega_front << "," << omega_rear << ","
            << R_eff_front << "," << R_eff_rear << "," << long_stiffness << "\n";
        
        validCount++;
    }
    
    // Second pass: NEW method samples (loaded radius)
    for (size_t i = 0; i < car.slipRLSamples_slip.size(); i++) {
        // Bounds checking for all arrays
        double speed = (i < car.slipRLSamples_speed.size()) ? car.slipRLSamples_speed[i] : 0.0;
        double slip_rl = car.slipRLSamples_slip[i];
        double Fx = (i < car.slipRLSamples_Fx.size()) ? car.slipRLSamples_Fx[i] : 0.0;
        double Fz = (i < car.slipRLSamples_Fz.size()) ? car.slipRLSamples_Fz[i] : 0.0;
        double ax = (i < car.slipRLSamples_ax.size()) ? car.slipRLSamples_ax[i] : 0.0;
        
        if (!isfinite(speed) || !isfinite(slip_rl) || !isfinite(Fx)) continue;
        
        double mu = (Fz > 100.0 && isfinite(Fz)) ? (Fx / Fz) : 0.0;
        
        // Compute omega from speed
        double omega_front = (speed * KPH_TO_MPS) / R_NOMINAL_M;
        
        // Compute effective radii from Fz
        double R_eff_front = R_NOMINAL_M;
        double R_eff_rear = R_NOMINAL_M;
        if (Fz > 100.0) {
            // Estimate front/rear Fz split
            double fzF = VEHICLE_MASS_KG * G_MPS2 * (CG_TO_REAR_M / WHEELBASE_M);
            double fzR = VEHICLE_MASS_KG * G_MPS2 * (CG_TO_FRONT_M / WHEELBASE_M);
            if (isfinite(ax)) {
                fzF -= VEHICLE_MASS_KG * ax * (CG_HEIGHT_M / WHEELBASE_M);
                fzR += VEHICLE_MASS_KG * ax * (CG_HEIGHT_M / WHEELBASE_M);
            }
            R_eff_front = calcEffectiveRadius(fzF * 0.5);
            R_eff_rear = calcEffectiveRadius(fzR * 0.5);
        }
        
        // Back-calculate omega_rear from slip_rl
        double omega_rear = omega_front * (R_eff_front / R_eff_rear) * (1.0 + slip_rl);
        
        // Longitudinal stiffness
        double long_stiffness = 0.0;
        if (i > 0 && i < car.slipRLSamples_slip.size() - 1) {
            double dslip = car.slipRLSamples_slip[i+1] - car.slipRLSamples_slip[i-1];
            double dFx = car.slipRLSamples_Fx[i+1] - car.slipRLSamples_Fx[i-1];
            if (fabs(dslip) > 0.001) {
                long_stiffness = dFx / dslip;
            }
        }
        
        csv << fixed << setprecision(6);
        csv << speed << ",NaN," << slip_rl << "," << Fx << "," << Fz << "," << ax << ","
            << mu << "," << omega_front << "," << omega_rear << ","
            << R_eff_front << "," << R_eff_rear << "," << long_stiffness << "\n";
        
        validCount++;
    }
    
    csv.close();
    
    cout << "[OK] Unified data exported: " << UNIFIED_DATA_FILE << " (" << validCount << " points)\n";
    cout << "     Columns: speed, slip (relative/loaded), Fx, Fz, ax, mu, omega, R_eff, stiffness\n";
}

vector<DataChannel> getAvailableDataChannels() {
    vector<DataChannel> channels;
    
    channels.push_back(DataChannel("speed_kph", "km/h", "Vehicle speed"));
    channels.push_back(DataChannel("slip_relative", "-", "Slip ratio (velocity method)"));
    channels.push_back(DataChannel("slip_loaded_radius", "-", "Slip ratio (loaded radius method)"));
    channels.push_back(DataChannel("Fx_N", "N", "Longitudinal force (per tire)"));
    channels.push_back(DataChannel("Fz_N", "N", "Vertical load (per tire)"));
    channels.push_back(DataChannel("ax_mps2", "m/s2", "Longitudinal acceleration"));
    channels.push_back(DataChannel("mu", "-", "Friction coefficient (Fx/Fz, both per-tire)"));
    channels.push_back(DataChannel("omega_front_rad_s", "rad/s", "Front wheel angular velocity"));
    channels.push_back(DataChannel("omega_rear_rad_s", "rad/s", "Rear wheel angular velocity"));
    channels.push_back(DataChannel("R_eff_front_m", "m", "Front effective tire radius"));
    channels.push_back(DataChannel("R_eff_rear_m", "m", "Rear effective tire radius"));
    channels.push_back(DataChannel("longitudinal_stiffness_N", "N", "Tire longitudinal stiffness dFx/dslip (per tire)"));
    
    return channels;
}

void generateCustom2DPlot(const string& carName, const string& xChannel, const string& yChannel, 
                          const string& colorChannel = "") {
    cout << "\nGenerating custom 2D plot: " << yChannel << " vs " << xChannel;
    if (!colorChannel.empty()) {
        cout << " (color: " << colorChannel << ")";
    }
    cout << "\n";
    
    string scriptName = "plot_custom_2d.py";
    ofstream py(scriptName);
    
    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }
    
    py << "#!/usr/bin/env python3\n";
    py << "import pandas as pd\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "import numpy as np\n\n";
    
    py << "# Load unified data\n";
    py << "df = pd.read_csv('" << UNIFIED_DATA_FILE << "')\n";
    py << "print(f'Loaded {len(df)} data points')\n\n";
    
    py << "# Extract channels\n";
    py << "x = df['" << xChannel << "'].values\n";
    py << "y = df['" << yChannel << "'].values\n";
    
    if (!colorChannel.empty()) {
        py << "c = df['" << colorChannel << "'].values\n";
        py << "mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(c)\n";
    } else {
        py << "mask = np.isfinite(x) & np.isfinite(y)\n";
    }
    
    py << "x, y = x[mask], y[mask]\n";
    if (!colorChannel.empty()) {
        py << "c = c[mask]\n";
    }
    py << "print(f'{mask.sum()} valid points')\n\n";
    
    py << "# Create plot\n";
    py << "fig, ax = plt.subplots(figsize=(12, 8))\n";
    
    if (!colorChannel.empty()) {
        py << "scatter = ax.scatter(x, y, c=c, cmap='viridis', s=3, alpha=0.6, edgecolors='none')\n";
        py << "fig.colorbar(scatter, ax=ax, label='" << colorChannel << "')\n";
    } else {
        py << "ax.scatter(x, y, c='blue', s=3, alpha=0.6, edgecolors='none')\n";
    }
    
    py << "ax.set_xlabel('" << xChannel << "', fontsize=12, fontweight='bold')\n";
    py << "ax.set_ylabel('" << yChannel << "', fontsize=12, fontweight='bold')\n";
    py << "ax.set_title('Custom 2D Plot: " << yChannel << " vs " << xChannel << " - " << carName << "', ";
    py << "fontsize=14, fontweight='bold')\n";
    py << "ax.grid(True, alpha=0.3)\n";
    py << "plt.tight_layout()\n";
    py << "plt.savefig('plot_custom_2d.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_custom_2d.png')\n";
    py << "plt.show()\n";
    
    py.close();
    
    cout << "? Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "Run manually: python " << scriptName << "\n";
    }
}

void generateCustom3DPlot(const string& carName, const string& xChannel, const string& yChannel,
                          const string& zChannel, const string& colorChannel = "") {
    cout << "\nGenerating custom 3D plot: " << xChannel << " vs " << yChannel << " vs " << zChannel;
    if (!colorChannel.empty()) {
        cout << " (color: " << colorChannel << ")";
    }
    cout << "\n";
    
    string scriptName = "plot_custom_3d.py";
    ofstream py(scriptName);
    
    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }
    
    py << "#!/usr/bin/env python3\n";
    py << "import pandas as pd\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "from mpl_toolkits.mplot3d import Axes3D\n";
    py << "import numpy as np\n\n";
    
    py << "# Load unified data\n";
    py << "df = pd.read_csv('" << UNIFIED_DATA_FILE << "')\n";
    py << "print(f'Loaded {len(df)} data points')\n\n";
    
    py << "# Extract channels\n";
    py << "x = df['" << xChannel << "'].values\n";
    py << "y = df['" << yChannel << "'].values\n";
    py << "z = df['" << zChannel << "'].values\n";
    
    if (!colorChannel.empty()) {
        py << "c = df['" << colorChannel << "'].values\n";
        py << "mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & np.isfinite(c)\n";
    } else {
        py << "mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)\n";
        py << "c = z  # Color by z-axis if no color channel specified\n";
    }
    
    py << "x, y, z = x[mask], y[mask], z[mask]\n";
    py << "c = c[mask]\n";
    py << "print(f'{mask.sum()} valid points')\n\n";
    
    py << "# Create 3D plot\n";
    py << "fig = plt.figure(figsize=(14, 10))\n";
    py << "ax = fig.add_subplot(111, projection='3d')\n\n";
    
    py << "scatter = ax.scatter(x, y, z, c=c, cmap='viridis', s=2, alpha=0.6, edgecolors='none')\n";
    py << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='" 
       << (colorChannel.empty() ? zChannel : colorChannel) << "')\n\n";
    
    py << "ax.set_xlabel('" << xChannel << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_ylabel('" << yChannel << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_zlabel('" << zChannel << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_title('Custom 3D Plot - " << carName << "', fontsize=14, fontweight='bold', pad=20)\n";
    py << "ax.view_init(elev=25, azim=45)\n";
    py << "plt.tight_layout()\n";
    py << "plt.savefig('plot_custom_3d.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_custom_3d.png')\n";
    py << "plt.show()\n";
    
    py.close();
    
    cout << "? Python script generated: " << scriptName << "\n";
    
    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());
    
    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "Run manually: python " << scriptName << "\n";
    }
}

void customPlotMenu(const CarData& car) {
    // First, ensure unified data is exported
    exportUnifiedPlotData(car);
    
    vector<DataChannel> channels = getAvailableDataChannels();
    
    cout << "\n-====================================================================¬\n";
    cout << "|                    Custom Plot Creator                             |\n";
    cout << "|====================================================================|\n";
    cout << "|  1. Create 2D plot                                                 |\n";
    cout << "|  2. Create 3D plot                                                 |\n";
    cout << "|  0. Back                                                          |\n";
    cout << "L====================================================================-\n";
    cout << "Choice: ";
    
    int plotType;
    cin >> plotType;
    cin.ignore();
    
    if (plotType == 0) return;
    
    // Display available channels
    cout << "\n=== Available Data Channels ===\n";
    for (size_t i = 0; i < channels.size(); i++) {
        cout << (i + 1) << ". " << channels[i].name 
             << " [" << channels[i].unit << "] - " << channels[i].description << "\n";
    }
    
    if (plotType == 1) {
        // 2D plot
        cout << "\nSelect X-axis channel (1-" << channels.size() << "): ";
        int xIdx;
        cin >> xIdx;
        cin.ignore();
        
        if (xIdx < 1 || xIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }
        
        cout << "Select Y-axis channel (1-" << channels.size() << "): ";
        int yIdx;
        cin >> yIdx;
        cin.ignore();
        
        if (yIdx < 1 || yIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }
        
        cout << "Select color channel (0 for none, 1-" << channels.size() << "): ";
        int cIdx;
        cin >> cIdx;
        cin.ignore();
        
        string colorChan = "";
        if (cIdx > 0 && cIdx <= (int)channels.size()) {
            colorChan = channels[cIdx - 1].name;
        }
        
        generateCustom2DPlot(car.name, channels[xIdx - 1].name, channels[yIdx - 1].name, colorChan);
        
    } else if (plotType == 2) {
        // 3D plot
        cout << "\nSelect X-axis channel (1-" << channels.size() << "): ";
        int xIdx;
        cin >> xIdx;
        cin.ignore();
        
        if (xIdx < 1 || xIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }
        
        cout << "Select Y-axis channel (1-" << channels.size() << "): ";
        int yIdx;
        cin >> yIdx;
        cin.ignore();
        
        if (yIdx < 1 || yIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }
        
        cout << "Select Z-axis channel (1-" << channels.size() << "): ";
        int zIdx;
        cin >> zIdx;
        cin.ignore();
        
        if (zIdx < 1 || zIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }
        
        cout << "Select color channel (0 for Z-axis, 1-" << channels.size() << "): ";
        int cIdx;
        cin >> cIdx;
        cin.ignore();
        
        string colorChan = "";
        if (cIdx > 0 && cIdx <= (int)channels.size()) {
            colorChan = channels[cIdx - 1].name;
        }
        
        generateCustom3DPlot(car.name, channels[xIdx - 1].name, channels[yIdx - 1].name,
                            channels[zIdx - 1].name, colorChan);
    }
}

// =========================
// Interactive Plot Menu (Updated)
// =========================

void interactivePlotMenu(const vector<vector<double>>& sumFx, const vector<vector<int>>& cntFx,
                         const vector<vector<double>>& sumFxRL, const vector<vector<int>>& cntFxRL,
                         int nSpeedBins, int nRelBins, int nRLBins, const CarData& car) {
    while (true) {
        cout << "\n-============================================================¬\n";
        cout << "|          Interactive Plotter                               |\n";
        cout << "|============================================================|\n";
        cout << "|  ACCELERATION (WOT) PLOTS:                                 |\n";
        cout << "|  1. Plot Fx vs Slip at specific speed (OLD method)        |\n";
        cout << "|  2. Plot Fx vs Slip at specific speed (LOADED RADIUS)     |\n";
        cout << "|  3. Generate 3D scatter plot (Fx, OLD method)              |\n";
        cout << "|  4. Generate 3D scatter plot (mu, OLD method)              |\n";
        cout << "|  5. Generate 3D scatter plot (Fx, LOADED RADIUS)           |\n";
        cout << "|  6. Generate 3D scatter plot (mu, LOADED RADIUS)           |\n";
        cout << "|  7. View coastdown data and fitted curve                   |\n";
        cout << "|  8. 3D: Slip vs Fx vs Fz (LOADED RADIUS)                   |\n";
        cout << "|  9. 3D: Slip vs mu vs Fz (LOADED RADIUS)                   |\n";
        cout << "|  10. 3D: Slip vs Fx vs ax (LOADED RADIUS)                  |\n";
        cout << "|  11. 3D: Slip vs mu vs ax (LOADED RADIUS)                  |\n";
        cout << "|  12. 3D: Slip vs Speed vs Fz, color: Fx (LOADED RADIUS)    |\n";
        cout << "|                                                            |\n";
        cout << "|  BRAKING PLOTS:                                             |\n";
        cout << "|  13. Brake: mu vs Slip Ratio (all wheels)                  |\n";
        cout << "|  14. Brake: 3D Slip vs Fx vs Fz (all wheels)               |\n";
        cout << "|  17. Brake: mu vs Slip colored by Pressure (NEW)           |\n";
        cout << "|  18. Brake: mu vs Slip colored by Speed (NEW)              |\n";
        cout << "|  19. Brake: Slip vs Pressure colored by mu (NEW)           |\n";
        cout << "|                                                            |\n";
        cout << "|  CUSTOM PLOTS:                                              |\n";
        cout << "|  15. ** Create custom 2D/3D plot (WOT data) **             |\n";
        cout << "|  16. ** Create custom 2D/3D plot (BRAKE data) **           |\n";
        cout << "|                                                            |\n";
        cout << "|  0. Exit plotter                                            |\n";
        cout << "L============================================================-\n";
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
        else if (menuChoice == 13) {
            // Brake: mu vs Slip Ratio
            generateBrakeMuVsSlipPlot(car);
        }
        else if (menuChoice == 14) {
            // Brake: 3D Slip vs Fx vs Fz
            generateBrakeSlipFxFzPlot(car);
        }
        else if (menuChoice == 15) {
            // Custom plot creator (WOT data)
            customPlotMenu(car);
        }
        else if (menuChoice == 16) {
            // Custom plot creator (BRAKE data)
            customBrakePlotMenu(car);
        }
        else if (menuChoice == 17) {
            // Brake: mu vs Slip colored by Pressure
            generateBrakeMuVsSlipColoredByPressure(car);
        }
        else if (menuChoice == 18) {
            // Brake: mu vs Slip colored by Speed
            generateBrakeMuVsSlipColoredBySpeed(car);
        }
        else if (menuChoice == 19) {
            // Brake: Slip vs Pressure colored by mu
            generateBrakeSlipVsPressure(car);
        }
        else {
            cout << "Invalid choice.\n";
        }
        
        cout << "\nPress Enter to continue...";
        cin.ignore(10000, '\n');
        cin.get();
    }
}

void customBrakePlotMenu(const CarData& car) {
    // Check if brake data exists
    bool hasData = false;
    for (size_t i = 0; i < car.brakeSlipSamples_slip.size(); i++) {
        if (!car.brakeSlipSamples_slip[i].empty()) {
            hasData = true;
            break;
        }
    }

    if (!hasData) {
        cout << "\nNo brake slip data available. Process files with brake analysis first.\n";
        return;
    }

    // Export unified brake data for custom plotting
    string brakeDataFile = "unified_brake_plot_data.csv";
    ofstream csv(brakeDataFile);
    if (!csv.is_open()) {
        cerr << "Failed to create brake data file\n";
        return;
    }

    csv << "wheel_id,wheel_name,slip_ratio,mu,Fx_N,Fz_N,speed_kph,brake_pressure_bar\n";

    const char* wheelNames[] = {"FL", "FR", "RL", "RR"};
    int totalSamples = 0;

    for (size_t wheelId = 0; wheelId < car.brakeSlipSamples_slip.size(); wheelId++) {
        for (size_t i = 0; i < car.brakeSlipSamples_slip[wheelId].size(); i++) {
            csv << wheelId << ","
                << wheelNames[wheelId] << ","
                << car.brakeSlipSamples_slip[wheelId][i] << ","
                << car.brakeSlipSamples_mu[wheelId][i] << ","
                << car.brakeSlipSamples_Fx[wheelId][i] << ","
                << car.brakeSlipSamples_Fz[wheelId][i] << ","
                << car.brakeSlipSamples_speed[wheelId][i] << ","
                << car.brakeSlipSamples_pressure[wheelId][i] << "\n";
            totalSamples++;
        }
    }
    csv.close();

    cout << "\n[OK] Unified brake data exported: " << brakeDataFile << " (" << totalSamples << " samples)\n";

    // Available channels for brake data
    vector<DataChannel> channels;
    channels.push_back(DataChannel("wheel_id", "", "Wheel identifier (0=FL,1=FR,2=RL,3=RR)"));
    channels.push_back(DataChannel("slip_ratio", "-", "Brake slip ratio"));
    channels.push_back(DataChannel("mu", "-", "Estimated friction coefficient"));
    channels.push_back(DataChannel("Fx_N", "N", "Longitudinal force"));
    channels.push_back(DataChannel("Fz_N", "N", "Vertical load"));
    channels.push_back(DataChannel("speed_kph", "km/h", "Vehicle speed"));
    channels.push_back(DataChannel("brake_pressure_bar", "bar", "Brake pressure"));

    cout << "\n-====================================================================¬\n";
    cout << "|                    Custom Brake Plot Creator                       |\n";
    cout << "|====================================================================|\n";
    cout << "|  1. Create 2D plot                                                 |\n";
    cout << "|  2. Create 3D plot                                                 |\n";
    cout << "|  0. Back                                                           |\n";
    cout << "L====================================================================-\n";
    cout << "Choice: ";

    int plotType;
    cin >> plotType;
    cin.ignore();

    if (plotType == 0) return;

    // Display available channels
    cout << "\n=== Available Brake Data Channels ===\n";
    for (size_t i = 0; i < channels.size(); i++) {
        cout << (i + 1) << ". " << channels[i].name 
             << " [" << channels[i].unit << "] - " << channels[i].description << "\n";
    }

    if (plotType == 1) {
        // 2D plot
        cout << "\nSelect X-axis channel (1-" << channels.size() << "): ";
        int xIdx;
        cin >> xIdx;
        cin.ignore();

        if (xIdx < 1 || xIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }

        cout << "Select Y-axis channel (1-" << channels.size() << "): ";
        int yIdx;
        cin >> yIdx;
        cin.ignore();

        if (yIdx < 1 || yIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }

        cout << "Select color channel (0 for none, 1-" << channels.size() << "): ";
        int cIdx;
        cin >> cIdx;
        cin.ignore();

        string colorChan = "";
        if (cIdx > 0 && cIdx <= (int)channels.size()) {
            colorChan = channels[cIdx - 1].name;
        }

        generateCustomBrake2DPlot(car.name, brakeDataFile, channels[xIdx - 1].name, 
                                  channels[yIdx - 1].name, colorChan);

    } else if (plotType == 2) {
        // 3D plot
        cout << "\nSelect X-axis channel (1-" << channels.size() << "): ";
        int xIdx;
        cin >> xIdx;
        cin.ignore();

        if (xIdx < 1 || xIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }

        cout << "Select Y-axis channel (1-" << channels.size() << "): ";
        int yIdx;
        cin >> yIdx;
        cin.ignore();

        if (yIdx < 1 || yIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }

        cout << "Select Z-axis channel (1-" << channels.size() << "): ";
        int zIdx;
        cin >> zIdx;
        cin.ignore();

        if (zIdx < 1 || zIdx > (int)channels.size()) {
            cout << "Invalid selection\n";
            return;
        }

        cout << "Select color channel (0 for Z-axis, 1-" << channels.size() << "): ";
        int cIdx;
        cin >> cIdx;
        cin.ignore();

        string colorChan = "";
        if (cIdx > 0 && cIdx <= (int)channels.size()) {
            colorChan = channels[cIdx - 1].name;
        }

        generateCustomBrake3DPlot(car.name, brakeDataFile, channels[xIdx - 1].name, 
                                  channels[yIdx - 1].name, channels[zIdx - 1].name, colorChan);
    }
}

void generateCustomBrake2DPlot(const string& carName, const string& dataFile,
                               const string& xChannel, const string& yChannel, 
                               const string& colorChannel = "") {
    cout << "\nGenerating custom brake 2D plot: " << yChannel << " vs " << xChannel;
    if (!colorChannel.empty()) {
        cout << " (color: " << colorChannel << ")";
    }
    cout << "\n";

    string scriptName = "plot_custom_brake_2d.py";
    ofstream py(scriptName);

    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }

    py << "#!/usr/bin/env python3\n";
    py << "import pandas as pd\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "import numpy as np\n\n";

    py << "# Load brake data\n";
    py << "df = pd.read_csv('" << dataFile << "')\n";
    py << "print(f'Loaded {len(df)} brake data points')\n\n";

    py << "# Extract channels\n";
    py << "x = df['" << xChannel << "'].values\n";
    py << "y = df['" << yChannel << "'].values\n";

    if (!colorChannel.empty()) {
        py << "c = df['" << colorChannel << "'].values\n";
        py << "mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(c)\n";
    } else {
        py << "mask = np.isfinite(x) & np.isfinite(y)\n";
    }

    py << "x, y = x[mask], y[mask]\n";
    if (!colorChannel.empty()) {
        py << "c = c[mask]\n";
    }
    py << "print(f'{mask.sum()} valid points')\n\n";

    py << "# Create plot\n";
    py << "fig, ax = plt.subplots(figsize=(12, 8))\n";

    if (!colorChannel.empty()) {
        py << "scatter = ax.scatter(x, y, c=c, cmap='viridis', s=3, alpha=0.6, edgecolors='none')\n";
        py << "fig.colorbar(scatter, ax=ax, label='" << colorChannel << "')\n";
    } else {
        py << "ax.scatter(x, y, c='blue', s=3, alpha=0.6, edgecolors='none')\n";
    }

    py << "ax.set_xlabel('" << xChannel << "', fontsize=12, fontweight='bold')\n";
    py << "ax.set_ylabel('" << yChannel << "', fontsize=12, fontweight='bold')\n";
    py << "ax.set_title('Custom Brake Plot: " << yChannel << " vs " << xChannel << " - " << carName << "', ";
    py << "fontsize=14, fontweight='bold')\n";
    py << "ax.grid(True, alpha=0.3)\n";
    py << "plt.tight_layout()\n";
    py << "plt.savefig('plot_custom_brake_2d.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_custom_brake_2d.png')\n";
    py << "plt.show()\n";

    py.close();

    cout << "✓ Python script generated: " << scriptName << "\n";

    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());

    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "Run manually: python " << scriptName << "\n";
    }
}

void generateCustomBrake3DPlot(const string& carName, const string& dataFile,
                               const string& xChannel, const string& yChannel,
                               const string& zChannel, const string& colorChannel = "") {
    cout << "\nGenerating custom brake 3D plot: " << xChannel << " vs " << yChannel << " vs " << zChannel;
    if (!colorChannel.empty()) {
        cout << " (color: " << colorChannel << ")";
    }
    cout << "\n";

    string scriptName = "plot_custom_brake_3d.py";
    ofstream py(scriptName);

    if (!py.is_open()) {
        cerr << "Failed to create Python script\n";
        return;
    }

    py << "#!/usr/bin/env python3\n";
    py << "import pandas as pd\n";
    py << "import matplotlib.pyplot as plt\n";
    py << "from mpl_toolkits.mplot3d import Axes3D\n";
    py << "import numpy as np\n\n";

    py << "# Load brake data\n";
    py << "df = pd.read_csv('" << dataFile << "')\n";
    py << "print(f'Loaded {len(df)} brake data points')\n\n";

    py << "# Extract channels\n";
    py << "x = df['" << xChannel << "'].values\n";
    py << "y = df['" << yChannel << "'].values\n";
    py << "z = df['" << zChannel << "'].values\n";

    if (!colorChannel.empty()) {
        py << "c = df['" << colorChannel << "'].values\n";
        py << "mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & np.isfinite(c)\n";
    } else {
        py << "mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)\n";
        py << "c = z  # Color by z-axis if no color channel specified\n";
    }

    py << "x, y, z = x[mask], y[mask], z[mask]\n";
    py << "c = c[mask]\n";
    py << "print(f'{mask.sum()} valid points')\n\n";

    py << "# Create 3D plot\n";
    py << "fig = plt.figure(figsize=(14, 10))\n";
    py << "ax = fig.add_subplot(111, projection='3d')\n\n";

    py << "scatter = ax.scatter(x, y, z, c=c, cmap='viridis', s=2, alpha=0.6, edgecolors='none')\n";
    py << "fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='" 
       << (colorChannel.empty() ? zChannel : colorChannel) << "')\n\n";

    py << "ax.set_xlabel('" << xChannel << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_ylabel('" << yChannel << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_zlabel('" << zChannel << "', fontsize=12, fontweight='bold', labelpad=10)\n";
    py << "ax.set_title('Custom Brake 3D Plot - " << carName << "', fontsize=14, fontweight='bold', pad=20)\n";
    py << "ax.view_init(elev=25, azim=45)\n";
    py << "plt.tight_layout()\n";
    py << "plt.savefig('plot_custom_brake_3d.png', dpi=300, bbox_inches='tight')\n";
    py << "print('Plot saved as: plot_custom_brake_3d.png')\n";
    py << "plt.show()\n";

    py.close();

    cout << "✓ Python script generated: " << scriptName << "\n";

    string pythonCmd = "python " + scriptName;
    int result = system(pythonCmd.c_str());

    if (result != 0) {
        cout << "\nNote: Could not auto-execute Python script.\n";
        cout << "Run manually: python " << scriptName << "\n";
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
cout << (savedCars.size() + 5) << " - Compute reference speed (KF+RTS)\n";
if (ENABLE_WHEEL_DIFF_SPEED_EST) {
    cout << (savedCars.size() + 6) << " - Compute speed & acceleration estimation (Method 3)\n";
    cout << (savedCars.size() + 7) << " - Telemetry Viewer\n";
    cout << (savedCars.size() + 8) << " - Quit\n\n";
} else {
    cout << (savedCars.size() + 6) << " - Telemetry Viewer\n";
    cout << (savedCars.size() + 7) << " - Quit\n\n";
}

cout << "Select option: ";
int choice;
cin >> choice;
cin.ignore();

int quitOption   = ENABLE_WHEEL_DIFF_SPEED_EST ? (int)(savedCars.size() + 8) : (int)(savedCars.size() + 7);
int tvOption     = ENABLE_WHEEL_DIFF_SPEED_EST ? (int)(savedCars.size() + 7) : (int)(savedCars.size() + 6);
int method3Option = (int)(savedCars.size() + 6);  // only valid when ENABLE_WHEEL_DIFF_SPEED_EST

if (choice == quitOption) {
    cout << "Exiting...\n";
    return 0;
}

if (choice == tvOption) {
    // TELEMETRY VIEWER
    telemetryViewerMenu();
    return 0;
}

if (ENABLE_WHEEL_DIFF_SPEED_EST && choice == method3Option) {
    // COMPUTE METHOD 3 SPEED & ACCELERATION ESTIMATION
    vector<string> inputFiles = listInputFiles();

    if (inputFiles.empty()) {
        cout << "No input files found in '" << INPUT_FILES_DIR << "/' folder.\n";
        cout << "Press Enter to continue...";
        cin.get();
        return 0;
    }

    cout << "\nSelect input file for Method 3 speed & acceleration estimation:\n";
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
    computeWheelDiffSpeedAndSave(selectedFile);

    cout << "\nPress Enter to continue...";
    cin.get();
    return 0;
}

if (choice == savedCars.size() + 5) {
    // COMPUTE REFERENCE SPEED
    vector<string> inputFiles = listInputFiles();

    if (inputFiles.empty()) {
        cout << "No input files found in '" << INPUT_FILES_DIR << "/' folder.\n";
        cout << "Press Enter to continue...";
        cin.get();
        return 0;
    }

    cout << "\nSelect input file for reference speed computation:\n";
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
    computeReferenceSpeedAndSave(selectedFile);

    cout << "\nPress Enter to continue...";
    cin.get();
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
        cout << "Stored total drag: F = " << currentCar.totalDrag.A
            << " + " << currentCar.totalDrag.B << "*v + "
            << currentCar.totalDrag.C << "*v^2\n";
        cout << "Based on " << currentCar.totalDrag.numPoints << " coastdown points (";
        cout << currentCar.coastdownSpeeds.size() << " raw points stored)\n";
        cout << "Last updated: " << currentCar.totalDrag.timestamp << "\n";
        cout << "Slip relative data (OLD): " << currentCar.slipRelSamples_slip.size() << " raw samples\n";
        cout << "Slip loaded radius data (NEW): " << currentCar.slipRLSamples_slip.size() << " raw samples\n\n";

        // =========================
        // OPTION TO USE STORED DATA OR PROCESS NEW FILES
        // =========================
        
        bool hasStoredSlipData = (currentCar.slipRelSamples_slip.size() >= 50 || 
                                  currentCar.slipRLSamples_slip.size() >= 50);
        
        if (hasStoredSlipData) {
            cout << "-====================================================================¬\n";
            cout << "|  Sufficient stored data found! What would you like to do?         |\n";
            cout << "|====================================================================|\n";
            cout << "|  1 - Enter interactive plotter (use stored data)                  |\n";
            cout << "|  2 - Process new input file(s)                                    |\n";
            cout << "|  3 - Exit                                                         |\n";
            cout << "L====================================================================-\n";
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
        vector<double> racebox_speed_kph;  // Racebox speed channel (delay-corrected)
        vector<double> ref_speed_kph;      // Precomputed reference speed (KF+RTS), from speed_ref_kph column
        vector<double> speed_est_kph;      // Method 3 estimated speed, from speed_est_kph column
        vector<double> accel_est_mps2;     // Method 3 estimated acceleration, from accel_est_mps2 column
        vector<int> gear;
        vector<double> rpm, gearChangeTime;
        vector<double> lastGearChangeTime;
        vector<double> brake_front, brake_rear;  // Brake pressure channels (bar)
        bool hasWheelSpeeds;
        bool hasGear, hasRPM, hasGearChangeTime;
        bool hasGPSSpeed, hasRaceboxSpeed;  // Speed source flags
        bool hasRefSpeed;                   // true when speed_ref_kph column was found in input file
        bool hasSpeedEst;                   // true when speed_est_kph column was found in input file
        bool hasAccelEst;                   // true when accel_est_mps2 column was found in input file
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
        int cRaceboxSpeed = findColByKey(header, { "speed_racebox" });
        int cRefSpeedCol = findColByKey(header, { "speed_ref_kph" });
        int cSpeedEstCol  = findColByKey(header, { "speed_est_kph" });
        int cAccelEstCol  = findColByKey(header, { "accel_est_mps2" });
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
        bool hasRaceboxSpeed = (cRaceboxSpeed >= 0);
        bool hasRefSpeed = (cRefSpeedCol >= 0);
        bool hasSpeedEst = (cSpeedEstCol >= 0);
        bool hasAccelEst = (cAccelEstCol >= 0);
        
        // Log whether precomputed speed columns were found
        if (hasRefSpeed) {
            cout << "[INFO] " << selectedFile << ": 'speed_ref_kph' column found - will use precomputed reference speed (skipping KF computation).\n";
        } else if (hasSpeedEst) {
            cout << "[INFO] " << selectedFile << ": 'speed_est_kph' column found - will use Method 3 estimated speed for brake analysis.\n";
        } else {
            if (ENABLE_KF_RTS_SPEED_ESTIMATION) {
                cout << "[INFO] " << selectedFile << ": No precomputed speed column - will compute reference speed using KF+RTS smoother (Option 3).\n";
            } else {
                cout << "[INFO] " << selectedFile << ": No precomputed speed column and KF+RTS disabled - will use delay-synchronized GPS/Racebox speed directly (Option 4 fallback).\n";
            }
        }
        if (hasAccelEst && USE_ESTIMATED_ACCEL_IN_ANALYSIS) {
            cout << "[INFO] " << selectedFile << ": 'accel_est_mps2' column found - will use estimated acceleration (USE_ESTIMATED_ACCEL_IN_ANALYSIS=1).\n";
        }
        
        // Check which brake and yaw sensors are available
        bool hasBrakeFront = (cBrakeFront >= 0);
        bool hasBrakeRear = (cBrakeRear >= 0);
        bool hasGyroZ = (cGyroZ >= 0);
        bool hasYawFront = (cYawFront >= 0);
        bool hasYawRear = (cYawRear >= 0);

        if (!hasWheelSpeeds && !hasGPSSpeed && !hasRaceboxSpeed) {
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
        SparseChannel sparseGpsSpeed, sparseRaceboxSpeed, sparseTps, sparseRpm, sparseGct;
        SparseChannel sparseBrakeFront, sparseBrakeRear;
        SparseChannel sparseGyroZ, sparseYawFront, sparseYawRear;
        SparseChannel sparseRefSpeed, sparseSpeedEst, sparseAccelEst;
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
            }

            // CRITICAL: ALWAYS read GPS speed if available
            // GPS speed is interpolated to uniform grid like all other channels
            // Usage:
            //   - BRAKE SLIP: GPS speed is REQUIRED as reference velocity for ALL wheels (including fronts)
            //                 Using driven wheel speeds as reference would contaminate brake slip measurements
            //   - WOT SLIP:   GPS speed is ONLY used as fallback when front wheel speeds unavailable
            if (hasGPSSpeed && cGPSSpeed >= 0 && cGPSSpeed < (int)row.size() && toDouble(row[cGPSSpeed], tmp)) {
                sparseGpsSpeed.addSample(tsec, tmp);
            }

            // CRITICAL: ALWAYS read Racebox speed if available
            // Racebox speed is handled identically to GPS speed (delay-corrected, interpolated)
            // Can be selected as reference speed for brake slip analysis via USE_RACEBOX_SPEED_FOR_BRAKE_REF
            if (hasRaceboxSpeed && cRaceboxSpeed >= 0 && cRaceboxSpeed < (int)row.size() && toDouble(row[cRaceboxSpeed], tmp)) {
                sparseRaceboxSpeed.addSample(tsec, tmp);
            }

            // Read precomputed reference speed column if available (in km/h)
            if (hasRefSpeed && cRefSpeedCol >= 0 && cRefSpeedCol < (int)row.size() && toDouble(row[cRefSpeedCol], tmp)) {
                sparseRefSpeed.addSample(tsec, tmp);
            }

            // Read Method 3 estimated speed column if available (in km/h)
            if (hasSpeedEst && cSpeedEstCol >= 0 && cSpeedEstCol < (int)row.size() && toDouble(row[cSpeedEstCol], tmp)) {
                sparseSpeedEst.addSample(tsec, tmp);
            }

            // Read Method 3 estimated acceleration column if available (in m/s2)
            if (hasAccelEst && cAccelEstCol >= 0 && cAccelEstCol < (int)row.size() && toDouble(row[cAccelEstCol], tmp)) {
                sparseAccelEst.addSample(tsec, tmp);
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
        // Auto-detect and correct GPS delay BEFORE interpolation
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

        // GPS delay auto-sync: estimate delay and shift timestamps
        if (ENABLE_GPS_DELAY_AUTO_SYNC && hasGPSSpeed && !sparseGpsSpeed.empty() && sparseGpsSpeed.times.size() >= GPS_DELAY_MIN_SAMPLES) {
            cout << "\n=== GPS Delay Auto-Sync ===\n";
            cout << "Analyzing GPS delay for: " << selectedFile << "\n";

            // Build reference signals at uniform intervals for correlation
            vector<double> testTimeGrid = generateUniformTimeGrid(tMin, tMax, sampleRate);

            // Interpolate signals to uniform grid for correlation
            vector<double> wheelRef, axRef, gpsTest;

            if (hasWheelSpeeds && !sparseFL.empty() && !sparseFR.empty()) {
                // Primary: use front wheel speed as reference
                vector<double> fl = interpolateSparseChannel(sparseFL, testTimeGrid, 0.0);
                vector<double> fr = interpolateSparseChannel(sparseFR, testTimeGrid, 0.0);
                wheelRef.resize(testTimeGrid.size());
                for (size_t i = 0; i < testTimeGrid.size(); i++) {
                    wheelRef[i] = 0.5 * (fl[i] + fr[i]);
                }
            }

            if (!sparseAx.empty()) {
                axRef = interpolateSparseChannel(sparseAx, testTimeGrid, 0.0);
            }

            gpsTest = interpolateSparseChannel(sparseGpsSpeed, testTimeGrid, 0.0);

            // Build clean-segment mask: exclude braking events so the correlation is
            // not biased by wheel-speed drop (the very phenomenon we're measuring).
            // Mask is true for "clean" samples: no braking on either axle.
            vector<bool> cleanMask(testTimeGrid.size(), true);
            if (hasBrakeFront || hasBrakeRear) {
                vector<double> bfInterp = interpolateSparseChannel(sparseBrakeFront, testTimeGrid, 0.0);
                vector<double> brInterp = interpolateSparseChannel(sparseBrakeRear,  testTimeGrid, 0.0);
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
                for (size_t i = 0; i < sparseGpsSpeed.times.size(); i++) {
                    sparseGpsSpeed.times[i] -= delaySeconds;
                }

                cout << "[OK] GPS timestamps shifted by " << setprecision(3) << -delaySeconds 
                     << " s to compensate\n";

                // Update time bounds if GPS data extends beyond previous range
                if (!sparseGpsSpeed.times.empty()) {
                    tMin = min(tMin, sparseGpsSpeed.times.front());
                    tMax = max(tMax, sparseGpsSpeed.times.back());
                }
            } else {
                cout << "[OK] GPS delay negligible, no correction needed\n";
            }

            cout << "\n";
        }

        // Racebox speed delay auto-sync: apply same delay correction as GPS
        if (ENABLE_GPS_DELAY_AUTO_SYNC && hasRaceboxSpeed && !sparseRaceboxSpeed.empty() && sparseRaceboxSpeed.times.size() >= GPS_DELAY_MIN_SAMPLES) {
            cout << "=== Racebox Speed Delay Auto-Sync ===\n";
            cout << "Analyzing Racebox speed delay for: " << selectedFile << "\n";

            // Build reference signals at uniform intervals for correlation
            vector<double> testTimeGrid = generateUniformTimeGrid(tMin, tMax, sampleRate);

            // Interpolate signals to uniform grid for correlation
            vector<double> wheelRef, axRef, raceboxTest;

            if (hasWheelSpeeds && !sparseFL.empty() && !sparseFR.empty()) {
                // Primary: use front wheel speed as reference
                vector<double> fl = interpolateSparseChannel(sparseFL, testTimeGrid, 0.0);
                vector<double> fr = interpolateSparseChannel(sparseFR, testTimeGrid, 0.0);
                wheelRef.resize(testTimeGrid.size());
                for (size_t i = 0; i < testTimeGrid.size(); i++) {
                    wheelRef[i] = 0.5 * (fl[i] + fr[i]);
                }
            }

            if (!sparseAx.empty()) {
                axRef = interpolateSparseChannel(sparseAx, testTimeGrid, 0.0);
            }

            raceboxTest = interpolateSparseChannel(sparseRaceboxSpeed, testTimeGrid, 0.0);

            // Build clean-segment mask (same logic as GPS above)
            vector<bool> cleanMask(testTimeGrid.size(), true);
            if (hasBrakeFront || hasBrakeRear) {
                vector<double> bfInterp = interpolateSparseChannel(sparseBrakeFront, testTimeGrid, 0.0);
                vector<double> brInterp = interpolateSparseChannel(sparseBrakeRear,  testTimeGrid, 0.0);
                for (size_t mi = 0; mi < testTimeGrid.size(); mi++) {
                    if (bfInterp[mi] > BRAKE_PRESSURE_ON_THRESHOLD ||
                        brInterp[mi] > BRAKE_PRESSURE_ON_THRESHOLD) {
                        cleanMask[mi] = false;
                    }
                }
            }

            // Estimate delay using clean (non-braking) segments only
            int delaySamples = estimateGpsDelaySamples(wheelRef, raceboxTest, axRef, sampleRate, cleanMask);
            double delaySeconds = delaySamples / sampleRate;

            cout << "Detected Racebox speed delay: " << fixed << setprecision(3) << delaySeconds << " s (" 
                 << delaySamples << " samples @ " << setprecision(1) << sampleRate << " Hz)\n";

            if (fabs(delaySeconds) >= 0.01) {  // Only apply if significant (>10ms)
                // Shift Racebox speed timestamps to compensate for delay
                for (size_t i = 0; i < sparseRaceboxSpeed.times.size(); i++) {
                    sparseRaceboxSpeed.times[i] -= delaySeconds;
                }

                cout << "[OK] Racebox speed timestamps shifted by " << setprecision(3) << -delaySeconds 
                     << " s to compensate\n";

                // Update time bounds if Racebox speed data extends beyond previous range
                if (!sparseRaceboxSpeed.times.empty()) {
                    tMin = min(tMin, sparseRaceboxSpeed.times.front());
                    tMax = max(tMax, sparseRaceboxSpeed.times.back());
                }
            } else {
                cout << "[OK] Racebox speed delay negligible, no correction needed\n";
            }

            cout << "\n";
        }

        // =========================
        // Interpolate sparse channels to uniform time grid
        // =========================
        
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
        fd.hasGPSSpeed = hasGPSSpeed;
        fd.hasRaceboxSpeed = hasRaceboxSpeed;
        fd.hasRefSpeed = hasRefSpeed;
        fd.hasSpeedEst = hasSpeedEst;
        fd.hasAccelEst = hasAccelEst;

        fd.t_s = uniformTime;
        fd.ax_mps2 = interpolateSparseChannel(sparseAx, uniformTime, 0.0);
        fd.tps = interpolateSparseChannel(sparseTps, uniformTime, 0.0);

        // CRITICAL: GPS speed is ALWAYS interpolated to uniform grid
        // This ensures it's available as a proper time-aligned channel like wheel speeds
        fd.gps_speed_kph = interpolateSparseChannel(sparseGpsSpeed, uniformTime, 0.0);

        // Racebox speed is also always interpolated when available
        fd.racebox_speed_kph = interpolateSparseChannel(sparseRaceboxSpeed, uniformTime, 0.0);

        // Precomputed reference speed (from speed_ref_kph column): interpolated when available
        fd.ref_speed_kph = hasRefSpeed ? interpolateSparseChannel(sparseRefSpeed, uniformTime, 0.0)
                                       : vector<double>(uniformTime.size(), 0.0);

        // Method 3 estimated speed (from speed_est_kph column): interpolated when available
        fd.speed_est_kph = hasSpeedEst ? interpolateSparseChannel(sparseSpeedEst, uniformTime, 0.0)
                                       : vector<double>(uniformTime.size(), 0.0);

        // Method 3 estimated acceleration (from accel_est_mps2 column): interpolated when available
        fd.accel_est_mps2 = hasAccelEst ? interpolateSparseChannel(sparseAccelEst, uniformTime, 0.0)
                                        : vector<double>(uniformTime.size(), 0.0);

        if (hasWheelSpeeds) {
            // Interpolate all wheel speeds to uniform grid
            fd.wfl_kph = interpolateSparseChannel(sparseFL, uniformTime, 0.0);
            fd.wfr_kph = interpolateSparseChannel(sparseFR, uniformTime, 0.0);
            fd.wrl_kph = interpolateSparseChannel(sparseRL, uniformTime, 0.0);
            fd.wrr_kph = interpolateSparseChannel(sparseRR, uniformTime, 0.0);
            // GPS speed already interpolated above (needed for brake slip on driven wheels)
        } else {
            // No wheel speeds available - fill with zeros
            // GPS speed will be primary velocity source
            fd.wfl_kph = vector<double>(uniformTime.size(), 0.0);
            fd.wfr_kph = vector<double>(uniformTime.size(), 0.0);
            fd.wrl_kph = vector<double>(uniformTime.size(), 0.0);
            fd.wrr_kph = vector<double>(uniformTime.size(), 0.0);
        }
        
        fd.gear = interpolateSparseChannelInt(sparseGear, uniformTime, 0);
        fd.rpm = interpolateSparseChannel(sparseRpm, uniformTime, 0.0);
        
        // Interpolate brake signals (bar)
        fd.brake_front = interpolateSparseChannel(sparseBrakeFront, uniformTime, 0.0);
        fd.brake_rear = interpolateSparseChannel(sparseBrakeRear, uniformTime, 0.0);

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
            double brakeFrontVal = (i < fd.brake_front.size()) ? fd.brake_front[i] : 0.0;
            double brakeRearVal = (i < fd.brake_rear.size()) ? fd.brake_rear[i] : 0.0;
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
    }  // ? ZAMKNIJ PĘTLĘ for (size_t fileIdx...)
    
    // =========================
    // PHASE 2: FIT COASTDOWN (or use predefined values)
    // =========================

    double A, B, C;

    // Check if using predefined total drag (for debugging)
    if (USE_PREDEFINED_ROAD_LOAD) {
        A = PREDEFINED_ROAD_LOAD_A;
        B = PREDEFINED_ROAD_LOAD_B;

        if (USE_KNOWN_DRAG) {
            C = 0.0;  // C is calculated from drag formula
            cout << "\n-====================================================================¬\n";
            cout << "|  USING PREDEFINED TOTAL DRAG (DEBUG MODE)                          |\n";
            cout << "|====================================================================|\n";
            cout << "|  Rolling resistance: F_roll = " << A << " + " << B << "*v             |\n";
            cout << "|  Drag: calculated from CdA = " << AERO_CDA << "                       |\n";
            cout << "L====================================================================-\n";
        } else {
            C = PREDEFINED_ROAD_LOAD_C;
            cout << "\n-====================================================================¬\n";
            cout << "|  USING PREDEFINED TOTAL DRAG (DEBUG MODE)                          |\n";
            cout << "|====================================================================|\n";
            cout << "|  F_total_drag = " << A << " + " << B << "*v + " << C << "*v2            |\n";
            cout << "L==============================================================================-\n";
        }

        // Still collect coastdown data for potential future use, but don't fit
        cout << "Coastdown data collected but NOT used for fitting: " 
             << allFilesCoastV.size() << " points\n";

        // Optionally update car data with predefined values
        currentCar.totalDrag.A = A;
        currentCar.totalDrag.B = B;
        currentCar.totalDrag.C = C;
        currentCar.totalDrag.numPoints = 0;  // Mark as predefined
        currentCar.totalDrag.timestamp = getCurrentTimestamp() + " (PREDEFINED)";
        
    } else {
        // Original coastdown fitting logic
        A = currentCar.totalDrag.A;
        B = currentCar.totalDrag.B;
        C = currentCar.totalDrag.C;

        if (processAllFiles) {
            cout << "\n=== PHASE 2: Fitting combined coastdown from all files ===\n";
            cout << "Total coastdown points collected: " << allFilesCoastV.size() << "\n";
        }

        // Combine with existing stored data if available
        vector<double> combinedCoastV = currentCar.coastdownSpeeds;
        vector<double> combinedCoastF = currentCar.coastdownForces;
        combinedCoastV.insert(combinedCoastV.end(), allFilesCoastV.begin(), allFilesCoastV.end());
        combinedCoastF.insert(combinedCoastF.end(), allFilesCoastF.begin(), allFilesCoastF.end());

        TotalDragCoeff newCoeff, combinedCoeff;
        bool hasNewCoastdown = (allFilesCoastV.size() >= 12);

        if (hasNewCoastdown) {
            bool newFitOK;
            if (USE_KNOWN_DRAG) {
                newFitOK = fitTotalDragAB(allFilesCoastV, allFilesCoastF, newCoeff.A, newCoeff.B);
                newCoeff.C = 0.0;
            } else {
                newFitOK = fitTotalDragABC(allFilesCoastV, allFilesCoastF, newCoeff.A, newCoeff.B, newCoeff.C);
            }
            newCoeff.numPoints = allFilesCoastV.size();
            newCoeff.timestamp = getCurrentTimestamp();

            if (newFitOK) {
                cout << "New fit from " << (processAllFiles ? "all files" : "file") << ": F = " 
                     << newCoeff.A << " + " << newCoeff.B << "*v + " << newCoeff.C << "*v^2\n";
            }

            if (!isNewCar && currentCar.totalDrag.numPoints > 0 && !currentCar.coastdownSpeeds.empty()) {
                bool combinedFitOK;
                if (USE_KNOWN_DRAG) {
                    combinedFitOK = fitTotalDragAB(combinedCoastV, combinedCoastF, combinedCoeff.A, combinedCoeff.B);
                    combinedCoeff.C = 0.0;
                } else {
                    combinedFitOK = fitTotalDragABC(combinedCoastV, combinedCoastF, 
                                                  combinedCoeff.A, combinedCoeff.B, combinedCoeff.C);
                }
                combinedCoeff.numPoints = combinedCoastV.size();
                combinedCoeff.timestamp = getCurrentTimestamp();

                if (combinedFitOK) {
                    cout << "Combined fit (" << combinedCoastV.size() << " points): F = "
                         << combinedCoeff.A << " + " << combinedCoeff.B << "*v + "
                         << combinedCoeff.C << "*v^2\n";
                }

                writeCoastdownComparison(currentCar.totalDrag, newCoeff, combinedCoeff);

                cout << "\nWhich total drag should be saved?\n";
                cout << "1 - Keep OLD fit\n";
                cout << "2 - Use NEW fit only\n";
                cout << "3 - Use COMBINED fit (recommended)\n";
                cout << "Choice: ";
                int fitChoice;
                cin >> fitChoice;
                cin.ignore();

                if (fitChoice == 2) {
                    A = newCoeff.A; B = newCoeff.B; C = newCoeff.C;
                    currentCar.totalDrag = newCoeff;
                    currentCar.coastdownSpeeds = allFilesCoastV;
                    currentCar.coastdownForces = allFilesCoastF;
                } else if (fitChoice == 3 && combinedFitOK) {
                    A = combinedCoeff.A; B = combinedCoeff.B; C = combinedCoeff.C;
                    currentCar.totalDrag = combinedCoeff;
                    currentCar.coastdownSpeeds = combinedCoastV;
                    currentCar.coastdownForces = combinedCoastF;
                }
            } else {
                if (newFitOK) {
                    A = newCoeff.A; B = newCoeff.B; C = newCoeff.C;
                    currentCar.totalDrag = newCoeff;
                    currentCar.coastdownSpeeds = allFilesCoastV;
                    currentCar.coastdownForces = allFilesCoastF;
                }
            }
        } else {
            if (isNewCar || currentCar.totalDrag.numPoints == 0) {
                cout << "WARNING: Not enough coastdown data. Using A=B=C=0.\n";
                A = B = C = 0;
            } else {
                cout << "Using stored total drag coefficients.\n";
            }
        }

        cout << "\nFinal total drag: F = " << A << " + " << B << "*v + " << C << "*v^2\n";
        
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
                   << "Fz_front_N,Fz_rear_N,R_eff_front_m,R_eff_rear_m,F_total_drag_N,Fx_est_per_tire_N\n";

        // Truncate (or create) the brake rejection log for this analysis run
        if (ENABLE_BRAKE_SLIP_ANALYSIS) {
            ofstream rejLogInit(OUT_BRAKE_REJECTION_LOG, ios::trunc);
            if (rejLogInit.is_open()) {
                rejLogInit << "# Brake slip sample/event rejection log\n";
                rejLogInit << "# Rejection reasons:\n";
                rejLogInit << "#   vref_below_wheel  : KF v_ref < max wheel speed (physically impossible)\n";
                rejLogInit << "#   speed_below_min   : v_ref < BRAKE_STATE_MIN_SPEED during active braking\n";
                rejLogInit << "#   rls_not_init      : RLS not yet initialized (first sample of event)\n";
                rejLogInit << "#   rls_convergence   : RLS convergence filter dropped sample (initial period or high P)\n";
                rejLogInit << "#   event_too_short   : event duration < MIN_BRAKE_EVENT_DURATION\n";
                rejLogInit << "# Per-wheel format: :FL:N:FR:N:RL:N:RR:N\n";
                rejLogInit << "# Generated: " << getCurrentTimestamp() << "\n";
            }
        }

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

            // Initialize brake event states (one per wheel) with event segmentation
            BrakeEventState eventFL, eventFR, eventRL, eventRR;

            // Pass 1: 2-state KF forward pass + RTS smoother to produce smoothed reference speed.
            // State: x = [v (m/s), b_a (m/s²)].  Eliminates lag from GPS/RaceBox during braking.
            // Adaptive R: inflates measurement noise when braking + large innovation detected.
            // Priority order for reference speed:
            //   1. speed_ref_kph column (KF+RTS precomputed) - always preferred
            //   2. speed_est_kph column (Method 3 precomputed) - used when speed_ref_kph absent
            //   3. KF+RTS computed on-the-fly (if ENABLE_KF_RTS_SPEED_ESTIMATION=1)
            //   4. Direct GPS/Racebox speed (if KF disabled and no precomputed column)
            vector<double> vRefSmoothed_mps(fd.t_s.size(), 0.0);
            // vRefBelowWheelSpeed[i] = true when the raw KF speed was below max wheel speed before
            // clamping (physically impossible → sample is rejected from slip analysis).
            vector<bool> vRefBelowWheelSpeed(fd.t_s.size(), false);

            // Helper lambda for wheel-speed lower-bound clamp (shared by all paths)
            auto applyWheelClamp = [&]() {
                for (size_t i = 0; i < fd.t_s.size() && i < vRefSmoothed_mps.size(); i++) {
                    double bfC = (i < fd.brake_front.size()) ? fd.brake_front[i] : 0.0;
                    double brC = (i < fd.brake_rear.size())  ? fd.brake_rear[i]  : 0.0;
                    bool clampBraking = (bfC > BRAKE_PRESSURE_ON_THRESHOLD ||
                                        brC > BRAKE_PRESSURE_ON_THRESHOLD);
                    if (clampBraking && fd.hasWheelSpeeds) {
                        double vFrontKph = 0.5 * (fd.wfl_kph[i] + fd.wfr_kph[i]);
                        double vRearKph  = 0.5 * (fd.wrl_kph[i] + fd.wrr_kph[i]);
                        double vWheelMax_mps = max(vFrontKph, vRearKph) * KPH_TO_MPS;
                        if (isfinite(vWheelMax_mps) &&
                            vRefSmoothed_mps[i] < vWheelMax_mps - KF_WHEEL_CLAMP_MARGIN_MPS) {
                            vRefBelowWheelSpeed[i] = true;
                            vRefSmoothed_mps[i] = vWheelMax_mps;
                        }
                    }
                }
            };

            if (ENABLE_BRAKE_SLIP_ANALYSIS && fd.hasWheelSpeeds) {
                if (fd.hasRefSpeed) {
                    // Use precomputed reference speed from 'speed_ref_kph' column
                    cout << "[INFO] Using precomputed reference speed from 'speed_ref_kph' column.\n";
                    for (size_t i = 0; i < fd.t_s.size(); i++) {
                        vRefSmoothed_mps[i] = fd.ref_speed_kph[i] * KPH_TO_MPS;
                    }
                    applyWheelClamp();
                } else if (fd.hasSpeedEst) {
                    // Use Method 3 estimated speed from 'speed_est_kph' column
                    cout << "[INFO] Using Method 3 estimated speed from 'speed_est_kph' column.\n";
                    for (size_t i = 0; i < fd.t_s.size(); i++) {
                        vRefSmoothed_mps[i] = fd.speed_est_kph[i] * KPH_TO_MPS;
                    }
                    applyWheelClamp();
                } else if (ENABLE_KF_RTS_SPEED_ESTIMATION) {
                vector<KFStep> kfHistory;
                kfHistory.reserve(fd.t_s.size());

                // 2-state: [v, b_a]
                double kf_v  = 0.0;
                double kf_b  = 0.0;
                double kf_P00 = KF_SPEED_INITIAL_P;
                double kf_P01 = 0.0;
                double kf_P11 = KF_ACCEL_BIAS_INITIAL_P;
                bool kf_initialized = false;
                const double R_base = KF_SPEED_MEAS_NOISE_MPS * KF_SPEED_MEAS_NOISE_MPS;

                for (size_t i = 0; i < fd.t_s.size(); i++) {
                    double dt = (i > 0) ? (fd.t_s[i] - fd.t_s[i - 1]) : (1.0 / INTERPOLATION_SAMPLE_RATE_HZ);
                    double ax = isfinite(fd.ax_mps2[i]) ? fd.ax_mps2[i] : 0.0;

                    // Read brake pressure for adaptive-R check (available from FileData)
                    double brakeFrontPressKF = (i < fd.brake_front.size()) ? fd.brake_front[i] : 0.0;
                    double brakeRearPressKF  = (i < fd.brake_rear.size())  ? fd.brake_rear[i]  : 0.0;
                    bool isBrakingNow = (brakeFrontPressKF > BRAKE_PRESSURE_ON_THRESHOLD ||
                                        brakeRearPressKF  > BRAKE_PRESSURE_ON_THRESHOLD);

                    // Select measurement: GPS/RaceBox first, then robust axle-average wheel speed
                    double vMeas_mps = 0.0;
                    bool hasMeas = false;
                    if (USE_RACEBOX_SPEED_FOR_BRAKE_REF && fd.hasRaceboxSpeed &&
                        i < fd.racebox_speed_kph.size() && isfinite(fd.racebox_speed_kph[i])) {
                        vMeas_mps = fd.racebox_speed_kph[i] * KPH_TO_MPS;
                        hasMeas = true;
                    } else if (fd.hasGPSSpeed && i < fd.gps_speed_kph.size() && isfinite(fd.gps_speed_kph[i])) {
                        vMeas_mps = fd.gps_speed_kph[i] * KPH_TO_MPS;
                        hasMeas = true;
                    } else {
                        // Fallback: use max(frontAxleAvg, rearAxleAvg) for robustness
                        // against a single spiky wheel sensor
                        double wfl = fd.wfl_kph[i], wfr = fd.wfr_kph[i];
                        double wrl = fd.wrl_kph[i], wrr = fd.wrr_kph[i];
                        if (isfinite(wfl) && isfinite(wfr) && isfinite(wrl) && isfinite(wrr)) {
                            double vFront_kph = 0.5 * (wfl + wfr);
                            double vRear_kph  = 0.5 * (wrl + wrr);
                            vMeas_mps = max(vFront_kph, vRear_kph) * KPH_TO_MPS;
                            hasMeas = true;
                        }
                    }

                    if (!kf_initialized && hasMeas && vMeas_mps > 0.0) {
                        kf_v   = vMeas_mps;
                        kf_b   = 0.0;
                        kf_P00 = KF_SPEED_INITIAL_P;
                        kf_P01 = 0.0;
                        kf_P11 = KF_ACCEL_BIAS_INITIAL_P;
                        kf_initialized = true;
                    }

                    KFStep step{};
                    if (!kf_initialized) {
                        step.v_pred  = 0.0; step.b_pred  = 0.0;
                        step.P00_pred = KF_SPEED_INITIAL_P; step.P01_pred = 0.0;
                        step.P11_pred = KF_ACCEL_BIAS_INITIAL_P;
                        step.v_filt  = 0.0; step.b_filt  = 0.0;
                        step.P00_filt = KF_SPEED_INITIAL_P; step.P01_filt = 0.0;
                        step.P11_filt = KF_ACCEL_BIAS_INITIAL_P;
                        step.dt_used  = 0.0;
                        kfHistory.push_back(step);
                        continue;
                    }

                    // --- Predict ---
                    // dt > 0.2 s indicates a data gap; freeze propagation to avoid drift
                    double pred_dt = (dt > 0 && dt < 0.2) ? dt : 0.0;
                    step.dt_used = pred_dt;

                    // v_{k+1} = v_k + (ax - b_a) * dt
                    step.v_pred = max(0.0, kf_v + (ax - kf_b) * pred_dt);
                    step.b_pred = kf_b;

                    // P_{k+1} = F*P*F^T + Q,  F = [[1,-dt],[0,1]]
                    // F*P*F^T upper triangle:
                    double dt2 = pred_dt * pred_dt;
                    step.P00_pred = kf_P00 - 2.0 * kf_P01 * pred_dt + kf_P11 * dt2;
                    step.P01_pred = kf_P01 - kf_P11 * pred_dt;
                    step.P11_pred = kf_P11;
                    // Add process noise Q: diagonal [q_v, q_b]
                    // q_v = σ_a² · dt² : acceleration noise σ_a enters velocity through integration (v = ∫a dt),
                    //   so velocity variance grows as σ_a² · dt².
                    // q_b = σ_b² · dt  : bias is a random walk with spectral density σ_b,
                    //   so bias variance grows linearly as σ_b² · dt.
                    double q_v = KF_SPEED_PROCESS_NOISE_MPS2 * KF_SPEED_PROCESS_NOISE_MPS2 * dt2;
                    double q_b = KF_ACCEL_BIAS_NOISE_DENS * KF_ACCEL_BIAS_NOISE_DENS * pred_dt;
                    step.P00_pred += q_v;
                    step.P11_pred += q_b;
                    step.P00_pred = max(step.P00_pred, 1e-6);
                    step.P11_pred = max(step.P11_pred, 1e-6);

                    // --- Update ---
                    if (hasMeas && isfinite(vMeas_mps)) {
                        // Adaptive R: inflate during braking when innovation is suspicious
                        double innovation = vMeas_mps - step.v_pred;
                        double S = step.P00_pred + R_base;  // innovation covariance (H=[1,0])
                        double R_meas = R_base;
                        if (isBrakingNow &&
                            fabs(innovation) > KF_ADAPTIVE_R_INNOV_GATE * sqrt(S)) {
                            // Large innovation during braking: GPS/RaceBox likely lagging
                            R_meas = R_base * KF_ADAPTIVE_R_BRAKING_MULT;
                            S = step.P00_pred + R_meas;
                        }

                        // H = [1, 0]  →  K = P * H^T / S = [P00, P01]^T / S
                        double K0 = step.P00_pred / S;
                        double K1 = step.P01_pred / S;

                        step.v_filt = max(0.0, step.v_pred + K0 * innovation);
                        step.b_filt = step.b_pred + K1 * innovation;

                        // P_filt = (I - K*H) * P_pred  →  multiply rows by (1-K0) and correct b row
                        step.P00_filt = (1.0 - K0) * step.P00_pred;
                        step.P01_filt = (1.0 - K0) * step.P01_pred;
                        step.P11_filt = step.P11_pred - K1 * step.P01_pred;
                    } else {
                        step.v_filt   = step.v_pred;
                        step.b_filt   = step.b_pred;
                        step.P00_filt = step.P00_pred;
                        step.P01_filt = step.P01_pred;
                        step.P11_filt = step.P11_pred;
                    }

                    // Floor covariance diagonal
                    step.P00_filt = max(step.P00_filt, 1e-6);
                    step.P11_filt = max(step.P11_filt, 1e-6);

                    kf_v   = step.v_filt;
                    kf_b   = step.b_filt;
                    kf_P00 = step.P00_filt;
                    kf_P01 = step.P01_filt;
                    kf_P11 = step.P11_filt;
                    kfHistory.push_back(step);
                }

                // Pass 1b: RTS backward smoother (2-state)
                rtsSmooth(kfHistory, vRefSmoothed_mps);

                // Wheel-speed lower-bound clamp (physical constraint during braking):
                // The vehicle cannot travel slower than its fastest spinning wheel,
                // so v_ref must be >= max(v_front_avg, v_rear_avg) during braking.
                // vRefBelowWheelSpeed[i] is set true when the raw KF estimate needed clamping;
                // those samples are physically impossible and are rejected from slip analysis.
                for (size_t i = 0; i < fd.t_s.size() && i < vRefSmoothed_mps.size(); i++) {
                    double bfClamp = (i < fd.brake_front.size()) ? fd.brake_front[i] : 0.0;
                    double brClamp = (i < fd.brake_rear.size())  ? fd.brake_rear[i]  : 0.0;
                    bool clampBraking = (bfClamp > BRAKE_PRESSURE_ON_THRESHOLD ||
                                        brClamp > BRAKE_PRESSURE_ON_THRESHOLD);
                    if (clampBraking) {
                        double vFrontKph = 0.5 * (fd.wfl_kph[i] + fd.wfr_kph[i]);
                        double vRearKph  = 0.5 * (fd.wrl_kph[i] + fd.wrr_kph[i]);
                        double vWheelMax_mps = max(vFrontKph, vRearKph) * KPH_TO_MPS;
                        if (isfinite(vWheelMax_mps) &&
                            vRefSmoothed_mps[i] < vWheelMax_mps - KF_WHEEL_CLAMP_MARGIN_MPS) {
                            vRefBelowWheelSpeed[i] = true;  // mark for rejection from slip analysis
                            vRefSmoothed_mps[i] = vWheelMax_mps;
                        }
                    }
                }
                }  // end ENABLE_KF_RTS_SPEED_ESTIMATION path
                else {
                    // Option 4 (fallback): use delay-synchronized GPS/Racebox speed directly.
                    // GPS/Racebox timestamps were already shifted by ENABLE_GPS_DELAY_AUTO_SYNC
                    // earlier in the pipeline, so this speed is properly time-synchronized.
                    cout << "[INFO] Using delay-synchronized GPS/Racebox speed directly for brake reference (Option 4 fallback).\n";
                    for (size_t i = 0; i < fd.t_s.size(); i++) {
                        double vDirect_kph = 0.0;
                        if (USE_RACEBOX_SPEED_FOR_BRAKE_REF && fd.hasRaceboxSpeed &&
                            i < fd.racebox_speed_kph.size() && isfinite(fd.racebox_speed_kph[i])) {
                            vDirect_kph = fd.racebox_speed_kph[i];
                        } else if (fd.hasGPSSpeed && i < fd.gps_speed_kph.size() && isfinite(fd.gps_speed_kph[i])) {
                            vDirect_kph = fd.gps_speed_kph[i];
                        }
                        vRefSmoothed_mps[i] = vDirect_kph * KPH_TO_MPS;
                    }
                    applyWheelClamp();
                }
            }

            // Temporary brake data storage (per-wheel) - accumulates samples from valid events only
            vector<double> brakeSlipFL, brakeMuFL, brakeFxFL, brakeFzFL, brakeSpeedFL, brakePressureFL;
            vector<double> brakeSlipFR, brakeMuFR, brakeFxFR, brakeFzFR, brakeSpeedFR, brakePressureFR;
            vector<double> brakeSlipRL, brakeMuRL, brakeFxRL, brakeFzRL, brakeSpeedRL, brakePressureRL;
            vector<double> brakeSlipRR, brakeMuRR, brakeFxRR, brakeFzRR, brakeSpeedRR, brakePressureRR;

            // Per-wheel counters for samples rejected due to v_ref < wheel speed
            int rejVRefFL = 0, rejVRefFR = 0, rejVRefRL = 0, rejVRefRR = 0;

            // Per-wheel counters for samples rejected due to speed below BRAKE_STATE_MIN_SPEED
            int rejSpeedLowFL = 0, rejSpeedLowFR = 0, rejSpeedLowRL = 0, rejSpeedLowRR = 0;

            // Per-wheel counters for samples where RLS was not yet initialized
            int rejRLSNotInitFL = 0, rejRLSNotInitFR = 0, rejRLSNotInitRL = 0, rejRLSNotInitRR = 0;

            for (size_t i = 0; i < fd.t_s.size(); i++) {
                // Use estimated acceleration when configured and available; otherwise use measured
                double ax = (USE_ESTIMATED_ACCEL_IN_ANALYSIS && fd.hasAccelEst &&
                             i < fd.accel_est_mps2.size() && isfinite(fd.accel_est_mps2[i]))
                            ? fd.accel_est_mps2[i]
                            : fd.ax_mps2[i];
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
                    // Fallback: use GPS speed when wheel speeds not available
                    // Note: Slip ratio calculation impossible without individual wheel speeds
                    v = fd.gps_speed_kph[i];
                    vF = v;
                    vR = v;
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

                // Calculate total drag and longitudinal force
                double Ftotal_drag;
                if (USE_KNOWN_DRAG) {
                    Ftotal_drag = A + B * vF + calcDragForce(vF);
                } else {
                    Ftotal_drag = A + B * vF + C * vF * vF;
                }
                double Fx = m_analysis * ax + Ftotal_drag;

                // CRITICAL: Convert to per-tire force (rear axle has 2 wheels)
                // This ensures consistent per-tire storage for both Fx and Fz
                Fx = Fx / 2.0;

                // CRITICAL: Convert fzR to per-tire load for consistent storage
                // WOT data stores PER-TIRE values for both Fx and Fz
                double fzR_per_tire = fzR / 2.0;

                // Write sample to output (NOTE: Fz values here are still AXLE loads for visualization)
                string shortFilename = fd.filename.substr(fd.filename.find_last_of("/\\") + 1);
                outSamples << shortFilename << "," << fd.t_s[i] << "," << fd.tps[i] << ","
                   << (ax / G_MPS2) << "," << vF << "," << vR << ","
                   << slipRel << "," << slipRL << ","
                   << fzF << "," << fzR << "," << rf << "," << rr << ","
                   << Ftotal_drag << "," << Fx << "\n";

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

                        // Store sample temporarily (with PER-TIRE Fz)
                        PotentialSample ps;
                        ps.slipRel = slipRel;
                        ps.slipRL = slipRL;
                        ps.fx = Fx;
                        ps.speed = vF;
                        ps.fz = fzR_per_tire;  // Store per-tire load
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

                            // OLD method - store PER-TIRE values
                            if (releasedSample.hasSlipRel) {
                                fileWotSlipRel.push_back(releasedSample.slipRel);
                                fileWotFx.push_back(releasedSample.fx);
                                fileWotSpeed.push_back(releasedSample.speed);
                                fileWotFz.push_back(releasedSample.fz);  // Already per-tire
                                fileWotAx.push_back(releasedSample.ax);
                                totalWotAccepted++;
                                
                                // Add to 2D grid - OLD method
                                double v = releasedSample.speed;
                                double s = releasedSample.slipRel;
                                if (v >= SPEED_MIN_BIN && v < SPEED_MAX_BIN && s >= SLIP_REL_MIN && s < SLIP_REL_MAX) {
                                    int vb = (int)floor((v - SPEED_MIN_BIN) / SPEED_BIN_W);
                                    int sb = (int)floor((s - SLIP_REL_MIN) / SLIP_REL_BIN_W);
                                    if (vb >= 0 && vb < nSpeedBins && sb >= 0 && sb < nRelBins) {
                                        sumFxCombined[vb][sb] += releasedSample.fx;
                                        cntFxCombined[vb][sb] += 1;
                                    }
                                }
                            }
                            
                            // NEW loaded radius method - store PER-TIRE values
                            if (releasedSample.hasSlipRL) {
                                fileWotSlipRL.push_back(releasedSample.slipRL);
                                fileWotFxRL.push_back(releasedSample.fx);
                                fileWotSpeedRL.push_back(releasedSample.speed);
                                fileWotFzRL.push_back(releasedSample.fz);  // Already per-tire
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
                            // OLD method - store PER-TIRE values
                            if (isfinite(slipRel)) {
                                fileWotSlipRel.push_back(slipRel);
                                fileWotFx.push_back(Fx);
                                fileWotSpeed.push_back(vF);
                                fileWotFz.push_back(fzR_per_tire);  // Store per-tire load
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

                            // NEW loaded radius method - store PER-TIRE values
                            if (isfinite(slipRL)) {
                                fileWotSlipRL.push_back(slipRL);
                                fileWotFxRL.push_back(Fx);
                                fileWotSpeedRL.push_back(vF);
                                fileWotFzRL.push_back(fzR_per_tire);  // Store per-tire load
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

                // =========================
                // BRAKE SLIP ANALYSIS (per wheel with event segmentation and state machine)
                // =========================
                // Pass 2: uses KF+RTS smoothed reference speed (vRefSmoothed_mps),
                // which eliminates forward-pass lag during hard braking.

                if (ENABLE_BRAKE_SLIP_ANALYSIS && fd.hasWheelSpeeds && i > 0) {
                    double dt = fd.t_s[i] - fd.t_s[i-1];

                    // Get brake pressures
                    double brakeFrontPress = (i < fd.brake_front.size()) ? fd.brake_front[i] : 0.0;
                    double brakeRearPress = (i < fd.brake_rear.size()) ? fd.brake_rear[i] : 0.0;

                    // Use KF+RTS smoothed reference speed (m/s) for all slip/gate calculations
                    double vRefUsed_mps = vRefSmoothed_mps[i];

                    // CRITICAL FIX: Compute omega from NOMINAL radius (not loaded radius)
                    // This prevents corrupting dω/dt with radius changes
                    double vFL = fd.wfl_kph[i];
                    double vFR = fd.wfr_kph[i];
                    double vRL = fd.wrl_kph[i];
                    double vRR = fd.wrr_kph[i];

                    // Compute angular velocities from nominal radius
                    double omegaFL = (vFL * KPH_TO_MPS) / R_NOMINAL_M;
                    double omegaFR = (vFR * KPH_TO_MPS) / R_NOMINAL_M;
                    double omegaRL = (vRL * KPH_TO_MPS) / R_NOMINAL_M;
                    double omegaRR = (vRR * KPH_TO_MPS) / R_NOMINAL_M;

                    // Gate on smoothed speed (consistent with the reference used for slip)
                    bool speedTooLow = (!isfinite(vRefUsed_mps) || (vRefUsed_mps * MPS_TO_KPH < BRAKE_STATE_MIN_SPEED));

                    // fzF, fzR, rf, rr already calculated above for WOT
                    // CRITICAL FIX: Use these consistent axle loads for ALL brake calculations

                    // Per-wheel vertical loads (assume 50/50 split left/right)
                    double fzFL_wheel = fzF * 0.5;
                    double fzFR_wheel = fzF * 0.5;
                    double fzRL_wheel = fzR * 0.5;
                    double fzRR_wheel = fzR * 0.5;

                    // Calculate effective radii per wheel (for model, NOT for omega)
                    double rFL = calcEffectiveRadius(fzFL_wheel);
                    double rFR = calcEffectiveRadius(fzFR_wheel);
                    double rRL = calcEffectiveRadius(fzRL_wheel);
                    double rRR = calcEffectiveRadius(fzRR_wheel);

                    // Speed stored in addSample: smoothed speed in km/h (consistent with slip)
                    double vRefUsed_kph = vRefUsed_mps * MPS_TO_KPH;

                    // Process each wheel with state machine

                    // FL (Front Left)
                    if (brakeFrontPress > BRAKE_PRESSURE_ON_THRESHOLD && !speedTooLow) {
                        // Update state machine
                        if (!eventFL.wasBraking) {
                            eventFL.startNewEvent(fd.t_s[i], brakeFrontPress);
                        } else {
                            eventFL.updateStateMachine(brakeFrontPress, dt);
                        }

                        // CRITICAL FIX: Pass consistent Fz_wheel (do NOT recompute inside updateRLS)
                        updateRLS(eventFL.rls, omegaFL, dt, brakeFrontPress, fzFL_wheel, rFL, 
                                  WHEEL_INERTIA_FRONT, true);

                        if (!eventFL.rls.initialized) {
                            rejRLSNotInitFL++;
                        } else if (vRefUsed_mps >= KF_VMIN_FOR_SLIP_MPS) {
                            if (i < vRefBelowWheelSpeed.size() && vRefBelowWheelSpeed[i]) {
                                // Reject: KF speed was below wheel speed – physically impossible
                                rejVRefFL++;
                            } else {
                                double vRefDenom = max(vRefUsed_mps, KF_VMIN_FOR_SLIP_MPS);
                                double slipFL = 1.0 - (omegaFL * R_NOMINAL_M) / vRefDenom;
                                double fxFL = eventFL.rls.mu * fzFL_wheel;

                                // Add to event buffer (speed column matches the reference used for slip)
                                eventFL.addSample(slipFL, eventFL.rls.mu, fxFL, fzFL_wheel, vRefUsed_kph, brakeFrontPress);
                            }
                        }
                    } else if (brakeFrontPress > BRAKE_PRESSURE_ON_THRESHOLD && speedTooLow) {
                        // Braking is active but speed is below the analysis threshold
                        if (eventFL.wasBraking) {
                            rejSpeedLowFL++;
                            eventFL.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                            brakeSlipFL, brakeMuFL, brakeFxFL, brakeFzFL,
                                            brakeSpeedFL, brakePressureFL);
                        }
                    } else if (eventFL.wasBraking && brakeFrontPress < BRAKE_PRESSURE_OFF_THRESHOLD) {
                        // End event (pressure dropped)
                        eventFL.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                        brakeSlipFL, brakeMuFL, brakeFxFL, brakeFzFL, 
                                        brakeSpeedFL, brakePressureFL);
                    }

                    // FR (Front Right)
                    if (brakeFrontPress > BRAKE_PRESSURE_ON_THRESHOLD && !speedTooLow) {
                        if (!eventFR.wasBraking) {
                            eventFR.startNewEvent(fd.t_s[i], brakeFrontPress);
                        } else {
                            eventFR.updateStateMachine(brakeFrontPress, dt);
                        }

                        updateRLS(eventFR.rls, omegaFR, dt, brakeFrontPress, fzFR_wheel, rFR, 
                                  WHEEL_INERTIA_FRONT, true);

                        if (!eventFR.rls.initialized) {
                            rejRLSNotInitFR++;
                        } else if (vRefUsed_mps >= KF_VMIN_FOR_SLIP_MPS) {
                            if (i < vRefBelowWheelSpeed.size() && vRefBelowWheelSpeed[i]) {
                                rejVRefFR++;
                            } else {
                                double vRefDenom = max(vRefUsed_mps, KF_VMIN_FOR_SLIP_MPS);
                                double slipFR = 1.0 - (omegaFR * R_NOMINAL_M) / vRefDenom;
                                double fxFR = eventFR.rls.mu * fzFR_wheel;

                                eventFR.addSample(slipFR, eventFR.rls.mu, fxFR, fzFR_wheel, vRefUsed_kph, brakeFrontPress);
                            }
                        }
                    } else if (brakeFrontPress > BRAKE_PRESSURE_ON_THRESHOLD && speedTooLow) {
                        if (eventFR.wasBraking) {
                            rejSpeedLowFR++;
                            eventFR.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                            brakeSlipFR, brakeMuFR, brakeFxFR, brakeFzFR,
                                            brakeSpeedFR, brakePressureFR);
                        }
                    } else if (eventFR.wasBraking && brakeFrontPress < BRAKE_PRESSURE_OFF_THRESHOLD) {
                        eventFR.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                        brakeSlipFR, brakeMuFR, brakeFxFR, brakeFzFR, 
                                        brakeSpeedFR, brakePressureFR);
                    }

                    // RL (Rear Left)
                    if (brakeRearPress > BRAKE_PRESSURE_ON_THRESHOLD && !speedTooLow) {
                        if (!eventRL.wasBraking) {
                            eventRL.startNewEvent(fd.t_s[i], brakeRearPress);
                        } else {
                            eventRL.updateStateMachine(brakeRearPress, dt);
                        }

                        updateRLS(eventRL.rls, omegaRL, dt, brakeRearPress, fzRL_wheel, rRL, 
                                  WHEEL_INERTIA_REAR, false);

                        if (!eventRL.rls.initialized) {
                            rejRLSNotInitRL++;
                        } else if (vRefUsed_mps >= KF_VMIN_FOR_SLIP_MPS) {
                            if (i < vRefBelowWheelSpeed.size() && vRefBelowWheelSpeed[i]) {
                                rejVRefRL++;
                            } else {
                                double vRefDenom = max(vRefUsed_mps, KF_VMIN_FOR_SLIP_MPS);
                                double slipRL = 1.0 - (omegaRL * R_NOMINAL_M) / vRefDenom;
                                double fxRL = eventRL.rls.mu * fzRL_wheel;

                                eventRL.addSample(slipRL, eventRL.rls.mu, fxRL, fzRL_wheel, vRefUsed_kph, brakeRearPress);
                            }
                        }
                    } else if (brakeRearPress > BRAKE_PRESSURE_ON_THRESHOLD && speedTooLow) {
                        if (eventRL.wasBraking) {
                            rejSpeedLowRL++;
                            eventRL.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                            brakeSlipRL, brakeMuRL, brakeFxRL, brakeFzRL,
                                            brakeSpeedRL, brakePressureRL);
                        }
                    } else if (eventRL.wasBraking && brakeRearPress < BRAKE_PRESSURE_OFF_THRESHOLD) {
                        eventRL.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                        brakeSlipRL, brakeMuRL, brakeFxRL, brakeFzRL, 
                                        brakeSpeedRL, brakePressureRL);
                    }

                    // RR (Rear Right)
                    if (brakeRearPress > BRAKE_PRESSURE_ON_THRESHOLD && !speedTooLow) {
                        if (!eventRR.wasBraking) {
                            eventRR.startNewEvent(fd.t_s[i], brakeRearPress);
                        } else {
                            eventRR.updateStateMachine(brakeRearPress, dt);
                        }

                        updateRLS(eventRR.rls, omegaRR, dt, brakeRearPress, fzRR_wheel, rRR, 
                                  WHEEL_INERTIA_REAR, false);

                        if (!eventRR.rls.initialized) {
                            rejRLSNotInitRR++;
                        } else if (vRefUsed_mps >= KF_VMIN_FOR_SLIP_MPS) {
                            if (i < vRefBelowWheelSpeed.size() && vRefBelowWheelSpeed[i]) {
                                rejVRefRR++;
                            } else {
                                double vRefDenom = max(vRefUsed_mps, KF_VMIN_FOR_SLIP_MPS);
                                double slipRR = 1.0 - (omegaRR * R_NOMINAL_M) / vRefDenom;
                                double fxRR = eventRR.rls.mu * fzRR_wheel;

                                eventRR.addSample(slipRR, eventRR.rls.mu, fxRR, fzRR_wheel, vRefUsed_kph, brakeRearPress);
                            }
                        }
                    } else if (brakeRearPress > BRAKE_PRESSURE_ON_THRESHOLD && speedTooLow) {
                        if (eventRR.wasBraking) {
                            rejSpeedLowRR++;
                            eventRR.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                            brakeSlipRR, brakeMuRR, brakeFxRR, brakeFzRR,
                                            brakeSpeedRR, brakePressureRR);
                        }
                    } else if (eventRR.wasBraking && brakeRearPress < BRAKE_PRESSURE_OFF_THRESHOLD) {
                        // End event (pressure dropped)
                        eventRR.endEvent(fd.t_s[i], MIN_BRAKE_EVENT_DURATION,
                                        brakeSlipRR, brakeMuRR, brakeFxRR, brakeFzRR, 
                                        brakeSpeedRR, brakePressureRR);
                    }
                }
            }

            // End of file - flush any remaining brake events
            if (ENABLE_BRAKE_SLIP_ANALYSIS) {
                if (eventFL.wasBraking) {
                    eventFL.endEvent(fd.t_s.back() + 1.0, MIN_BRAKE_EVENT_DURATION,
                                    brakeSlipFL, brakeMuFL, brakeFxFL, brakeFzFL, 
                                    brakeSpeedFL, brakePressureFL);
                }
                if (eventFR.wasBraking) {
                    eventFR.endEvent(fd.t_s.back() + 1.0, MIN_BRAKE_EVENT_DURATION,
                                    brakeSlipFR, brakeMuFR, brakeFxFR, brakeFzFR, 
                                    brakeSpeedFR, brakePressureFR);
                }
                if (eventRL.wasBraking) {
                    eventRL.endEvent(fd.t_s.back() + 1.0, MIN_BRAKE_EVENT_DURATION,
                                    brakeSlipRL, brakeMuRL, brakeFxRL, brakeFzRL, 
                                    brakeSpeedRL, brakePressureRL);
                }
                if (eventRR.wasBraking) {
                    eventRR.endEvent(fd.t_s.back() + 1.0, MIN_BRAKE_EVENT_DURATION,
                                    brakeSlipRR, brakeMuRR, brakeFxRR, brakeFzRR, 
                                    brakeSpeedRR, brakePressureRR);
                }
            }

                                    // Flush remaining buffered samples (at end of file)
                                    if (GEAR_CHANGE_FILTER_MODE_WOT == 2 && fd.hasGearChangeTime) {
                                        vector<size_t> remaining = wotGearFilter.flushRemaining();
                                        for (size_t idx : remaining) {
                    const auto& sample = potentialSamples[idx];

                    // OLD method - PER-TIRE values
                    if (sample.hasSlipRel) {
                        fileWotSlipRel.push_back(sample.slipRel);
                        fileWotFx.push_back(sample.fx);
                        fileWotSpeed.push_back(sample.speed);
                        fileWotFz.push_back(sample.fz);  // Already per-tire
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
                    
                    // NEW loaded radius method - PER-TIRE values
                    if (sample.hasSlipRL) {
                        fileWotSlipRL.push_back(sample.slipRL);
                        fileWotFxRL.push_back(sample.fx);
                        fileWotSpeedRL.push_back(sample.speed);
                        fileWotFzRL.push_back(sample.fz);  // Already per-tire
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

    // Merge brake slip data into car data (per-wheel)
    if (ENABLE_BRAKE_SLIP_ANALYSIS) {
        // Initialize brake data structures if needed
        if (currentCar.brakeSlipSamples_slip.empty()) {
            currentCar.brakeSlipSamples_slip.resize(4);
            currentCar.brakeSlipSamples_mu.resize(4);
            currentCar.brakeSlipSamples_Fx.resize(4);
            currentCar.brakeSlipSamples_Fz.resize(4);
            currentCar.brakeSlipSamples_speed.resize(4);
            currentCar.brakeSlipSamples_pressure.resize(4);
            currentCar.brakeSlipSamples_wheelId.resize(4);
        }

        // Merge FL (wheel 0)
        currentCar.brakeSlipSamples_slip[0].insert(currentCar.brakeSlipSamples_slip[0].end(),
                                                   brakeSlipFL.begin(), brakeSlipFL.end());
        currentCar.brakeSlipSamples_mu[0].insert(currentCar.brakeSlipSamples_mu[0].end(),
                                                 brakeMuFL.begin(), brakeMuFL.end());
        currentCar.brakeSlipSamples_Fx[0].insert(currentCar.brakeSlipSamples_Fx[0].end(),
                                                 brakeFxFL.begin(), brakeFxFL.end());
        currentCar.brakeSlipSamples_Fz[0].insert(currentCar.brakeSlipSamples_Fz[0].end(),
                                                 brakeFzFL.begin(), brakeFzFL.end());
        currentCar.brakeSlipSamples_speed[0].insert(currentCar.brakeSlipSamples_speed[0].end(),
                                                    brakeSpeedFL.begin(), brakeSpeedFL.end());
        currentCar.brakeSlipSamples_pressure[0].insert(currentCar.brakeSlipSamples_pressure[0].end(),
                                                       brakePressureFL.begin(), brakePressureFL.end());

        // Merge FR (wheel 1)
        currentCar.brakeSlipSamples_slip[1].insert(currentCar.brakeSlipSamples_slip[1].end(),
                                                   brakeSlipFR.begin(), brakeSlipFR.end());
        currentCar.brakeSlipSamples_mu[1].insert(currentCar.brakeSlipSamples_mu[1].end(),
                                                 brakeMuFR.begin(), brakeMuFR.end());
        currentCar.brakeSlipSamples_Fx[1].insert(currentCar.brakeSlipSamples_Fx[1].end(),
                                                 brakeFxFR.begin(), brakeFxFR.end());
        currentCar.brakeSlipSamples_Fz[1].insert(currentCar.brakeSlipSamples_Fz[1].end(),
                                                 brakeFzFR.begin(), brakeFzFR.end());
        currentCar.brakeSlipSamples_speed[1].insert(currentCar.brakeSlipSamples_speed[1].end(),
                                                    brakeSpeedFR.begin(), brakeSpeedFR.end());
        currentCar.brakeSlipSamples_pressure[1].insert(currentCar.brakeSlipSamples_pressure[1].end(),
                                                       brakePressureFR.begin(), brakePressureFR.end());

        // Merge RL (wheel 2)
        currentCar.brakeSlipSamples_slip[2].insert(currentCar.brakeSlipSamples_slip[2].end(),
                                                   brakeSlipRL.begin(), brakeSlipRL.end());
        currentCar.brakeSlipSamples_mu[2].insert(currentCar.brakeSlipSamples_mu[2].end(),
                                                 brakeMuRL.begin(), brakeMuRL.end());
        currentCar.brakeSlipSamples_Fx[2].insert(currentCar.brakeSlipSamples_Fx[2].end(),
                                                 brakeFxRL.begin(), brakeFxRL.end());
        currentCar.brakeSlipSamples_Fz[2].insert(currentCar.brakeSlipSamples_Fz[2].end(),
                                                 brakeFzRL.begin(), brakeFzRL.end());
        currentCar.brakeSlipSamples_speed[2].insert(currentCar.brakeSlipSamples_speed[2].end(),
                                                    brakeSpeedRL.begin(), brakeSpeedRL.end());
        currentCar.brakeSlipSamples_pressure[2].insert(currentCar.brakeSlipSamples_pressure[2].end(),
                                                       brakePressureRL.begin(), brakePressureRL.end());

        // Merge RR (wheel 3)
        currentCar.brakeSlipSamples_slip[3].insert(currentCar.brakeSlipSamples_slip[3].end(),
                                                   brakeSlipRR.begin(), brakeSlipRR.end());
        currentCar.brakeSlipSamples_mu[3].insert(currentCar.brakeSlipSamples_mu[3].end(),
                                                 brakeMuRR.begin(), brakeMuRR.end());
        currentCar.brakeSlipSamples_Fx[3].insert(currentCar.brakeSlipSamples_Fx[3].end(),
                                                 brakeFxRR.begin(), brakeFxRR.end());
        currentCar.brakeSlipSamples_Fz[3].insert(currentCar.brakeSlipSamples_Fz[3].end(),
                                                 brakeFzRR.begin(), brakeFzRR.end());
        currentCar.brakeSlipSamples_speed[3].insert(currentCar.brakeSlipSamples_speed[3].end(),
                                                    brakeSpeedRR.begin(), brakeSpeedRR.end());
        currentCar.brakeSlipSamples_pressure[3].insert(currentCar.brakeSlipSamples_pressure[3].end(),
                                                       brakePressureRR.begin(), brakePressureRR.end());

        if (processAllFiles) {
            int totalBrakeSamples = brakeSlipFL.size() + brakeSlipFR.size() + 
                                   brakeSlipRL.size() + brakeSlipRR.size();
            if (totalBrakeSamples > 0) {
                cout << "  -> " << totalBrakeSamples << " brake samples (FL:" << brakeSlipFL.size()
                     << ", FR:" << brakeSlipFR.size() << ", RL:" << brakeSlipRL.size()
                     << ", RR:" << brakeSlipRR.size() << ")\n";
            }
        }

        // --- Rejection report (all brake rejection reasons) ---
        int totalRejVRef       = rejVRefFL       + rejVRefFR       + rejVRefRL       + rejVRefRR;
        int totalRejSpeedLow   = rejSpeedLowFL   + rejSpeedLowFR   + rejSpeedLowRL   + rejSpeedLowRR;
        int totalRejRLSNotInit = rejRLSNotInitFL + rejRLSNotInitFR + rejRLSNotInitRL + rejRLSNotInitRR;
        int totalRejConv       = eventFL.rejConvergenceCount + eventFR.rejConvergenceCount
                                 + eventRL.rejConvergenceCount + eventRR.rejConvergenceCount;
        int totalRejShortEvt   = eventFL.rejShortEventCount  + eventFR.rejShortEventCount
                                 + eventRL.rejShortEventCount  + eventRR.rejShortEventCount;
        int totalRejShortSamp  = eventFL.rejShortEventSamples + eventFR.rejShortEventSamples
                                 + eventRL.rejShortEventSamples + eventRR.rejShortEventSamples;
        string shortName = fd.filename.substr(fd.filename.find_last_of("/\\") + 1);

        // Terminal summary — one line per reason, always printed for brake analysis
        auto printRej = [&](const char* label, int total,
                            int fl, int fr, int rl, int rr) {
            cout << "  [Brake reject " << label << "] " << shortName
                 << ": " << total << " (FL:" << fl << ", FR:" << fr
                 << ", RL:" << rl << ", RR:" << rr << ")\n";
        };
        printRej("v_ref<wheel   ", totalRejVRef,       rejVRefFL,       rejVRefFR,       rejVRefRL,       rejVRefRR);
        printRej("speed<min     ", totalRejSpeedLow,   rejSpeedLowFL,   rejSpeedLowFR,   rejSpeedLowRL,   rejSpeedLowRR);
        printRej("RLS not init  ", totalRejRLSNotInit, rejRLSNotInitFL, rejRLSNotInitFR, rejRLSNotInitRL, rejRLSNotInitRR);
        cout     << "  [Brake reject convergence   ] " << shortName << ": " << totalRejConv
                 << " (FL:" << eventFL.rejConvergenceCount << ", FR:" << eventFR.rejConvergenceCount
                 << ", RL:" << eventRL.rejConvergenceCount << ", RR:" << eventRR.rejConvergenceCount << ")\n";
        cout     << "  [Brake reject event too short] " << shortName << ": "
                 << totalRejShortEvt << " events, " << totalRejShortSamp << " samples lost"
                 << " (FL:" << eventFL.rejShortEventCount << "/" << eventFL.rejShortEventSamples
                 << ", FR:" << eventFR.rejShortEventCount << "/" << eventFR.rejShortEventSamples
                 << ", RL:" << eventRL.rejShortEventCount << "/" << eventRL.rejShortEventSamples
                 << ", RR:" << eventRR.rejShortEventCount << "/" << eventRR.rejShortEventSamples << ")\n";

        // Append per-file entry to rejection log file
        {
            ofstream rejLog(OUT_BRAKE_REJECTION_LOG, ios::app);
            if (rejLog.is_open()) {
                rejLog << shortName
                       << ",vref_below_wheel=total:"  << totalRejVRef
                           << ":FL:" << rejVRefFL
                           << ":FR:" << rejVRefFR
                           << ":RL:" << rejVRefRL
                           << ":RR:" << rejVRefRR
                       << ",speed_below_min=total:"   << totalRejSpeedLow
                           << ":FL:" << rejSpeedLowFL
                           << ":FR:" << rejSpeedLowFR
                           << ":RL:" << rejSpeedLowRL
                           << ":RR:" << rejSpeedLowRR
                       << ",rls_not_init=total:"      << totalRejRLSNotInit
                           << ":FL:" << rejRLSNotInitFL
                           << ":FR:" << rejRLSNotInitFR
                           << ":RL:" << rejRLSNotInitRL
                           << ":RR:" << rejRLSNotInitRR
                       << ",rls_convergence=total:"   << totalRejConv
                           << ":FL:" << eventFL.rejConvergenceCount
                           << ":FR:" << eventFR.rejConvergenceCount
                           << ":RL:" << eventRL.rejConvergenceCount
                           << ":RR:" << eventRR.rejConvergenceCount
                       << ",event_too_short_evts="    << totalRejShortEvt
                       << ",event_too_short_samples=" << totalRejShortSamp
                           << ":FL:" << eventFL.rejShortEventCount << "/" << eventFL.rejShortEventSamples
                           << ":FR:" << eventFR.rejShortEventCount << "/" << eventFR.rejShortEventSamples
                           << ":RL:" << eventRL.rejShortEventCount << "/" << eventRL.rejShortEventSamples
                           << ":RR:" << eventRR.rejShortEventCount << "/" << eventRR.rejShortEventSamples
                       << "\n";
            }
        }
    }  // end if (ENABLE_BRAKE_SLIP_ANALYSIS)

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
    
    cout << "[OK] Grid rebuild complete:\n";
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
    outOptSlipSpeed << "speed_bin_center_kph,optimal_slip_rel,mean_Fx_at_opt_per_tire_N,count_at_opt\n";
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
    // EXPORT BRAKE SLIP ANALYSIS DATA
    // =========================

    if (ENABLE_BRAKE_SLIP_ANALYSIS) {
        exportBrakeSlipSamples(currentCar);
        exportBrakeSlipBins(currentCar);
    }

    // =========================
    // INTERACTIVE PLOT MENU (available after single file OR all-files)
    // =========================

    bool hasSufficientData = (currentCar.slipRelSamples_slip.size() >= 10 || 
                              currentCar.slipRLSamples_slip.size() >= 10);
    
    if (hasSufficientData) {
        cout << "\n-====================================================================¬\n";
        cout << "|  Analysis complete!                                                |\n";
        cout << "|  OLD method: " << currentCar.slipRelSamples_slip.size() 
             << " samples                                       |\n";
        cout << "|  NEW method: " << currentCar.slipRLSamples_slip.size() 
             << " samples                                       |\n";
        cout << "|  Would you like to enter the interactive plotter?                 |\n";
        cout << "L====================================================================-\n";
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
