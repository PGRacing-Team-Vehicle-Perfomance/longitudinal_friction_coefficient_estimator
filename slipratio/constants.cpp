#pragma once
#include <cmath>
// ----- FILE ORGANIZATION -----
#define CAR_DATA_DIR       "car_data"
#define INPUT_FILES_DIR    "input_files"

// ----- VEHICLE PARAMETERS -----
#define VEHICLE_MASS_KG    280.0 // 210 car + 70 driver
#define WHEELBASE_M        1.528
#define CG_HEIGHT_M        0.33
#define CG_DIST_FRONT      0.48

#define USE_KNOWN_DOWNFORCE 1         // 1 = use known downforce formula, 0 = ignore downforce
#define AERO_CLA           3.73       // Lift coefficient * reference area in m2 - DOWNFORCE
#define AERO_DIST_FRONT    0.51

#define USE_KNOWN_DRAG     1          // 1 = use known drag formula, 0 = fit from coastdown
#define AERO_CDA           1.56       // Drag coefficient x Area (m2) - total CdA of vehicle

#define R_NOMINAL_M        0.2057     // Nominal tire radius in meters (used for v = omega * R); hardcoded here TODO: add to car class (optional)

									  // Tire effective rolling radius model: R_eff(Fz) = R_EFF_A * Fz_wheel + R_EFF_B; hardcoded here TODO: add to car class (optional)
									  // Empirical fit: R_eff = 2e-5 * Fz + 0.211
#define R_EFF_A            2.0e-5     // slope (m/N)
#define R_EFF_B            0.211      // intercept (m)

// Brake system constants (for torque calculation)
#define BRAKE_MU_PAD                 0.6      // Brake pad friction coefficient
#define BRAKE_PISTON_AREA_FRONT      0.0019625    // Front brake piston area (m2)
#define BRAKE_PISTON_AREA_REAR       0.00098125    // Rear brake piston area (m2)
#define BRAKE_EFFECTIVE_RADIUS_FRONT 0.075      // Front brake disc effective radius (m)
#define BRAKE_EFFECTIVE_RADIUS_REAR  0.072     // Rear brake disc effective radius (m)
// Wheel rotational inertia (kg*m2)
#define WHEEL_INERTIA_FRONT          0.35      // Front wheel rotational inertia IR (typical for racing)
#define WHEEL_INERTIA_REAR           0.35      // Rear wheel rotational inertia IR

// ----- ENVIROMENT PARAMETERS -----
#define AIR_DENSITY        1.225      // kg/m3 (sea level, 15°C)
#define G_MPS2 9.80665
#define M_PI 3.14159265358979323846

#define BAR_TO_PA 100000.0

#define MPS_TO_KPH 3.6
#define KPH_TO_MPS (1.0 / 3.6)

#define SEC_TO_MS 1000
#define MS_TO_SEC(ms) ((ms)/1000.0)
#define HZ_TO_MS(hz) (1000.0/(hz))
#define HZ_TO_S(hz) (1.0/(hz))

#define RAD_TO_DEG 180 / M_PI

// =============================
// ===== ANALYSIS SETTINGS =====
// =============================

#define EXPORT_ALL_FILE_SAMPLES           1      // 1 = export samples after each file analysis, 0 = only export when the option is selected in the menu

#define ENABLE_BRAKE_SLIP_ANALYSIS   1         // 1 = enable brake slip analysis, 0 = disable

#define ADD_COASTDOWN_SAMPLES			0			// 1 = add coastdown samples to the dataset (if coastdown data is available), 0 = do not add coastdown samples

#define USE_RACEBOX_GPS_SPEED 		0         //(if front wheels not available) 1 = use Racebox speed as primary reference, 0 = use GPS speed (if available, fallback is still racebox if exists)

#define GEAR_CHANGE_FILTER_MODE		2			// 0 = no filtering, 1 = constant pre-shift and post-shift filter time, 2 = constant pre-shift filter time and automatic post-shift filter time based on gear_change_time + user-defined margin
#define GEAR_CHANGE_PRE_SHIFT_FILTER_SEC 0.0	// Seconds before shift event to filter out (for all modes)
#define GEAR_CHANGE_POST_SHIFT_FILTER_SEC 0.0	// Seconds after shift event to filter out (in mode 2 it is margin after auto-detected gear_change_time)

// ----- STATE FILTERING -----
#define BRAKE_PRESSURE_ON_THRESHOLD  2.0       // Pressure to enter state (bar)
#define SPEED_BRAKE_MIN			5				// KPH Minimum speed to consider for brake slip ratio analysis (avoid noise at low speeds)
#define BRAKE_RLS_INITIAL_MU		0.8				// Initial slip ratio for brake release (RLS) events
#define BRAKE_RLS_INITIAL_P0         5           // Initial covariance for RLS (P0 = 1.0 for conservative startup, P0 = 5.0 as a good default, P0 = 10.0 for faster startup)

#define TPS_WOT_MIN				100				// % Throttle position above this is considered wide open throttle (WOT) for slip ratio analysis
#define SPEED_WOT_MIN			10				// KPH Minimum speed to consider for WOT slip ratio analysis (avoid noise at low speeds)
#define ACCEL_WOT_MIN			1				// [m/s^2] Minimum acceleration to consider for WOT slip ratio analysis (avoid coasting or deceleration)
#define YAW_RATE_MAX		    30  			// deg/s max absolute yaw rate to accept a sample

#define TPS_COAST_MAX      0.0        // coastdown detection threshold
#define SPEED_COAST_MIN    5.0       // km/h only trust coastdown above this speed  
#define DECEL_COAST_MIN    -5     // m/s^2 ignore huge braking events, keep it "coast-ish"
#define DECEL_COAST_MAX    -0.05       // m/s^2 must be decelerating at least a little

// ============================
// ===== PROGRAM SETTINGS =====
// ============================

// ----- GPS SYNCH -----
#define ENABLE_GPS_DELAY_AUTO_SYNC    1          // 1 = estimate GPS/Racebox delay vs wheel/accel, 0 = disable
#define GPS_DELAY_MIN_SAMPLES		  250		 // Minimum samples for delay estimation
#define GPS_DELAY_MAX_SEC             2.0        // Max absolute delay to search (seconds)
#define GPS_DELAY_MIN_SPEED_KPH       5.0        // Minimum speed for correlation (km/h)

// ----- INTERPOLATION -----
#define USE_DATA_INTERPOLATION        1          // 1 = interpolate input data to uniform sample rate
#define AUTO_DETECT_SAMPLE_RATE			0		// 1 = auto-detect sample rate from data, 0 = use fixed sample rate
#define INTERPOLATION_SAMPLE_RATE_HZ 100.0			// Default sample rate for interpolation (if auto-detect is off or fails)
#define INTERPOLATION_METHOD_LINEAR   1          // 1 = linear, 0 = nearest neighbor
#define MAX_INTERPOLATION_GAP_SEC     2.0		 // Mark as invalid if gap > 2 seconds

