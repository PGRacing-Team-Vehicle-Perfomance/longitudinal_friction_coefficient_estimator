// ----- FILE ORGANIZATION -----
#define CAR_DATA_DIR       "car_data"
#define INPUT_FILES_DIR    "input_files"

// ----- VEHICLE PARAMETERS -----
#define VEHICLE_MASS_KG    280.0 // 210 car + 70 driver
#define WHEELBASE_M        1.528
#define CG_HEIGHT_M        0.33
#define CG_DIST_FRONT      0.48

#define USE_KNOWN_DOWNFORCE 1         // 1 = use known downforce formula, 0 = ignore downforce
#define AERO_CLA           3.73        // Lift coefficient * reference area in m2 - DOWNFORCE
#define AERO_DIST_FRONT    0.51

#define USE_KNOWN_DRAG     1          // 1 = use known drag formula, 0 = fit from coastdown
#define AERO_CDA           1.56          // Drag coefficient x Area (m2) - total CdA of vehicle

// ----- ENVIROMENT PARAMETERS -----
#define AIR_DENSITY        1.225      // kg/m3 (sea level, 15°C)
#define G_MPS2 9.80665

#define MPS_TO_KPH 3.6
#define KPH_TO_MPS (1.0 / 3.6)

// ----- INPUT DATA FILTERING -----
#define BRAKE_PRESSURE_ON_THRESHOLD  2.0       // Pressure to enter state (bar)


// =============================
// ===== ANALYSIS SETTINGS =====
// =============================

#define ENABLE_BRAKE_SLIP_ANALYSIS   1         // 1 = enable brake slip analysis, 0 = disable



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
#define AUTO_DETECT_SAMPLE_RATE			1		// 1 = auto-detect sample rate from data, 0 = use fixed sample rate
#define INTERPOLATION_SAMPLE_RATE_HZ 100.0			// Default sample rate for interpolation (if auto-detect is off or fails)
#define INTERPOLATION_METHOD_LINEAR   1          // 1 = linear, 0 = nearest neighbor
#define MAX_INTERPOLATION_GAP_SEC     2.0		 // Mark as invalid if gap > 2 seconds

