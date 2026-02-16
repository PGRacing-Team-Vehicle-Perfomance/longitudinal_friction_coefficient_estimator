# Slip Ratio Analysis Tool

A C++ tool for analyzing tire slip ratio and longitudinal force (Fx) from vehicle telemetry data. Designed for motorsport applications to understand tire behavior under acceleration.

## 📖 Documentation Quick Links

- **[CODE_STRUCTURE.md](CODE_STRUCTURE.md)** - Visual guide to the refactored code structure
- **[ARCHITECTURE.md](ARCHITECTURE.md)** - Detailed architecture and design decisions  
- **[REFACTORING_SUMMARY.md](REFACTORING_SUMMARY.md)** - What was refactored and why
- **[src/README.md](slipratio/src/README.md)** - Module-by-module documentation

## 🏗️ Code Organization

The codebase has been refactored into modular, well-organized components:

```
slipratio/src/
├── config/         # Configuration (VehicleConfig)
├── physics/        # Physics calculations (TirePhysics, RoadLoadModel)
├── data/          # Data structures and I/O (CarDatabase, CSVParser)
├── processing/    # Data processing (planned)
├── visualization/ # Plotting and export (planned)
└── ui/           # User interface (planned)
```

See [CODE_STRUCTURE.md](CODE_STRUCTURE.md) for a visual guide to the new structure.

## Table of Contents

- [Features](#features)
- [Requirements](#requirements)
- [Input Data Format](#input-data-format)
- [Configuration Reference](#configuration-reference)
  - [Input Units](#input-units)
  - [Vehicle Parameters](#vehicle-parameters)
  - [Aerodynamics](#aerodynamics)
  - [Road Load](#road-load)
  - [Tire Model](#tire-model)
  - [Segment Detection](#segment-detection)
  - [Data Interpolation](#data-interpolation)
  - [Gear Change Filtering](#gear-change-filtering)
  - [Advanced Coastdown Filtering](#advanced-coastdown-filtering)
  - [Binning Settings](#binning-settings)
  - [Output Files](#output-files)
- [Setting Dependencies](#setting-dependencies)
- [Usage](#usage)
- [Output Files Description](#output-files-description)

---

## Features

- Slip ratio calculation from wheel speed sensors
- Longitudinal force (Fx) estimation using Newton's second law
- Coastdown analysis for road load coefficient fitting
- Gear change filtering (manual and automatic modes)
- 3D visualization of Fx vs Speed vs Slip
- Friction coefficient μ analysis
- Persistent car database with raw data storage

---

## Requirements

- C++17 compatible compiler (Project is fitted to run directly via Microsoft Visual Studio)
- To run the program simply copy the repo URL into "clone repo" option in the launcher.
- Python 3.x with `matplotlib`, `pandas`, `numpy` (for plotting)
- Input CSV files with telemetry data

---

## Input Data Format

Place CSV files in the `input_files/` directory. Required columns:

| Column Name | Required | Description |
|-------------|----------|-------------|
| `Time` | Yes | Timestamp in milliseconds |
| `accelerometer_racebox_x` / `accel_x` / `ax` | Yes | Longitudinal acceleration |
| `tps` / `throttle` | Yes | Throttle position (0-100%) |
| `front_left_speed` | * | Front left wheel speed |
| `front_right_speed` | * | Front right wheel speed |
| `rear_left_speed` | Yes | Rear left wheel speed |
| `rear_right_speed` | Yes | Rear right wheel speed |
| `speed_gps` / `gps_speed` / `speed` | * | GPS speed (fallback) |
| `gear` | Recommended | Current gear (for manual filtering) |
| `gear_change_time` | Recommended | Shift duration in ms (for auto filtering) |
| `rpm` | Optional | Engine RPM (Not tested!) |

\* Either front wheel speeds OR GPS speed required.

---

## Configuration Reference

All settings are defined as `#define` macros at the top of `slipratio.cpp` (lines 16-150).

### Input Units

| Setting | Default | Description |
|---------|---------|-------------|
| `SPEED_INPUT_IS_KPH` | `1` | Set to `1` if wheel speeds are in km/h, `0` if m/s |
| `ACCEL_INPUT_IS_G` | `1` | Set to `1` if acceleration is in g, `0` if m/s<sup>2</sup> |

---

### Vehicle Parameters

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `VEHICLE_MASS_KG` | `280.0` | kg | Total vehicle mass including driver |
| `WHEELBASE_M` | `1.528` | m | Distance between front and rear axles |
| `CG_HEIGHT_M` | `0.33` | m | Center of gravity height |
| `CG_DIST_FRONT` | `0.48` | - | CG distribution to front (0.0-1.0) |
| `CG_TO_FRONT_M` | *(calculated)* | m | Distance from CG to front axle: `WHEELBASE_M × (1 - CG_DIST_FRONT)` |
| `CG_TO_REAR_M` | *(calculated)* | m | Distance from CG to rear axle (auto-calculated) |
| `ROT_MASS_FRAC` | `0.03` | - | Rotational inertia fraction: `m_eq = m × (1 + ROT_MASS_FRAC)` |

---

### Aerodynamics

#### Downforce Settings

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `USE_KNOWN_DOWNFORCE` | `1` | - | `1` = use downforce formula, `0` = ignore |
| `AERO_CLA` | `3.73` | m<sup>2</sup> | Lift coefficient × reference area (ClA) |
| `AERO_DIST_FRONT` | `0.51` | - | Aerodynamic distribution to front (0.0-1.0) |
| `AERO_DIST` | *(calculated)* | - | Aerodynamic distribution to rear: `1 - AERO_DIST_FRONT` |
| `AIR_DENSITY` | `1.225` | kg/m<sup>3</sup> | Air density (sea level, 15°C) |

#### Drag Settings

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `USE_KNOWN_DRAG` | `1` | - | `1` = use drag formula, `0` = fit from coastdown |
| `AERO_CDA` | `1.56` | m<sup>2</sup> | Drag coefficient × area (CdA) |

> **Dependency:** If `USE_KNOWN_DRAG = 1`, the road load C coefficient is set to 0 and drag is calculated separately using the CdA formula.

---

### Road Load

Road load formula: **F_road = A + B×v + C×v<sup>2</sup>**

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `USE_PREDEFINED_ROAD_LOAD` | `0` | - | `1` = use predefined values, `0` = fit from data |
| `PREDEFINED_ROAD_LOAD_A` | `152.249` | N | Constant term (rolling resistance base) |
| `PREDEFINED_ROAD_LOAD_B` | `10.7115` | N/(km/h) | Linear term (speed-dependent rolling) |
| `PREDEFINED_ROAD_LOAD_C` | `0` | N/(km/h)<sup>2</sup> | Quadratic term (aero drag) |

> **Dependencies:**
> - If `USE_PREDEFINED_ROAD_LOAD = 1`: Uses A, B, C values directly, skips coastdown fitting
> - If `USE_KNOWN_DRAG = 1`: C coefficient is ignored, drag calculated from CdA formula

---

### Tire Model

Effective rolling radius formula: **R_eff = R_EFF_A × Fz + R_EFF_B**

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `R_EFF_A` | `2.0e-5` | m/N | Slope of Fz dependency |
| `R_EFF_B` | `0.211` | m | Base rolling radius |
| `R_MIN_M` | `0.150` | m | Minimum allowed radius (clamp) |

---

### Segment Detection

#### WOT (Wide Open Throttle) Detection

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `TPS_WOT_MIN` | `100.0` | % | Minimum throttle for WOT classification |
| `MIN_SPEED_FOR_FX` | `10` | km/h | Minimum speed for Fx calculation |
| `EPS_SPEED_KPH` | `10` | km/h | Minimum speed to avoid slip ratio explosion |
| `WOT_MIN_ACCEL_MPS2` | `6.5` | m/s<sup>2</sup> | Minimum acceleration for valid WOT sample |

#### Coastdown Detection

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `TPS_COAST_MAX` | `0.0` | % | Maximum throttle for coastdown |
| `COAST_MIN_SPEED` | `5.0` | km/h | Minimum speed for valid coastdown |
| `COAST_MIN_DECEL` | `-0.05` | m/s<sup>2</sup> | Minimum deceleration (must be negative) |
| `COAST_MAX_DECEL` | `-5.0` | m/s<sup>2</sup> | Maximum deceleration (ignore heavy braking) |

---

### Data Interpolation

| Setting | Default | Description |
|---------|---------|-------------|
| `USE_DATA_INTERPOLATION` | `1` | `1` = interpolate to uniform sample rate |
| `AUTO_DETECT_SAMPLE_RATE` | `1` | `1` = auto-detect from data, `0` = use defined rate |
| `INTERPOLATION_SAMPLE_RATE_HZ` | `100` | Target sample rate in Hz |
| `INTERPOLATION_METHOD_LINEAR` | `1` | `1` = linear interpolation, `0` = nearest neighbor |

> **Dependency:** `INTERPOLATION_SAMPLE_RATE_HZ` is only used when `AUTO_DETECT_SAMPLE_RATE = 0`

---

### Gear Change Filtering

This is the most complex configuration section with multiple interdependent settings.

#### Filter Mode Selection

| Setting | Default | Description |
|---------|---------|-------------|
| `GEAR_CHANGE_FILTER_MODE_WOT` | `2` | Filter mode for WOT samples |
| `GEAR_CHANGE_FILTER_MODE_COAST` | `2` | Filter mode for coastdown samples |

**Available Modes:**

| Mode | Name | Description | Required Data Column |
|------|------|-------------|---------------------|
| `0` | Disabled | No gear change filtering | None |
| `1` | Manual | Detect from gear column transitions | `gear` |
| `2` | Auto | Use gear_change_time column (recommended) | `gear_change_time` |

---

#### Mode 2 (Auto) Settings

These settings are **only used when filter mode = 2**:

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC` | `5.0` | s | Buffer size for retrospective filtering |
| `WOT_PRE_SHIFT_MARGIN` | `0.05` | s | Additional margin BEFORE shift starts for WOT |
| `WOT_POST_SHIFT_MARGIN` | `0.1` | s | Additional margin AFTER shift completes for WOT |
| `COAST_PRE_SHIFT_MARGIN` | `0.1` | s | Additional margin BEFORE shift starts for coastdown |
| `COAST_POST_SHIFT_MARGIN` | `1.0` | s | Additional margin AFTER shift completes for coastdown |

**How Auto Mode Works:**

The `gear_change_time` column contains the duration of the gear shift in milliseconds. This value only appears **after** the gear change completes. The filter works **retrospectively** using a buffering mechanism:

1. Samples are added to a buffer as they are processed
2. When `gear_change_time` value appears (e.g., 500ms), the filter:
   - Calculates rejection window: from `(current_time - shift_duration - pre_margin)` to `(current_time + post_margin)`
   - Marks all buffered samples within this window as rejected
   - Releases samples from buffer that are older than buffer duration
3. Buffer must be large enough to hold samples for retrospective marking

> **Important:** `GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC` must be **>** maximum expected `gear_change_time` value (converted to seconds) **PLUS** the pre-shift margin. Example: if shifts can take up to 800ms and pre-margin is 0.1s, set buffer to at least 0.9 seconds.

---

#### Mode 1 (Manual) Settings

These settings are **only used when filter mode = 1**:

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `WOT_GEAR_CHANGE_REJECT_TIME` | `0.3` | s | Time to reject after gear column changes (WOT) |
| `COASTDOWN_GEAR_CHANGE_REJECT_TIME` | `2.0` | s | Time to reject after gear column changes (coastdown) |

**How Manual Mode Works:**

1. Monitors the `gear` column for value changes
2. When gear changes (e.g., 3 -> 4), marks the timestamp
3. Rejects all samples for the specified duration **after** the change

---

#### Deprecated/Legacy Settings

These settings were used in an older implementation and are **no longer active**:

| Setting | Status | Description |
|---------|--------|-------------|
| `WOT_POST_SHIFT_REJECT_TIME` | Deprecated | Was used for forward-filtering after shift |
| `COAST_POST_SHIFT_REJECT_TIME` | Deprecated | Was used for forward-filtering after shift |

---

### Advanced Coastdown Filtering

| Setting | Default | Description |
|---------|---------|-------------|
| `USE_ADVANCED_COASTDOWN_FILTER` | `0` | `1` = enable weighted scoring, `0` = disable |

**When enabled (`= 1`), these additional settings apply:**

| Setting | Default | Description |
|---------|---------|-------------|
| `COASTDOWN_MIN_GEAR` | `5` | Minimum gear for coastdown acceptance |
| `COASTDOWN_ALLOW_NEUTRAL` | `1` | `1` = accept neutral (gear=0) |
| `COASTDOWN_RPM_IDLE_MIN` | `800.0` | Minimum idle RPM range |
| `COASTDOWN_RPM_IDLE_MAX` | `1200.0` | Maximum idle RPM range |
| `COASTDOWN_WEIGHT_GEAR` | `0.4` | Weight for gear appropriateness score |
| `COASTDOWN_WEIGHT_DECEL` | `0.3` | Weight for deceleration consistency score |
| `COASTDOWN_WEIGHT_RPM` | `0.3` | Weight for RPM score (lower = better) |
| `COASTDOWN_MIN_SCORE` | `0.5` | Minimum weighted score to accept point |

> **Dependency:** All settings in this section are ignored when `USE_ADVANCED_COASTDOWN_FILTER = 0`

---

### Binning Settings

#### Slip Ratio Bins

κ<sub>rel</sub> = $\frac{V_{\text{rear}}}{V_{\text{front}}} - 1$

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `SLIP_REL_BIN_W` | `0.01` | - | Bin width for relative slip ratio |
| `SLIP_REL_MIN` | `-0.20` | - | Minimum slip ratio |
| `SLIP_REL_MAX` | `10.00` | - | Maximum slip ratio |

#### Differential Slip Bins

**WARNING - THIS DATA IS USELESS UNTIL BETTER FILTRATION IS IMPLEMENTED**

κ<sub>diff</sub> = $V_{\text{rear}} - V_{\text{front}}$

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `SLIP_DIFF_BIN_W` | `0.75` | km/h | Bin width for differential slip |
| `SLIP_DIFF_MIN` | `-0.5` | km/h | Minimum differential slip |
| `SLIP_DIFF_MAX` | `120.0` | km/h | Maximum differential slip |

#### Speed Bins

| Setting | Default | Unit | Description |
|---------|---------|------|-------------|
| `SPEED_BIN_W` | `5` | km/h | Speed bin width |
| `SPEED_MIN_BIN` | `0.0` | km/h | Minimum speed for binning |
| `SPEED_MAX_BIN` | `150.0` | km/h | Maximum speed for binning |

---

### Output Files

| Setting | Default Filename | Description |
|---------|------------------|-------------|
| `OUT_SAMPLES_FILE` | `out_samples_with_fx_and_slip.csv` | All processed samples |
| `OUT_FX_VS_SLIP_REL_FILE` | `out_fx_vs_slip_relative_bins.csv` | Fx vs slip ratio (accumulated) |
| `OUT_FX_VS_SLIP_REL_CURRENT` | `out_fx_vs_slip_relative_bins_current.csv` | Fx vs slip ratio (current session) |
| `OUT_FX_VS_SLIP_DIFF_FILE` | `out_fx_vs_slip_differential_bins.csv` | Fx vs differential slip (accumulated) |
| `OUT_FX_VS_SLIP_DIFF_CURRENT` | `out_fx_vs_slip_differential_bins_current.csv` | Fx vs differential slip (current session) |
| `OUT_OPT_SLIP_VS_SPEED_FILE` | `out_optimal_slip_vs_speed_bins.csv` | Optimal slip vs speed (accumulated) |
| `OUT_OPT_SLIP_CURRENT_FILE` | `out_optimal_slip_vs_speed_bins_current.csv` | Optimal slip vs speed (current session) |
| `OUT_COASTDOWN_COMPARISON` | `out_coastdown_comparison.csv` | Road load comparison |
| `OUT_3D_PLOT_DATA_FILE` | `out_3d_plot_data.csv` | Raw data for 3D Fx plot |
| `OUT_3D_MU_PLOT_DATA_FILE` | `out_3d_mu_plot_data.csv` | Raw data for 3D μ plot |

#### Directories

| Setting | Default Path | Description |
|---------|--------------|-------------|
| `CAR_DATA_DIR` | `car_data/` | Persistent car database storage |
| `INPUT_FILES_DIR` | `input_files/` | Input CSV files location |

---
## Setting Dependencies

### Quick Reference Diagrams

#### Gear Change Filter Mode Dependencies

Applies separately to:

* `GEAR_CHANGE_FILTER_MODE_WOT`
* `GEAR_CHANGE_FILTER_MODE_COAST`

| Mode | Name     | Required column    | Active settings                                                                | Ignored settings                                                               |
| ---: | -------- | ------------------ | ------------------------------------------------------------------------------ | ------------------------------------------------------------------------------ |
|  `0` | Disabled | None               | None                                                                           | All mode-specific gear filter settings                                         |
|  `1` | Manual   | `gear`             | `WOT_GEAR_CHANGE_REJECT_TIME`, `COASTDOWN_GEAR_CHANGE_REJECT_TIME`             | `GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC`, `WOT_PRE_SHIFT_MARGIN`, `WOT_POST_SHIFT_MARGIN`, `COAST_PRE_SHIFT_MARGIN`, `COAST_POST_SHIFT_MARGIN` |
|  `2` | Auto     | `gear_change_time` | `GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC`, `WOT_PRE_SHIFT_MARGIN`, `WOT_POST_SHIFT_MARGIN`, `COAST_PRE_SHIFT_MARGIN`, `COAST_POST_SHIFT_MARGIN` | `WOT_GEAR_CHANGE_REJECT_TIME`, `COASTDOWN_GEAR_CHANGE_REJECT_TIME`             |

---

#### Road Load Configuration Dependencies

Road load model: **F_road = A + B·v + C·v²**

| Setting combo                                           | What happens                  | Uses A/B/C from | Notes                                                |
| ------------------------------------------------------- | ----------------------------- | --------------- | ---------------------------------------------------- |
| `USE_PREDEFINED_ROAD_LOAD = 0` and `USE_KNOWN_DRAG = 0` | Fit A, B, C from coastdown    | Data fit        | Full road-load fit                                   |
| `USE_PREDEFINED_ROAD_LOAD = 0` and `USE_KNOWN_DRAG = 1` | Fit A, B only; ignore C       | Data fit        | Aero drag computed from `AERO_CDA` and `AIR_DENSITY` |
| `USE_PREDEFINED_ROAD_LOAD = 1` and `USE_KNOWN_DRAG = 0` | Use predefined A, B, C        | Macros          | Uses `PREDEFINED_ROAD_LOAD_A/B/C`                    |
| `USE_PREDEFINED_ROAD_LOAD = 1` and `USE_KNOWN_DRAG = 1` | Use predefined A, B; ignore C | Macros          | Aero drag computed from `AERO_CDA` and `AIR_DENSITY` |

---

#### Advanced Coastdown Filter Dependencies

| `USE_ADVANCED_COASTDOWN_FILTER` | Behavior                 | Settings used                                                                                                                                                                                         | Settings ignored                                                                                                                                                                                      |
| ------------------------------: | ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
|                             `0` | Basic filtering only     | None from this section                                                                                                                                                                                | `COASTDOWN_MIN_GEAR`, `COASTDOWN_ALLOW_NEUTRAL`, `COASTDOWN_RPM_IDLE_MIN`, `COASTDOWN_RPM_IDLE_MAX`, `COASTDOWN_WEIGHT_GEAR`, `COASTDOWN_WEIGHT_DECEL`, `COASTDOWN_WEIGHT_RPM`, `COASTDOWN_MIN_SCORE` |
|                             `1` | Weighted scoring enabled | `COASTDOWN_MIN_GEAR`, `COASTDOWN_ALLOW_NEUTRAL`, `COASTDOWN_RPM_IDLE_MIN`, `COASTDOWN_RPM_IDLE_MAX`, `COASTDOWN_WEIGHT_GEAR`, `COASTDOWN_WEIGHT_DECEL`, `COASTDOWN_WEIGHT_RPM`, `COASTDOWN_MIN_SCORE` | None                                                                                                                                                                                                  |

---

#### Interpolation Settings Dependencies

| `AUTO_DETECT_SAMPLE_RATE` | Sample rate source      | `INTERPOLATION_SAMPLE_RATE_HZ` |
| ------------------------: | ----------------------- | ------------------------------ |
|                       `1` | Auto-detected from data | Ignored                        |
|                       `0` | Fixed value from config | Used                           |

---


## Usage

### Basic Workflow

1. **Prepare Input Data**
   - Place CSV files in `input_files/` directory
   - Ensure required columns are present

2. **Configure Settings**
   - Edit settings in `slipratio.cpp` (lines 16-150)
   - Pay attention to setting dependencies

3. **Build and Run**
   ```bash
   # Using Visual Studio or compatible C++17 compiler
   # Run the executable
   ./slipratio.exe
   ```

4. **Select Car Profile**
   - Choose existing car or create new one
   - Car data is persisted in `car_data/` directory

5. **Process Files**
   - Select single file or process all files
   - View results in output files

6. **Interactive Plotting**
   - Use the interactive plotter for visualization
   - Requires Python with matplotlib, pandas, numpy

### Example Configuration for Auto Gear Filtering

```cpp
// Enable auto mode for both WOT and coastdown
#define GEAR_CHANGE_FILTER_MODE_WOT    2
#define GEAR_CHANGE_FILTER_MODE_COAST  2

// Configure auto mode settings
#define GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC  5.0    // Keep 5 seconds of samples in buffer for retrospective rejection
#define WOT_PRE_SHIFT_MARGIN           0.05   // 50ms before shift
#define WOT_POST_SHIFT_MARGIN          0.1    // 100ms after shift
#define COAST_PRE_SHIFT_MARGIN         0.1    // 100ms before shift
#define COAST_POST_SHIFT_MARGIN        1.0    // 1000ms after shift

// These are IGNORED in auto mode:
// #define WOT_GEAR_CHANGE_REJECT_TIME    0.3
// #define COASTDOWN_GEAR_CHANGE_REJECT_TIME 2.0
```

### Example Configuration for Manual Gear Filtering

```cpp
// Enable manual mode for both WOT and coastdown
#define GEAR_CHANGE_FILTER_MODE_WOT    1
#define GEAR_CHANGE_FILTER_MODE_COAST  1

// Configure manual mode settings
#define WOT_GEAR_CHANGE_REJECT_TIME    0.3    // Reject 0.3s after gear change
#define COASTDOWN_GEAR_CHANGE_REJECT_TIME 2.0 // Reject 2.0s after gear change

// These are IGNORED in manual mode:
// #define GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC  5.0
// #define WOT_PRE_SHIFT_MARGIN           0.05
// #define WOT_POST_SHIFT_MARGIN          0.1
// #define COAST_PRE_SHIFT_MARGIN         0.1
// #define COAST_POST_SHIFT_MARGIN        1.0
```

---

## Output Files Description

| File | Content | Use Case |
|------|---------|----------|
| `out_samples_with_fx_and_slip.csv` | Every processed sample with all calculated values | Detailed analysis, debugging |
| `out_fx_vs_slip_relative_bins.csv` | Mean Fx per slip ratio bin (all accumulated data) | Tire curve generation |
| `out_fx_vs_slip_relative_bins_current.csv` | Mean Fx per slip ratio bin (current session only) | Comparing current run to historical data |
| `out_optimal_slip_vs_speed_bins.csv` | Optimal slip ratio for each speed bin (accumulated) | Traction control tuning |
| `out_optimal_slip_vs_speed_bins_current.csv` | Optimal slip ratio for each speed bin (current session) | Comparing current run to historical data |
| `out_coastdown_comparison.csv` | Comparison of old/new/combined road load fits | Road load validation |
| `out_3d_plot_data.csv` | Raw data for 3D visualization (speed, slip, Fx) | 3D surface plots |
| `out_3d_mu_plot_data.csv` | Raw data for friction coefficient analysis | μ-slip analysis |

---

## Troubleshooting

### Common Issues

1. **No coastdown data collected**
   - Check `TPS_COAST_MAX` threshold
   - Verify deceleration thresholds (`COAST_MIN_DECEL`, `COAST_MAX_DECEL`)
   - Ensure sufficient low-throttle data in input files

2. **All WOT samples rejected**
   - Check gear change filter settings
   - Verify `gear_change_time` column exists (for auto mode)
   - Check `WOT_MIN_ACCEL_MPS2` threshold

3. **Slip ratio explosion**
   - Increase `EPS_SPEED_KPH` threshold
   - Check wheel speed sensor data quality

4. **Retrospective filter not working**
   - Ensure `GEAR_CHANGE_RETROSPECTIVE_BUFFER_SEC` > max shift time
   - Verify `gear_change_time` column contains values in milliseconds

---

Repository: https://github.com/pasjans05/slipratio
