#include "VehicleConfig.h"

VehicleConfig::VehicleConfig() {
    // Input units
    speedInputIsKph = true;
    accelInputIsG = true;

    // Vehicle parameters
    vehicleMassKg = 280.0;
    wheelbaseM = 1.528;
    cgHeightM = 0.33;
    cgDistFront = 0.48;
    cgToFrontM = wheelbaseM * (1 - cgDistFront);
    cgToRearM = wheelbaseM - cgToFrontM;

    // Aerodynamics - Downforce
    useKnownDownforce = true;
    aeroClA = 3.73;
    aeroDistFront = 0.51;
    aeroDist = 1 - aeroDistFront;
    airDensity = 1.225;

    // Aerodynamics - Drag
    useKnownDrag = false;
    aeroCdA = 1.56;

    // Predefined road load
    usePredefinedRoadLoad = true;
    predefinedRoadLoadA = 0.0;
    predefinedRoadLoadB = 0.0;
    predefinedRoadLoadC = 0.0;

    // Unit conversion
    mpsToKph = 3.6;
    kphToMps = 1.0 / 3.6;

    // Rotational inertia
    useRotationalInertia = true;
    rotMassFrac = 0.03;

    // Tire model
    rEffA = 2.0e-5;
    rEffB = 0.211;
    rMinM = 0.150;
    rNominalM = 0.2057;

    // Slip computation guards
    epsSpeedKph = 10.0;
    minSpeedForFx = 10.0;

    // Segment detection thresholds
    tpsWotMin = 100.0;
    tpsCoastMax = 0.0;
    coastMinSpeed = 5.0;
    coastMinDecel = -0.05;
    coastMaxDecel = -5.0;

    // Coastdown brake and yaw filter
    useCoastdownBrakeYawFilter = true;
    coastdownMaxBrakePressure = 0.0;
    coastdownMaxYawRate = 0.5;
    coastdownMaxAbsYawRate = 0.5;

    // Data interpolation
    useDataInterpolation = true;
    autoDetectSampleRate = true;
    interpolationSampleRateHz = 100;
    interpolationMethodLinear = true;

    // Gear change filtering
    gearChangeFilterModeWot = 2;
    gearChangeFilterModeCoast = 2;
    gearChangeRetrospectiveBufferSec = 5.0;
    wotPreShiftMargin = 0.2;
    wotPostShiftMargin = 0.2;
    coastPreShiftMargin = 0.2;
    coastPostShiftMargin = 0.5;
    wotGearChangeRejectTime = 0.3;
    coastdownGearChangeRejectTime = 2.0;

    // WOT acceleration filtering
    wotMinAccelMps2 = 4.5;

    // Binning settings
    slipRelBinW = 0.01;
    slipRelMin = -0.20;
    slipRelMax = 2.50;
    slipRlBinW = 0.01;
    slipRlMin = -0.20;
    slipRlMax = 2.50;
    speedBinW = 5.0;
    speedMinBin = 0.0;
    speedMaxBin = 150.0;

    // Output filenames
    outSamplesFile = "out_samples_with_fx_and_slip.csv";
    outFxVsSlipRelFile = "out_fx_vs_slip_relative_bins.csv";
    outFxVsSlipRelCurrent = "out_fx_vs_slip_relative_bins_current.csv";
    outFxVsSlipRlFile = "out_fx_vs_slip_loaded_radius_bins.csv";
    outFxVsSlipRlCurrent = "out_fx_vs_slip_loaded_radius_bins_current.csv";
    outOptSlipVsSpeedFile = "out_optimal_slip_vs_speed_bins.csv";
    outOptSlipCurrentFile = "out_optimal_slip_vs_speed_bins_current.csv";
    outOptSlipRlVsSpeedFile = "out_optimal_slip_loaded_radius_vs_speed_bins.csv";
    outOptSlipRlCurrentFile = "out_optimal_slip_loaded_radius_vs_speed_bins_current.csv";
    outCoastdownComparison = "out_coastdown_comparison.csv";
    unifiedDataFile = "unified_plot_data.csv";

    // Directories
    carDataDir = "car_data";
    inputFilesDir = "input_files";

    // Constants
    gMps2 = 9.80665;
}

double VehicleConfig::getEffectiveMass() const {
    if (useRotationalInertia) {
        return vehicleMassKg * (1.0 + rotMassFrac);
    }
    return vehicleMassKg;
}
