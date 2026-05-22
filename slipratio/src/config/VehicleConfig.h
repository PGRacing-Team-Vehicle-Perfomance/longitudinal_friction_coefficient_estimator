#ifndef VEHICLECONFIG_H
#define VEHICLECONFIG_H

#include <string>

class VehicleConfig {
public:
    // Input units
    bool speedInputIsKph;
    bool accelInputIsG;

    // Vehicle parameters
    double vehicleMassKg;
    double wheelbaseM;
    double cgHeightM;
    double cgDistFront;
    double cgToFrontM;
    double cgToRearM;

    // Aerodynamics - Downforce
    bool useKnownDownforce;
    double aeroClA;
    double aeroDistFront;
    double aeroDist;
    double airDensity;

    // Aerodynamics - Drag
    bool useKnownDrag;
    double aeroCdA;

    // Predefined road load
    bool usePredefinedRoadLoad;
    double predefinedRoadLoadA;
    double predefinedRoadLoadB;
    double predefinedRoadLoadC;

    // Unit conversion
    double mpsToKph;
    double kphToMps;

    // Rotational inertia
    bool useRotationalInertia;
    double rotMassFrac;

    // Tire model
    double rEffA;
    double rEffB;
    double rMinM;
    double rNominalM;

    // Slip computation guards
    double epsSpeedKph;
    double minSpeedForFx;

    // Segment detection thresholds
    double tpsWotMin;
    double tpsCoastMax;
    double coastMinSpeed;
    double coastMinDecel;
    double coastMaxDecel;

    // Coastdown brake and yaw filter
    bool useCoastdownBrakeYawFilter;
    double coastdownMaxBrakePressure;
    double coastdownMaxYawRate;
    double coastdownMaxAbsYawRate;

    // Data interpolation
    bool useDataInterpolation;
    bool autoDetectSampleRate;
    int interpolationSampleRateHz;
    bool interpolationMethodLinear;

    // Gear change filtering
    int gearChangeFilterModeWot;
    int gearChangeFilterModeCoast;
    double gearChangeRetrospectiveBufferSec;
    double wotPreShiftMargin;
    double wotPostShiftMargin;
    double coastPreShiftMargin;
    double coastPostShiftMargin;
    double wotGearChangeRejectTime;
    double coastdownGearChangeRejectTime;

    // WOT acceleration filtering
    double wotMinAccelMps2;

    // Binning settings
    double slipRelBinW;
    double slipRelMin;
    double slipRelMax;
    double slipRlBinW;
    double slipRlMin;
    double slipRlMax;
    double speedBinW;
    double speedMinBin;
    double speedMaxBin;

    // Output filenames
    std::string outSamplesFile;
    std::string outFxVsSlipRelFile;
    std::string outFxVsSlipRelCurrent;
    std::string outFxVsSlipRlFile;
    std::string outFxVsSlipRlCurrent;
    std::string outOptSlipVsSpeedFile;
    std::string outOptSlipCurrentFile;
    std::string outOptSlipRlVsSpeedFile;
    std::string outOptSlipRlCurrentFile;
    std::string outCoastdownComparison;
    std::string unifiedDataFile;

    // Directories
    std::string carDataDir;
    std::string inputFilesDir;

    // Constants
    double gMps2;

    VehicleConfig();
    
    double getEffectiveMass() const;
};

#endif // VEHICLECONFIG_H
