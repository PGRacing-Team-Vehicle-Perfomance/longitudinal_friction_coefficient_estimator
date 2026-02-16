#ifndef CARDATA_H
#define CARDATA_H

#include <string>
#include <vector>

struct RoadLoadCoeff {
    double A, B, C;
    int numPoints;
    std::string timestamp;

    RoadLoadCoeff() : A(0), B(0), C(0), numPoints(0), timestamp("") {}
};

struct CarData {
    std::string name;
    RoadLoadCoeff roadLoad;

    // RAW coastdown points (for recomputation)
    std::vector<double> coastdownSpeeds;
    std::vector<double> coastdownForces;

    // OLD METHOD: velocity-based slip ratio (v_rear/v_front - 1)
    std::vector<double> slipRelSamples_slip;    // slip ratio values
    std::vector<double> slipRelSamples_Fx;      // corresponding Fx values
    std::vector<double> slipRelSamples_speed;   // corresponding speed values
    std::vector<double> slipRelSamples_Fz;      // corresponding Fz values (rear axle)
    
    // NEW METHOD: loaded radius slip ratio (omega_rear*R_l_rear / omega_front*R_l_front - 1)
    std::vector<double> slipRLSamples_slip;     // slip ratio values (loaded radius method)
    std::vector<double> slipRLSamples_Fx;       // corresponding Fx values
    std::vector<double> slipRLSamples_speed;    // corresponding speed values
    std::vector<double> slipRLSamples_Fz;       // corresponding Fz values (rear axle)
    std::vector<double> slipRLSamples_ax;       // corresponding ax values (longitudinal acceleration)
};

#endif // CARDATA_H
