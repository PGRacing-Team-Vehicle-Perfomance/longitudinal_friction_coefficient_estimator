#ifndef ROADLOADMODEL_H
#define ROADLOADMODEL_H

#include <vector>
#include "../data/CarData.h"
#include "../config/VehicleConfig.h"
#include "TirePhysics.h"

class RoadLoadModel {
private:
    const VehicleConfig& config;
    const TirePhysics& tirePhysics;
    RoadLoadCoeff coeff;
    
    // Solver helpers
    bool solve3x3(double A[3][3], double b[3], double x[3]) const;
    bool solve2x2(double A[2][2], double b[2], double x[2]) const;

public:
    RoadLoadModel(const VehicleConfig& cfg, const TirePhysics& physics);
    
    // Fit road load coefficients from coastdown data
    bool fitFromCoastdownData(const std::vector<double>& v_kph, 
                             const std::vector<double>& F,
                             RoadLoadCoeff& outCoeff);
    
    // Predict resistance force at given speed
    double predictResistanceForce(double speed_kph, const RoadLoadCoeff& coeff) const;
    
    // Get current coefficients
    const RoadLoadCoeff& getCoefficients() const { return coeff; }
    void setCoefficients(const RoadLoadCoeff& c) { coeff = c; }
};

#endif // ROADLOADMODEL_H
