#ifndef TIREPHYSICS_H
#define TIREPHYSICS_H

#include "../config/VehicleConfig.h"

class TirePhysics {
private:
    const VehicleConfig& config;

public:
    TirePhysics(const VehicleConfig& cfg);
    
    // Calculate effective tire radius based on vertical load
    double calcEffectiveRadius(double Fz_wheel) const;
    
    // Calculate total downforce at given speed
    double calcDownforceTotal(double v_kph) const;
    
    // Calculate drag force at given speed
    double calcDragForce(double v_kph) const;
};

#endif // TIREPHYSICS_H
