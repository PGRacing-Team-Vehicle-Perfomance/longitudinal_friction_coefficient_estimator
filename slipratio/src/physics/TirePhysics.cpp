#include "TirePhysics.h"
#include <algorithm>

TirePhysics::TirePhysics(const VehicleConfig& cfg) : config(cfg) {}

double TirePhysics::calcEffectiveRadius(double Fz_wheel) const {
    double r = config.rEffA * (-1 * Fz_wheel) + config.rEffB;
    return std::max(config.rMinM, r);
}

double TirePhysics::calcDownforceTotal(double v_kph) const {
    if (!config.useKnownDownforce) return 0.0;
    
    double v_mps = v_kph * config.kphToMps;
    // F_downforce = 0.5 * CLA * rho * v^2
    return 0.5 * config.aeroClA * config.airDensity * v_mps * v_mps;
}

double TirePhysics::calcDragForce(double v_kph) const {
    if (!config.useKnownDrag) return 0.0;
    
    double v_mps = v_kph * config.kphToMps;
    // F_drag = 0.5 * CdA * rho * v^2
    return 0.5 * config.aeroCdA * config.airDensity * v_mps * v_mps;
}
