#include "RoadLoadModel.h"
#include <cmath>
#include <algorithm>

RoadLoadModel::RoadLoadModel(const VehicleConfig& cfg, const TirePhysics& physics) 
    : config(cfg), tirePhysics(physics) {
    coeff.A = 0;
    coeff.B = 0;
    coeff.C = 0;
}

bool RoadLoadModel::solve3x3(double A[3][3], double b[3], double x[3]) const {
    double M[3][4];
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) M[r][c] = A[r][c];
        M[r][3] = b[r];
    }

    for (int col = 0; col < 3; col++) {
        int pivot = col;
        for (int r = col + 1; r < 3; r++) {
            if (std::fabs(M[r][col]) > std::fabs(M[pivot][col])) pivot = r;
        }
        if (std::fabs(M[pivot][col]) < 1e-12) return false;
        if (pivot != col) {
            for (int c = col; c < 4; c++) std::swap(M[col][c], M[pivot][c]);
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

bool RoadLoadModel::solve2x2(double A[2][2], double b[2], double x[2]) const {
    double det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    if (std::fabs(det) < 1e-12) return false;
    
    x[0] = (b[0] * A[1][1] - b[1] * A[0][1]) / det;
    x[1] = (A[0][0] * b[1] - A[1][0] * b[0]) / det;
    return true;
}

bool RoadLoadModel::fitFromCoastdownData(const std::vector<double>& v_kph, 
                                         const std::vector<double>& F,
                                         RoadLoadCoeff& outCoeff) {
    if (config.useKnownDrag) {
        // Fit A and B only (linear fit), C is handled by drag formula
        if (v_kph.size() < 6) return false;
        
        double S0 = 0, S1 = 0, S2 = 0;
        double T0 = 0, T1 = 0;
        
        for (size_t i = 0; i < v_kph.size(); i++) {
            double x = v_kph[i];
            double F_drag = tirePhysics.calcDragForce(x);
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
        
        outCoeff.A = xx[0];
        outCoeff.B = xx[1];
        outCoeff.C = 0.0;  // Drag handled separately
        outCoeff.numPoints = v_kph.size();
        
        return true;
    } else {
        // Fit A, B, and C (quadratic fit)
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

        outCoeff.A = xx[0];
        outCoeff.B = xx[1];
        outCoeff.C = xx[2];
        outCoeff.numPoints = v_kph.size();
        
        return true;
    }
}

double RoadLoadModel::predictResistanceForce(double speed_kph, const RoadLoadCoeff& coeff) const {
    double F_rolling = coeff.A + coeff.B * speed_kph + coeff.C * speed_kph * speed_kph;
    
    // Add drag force if using known drag (since C coefficient doesn't include it)
    if (config.useKnownDrag) {
        F_rolling += tirePhysics.calcDragForce(speed_kph);
    }
    
    return F_rolling;
}
