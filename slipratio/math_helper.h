#pragma once
#include <algorithm>
#include "constants.cpp"
#include "car.h"
#include "car.h"

// =========================
// Simple 3x3 solver (Gaussian elimination)
// =========================
static bool solve3x3(double A[3][3], double b[3], double x[3]);

// =========================
// Simple 2x2 solver (for rolling resistance only fit)
// =========================
static bool solve2x2(double A[2][2], double b[2], double x[2]);

// Brake slip ratio calculation helpers - formulas from Kiencke 1993 "REALTIME ESTIMATION OF ADHESION CHARACTERISTIC BETWEEN TYRES AND ROAD"
double brake_torque(axle axle);
double X(double mass, double radius, axle axle);
double yn(double omegan, double omegan_1, double b_pressure, axle axle, double sampleRateHz);
double kn(double X_value, double Pn_1);
double mu_hatn(double mass, double mu_hat_n_1, double radius, axle axle, double Pn_1, double omegan, double omegan_1, double b_pressure, double sampleRateHz);
double Pn(double mu_hat_value, double omegan, double omegan_1, double b_pressure, axle axle, double sampleRateHz, double mass, double radius);

axle getAxle(tyre tyre) const;