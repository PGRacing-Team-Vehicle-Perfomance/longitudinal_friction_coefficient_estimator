#pragma once
#include <algorithm>
#include "types.h"

// =========================
// Simple 3x3 solver (Gaussian elimination)
// =========================
bool solve3x3(double A[3][3], double b[3], double x[3]);

// =========================
// Simple 2x2 solver (for rolling resistance only fit)
// =========================
bool solve2x2(double A[2][2], double b[2], double x[2]);

// Brake slip ratio calculation helpers - formulas from Kiencke 1993 "REALTIME ESTIMATION OF ADHESION CHARACTERISTIC BETWEEN TYRES AND ROAD"
double brake_torque(axle axle, double b_pressure);
double direct_mu(double fz, double radius, double omegan, double omegan_1, double b_pressure, axle axle, double dt);
double X(double fz, double radius, axle axle);
double yn(double omegan, double omegan_1, double b_pressure, axle axle, double dt);
double kn(double X_value, double Pn_1);
double mu_hatn(double mass, double mu_hat_n_1, double radius, axle axle, double Pn_1, double omegan, double omegan_1, double b_pressure, double dt);
double Pn(double mu_hat_value, double omegan, double omegan_1, double b_pressure, axle axle, double dt, double mass, double radius);

axle getAxle(tyre tyre);