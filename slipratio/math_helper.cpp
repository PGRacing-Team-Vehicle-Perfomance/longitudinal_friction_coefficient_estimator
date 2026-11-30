#include "math_helper.h"
#include "constants.cpp"

bool solve3x3(double A[3][3], double b[3], double x[3]) {
    double M[3][4];
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) M[r][c] = A[r][c];
        M[r][3] = b[r];
    }

    for (int col = 0; col < 3; col++) {
        int pivot = col;
        for (int r = col + 1; r < 3; r++) {
            if (fabs(M[r][col]) > fabs(M[pivot][col])) pivot = r;
        }
        if (fabs(M[pivot][col]) < 1e-12) return false;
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

bool solve2x2(double A[2][2], double b[2], double x[2]) {
    double det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    if (fabs(det) < 1e-12) return false;

    x[0] = (b[0] * A[1][1] - b[1] * A[0][1]) / det;
    x[1] = (A[0][0] * b[1] - A[1][0] * b[0]) / det;
    return true;
}

double brake_torque(axle axle, double b_pressure)
{
	double b_piston_area = (axle == FRONT) ? BRAKE_PISTON_AREA_FRONT : BRAKE_PISTON_AREA_REAR;
	double b_effective_radius = (axle == FRONT) ? BRAKE_EFFECTIVE_RADIUS_FRONT : BRAKE_EFFECTIVE_RADIUS_REAR;
	double pressure = b_pressure * BAR_TO_PA;
    return BRAKE_MU_PAD * b_piston_area * b_effective_radius * pressure;
}

double direct_mu(double fz, double radius, double omegan, double omegan_1, double b_pressure, axle axle, double dt)
{
    if (!isfinite(fz) || !isfinite(radius) || !isfinite(b_pressure) || fz <= 0.0 ||radius <= 0.0 || b_pressure < 0.0) return NAN;

    double omega_dot = ((omegan - omegan_1) / dt);
    double wheel_inertia = (axle == FRONT) ? WHEEL_INERTIA_FRONT : WHEEL_INERTIA_REAR;
    double torque = brake_torque(axle, b_pressure);
    return (torque + wheel_inertia * omega_dot) / (radius * fz);
}

double X(double fz, double radius, axle axle)
{
    double wheel_inertia = (axle == FRONT) ? WHEEL_INERTIA_FRONT : WHEEL_INERTIA_REAR;
    return (fz * radius) / wheel_inertia;
}

double yn(double omegan, double omegan_1, double b_pressure, axle axle, double dt)
{
    double wheel_inertia = (axle == FRONT) ? WHEEL_INERTIA_FRONT : WHEEL_INERTIA_REAR;
    double omega_dot = ((omegan - omegan_1) / dt);
    return omega_dot + brake_torque(axle, b_pressure)/wheel_inertia;
}

double kn(double X_value, double Pn_1)
{
    return (X_value * Pn_1) / (1 + pow(X_value, 2) * Pn_1);
}

double mu_hatn(double fz, double mu_hat_n_1, double radius, axle axle, double Pn_1, double omegan, double omegan_1, double b_pressure, double dt)
{
    double X_value = X(fz, radius, axle);
    double k_value = kn(X_value, Pn_1);
    double y_value = yn(omegan, omegan_1, b_pressure, axle, dt);
    return mu_hat_n_1 + k_value * (y_value - X_value * mu_hat_n_1);
}

double Pn(double mu_hat_value, double omegan, double omegan_1, double b_pressure, axle axle, double dt, double fz, double radius)
{
    double X_value = X(fz, radius, axle);
    double y_value = yn(omegan, omegan_1, b_pressure, axle, dt);
    return pow(10, 8) * pow(y_value - X_value * mu_hat_value, 2);
}

axle getAxle(tyre tyre) {
    return (tyre == FRONT_LEFT || tyre == FRONT_RIGHT) ? FRONT : REAR;
}