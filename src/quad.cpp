#include <Eigen/Core>
#include <iostream>
#include <cmath>

#include "quad.h"

using namespace std;

static Quaterniond expQuat(const Vector3d& phi) {
	const double theta = phi.norm();
	if (theta < 1e-9) {
		Eigen::Quaterniond dq(1.0, 0.5 * phi.x(), 0.5 * phi.y(), 0.5 * phi.z());
		dq.normalize();
		return dq;
	}
	return Quaterniond(Eigen::AngleAxisd(theta, phi / theta));
}

Quadrotor::Quadrotor(double mass, double thrust_coef, double drag_coef, Matrix3d inertia, double rotor_len)
	: mass(mass), thrust_coef(thrust_coef), drag_coef(drag_coef), inertia(inertia) {

	// Build rotor positions
	const double d = rotor_len / sqrt(2.0);
	rotor_pos[0] = Vector3d(d, d, 0);
	rotor_pos[1] = Vector3d(-d, d, 0);
	rotor_pos[2] = Vector3d(-d, -d, 0);
	rotor_pos[3] = Vector3d(d, -d, 0);

	// Build F_ which relates rotor speed to force and torque
	for (int i = 0; i < 4; ++i) {
		const double spin = (i % 2 == 0) ? 1.0 : -1.0; // (-1)^(i+1), i is 1-based in the notes
		F_.block<3, 1>(0, i) = thrust_coef * e3;
		F_.block<3, 1>(3, i) = spin * drag_coef * e3 + thrust_coef * rotor_pos[i].cross(e3);
	}
};

quad_state Quadrotor::step(double rotor_velos[4], double dt) {
	// Calculate signed square of rotor velos
	Vector4d w_sq;
	for (int i = 0; i < 4; ++i) w_sq(i) = rotor_velos[i] * std::abs(rotor_velos[i]);

	// Calculate thrust and torque
	const Eigen::Matrix<double, 6, 1> wrench = F_ * w_sq;
	const Vector3d thrust = wrench.head<3>();
	const Vector3d torque = wrench.tail<3>();

	// Calculate acceleration
	const Vector3d a_lin = -GRAV * e3 + (state.rot.toRotationMatrix() * thrust) / mass;
	const Vector3d a_agl = inertia.inverse() *  (torque - state.velo_ang.cross(inertia * state.velo_ang));

	accel_lin = a_lin;

	// Integrate
	state.velo_lin+= a_lin * dt;
	state.velo_ang += a_agl * dt;
	state.pos += state.velo_lin * dt;
	state.rot *= expQuat(state.velo_ang * dt);
	state.rot.normalize();

	return state;
}

quad_sensors Quadrotor::sensors() {
	const Quaterniond q_BW = state.rot.conjugate();

	quad_sensors readings;

	readings.gyro = state.velo_ang;
	readings.accel = q_BW * (accel_lin + GRAV * e3);
	readings.mag   = q_BW * mag_world;

	return readings;
}

void Quadrotor::printState() {
	Vector3d euler = state.rot.toRotationMatrix().canonicalEulerAngles(0, 1, 2);
	IOFormat fmt(4, Eigen::DontAlignCols, ", ", ", ", "", "", "[", "]");
	cout << "pos=" << state.pos.transpose().format(fmt)
	     << "rot=" << euler.transpose().format(fmt)
	     << "velo_lin=" << state.velo_lin.transpose().format(fmt)
	     << "velo_ang=" << state.velo_ang.transpose().format(fmt) << endl;
}

