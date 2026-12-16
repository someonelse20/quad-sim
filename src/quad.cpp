#include <cmath>

#include "quad.h"

using namespace std;

static Matrix3d hat(const Vector3d& a) {
	Matrix3d M;
	M << 0,     -a.z(), a.y(),
	        a.z(),  0,    -a.x(),
	        -a.y(), a.x(), 0;
	return M;
}

static double rotor_force(double velo) {

}

static double thrust_force(double rotor_velos[4]) {

}

static double drag_torque(double velo) {

}

static double thrust_torque(double thrust_force) {

}

static double total_torque(double rotor_velos[4], double thrust) {

}

static Vector3d accel_linear(Matrix3d rot, double force) {

}

static Vector3d accel_angular(Vector3d angle_velo, double torque) {

}

Quadrotor::Quadrotor(double mass, double thrust_coef, double drag_coef, Matrix3d inertia, double rotor_len)
	: mass(mass), thrust_coef(thrust_coef), drag_coef(drag_coef), inertia(inertia) {

	const double d = rotor_len / sqrt(2.0);
	rotor_pos[0] = Vector3d(d, d, 0);
	rotor_pos[1] = Vector3d(-d, d, 0);
	rotor_pos[2] = Vector3d(-d, -d, 0);
	rotor_pos[3] = Vector3d(d, -d, 0);
};

quad_state Quadrotor::step(double rotor_velos[4], double dt) {
	double thrust = thrust_force(rotor_velos);
	double torque = total_torque(rotor_velos, thrust);

	Vector3d a_lin = accel_linear(state.rot.toRotationMatrix(), thrust);
	Vector3d a_agl = accel_angular(state.velo_angular, torque);

	state.velo_linear += a_lin * dt;
	state.velo_angular += a_agl * dt;

	state.pos += state.velo_angular * dt;

	return state;
}

