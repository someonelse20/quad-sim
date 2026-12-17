#ifndef QUAD_H
#define QUAD_H

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#define GRAV 9.81

using namespace Eigen;

struct quad_state {
	Vector3d pos = Vector3d::Zero();
	Vector3d velo_lin = Vector3d::Zero();
	Vector3d velo_ang = Vector3d::Zero();
	Quaterniond rot = Quaterniond::Identity();
};

struct quad_sensors {
	Vector3d accel;
	Vector3d gyro;
	Vector3d mag;
};

class Quadrotor {
private:
	const Vector3d e3 = Vector3d(0.0, 0.0, 1.0);

	const double mass;
	const double thrust_coef;
	const double drag_coef;
	const Matrix3d inertia;

	Vector3d rotor_pos[4];
	Matrix<double, 6, 4> F_= Matrix<double, 6, 4>::Zero();

	Vector3d accel_lin; // For simulated sensor readings

public:
	// World-frame magnetic field. ~47 uT at ~60 deg inclination,
	// with world +x pointing north and z up.
	Vector3d mag_world = Vector3d(22.0, 0.0, -42.0);

	quad_state state;

	Quadrotor(double mass, double thrust_coef, double drag_coef, Matrix3d inertia, double rotor_len);

	quad_state step(double rotor_velos[4], double dt);

	quad_sensors sensors();

	void printState();
};


#endif
