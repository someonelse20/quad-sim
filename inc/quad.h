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

class Quadrotor {
private:
	const Vector3d e3 = Vector3d(0.0, 0.0, 1.0);

	const double mass;
	const double thrust_coef;
	const double drag_coef;
	const Matrix3d inertia;

	Vector3d rotor_pos[4];
	Matrix<double, 6, 4> F_= Matrix<double, 6, 4>::Zero();

public:
	quad_state state;

	Quadrotor(double mass, double thrust_coef, double drag_coef, Matrix3d inertia, double rotor_len);

	quad_state step(double rotor_velos[4], double dt);

	void printState();
};


#endif
