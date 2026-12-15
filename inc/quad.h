#ifndef QUAD_H
#define QUAD_H

#include <Eigen/Core>
#include <vector>
#include <Eigen/Dense>

using Eigen::MatrixXd;
using Eigen::Matrix3d;
using Eigen::Vector3d;

struct params {
	const double mass;
	const double thrust_coef;
	const Vector3d rotor_pos[4];
};

struct quad_state {
	Vector3d pos;
	Vector3d velo_linear;
	Vector3d velo_angular;
	Matrix3d rot;
};

double rotor_force(double velo);
double thrust_force(double rotor_velos[4]);

double drag_torque(double velo);
double thrust_torque(double thrust_force);
double torque(double drag_torque, double thrust_force);

#endif
