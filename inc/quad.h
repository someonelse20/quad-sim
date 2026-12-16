#ifndef QUAD_H
#define QUAD_H

#include <Eigen/Core>
#include <Eigen/Dense>

#define G 9.81

using Eigen::Matrix3d;
using Eigen::Vector3d;
using Eigen::Vector4d;

class Quadrotor {
private:
	const double mass;
	const double thrust_coef;
	const double drag_coef;
	const double rotor_len;
	const Matrix3d inertia;

public:
	struct quad_state {
		Vector3d pos = Vector3d::Zero();
		Vector3d velo_linear = Vector3d::Zero();
		Vector3d velo_angular = Vector3d::Zero();
		Vector4d rot = Vector4d::Zero();
	};

	Quadrotor(double mass, double thrust_coef, double drag_coef, double rotor_len, Matrix3d inertia);

	quad_state step(Vector4d rotor_velos);
};


#endif
