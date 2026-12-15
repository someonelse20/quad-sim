#ifndef QUAD_H
#define QUAD_H

#include <vector>

struct params {
	const double thrust_coef;
};

struct sys_state {
	double force_total[3];
	double torque_total[3];
};

struct quad_state {
	double pos[3];
	double velo_linear[3];
	double velo_angular[3];
	double orientation[4];
};

#endif
