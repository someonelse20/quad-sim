#ifndef FLIGHTCONTROLLER_H
#define FLIGHTCONTROLLER_H

#include <Eigen/Core>
#include <Eigen/Dense>

#include "pid.h"

using namespace Eigen;

class FlightController {
private:
	const double min_rpm;
	const double max_rpm;

	PID pid_x;
	PID pid_y;
	PID pid_z;

public:
	double rotor_speeds[4] = {0.0, 0.0, 0.0, 0.0};

	FlightController(double min_rpm, double max_rpm, PID pid_x, PID pid_y, PID pid_z);

	void tick(Vector3d rot, Vector3d set_rot, double throttle);
};

#endif
