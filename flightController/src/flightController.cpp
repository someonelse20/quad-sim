#include <iostream>

#include "flightController.h"
#include "pid.h"

double clamp(double val, double min, double max) {
	if (val < min)
		return min;
	if (val > max)
		return max;
	return val;
}

double map(double val, double in_min, double in_max, double out_min, double out_max) {
	return out_min + ((out_max - out_min) / (in_max - in_min)) * (val - in_min);
}

FlightController::FlightController(double min_rpm, double max_rpm, PID pid_x, PID pid_y, PID pid_z) 
	: min_rpm(min_rpm), max_rpm(max_rpm), pid_x(pid_x), pid_y(pid_y), pid_z(pid_z) {

}

void FlightController::tick(Vector3d rot, Vector3d set_rot, double throttle) {
	pid_x.tick(rot(0), set_rot(0));
	pid_y.tick(rot(1), set_rot(1));
	pid_z.tick(rot(2), set_rot(2));

	double throttle_mapped = map(throttle, 0.0, 1.0, min_rpm, max_rpm);

	/*
	std::cout << pid_x.out << ","
	          << pid_y.out << ","
	          << pid_z.out << std::endl;
	*/

	rotor_speeds[0] = clamp(throttle_mapped + pid_x.out + pid_y.out - pid_z.out, min_rpm, max_rpm);
	rotor_speeds[1] = clamp(throttle_mapped - pid_x.out + pid_y.out + pid_z.out, min_rpm, max_rpm);
	rotor_speeds[2] = clamp(throttle_mapped + pid_x.out - pid_y.out + pid_z.out, min_rpm, max_rpm);
	rotor_speeds[3] = clamp(throttle_mapped - pid_x.out - pid_y.out - pid_z.out, min_rpm, max_rpm);
}

