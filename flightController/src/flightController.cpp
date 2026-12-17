#include "flightController.h"
#include "pid.h"

double clamp(double val, double min, double max) {
	if (val < min)
		return min;
	if (val > max)
		return max;
	return val;
}

FlightController::FlightController(double min_rpm, double max_rpm, PID pid_x, PID pid_y, PID pid_z) 
	: min_rpm(min_rpm), max_rpm(max_rpm), pid_x(pid_x), pid_y(pid_y), pid_z(pid_z) {

}

void FlightController::tick(Vector3d rot, Vector3d set_rot, double throttle) {
	pid_x.tick(rot(0), set_rot(0));
	pid_y.tick(rot(1), set_rot(1));
	pid_z.tick(rot(2), set_rot(2));

	rotor_speeds[0] = clamp(throttle + pid_x.out + pid_y.out - pid_z.out, min_rpm, max_rpm);
	rotor_speeds[1] = clamp(throttle - pid_x.out + pid_y.out + pid_z.out, min_rpm, max_rpm);
	rotor_speeds[2] = clamp(throttle + pid_x.out - pid_y.out + pid_z.out, min_rpm, max_rpm);
	rotor_speeds[3] = clamp(throttle - pid_x.out - pid_y.out - pid_z.out, min_rpm, max_rpm);
}

