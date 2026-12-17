#include "pid.h"

PID::PID(double kP, double kI, double kD, double dt, double gain)
	: kP(kP), kI(kI), kD(kD), gain(gain){}

double PID::tick(double procces_value, double set_point) {
	double e = set_point - procces_value;

	p = kP * e;

	i = i + (kI * e * dt);
	if (i == -INFINITY) 
		i = 0;

	d = kD * ((e - prev_e) / dt);

	prev_e = e;

	output = p + i + d;

	return output * gain;
}

void PID::reset() {
	i = 0;
	prev_e = 0;
}

