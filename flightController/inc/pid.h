#ifndef PID_H
#define PID_H

#include <cmath>

class PID { // pid controller class
private:
	double prev_e = 0;
	double p = 0.0;
	double i = 0.0;
	double d = 0.0;

public:
	const double kP, kI, kD;
	const double gain;
	double dt;
	double output;

	PID(double kP, double kI, double kD, double dt, double gain = 1.0);

	double tick(double procces_value, double set_point);

	void reset();
};

#endif
