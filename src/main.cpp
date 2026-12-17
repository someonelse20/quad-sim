#include <iostream>
#include <cmath>

#include "quad.h"

using namespace std;

int main() {
	double m = 1.0;                            // mass [kg]
	Matrix3d J = Vector3d(0.01, 0.01, 0.02).asDiagonal(); // inertia [kg m^2]
	double c_f = 6.0e-6;                        // thrust coefficient
	double c_d = 1.5e-7;                        // drag torque coefficient
	double L = 0.17;
	double dt = 0.0001;

	double hoverSpeed = sqrt(m * GRAV / (4.0 * c_f));

	Quadrotor quad(m, c_f, c_d, J, L);

	// --- Test 1: hover. All rotors at hover speed: state should not change. ---
	{
		cout << "== Hover test ==\n";
		quad_state s;
		double w[] = {hoverSpeed, hoverSpeed, hoverSpeed, hoverSpeed};
		for (int k = 0; k <= 1000; ++k) {
			if (k % 500 == 0) quad.printState();
			s = quad.step(w, dt);
		}
	}

	// --- Test 2: climb. All rotors 5% faster: should accelerate upward in z. ---
	{
		cout << "\n== Climb test (+5% rotor speed) ==\n";
		quad_state s;
		double w[] = {1.05*hoverSpeed, 1.05*hoverSpeed, 1.05*hoverSpeed, 1.05*hoverSpeed};
		for (int k = 0; k <= 1000; ++k) {
			if (k % 500 == 0) quad.printState();
			s = quad.step(w, dt);
		}
	}

	// --- Test 3: one rotor faster. Produces roll/pitch torque plus a yaw torque
	//     from the unbalanced rotor drag. ---
	{
		cout << "\n== Single-rotor test (rotor 1 +2%) ==\n";
		quad_state s;
		double w[] = {hoverSpeed, hoverSpeed, hoverSpeed, hoverSpeed};
		w[0] *= 1.02;
		for (int k = 0; k <= 500; ++k) {
			if (k % 250 == 0) quad.printState();
			s = quad.step(w, dt);
		}
	}

	return 0;
}

