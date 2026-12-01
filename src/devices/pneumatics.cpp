#include "4478Y/devices/pneumatics.hpp"

using namespace pros;

/** Bind the claw controller to its pneumatic output. */
Pneumatic::Pneumatic(adi::DigitalOut& pnuematic) : piston(pnuematic) {}

/** Command the pneumatic output only when the requested state changes. */
void Pneumatic::setState(const clawState state) {
	if (currentClawState != state) {
		currentClawState = state;
		piston.set_value(state);
	}
}

/** @return The last claw state commanded through this object. */
Pneumatic::clawState Pneumatic::getState() {
	return currentClawState;
}