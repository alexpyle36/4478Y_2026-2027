#include "4478Y/api.hpp" // IWYU pragma: keep

/** Bind the claw controller to its pneumatic output. */
Claw::Claw(adi::DigitalOut& pnuematic) : piston(pnuematic) {}

/** Command the pneumatic output only when the requested state changes. */
void Claw::setClaw(const clawState state) {
	if (currentClawState != state) {
		currentClawState = state;
		piston.set_value(state);
	}
}

/** @return The last claw state commanded through this object. */
Claw::clawState Claw::getState() {
	return currentClawState;
}