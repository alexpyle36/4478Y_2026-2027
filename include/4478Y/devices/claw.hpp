#pragma once
#include "main.h" // IWYU pragma: keep

/** Controls the pneumatic claw and tracks its commanded state. */
class Claw{
    public:
        /** Bind the claw controller to its pneumatic output. */
        explicit Claw(pros::adi::DigitalOut& pnuematic);

        /** Logical claw states map directly to the pneumatic output value. */
        enum clawState {
            CLOSED = false,
            OPEN = true
        };

        /** Set the pneumatic output unless the requested state is already active. */
        void setClaw(clawState state);

        /** @return The last state commanded through this object. */
        clawState getState();
    private:
        pros::adi::DigitalOut piston;
        clawState currentClawState = CLOSED;
        
};