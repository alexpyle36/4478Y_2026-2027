#pragma once
#include "main.h" // IWYU pragma: keep

/** Controls the pneumatic claw and tracks its commanded state. */
class Pneumatic{
    public:
        /** Bind the claw controller to its pneumatic output. */
        explicit Pneumatic(pros::adi::DigitalOut& pnuematic);

        /** Logical claw states map directly to the pneumatic output value. */
        enum State {
            CLOSED = true,
            OPEN = false,
            UP = true,
            DOWN = false
        };

        /** Set the pneumatic output unless the requested state is already active. */
        void setState(State state);

        /** @return The last state commanded through this object. */
        State getState();
    private:
        pros::adi::DigitalOut piston;

        State currentState = OPEN;
};
