#pragma once
#include "main.h" // IWYU pragma: keep

/** Nominal vertical height represented by one pin unit, in inches. */
extern const double pinHeight;

/** Goal category selecting the cascade's scoring-height offset. */
enum class Goal {
    ALLIANCE, ///< Alliance-goal scoring offset.
    NEUTRAL, ///< Neutral-goal scoring offset.
    CENTER ///< Center-goal scoring offset.
};

/** Options for converting a scoring target into cascade motion. */
struct scoreParams {
    int maxspeed = -1; ///< Maximum motor velocity; -1 selects the motor group's limit.
    bool inHalfPins = true; ///< Interpret the requested height in half-pin units.
    Goal goalType = Goal::ALLIANCE; ///< Goal-specific height offset to apply.
    bool async = true; ///< Return immediately without waiting for the motion to complete.
};

/** Options for manual cascade movement. */
struct moveParams {
    int maxspeed = -1; ///< Maximum motor velocity; -1 selects the motor group's limit.
    bool up = true; ///< Move toward a greater cascade height when true.
};

/** Controls the cascade lift and exposes height-based motion commands. */
class Cascade {
    public:
        /** Bind the lift controller to its motor group. */
        explicit Cascade(pros::AbstractMotor& motorgroup);

        /**
         * @brief Move the cascade to a scoring height.
         * @param height Requested height in inches, or half-pin units when configured.
         * @param timeout Maximum controller runtime in milliseconds.
         * @param params Height conversion and motor-speed options.
         */
        void score(double height, int timeout, scoreParams params = {});
        
        /**
         * @brief Set the motor encoder positions from a requested height.
         * @param inches Encoder-derived travel in inches; `getHeight()` also
         *        applies the configured starting-height offset.
         */
        void setZeroPos(double inches = 0.0);

        /** Drive the lift manually with the selected direction and speed limit. */
        void move(moveParams params = {});

        /** Stop the lift and apply the configured hold-brake mode. */
        void brake();

        /** @return Estimated cascade height in inches. */
        double getHeightAll(bool inInches = true);

        /** 
         * @brief Estimate the height of a single cascade motor.
         * @param motorIndex Index of the motor in the configured group.
         * @param inInches whether the height is in inches or rotations.
         * @return Estimated cascade motor height in units. 
         */
        double getHeight(int motorIndex, bool inInches = true);

        /** @return Maximum velocity supported by the configured motor gearing. */

        /** @return True if any cascade motor is at or above the overheat threshold. */
        bool isOverheated();

        /** Block until the cascade motion is complete. */
        void waitUntilDone();

        /** @return True when the cascade is actively moving. */
        const bool isInMotion();

        static const double startingHeight;

        void cancelMotion();

    private:
        pros::MotorGroup motors;

        static const double inchesToRotations(double inches);

        static const double rotationsToInches(double rot);

        static const double perimeter;

        bool isActive = false;

        /** Run the closed-loop lift controller to a target or until timeout. */
        void pid();

        double pidTarget = 0.0;

        int pidMaxSpeed = 0;

        int pidTimeout = 0;
};