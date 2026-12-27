#pragma once
#include "pros/adi.hpp"

namespace subsystem {

class PneumaticMech {
public:
    PneumaticMech(pros::adi::Pneumatics& piston);

    void set(bool extended);
    void toggle();
    bool isExtended() const;

private:
    pros::adi::Pneumatics& piston_ref;
    bool extended_state;
};

// Global instances for easy access
extern PneumaticMech wing;
extern PneumaticMech middle_1;
extern PneumaticMech middle_2;
extern PneumaticMech tongue;
extern PneumaticMech descore;

} // namespace subsystem
