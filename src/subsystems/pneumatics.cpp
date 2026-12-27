#include "subsystems/pneumatics.hpp"
#include "hal/globals.hpp"

namespace subsystem {

PneumaticMech::PneumaticMech(pros::adi::Pneumatics& piston) 
    : piston_ref(piston), extended_state(false) {}

void PneumaticMech::set(bool extended) {
    extended_state = extended;
    if (extended_state) {
        piston_ref.extend();
    } else {
        piston_ref.retract();
    }
}

void PneumaticMech::toggle() {
    extended_state = !extended_state;
    if (extended_state) {
        piston_ref.extend();
    } else {
        piston_ref.retract();
    }
}

bool PneumaticMech::isExtended() const {
    return extended_state;
}

// Define the global instances, linking them to the HAL objects
PneumaticMech wing(hal::wing_mech);
PneumaticMech middle_1(hal::middle_1mech);
PneumaticMech middle_2(hal::middle_2mech);
PneumaticMech tongue(hal::tongue_mech);
PneumaticMech descore(hal::middle_descore);

} // namespace subsystem
