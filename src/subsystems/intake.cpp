#include "subsystems/intake.hpp"
#include "subsystems/pneumatics.hpp"
#include "hal/globals.hpp"

namespace subsystem {

// Define the global instance
Intake intake;

Intake::Intake() : current_state(IntakeState::IDLE) {}

void Intake::setState(IntakeState state) {
    current_state = state;
}

IntakeState Intake::getState() const {
    return current_state;
}

void Intake::update() {
    switch (current_state) {
        case IntakeState::IDLE:
            hal::first_stage.move_voltage(0);
            hal::back_stage.move_voltage(0);
            break;
            
        case IntakeState::SCORING:
            hal::first_stage.move_voltage(12000);
            hal::back_stage.move_voltage(-12000);
            subsystem::middle_1.set(true);
            subsystem::middle_2.set(true);
            break;
            
        case IntakeState::REVERSING:
            hal::first_stage.move_voltage(-12000);
            hal::back_stage.move_voltage(12000);
            break;
            
        case IntakeState::HOLDING:
            hal::first_stage.move_voltage(12000);
            hal::back_stage.move_voltage(-12000);
            subsystem::middle_1.set(true);
            subsystem::middle_2.set(false);
            break;
        
        case IntakeState::MIDDLESCORING:
            hal::first_stage.move_voltage(12000 * .75);
            hal::back_stage.move_voltage(-12000 * .75);
            subsystem::middle_1.set(false);
            subsystem::middle_2.set(false);
            break;
    }
}

} // namespace subsystem
