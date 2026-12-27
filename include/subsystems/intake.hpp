#pragma once

namespace subsystem {

enum class IntakeState {
    IDLE,
    SCORING,
    REVERSING,
    HOLDING,
    MIDDLESCORING
};

class Intake {
public:
    Intake();
    
    // Commands the intake to enter a specific state
    void setState(IntakeState state);
    
    // Returns the current state
    IntakeState getState() const;
    
    // To be called periodically (e.g., every 20ms) in a background task
    void update();

private:
    IntakeState current_state;
};

// Global instance for easy access
extern Intake intake;

} // namespace subsystem
