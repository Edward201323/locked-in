#pragma once

namespace physics {

// What feeds the motors of one machine. The more they draw together, the lower the voltage is for each.
struct PowerSupply {
    double volts = 0;  // While they draw nothing.
    double ohms = 0;   // Of all that is on the way from there to the motors: the supply itself, its cable and the plugs.
};

}
