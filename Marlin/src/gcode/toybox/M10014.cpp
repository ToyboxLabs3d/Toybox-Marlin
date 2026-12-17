#ifdef ENV_ALPHA4

#include "../gcode.h"
#include "../../HAL/HC32/cs1237.h"

/**
 * M10014: CS1237 sensor-fault test hook
 *   S1 - hold the chip in power-down (DRDY never falls): G30/G29 must abort with an error,
 *        leave Z untrusted and not descend
 *   S0 - release and re-initialise the sensor
 *   (no S) - report test flag and current fault state
 */
void GcodeSuite::M10014(){
    if (parser.seenval('S')) {
        cs1237.set_test_power_down(parser.value_bool());
    }
    SERIAL_ECHOLNPGM("cs1237 test power-down: ", cs1237.test_power_down(), " sensor fault: ", cs1237.sensor_fault());
}

#endif // ENV_ALPHA4
