#ifdef ENV_ALPHA4

#include "../gcode.h"
#include  "../../HAL/HC32/cs1237.h"
//e.g:"M10010 S100 \n"     set threshold 0.1mV
void GcodeSuite::M10010(){
    if (parser.seenval('S')) {
        cs1237.set_threshold(parser.value_long());   // int16_t truncated values >= 32768 uV
    } else {
        SERIAL_ECHOLNPGM("cs1237 current threshold: ", cs1237.get_threshold());
    }
}
//e.g: "M10011\n"
void GcodeSuite::M10011(){
    if(parser.seen('R')){
        SERIAL_ECHOLNPGM("cs1237 current value: ", cs1237.get_raw_data()); 
    }else{
        SERIAL_ECHOLNPGM("cs1237 current value: ", cs1237.get_current_value()); 
    }
}

void GcodeSuite::M10012(){
   SERIAL_ECHOLNPGM("cs1237 zero value: ",cs1237.get_zero_value());
}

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
#endif