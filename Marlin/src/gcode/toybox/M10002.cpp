#include "../gcode.h"
#include "build_numbers.h"

void GcodeSuite::M10002(){
  SERIAL_ECHO_MSG("Toybox-marlin BUILD: " STRINGIFY(BUILD_NUMBER) " VERSION: " VERSION_STRING);
}