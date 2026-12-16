#pragma once

#include "../../inc/MarlinConfig.h"

#if ENABLED(TOYBOX_FAST_CMDS)

void fast_cancel();
void fast_pause();

#endif // TOYBOX_FAST_CMDS

#if HAS_FILAMENT_SENSOR
void on_filament_runout();
#endif // HAS_FILAMENT_SENSOR

#if ENABLED(TOYBOX_FAST_CMDS) || HAS_FILAMENT_SENSOR
void clear_queue_and_serial();
#endif