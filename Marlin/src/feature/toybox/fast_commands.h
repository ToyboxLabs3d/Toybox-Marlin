#pragma once

#include "../../inc/MarlinConfig.h"

#if ENABLED(TOYBOX_FAST_CMDS)

void fast_cancel();
void fast_pause();
// Fast-pause state machine (see the comment block in fast_commands.cpp)
bool fast_pause_refuses_motion();       // pause pending and lines after the executed one were dropped
bool fast_pause_handler_interrupted();  // motion refused or a blocking wait cut short: the host replays this line
bool fast_cmd_abort_wait();             // for blocking waits (dwell, softWaitForTemp): stop now? (a pause then counts as an interruption)
long fast_pause_resume_line();          // the line reported as first_line_cleared
void fast_pause_finish();               // loop(), handler unwound: synchronize, report, synced-after-stop

#endif // TOYBOX_FAST_CMDS

#if HAS_FILAMENT_SENSOR
void on_filament_runout();
#endif // HAS_FILAMENT_SENSOR

#if ENABLED(TOYBOX_FAST_CMDS) || HAS_FILAMENT_SENSOR
void clear_queue_and_serial();
#endif