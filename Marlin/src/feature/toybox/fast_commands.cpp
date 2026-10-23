
#include "fast_commands.h"
#include "../../gcode/queue.h"
#include "../../MarlinCore.h"
#include "../../module/temperature.h"
#include "../../module/planner.h"
#include "../../module/motion.h"

#if ENABLED(TOYBOX_FAST_CMDS) || HAS_FILAMENT_SENSOR
void clear_queue_and_serial(){
    do{
        SERIAL_IMPL.flush();
        for(auto i = 0; i < NUM_SERIAL; i++){
            while (SERIAL_IMPL.read(i) != -1) {
                // Just ignore
            }         
        }
        queue.clear(); // empty the queue
        queue.get_available_commands(); // refill the queue from serial
    } while (queue.has_commands_queued());
}
#endif

#if ENABLED(TOYBOX_FAST_CMDS)

/**
 * INCOMPLETE
 * 
 * Finish the current *block* then decelerate as fast as possible. Position continues to 
 * be known, but we may be stopping mid-command. 
 * 
 * Clear all previously queued commands. 
 * 
 * If we're here, the ESP32 shouldn't be sending any further commands until it receives 
 * the message "fast-cancel-done"
 */
void fast_cancel(){
    SERIAL_ECHOLNPGM(">> Fast Cancel");

    stop_running_move = true;
    planner.need_to_clear = true;      // drop motion already buffered instead of running every parsed move
    clear_queue_and_serial();
    planner.synchronize();
    planner.clear_cleared_lines();
    resync_position_from_steppers();   // current_position was planned ahead of the flushed buffer; adopt the true stop

    thermalManager.disable_all_heaters();

    // FIXME: move to MarlinCore where it sets stop_running_move = false.
    SERIAL_ECHOLNPGM("fast-cancel-done"); // tell ESP32 it's okay to start sending commands again
}

/**
 * NOT WORKING
 * 
 * Finish the current *line* then decelerate as fast as possible. Position continues to 
 * be known, and the last completed line will be reported to the ESP32. 
 * 
 * Clear all previously queued commands. 
 * 
 * If we're here, the ESP32 shouldn't be sending any further commands until it receives 
 * the message "synced-after-stop"
 */
void fast_pause(){
    SERIAL_ECHOLNPGM(">> Fast Pause");
    planner.need_to_clear = true;
    clear_queue_and_serial();
    planner.synchronize();
    planner.process_cleared_lines();
    SERIAL_ECHO_MSG("synced-after-stop");
}


#endif // TOYBOX_FAST_CMDS

#if HAS_FILAMENT_SENSOR
void on_filament_runout(){
    SERIAL_ECHO_MSG("filament_runout");
    // stop_after_current_line();
    planner.need_to_clear = true;

    millis_t start = millis();
    // Give ESP32 a chance to stop sending commands.
    while(millis() - start < 1000) {
        idle();
    }
    clear_queue_and_serial();

    planner.synchronize();
    planner.process_cleared_lines();
    // SERIAL_ECHO_MSG("synchronized planner after runout event");
    SERIAL_ECHO_MSG("synced-after-stop");
}
#endif // HAS_FILAMENT_SENSOR