#pragma once

#include <stdint.h>
#include <library/inc/hc32f460_gpio.h>

#define CS1237_NUM_PREV_VALUES 11
// #define LOG_CS1237_SAMPLE_RATE 

static_assert(CS1237_NUM_PREV_VALUES % 2 == 1, "CS1237_NUM_PREV_VALUES must be odd to have a clear median");

class CS1237PollingEnabler;

class CS1237{
    friend class CS1237PollingEnabler;
public:
    CS1237();
    void func_init();
    //cs1237触发状态 (cs1237 trigger state)
    //根据configuration.h设置的Z_MIN_PROBE_ENDSTOP_HIT_STATE (Based on Z_MIN_PROBE_ENDSTOP_HIT_STATE set in configuration.h)
    //如果Z_MIN_PROBE_ENDSTOP_HIT_STATE为HIGH时，返回1为触发，发回0为未触发； (When HIGH: returns 1 = triggered, 0 = not triggered)
    //如果Z_MIN_PROBE_ENDSTOP_HIT_STATE为LOW时，返回0为触发，发回1为未触发； (When LOW: returns 0 = triggered, 1 = not triggered)
    uint8_t get_fake_probe_pin_state();
    //清零，每次回零或调平时，执行一次。 (Zero out; called once each homing or leveling)
    // Returns false (and keeps the previous zero) if the sensor could not be read.
    bool set_zero();
    void set_threshold(int32_t thr);
    int32_t get_threshold();
    int32_t get_current_value();
    void check_trigger_state();
    void clear_trigger_state();
    uint32_t get_raw_data();

    FORCE_INLINE void process(){
        if(_reasons_for_polling == 0) {
            return;
        }
        check_trigger_state();
    }
    int32_t get_zero_value() { return _zero_val; }
    // true when the most recent get_current_value() included a failed read; the fake
    // probe pin then reads TRIGGERED (fail-safe) until a call with only good samples.
    bool sensor_fault() const { return _sensor_fault; }

    // Service/test hook (M10014): hold the chip in power-down so DRDY genuinely never falls,
    // which exercises the real sensor-fault path (G30/G29 must abort, Z becomes untrusted)
    // without touching the PCB. Disarming re-runs the normal reset + config sequence.
    void set_test_power_down(const bool on);
    bool test_power_down() const { return _test_power_down; }

private:
    int _drdy_mode_set(uint8_t);
    int _gpio_init();
    int _drdy_write(uint8_t);
    uint8_t _drdy_read();
    int _sck_write(uint8_t);
    int _write_config();
    uint8_t _read_config();
    int _power_down();
    void _config_init();

    int32_t _data_dir(int32_t input_data);
    int32_t _data_deal(int32_t input_data);
    void _write_bit(uint8_t bit);
    void _build_data();
    bool _wait_drdy_ready(uint32_t timeout_ms);
    
    int32_t _zero_val;
    int32_t _threshold;
    uint8_t _fake_probe_pin_state;
    bool _sensor_fault = false;
    bool _test_power_down = false;   // M10014 S1: SCLK is held high, _sck_write(0) is suppressed
    bool _last_raw_read_failed = false;

    stc_port_init_t _stcPortInit;

    int32_t _prev_values[CS1237_NUM_PREV_VALUES] = {0};
    int8_t _prev_values_index = 0;
    uint32_t _last_read_time_ms = 0;
    uint8_t _reasons_for_polling = 0;
    uint32_t _neg_spike_log_ms = 0;
    uint16_t _neg_spike_count = 0;
    #ifdef LOG_CS1237_SAMPLE_RATE
        uint32_t _sample_count_start_time_ms = 0;
        int16_t _sample_count = 0;
    #endif
};

class CS1237PollingEnabler {
public:
    CS1237PollingEnabler(CS1237* cs1237);
    ~CS1237PollingEnabler();
private:
    CS1237* _cs1237 = nullptr;
};

extern CS1237 cs1237;



