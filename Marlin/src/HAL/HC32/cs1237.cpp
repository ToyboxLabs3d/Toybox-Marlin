#ifdef ENV_ALPHA4

#include "cs1237.h"
#include "../../core/serial.h"
#include "sysclock.h"
#include "../../core/serial.h"
#include <library/inc/hc32f460_timer6.h>
#include <library/inc/hc32f460_interrupts.h>
#include <library/inc/hc32f460_pwc.h>
#include "dwt.h"

#define CS1237_MINI_PLUSE_US         1 //91 //40
#define CS1237_RST_PLUSE_US         200//12000

#define CS1237_DOUT_OUTPUT  0x0
#define CS1237_DOUT_INTPUT  0x1

#define CS1237_SCK_PORT     PortA
#define CS1237_SCK_PIN      Pin12
#define CS1237_DRDY_PORT    PortA
#define CS1237_DRDY_PIN     Pin11

#define CS1237_VREF                     4.89
#define CS1237_GAIN                     128
#define CS1237_ADC_BIT                  8388607
#define CS1237_FIL                      0.9

#define ZERO_TIMES                      1

// DRDY wait budgets. A conversion is ready every 1.6 ms at 640 Hz (100 ms at the chip's
// power-on 10 Hz), so a data read that has not seen DRDY in 150 ms is a dead/powered-down
// sensor. Only the boot-time config write/read (right after the reset pulse) gets 1 s.
#define CS1237_DATA_TIMEOUT_MS          150
#define CS1237_CONFIG_TIMEOUT_MS        1000

#define MAX_SIMULTANEOUS_POLLING_REASONS 2

#define NANOS_PER_SEC 1'000'000'000ULL
#define MICROS_PER_SEC 1'000'000ULL

#define INITIAL_ZERO_VALUE (-1351)

/************************************************************************
 *  0x5c    //REF输出关闭，输出40hz     PGA=128(有效分辨率为20bit)  通道A  *  (REF off, 40Hz output, PGA=128 [effective 20-bit], channel A)
 *  0x4c    //REF输出关闭，输出10hz     PGA=128(有效分辨率为20bit)  通道A  *  (REF off, 10Hz output, PGA=128 [effective 20-bit], channel A)
 *  0x1c    //REF输出开启，输出40hz     PGA=128(有效分辨率为20bit)  通道A  *  (REF on, 40Hz output, PGA=128 [effective 20-bit], channel A)
 *  0x2c    //REF输出开启，输出640hz    PGA=128(有效分辨率为20bit)  通道A  *  (REF on, 640Hz output, PGA=128 [effective 20-bit], channel A)
 *  0x3c    //REF输出开启，输出1280hz   PGA=128(有效分辨率为20bit)  通道A  *  (REF on, 1280Hz output, PGA=128 [effective 20-bit], channel A)
*************************************************************************/
static constexpr uint8_t config_value = 0x2c;

#define NEG_SPIKE_LOG_INTERVAL_MS 500

#ifdef TOYBOX_DEBUG_CS1237
    #define CS1237_DEBUG_ECHOLN(V...) SERIAL_ECHOLN(V)
#else
    #define CS1237_DEBUG_ECHOLN(V...) NOOP
#endif

#if Z_MIN_PROBE_ENDSTOP_HIT_STATE == LOW
    #define FAKE_PROBE_PIN_NOT_TRIGGERED 1
    #define FAKE_PROBE_PIN_TRIGGERED 0
#else
    #define FAKE_PROBE_PIN_NOT_TRIGGERED 0
    #define FAKE_PROBE_PIN_TRIGGERED 1
#endif


// static uint32_t pop_counts[32] = {0};

static void st_timer_init(void) {
    dwt_init();
}


static int delay_us(uint32_t us) {
    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = uint32_t(uint64_t(us) * F_SYSTEM_CLOCK / MICROS_PER_SEC);

    while ((DWT->CYCCNT - start) < cycles);
    return 0;
}

/**
 * Delay for a specified number of nanoseconds.
 * I don't think this is tested.
 */
[[maybe_unused]] static int delay_ns(uint32_t ns) {
    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = uint32_t(uint64_t(ns) * F_SYSTEM_CLOCK / NANOS_PER_SEC);

    while ((DWT->CYCCNT - start) < cycles);
    return 0;
}


int CS1237::_gpio_init() {

    MEM_ZERO_STRUCT(_stcPortInit);

    _stcPortInit.enPinMode = Pin_Mode_Out;
    _stcPortInit.enLatch = Disable;
    _stcPortInit.enExInt = Disable;
    _stcPortInit.enInvert = Disable;
    _stcPortInit.enPullUp = Disable;
    _stcPortInit.enPinDrv = Pin_Drv_H;
    _stcPortInit.enPinOType = Pin_OType_Od;
    _stcPortInit.enPinSubFunc = Disable;

    PORT_Init(CS1237_DRDY_PORT, CS1237_DRDY_PIN, &_stcPortInit);
    PORT_Init(CS1237_SCK_PORT, CS1237_SCK_PIN, &_stcPortInit);

    return 0;
}

int CS1237::_drdy_mode_set(uint8_t mode) {

    if(mode == CS1237_DOUT_OUTPUT) {
        _stcPortInit.enPinMode = Pin_Mode_Out;
        PORT_Init(CS1237_DRDY_PORT, CS1237_DRDY_PIN, &_stcPortInit);
    }else {
        _stcPortInit.enPinMode = Pin_Mode_In;
        PORT_Init(CS1237_DRDY_PORT, CS1237_DRDY_PIN, &_stcPortInit);
    }
    return 0;
}

int CS1237::_drdy_write(uint8_t state) {
    if(state){
        PORT_SetBits(CS1237_DRDY_PORT, CS1237_DRDY_PIN);
    }
    else{
        PORT_ResetBits(CS1237_DRDY_PORT, CS1237_DRDY_PIN);
    }
    return 0;
}

uint8_t CS1237::_drdy_read(void) {

    return (uint8_t)PORT_GetBit(CS1237_DRDY_PORT, CS1237_DRDY_PIN);
}


int CS1237::_sck_write(uint8_t state) {

    if(state)
        PORT_SetBits(CS1237_SCK_PORT, CS1237_SCK_PIN);
    else if(!_test_power_down)   // M10014 S1: keep SCLK high so the chip stays in power-down
        PORT_ResetBits(CS1237_SCK_PORT, CS1237_SCK_PIN);

    return 0;
}

void CS1237::set_test_power_down(const bool on) {
    if(on == _test_power_down) return;
    if(on) {
        // SCLK high for > 100 us puts the CS1237 into power-down; DRDY/DOUT stays high from then on,
        // so every _wait_drdy_ready() times out exactly like a dead or disconnected sensor.
        _test_power_down = true;
        _sck_write(1);
        delay_us(CS1237_RST_PLUSE_US);
        SERIAL_ECHOLNPGM("CS1237: TEST power-down armed (SCLK held high). G30/G29 must now fail safe. M10014 S0 to release.");
    }
    else {
        _test_power_down = false;
        _config_init();              // reset pulse + write/verify config, as at boot
        _sensor_fault = false;
        _last_raw_read_failed = false;
        SERIAL_ECHOLNPGM("CS1237: TEST power-down released, sensor re-initialised");
    }
}

// Zero-initialised storage would read TRIGGERED with Z_MIN_PROBE_ENDSTOP_HIT_STATE LOW
// until func_init() runs (at the very end of setup()); start out NOT_TRIGGERED.
CS1237::CS1237() :
    _zero_val(INITIAL_ZERO_VALUE),
    _threshold(CS1237_THRESHOLD),
    _fake_probe_pin_state(FAKE_PROBE_PIN_NOT_TRIGGERED)
{}

void CS1237::func_init(void) {
    SERIAL_ECHOLNPGM("CS1237: initializing");
    _gpio_init();
    st_timer_init();
    _config_init();
}

int32_t CS1237::_data_dir(int32_t input_data)
{
    int32_t output_data;

    if(input_data & (1 << 23)) {
        output_data = ~input_data;
        output_data = -((output_data + 1) & 0x00FF'FFE0);
    }else {
        output_data = input_data;
        output_data = (output_data) & 0x0FFF'FFE0;
    }

    return output_data;
}

int32_t CS1237::_data_deal(int32_t input_data) {
    int32_t output_data = _data_dir(input_data);
    output_data = int32_t(((output_data * ((0.5 * CS1237_VREF) / CS1237_GAIN )) / CS1237_ADC_BIT)* 1'000'000); // μV  微伏 (microvolts)
    // SERIAL_ECHOLNPGM("CS1237: deal data: ", output_data);
    return output_data;
}

// 执行清零的动作 (Perform the zeroing action)
bool CS1237::set_zero() {

    // 清零 (Zero out)
    // int32_t read_zero=0;
    // int32_t temp;
    // int32_t data_buf[ZERO_TIMES];

    // read_zero=0;

    // for (uint8_t i=0; i<ZERO_TIMES;i++) {
    //     temp = get_raw_data();
    //     while( temp == 0) {
    //         temp = get_raw_data();
    //     }
    //     data_buf[i] = temp;
    // }

    // for (uint8_t j=0; j<ZERO_TIMES;j++) {

    //     read_zero += data_buf[j] / ZERO_TIMES;
    // }

    // while(read_zero == 0) // 正常数值不应该为0 (Normal value should not be 0)
    // {
    //    read_zero =  get_raw_data();
    // }

    // _zero_val = (int32_t)(_data_deal(read_zero) * 1000000);  // μV  微伏 (microvolts)
    int32_t sum = 0;
    int i = 0;
    int fail_count = 0;
    while(i < ZERO_TIMES)  {
        int32_t value = get_current_value();
        if(_sensor_fault) break;   // a timeout/garbage sample must never become the tare
        if(value != 0) {
            sum += value;
            i++;
        }
        else if(++fail_count > ZERO_TIMES * 10) {
            SERIAL_ECHOLNPGM("CS1237: failed to get enough non-zero samples for zeroing");
            break;
        }
    }
    if(i == 0) {
        SERIAL_ECHOLNPGM("Error: CS1237: zeroing failed (sensor fault), keeping zero ", _zero_val);
        return false;
    }
    _zero_val = sum / i;
    SERIAL_ECHOLNPGM("CS1237: zero value set to ", _zero_val);
    return true;
}

void CS1237::set_threshold(int32_t thr)
{
    _threshold = thr;
}

int32_t CS1237::get_threshold()
{
    return _threshold;
}




static int32_t get_median_of_prev_values(const int32_t *prev_values) {
    int32_t buffer[CS1237_NUM_PREV_VALUES];
    memcpy(buffer, prev_values, sizeof(buffer));

    const int median_index = CS1237_NUM_PREV_VALUES / 2;

    // enough of a selection sort to get the median value in place; no need to fully sort the array
    for(int sort_iter=0; sort_iter <= median_index; sort_iter++) {
        int32_t min_value = buffer[sort_iter];
        int min_index = sort_iter;
        for(int canidate_idx=sort_iter+1; canidate_idx < CS1237_NUM_PREV_VALUES; canidate_idx++) {
            if(buffer[canidate_idx] < min_value) {
                min_value = buffer[canidate_idx];
                min_index = canidate_idx;
            }
        }
        buffer[min_index] = buffer[sort_iter];
        buffer[sort_iter] = min_value;
    }

    return buffer[median_index];
}

int32_t CS1237::get_current_value()
{
    bool any_read_failed = false;

    if(_last_read_time_ms == 0 || (millis() - _last_read_time_ms) >= 100) {
        CS1237_DEBUG_ECHOLN("CS1237: repopulating value buffer");
        for(_prev_values_index = 0; _prev_values_index < CS1237_NUM_PREV_VALUES-1; _prev_values_index++){
            _prev_values[_prev_values_index] = _data_deal(get_raw_data());
            any_read_failed |= _last_raw_read_failed;
            CS1237_DEBUG_ECHOLN("CS1237: value: ", _prev_values[_prev_values_index]);
            if(any_read_failed) break;   // dead sensor: fail fast instead of 10 more timeouts
        }
#ifdef LOG_CS1237_SAMPLE_RATE
        _sample_count_start_time_ms = millis();
        _sample_count = CS1237_NUM_PREV_VALUES-1;
#endif
    }
    _last_read_time_ms = millis();
#ifdef LOG_CS1237_SAMPLE_RATE
    if(_sample_count == 0) {
        _sample_count_start_time_ms = millis();
    }
#endif
    const int32_t raw_data = (int32_t)(get_raw_data());
    any_read_failed |= _last_raw_read_failed;
    const int32_t deal_val = _data_deal(raw_data);
    _prev_values[_prev_values_index] = deal_val;
    CS1237_DEBUG_ECHOLN("CS1237: value: ", deal_val);

    _prev_values_index = (_prev_values_index + 1) % CS1237_NUM_PREV_VALUES;

#ifdef LOG_CS1237_SAMPLE_RATE
    if(++_sample_count == 1600) {
        const float samples_per_sec = (_sample_count*1000.0) / float(millis() - _sample_count_start_time_ms) ;
        SERIAL_ECHOLN("CS1237: SR: ", samples_per_sec);
        _sample_count = 0;

        // for(int i=0; i<32; i++) {
        //     SERIAL_ECHOLNPGM("pop count[", i, "] = ", pop_counts[i]);
        // }
    }
#endif

    // A DRDY timeout returns 0xFFFFFFFF, which _data_dir() decodes to 0 uV, and the
    // 'implausible data' sentinel decodes to +19101 uV; neither may silently feed the
    // median. Flag the call so callers can fail safe instead.
    _sensor_fault = any_read_failed;

    const int32_t median = get_median_of_prev_values(_prev_values);
    CS1237_DEBUG_ECHOLN("CS1237: median value: ", median);
    return median;
}

void CS1237::_config_init() {
    _power_down();

    constexpr uint8_t max_attempts = 10;
    uint8_t attempts = 0;
    while (true){
        dwt_delay_ms(100);
        _write_config();
        const uint8_t read_back_value = _read_config();
        attempts++;
        if(read_back_value == config_value) {
            SERIAL_ECHOLN("CS1237: Successfully configured on attempt no. ", attempts);
            break;
        }
        SERIAL_ECHOLN("CS1237: Attempt ", attempts, " failed, read config value: ", read_back_value);
        if(attempts >= max_attempts) {
            SERIAL_ECHOLN("CS1237: Failed to configure after ", attempts, " attempts");
            break;
        }
    }


    _fake_probe_pin_state = FAKE_PROBE_PIN_NOT_TRIGGERED;
    set_threshold(CS1237_THRESHOLD);
    _zero_val = INITIAL_ZERO_VALUE; // might already be pressing into the bed,
                                    // so we have to just guess here instead of reading from the sensor
}

//获取触发状态 (Get trigger state)
//根据configuration.h设置的Z_MIN_PROBE_ENDSTOP_HIT_STATE (Based on Z_MIN_PROBE_ENDSTOP_HIT_STATE set in configuration.h)
//如果Z_MIN_PROBE_ENDSTOP_HIT_STATE为HIGH时，返回1为触发，发回0为未触发； (When HIGH: returns 1 = triggered, 0 = not triggered)
//如果Z_MIN_PROBE_ENDSTOP_HIT_STATE为LOW时，返回0为触发，发回1为未触发； (When LOW: returns 0 = triggered, 1 = not triggered)
uint8_t CS1237::get_fake_probe_pin_state(){
    return _fake_probe_pin_state;
}



//根据触发阈值，计算当前压力值是否达到触发条件。 (Compare current pressure value against trigger threshold)
//此函数会根据阈值，计算得到cs1237.cs_trigger_state的状态值 (This function updates cs1237._fake_probe_pin_state based on the threshold)
//此函数在idle()调用。 (Called from idle())
void CS1237::check_trigger_state()
{
    // int32_t raw_data = (int32_t)(get_raw_data());
    // int32_t value = (int32_t)(_data_deal(raw_data)*1000000); //  μV   微伏 (microvolts)

    const int32_t value = get_current_value();

    if(_sensor_fault) {
        // Fail safe: a load cell that cannot be read must stop the Z- move, not let it
        // continue (a DRDY timeout used to decode to 0 uV and hit the 'too small' path
        // below, freezing the previous NOT_TRIGGERED state for the rest of the move).
        if(_fake_probe_pin_state != FAKE_PROBE_PIN_TRIGGERED)
            SERIAL_ECHOLNPGM("Error: CS1237: sensor fault -> treating probe as TRIGGERED (fail-safe)");
        _fake_probe_pin_state = FAKE_PROBE_PIN_TRIGGERED;
        return;
    }

    // Alex: Not sure what the point of this is. All real values are negative with much higher magnitude than 20.
    // I'm not sure what significance distance from zero has in this context.
    if(abs(value) < 20) {
        SERIAL_ECHOLN("CS1237: value too small, ignoring. Value: ", value);
        return;
    }


    const int32_t abs_diff = abs(value - _zero_val);
    const int8_t sign = (value - _zero_val) >= 0 ? !!abs_diff : -1;
    const uint8_t prev_fake_pin_state = _fake_probe_pin_state;
    if(sign < 0 && abs_diff >= _threshold) {
        // Called from idle() on every loop while a G29/G30 holds a polling enabler; rate-limit
        // the (deliberate) error so a persistent negative excursion does not flood the serial link.
        _neg_spike_count++;
        if(_neg_spike_log_ms == 0 || ELAPSED(millis(), _neg_spike_log_ms + NEG_SPIKE_LOG_INTERVAL_MS)) {
            SERIAL_ECHOLN("Error: CS1237: Negative spike detected. Value: ", value, " abs diff: ", abs_diff, " zero: ", _zero_val, " (", _neg_spike_count, " since last report)");
            _neg_spike_log_ms = millis();
            _neg_spike_count = 0;
        }
        _fake_probe_pin_state = FAKE_PROBE_PIN_NOT_TRIGGERED;
        return;
    }
    _fake_probe_pin_state = (abs_diff >= _threshold)
                                ? FAKE_PROBE_PIN_TRIGGERED
                                : FAKE_PROBE_PIN_NOT_TRIGGERED;
    if(_fake_probe_pin_state == FAKE_PROBE_PIN_TRIGGERED
        && prev_fake_pin_state != FAKE_PROBE_PIN_TRIGGERED
    ) {
            CS1237_DEBUG_ECHOLN("CS1237: Triggered. Value: ", value, " abs diff: ", abs_diff, " Sign: ", sign, " zero: ", _zero_val);
    }
}


void CS1237::clear_trigger_state() {
    _fake_probe_pin_state = FAKE_PROBE_PIN_NOT_TRIGGERED;
}

/*********************************************************************************************************************
 *                                                 CS1237 驱动 (CS1237 driver)
*********************************************************************************************************************/



 // Present the bit before the rising edge so it is valid on both SCLK edges (the reference
 // driver does the same); it used to be set mid-pulse, i.e. only guaranteed at the falling edge.
 void CS1237::_write_bit(uint8_t bit) {
    _drdy_write(bit);
    _sck_write(1);
    delay_us(CS1237_MINI_PLUSE_US);
    _sck_write(0);
    delay_us(CS1237_MINI_PLUSE_US);
}

 void CS1237::_build_data(){
    _drdy_mode_set(CS1237_DOUT_OUTPUT);
    _drdy_write(1);
    _drdy_mode_set(CS1237_DOUT_INTPUT);
    _sck_write(0);
}

 bool CS1237::_wait_drdy_ready(uint32_t timeout_ms) {
    const uint32_t start_ms = millis();

    while (_drdy_read() == 1) {
        if ((millis() - start_ms) >= timeout_ms) {
            SERIAL_ECHOLN("Error: CS1237 DRDY not ready within timeout (", timeout_ms, " ms)  delta ms: ", millis() - start_ms);
            return false; // Timeout
        }
        // Bounded wait, but up to 1 s per sample and 11 samples per get_current_value():
        // with a dead sensor that exceeds the 5 s watchdog (reset mid-probe).
        hal.watchdog_refresh();
    }
    return true; // Ready
}


int CS1237::_write_config() {

    _build_data();

    const bool success = _wait_drdy_ready(CS1237_CONFIG_TIMEOUT_MS);
    if(!success) {
        SERIAL_ECHOLNPGM("Error: CS1237 DRDY not ready within timeout during config write");
        return -1; // DRDY not ready within timeout
    }

    //29个CLK脉冲 (29 CLK pulses)
    for (int i=0; i<29; i++) {
        _sck_write(1);
        delay_us(CS1237_MINI_PLUSE_US);
        _sck_write(0);
        delay_us(CS1237_MINI_PLUSE_US);
    }

    //第30~36个脉冲，写配置寄存器 (Pulses 30-36, write configuration register)
    _drdy_mode_set(CS1237_DOUT_OUTPUT);
    _write_bit(1);
    _write_bit(1);
    _write_bit(0);
    _write_bit(0);
    _write_bit(1);
    _write_bit(0);
    _write_bit(1);

    _sck_write(1);
    delay_us(CS1237_MINI_PLUSE_US);
    _sck_write(0);
    delay_us(CS1237_MINI_PLUSE_US);

    //第38~45个脉冲，写８位数据 (Pulses 38-45, write 8 bits of data)
    uint8_t data = config_value;
	for(int i=0; i < 8; i++)
	{
		_write_bit((data & 0x80) ? 1 : 0);
		data <<= 1;
	}

    //第46个脉冲结束，并释放引脚 (End of pulse 46; release the pin)
    _sck_write(1);
    delay_us(CS1237_MINI_PLUSE_US);
    _sck_write(0);
    delay_us(CS1237_MINI_PLUSE_US);

    _drdy_mode_set(CS1237_DOUT_OUTPUT);
    _drdy_write(1);

    return 0;
}

uint8_t CS1237::_read_config() {

    uint8_t i;
	uint8_t data = 0;

    _build_data();

    const bool success = _wait_drdy_ready(CS1237_CONFIG_TIMEOUT_MS);
    if(!success) {
        SERIAL_ECHOLNPGM("Error: CS1237 DRDY not ready within timeout during config read");
        return -1; // DRDY not ready within timeout
    }

    //29个CLK脉冲 (29 CLK pulses)
    for (int i=0; i<29; i++) {
        _sck_write(1);
        delay_us(CS1237_MINI_PLUSE_US);
        _sck_write(0);
        delay_us(CS1237_MINI_PLUSE_US);
    }

    // Pulses 30-36: 7-bit "read register" command 0x56 = 1010110 (MSB first).
    // Toybox: this used to clock out 8 bits (1,0,1,0,1,0,1,0 = 0x55 + a stray clock), which the
    // chip does not recognise, so the read-back always returned the idle-high line (0x01) and
    // config verification never worked. The write command (0x65) below it was always right.
    _drdy_mode_set(CS1237_DOUT_OUTPUT);
    constexpr uint8_t read_cmd = 0x56;
    for (int8_t b = 6; b >= 0; b--) {
        _write_bit((read_cmd >> b) & 0x01);
    }

    // Pulse 37: the chip switches DOUT to output
    _sck_write(1);
    delay_us(CS1237_MINI_PLUSE_US);
    _sck_write(0);
    delay_us(CS1237_MINI_PLUSE_US);

    _drdy_mode_set(CS1237_DOUT_INTPUT);

    // Pulses 38-45: register value, MSB first; the chip shifts on the rising edge, sample while high
    // (same as the 24-bit data read in get_raw_data()).
    for(i=0; i < 8; i++)
    {
		_sck_write(1);
		delay_us(CS1237_MINI_PLUSE_US);
        data <<= 1;
        if(_drdy_read() == 1) {
          data++;
        }
		_sck_write(0);
		delay_us(CS1237_MINI_PLUSE_US);
    }

    _sck_write(1);
    delay_us(CS1237_MINI_PLUSE_US);
    _sck_write(0);
    delay_us(CS1237_MINI_PLUSE_US);

    return data;
}

uint32_t CS1237::get_raw_data() {
    constexpr int max_tries = 5;

    for(int try_num = 0; try_num < max_tries; try_num++) {
        uint32_t data = 0x0;

        _build_data();

        const bool success = _wait_drdy_ready(CS1237_DATA_TIMEOUT_MS);
        if(!success) {
            SERIAL_ECHOLNPGM("Error: CS1237 DRDY not ready within timeout during data read");
            _last_raw_read_failed = true;
            return -1; // DRDY not ready within timeout
        }

        // 获取24位有效转换 (Read 24-bit valid conversion)
        for (int i=0; i<24; i++) {
            _sck_write(1);
            delay_us(CS1237_MINI_PLUSE_US);
            data <<= 1;
            if(_drdy_read() == 1){
                data++;
            }
            _sck_write(0);
            delay_us(CS1237_MINI_PLUSE_US);
        }

        // 第25~27个脉冲 (Pulses 25-27)
        for(int i=0; i<3; i++) {
            _sck_write(1);
            delay_us(CS1237_MINI_PLUSE_US);
            _sck_write(0);
            delay_us(CS1237_MINI_PLUSE_US);
        }

        _drdy_mode_set(CS1237_DOUT_INTPUT);

        static_assert(sizeof(data) == sizeof(unsigned int));
        const int bit_count = __builtin_popcount(data);
        // pop_counts[bit_count]++;
        if(bit_count > 2 && bit_count < 20) {
            _last_raw_read_failed = false;
            return data;
        }
        if(try_num >= 3){
            SERIAL_ECHOLNPGM("CS1237: invalid data read (try ", try_num+1, "/", max_tries, "): ", data, "  bit_count: ", bit_count);
        } else {
            CS1237_DEBUG_ECHOLN("CS1237: invalid data read (try ", try_num+1, "/", max_tries, "): ", data, "  bit_count: ", bit_count);
        }
    }
    SERIAL_ECHOLNPGM("CS1237: FAILED to read valid data after ", max_tries, " tries");
    _last_raw_read_failed = true;
    return (1 << 23) - 1; // max possible positive value. data is a 24 bit signed value.
}

int CS1237::_power_down() {
    _sck_write(1);
    delay_us(CS1237_RST_PLUSE_US);
    _sck_write(0);
    delay_us(200);

    return 0;
}

CS1237PollingEnabler::CS1237PollingEnabler(CS1237* cs1237) : _cs1237(cs1237) {
    if(!_cs1237){
        SERIAL_ECHOLNPGM("Error: CS1237PollingEnabler initialized with null CS1237 pointer");
        return;
    }
    if(_cs1237->_reasons_for_polling >= MAX_SIMULTANEOUS_POLLING_REASONS) {
        // We shouldn't be here, unless there is a bug.
        SERIAL_ECHOLNPGM("Error: CS1237PollingEnabler reasons_for_polling is high");
        _cs1237 = nullptr; // don't decrement _reasons_for_polling in destructor
        return;
    }
    _cs1237->_reasons_for_polling++;
}

CS1237PollingEnabler::~CS1237PollingEnabler() {
    if(!_cs1237) {
        return;
    }

    if( _cs1237->_reasons_for_polling >= MAX_SIMULTANEOUS_POLLING_REASONS + 1
        || _cs1237->_reasons_for_polling == 0)
    {
        // We shouldn't be here, unless there is a bug.
        if(_cs1237->_reasons_for_polling == 0) {
            SERIAL_ECHOLNPGM("Error: ~CS1237PollingEnabler() reasons_for_polling is zero before decrement");
            return;
        }
        SERIAL_ECHOLNPGM("Error: ~CS1237PollingEnabler() reasons_for_polling is high");
    }

    if(--_cs1237->_reasons_for_polling == 0) {
        _cs1237->clear_trigger_state();
    }
}


CS1237 cs1237;

#endif // ENV_ALPHA4


