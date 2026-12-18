#pragma once

enum TBDummyPins {
    TB_DUMMY_PIN_START = 1000,

    #ifdef HAS_FAKE_RUNOUT_PIN
        TB_FAKE_FIL_RUNOUT_PIN,
    #endif
    #ifdef Z_PROBE_CS1237
        TB_FAKE_PROBE_PIN,
    #endif
};