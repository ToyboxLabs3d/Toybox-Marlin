#pragma once

// CHANGE THIS WITH EVERY UPDATE
// Per-printer build number and version reported by M10002. Kept free of other includes so
// tools/build_info.sh can evaluate it with the C preprocessor (cc -E -DENV_ALPHA4 ...).

#if defined(ENV_ALPHA3)
    #define BUILD_NUMBER 10
    #define VERSION_STRING "1.0.1"
#elif defined(ENV_ALPHA4)
    #define BUILD_NUMBER 221
    #define VERSION_STRING "1.0.0"
#elif defined(ENV_CHARLIE)
    #define BUILD_NUMBER 101
    #define VERSION_STRING "1.0.0"
#else
    #define BUILD_NUMBER (-1)
    #define VERSION_STRING "Unknown"
#endif
