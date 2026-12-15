/*
 * platform_types.h  (STUB — implement for your platform)
 *
 * The attitude LKF driver depends on the symbols listed below. Provide them
 * in this header (or an equivalent that you put on the include path) before
 * building the sources in this folder.
 *
 * A working reference implementation suitable for desktop / QSPICE simulation
 * lives in ../lkf_sim/platform_types.h — copy and adapt it for your MCU /
 * toolchain if you prefer not to start from scratch.
 *
 * Author: Joe Corteo
 * Website: https://www.mujoseph.com/
 * GitHub: https://github.com/mujoseph
 */

#ifndef PLATFORM_TYPES_H_
#define PLATFORM_TYPES_H_

/*
 * ---------------------------------------------------------------------------
 * INCLUDE / LINKAGE (implement)
 * ---------------------------------------------------------------------------
 * - Pull in fixed-width integers (e.g. <stdint.h>) and bool if compiling as C.
 * - If you compile these sources as C++, wrap the declarations below in
 *   extern "C" { ... } so C++ name mangling does not break the API.
 * - On MSVC, define _USE_MATH_DEFINES before <math.h> if you rely on M_PI
 *   from the CRT; otherwise define M_PI yourself (see below).
 */

/*
 * ---------------------------------------------------------------------------
 * WIDTH ALIASES (implement)
 * ---------------------------------------------------------------------------
 * typedef uint8_t  uint8;
 * typedef uint16_t uint16;
 */

/*
 * ---------------------------------------------------------------------------
 * BOOLEAN MACROS USED BY TILT SIGN COMPARES (implement if not already defined)
 * ---------------------------------------------------------------------------
 * #ifndef TRUE
 * #define TRUE    1
 * #endif
 * #ifndef FALSE
 * #define FALSE   0
 * #endif
 */

/*
 * ---------------------------------------------------------------------------
 * M_PI (implement if your math.h does not provide it)
 * ---------------------------------------------------------------------------
 * #ifndef M_PI
 * #define M_PI    3.14159265358979323846
 * #endif
 */

/*
 * ---------------------------------------------------------------------------
 * AXIS LAYOUT (implement — tilt math indexes accel as [x, y, z])
 * ---------------------------------------------------------------------------
 * #define X_AXIS_IDX                      0
 * #define Y_AXIS_IDX                      1
 * #define Z_AXIS_IDX                      2
 * #define NUM_AXES                        3
 */

/*
 * ---------------------------------------------------------------------------
 * ACCEL TILT SIGN CONVENTION (implement for your airframe / sensor mount)
 * ---------------------------------------------------------------------------
 * Pitch inverted, roll not inverted is the convention used by the sim:
 * #define INVERT_ACCEL_PITCH_ANGLE_SIGN    TRUE
 * #define INVERT_ACCEL_ROLL_ANGLE_SIGN     FALSE
 */

/*
 * ---------------------------------------------------------------------------
 * ERROR CODES (implement — values used throughout the driver API)
 * ---------------------------------------------------------------------------
 * typedef enum
 * {
 *     PLATFORM_ERR_NONE             = (uint16)0,
 *     PLATFORM_ERR_MALLOC_FAILED    = (uint16)1,
 *     PLATFORM_ERR_NOT_IMPLEMENTED  = (uint16)2,
 *     PLATFORM_ERR_NOT_SUPPORTED    = (uint16)3,
 *     PLATFORM_ERR_INV_PARAM        = (uint16)4,
 *     PLATFORM_ERR_TIMEOUT          = (uint16)5,
 *     PLATFORM_ERR_FAILURE          = (uint16)0xFF,
 * } platform_err_t;
 */

#error "platform_types.h is a stub: implement the symbols documented above (see ../lkf_sim/platform_types.h)."

#endif /* PLATFORM_TYPES_H_ */
