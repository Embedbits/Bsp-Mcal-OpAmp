/**
 * \author Mr.Nobody
 * \file OpAmp.h
 * \ingroup OpAmp
 * \brief OpAmp module private header file
 *
 * This file contains the functionality private to the module (not shared
 * with the application or other modules through the Port file).
 *
 */

#ifndef OPAMP_OPAMP_H
#define OPAMP_OPAMP_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "OpAmp_Port.h"                     /* Module public interface        */
#include "OpAmp_Reg.h"                      /* Module register component      */
#include "Dwt_Port.h"                       /* Cycle counter (time base)      */
/* ============================= TYPEDEFS =================================== */

/** \brief List of the steps of the calibration of the input offset */
typedef enum
{
    OPAMP_CAL_STEP_IDLE = 0u, /**< No calibration runs                                  */
    OPAMP_CAL_STEP_NMOS     , /**< The code of the NMOS differential pair is searched   */
    OPAMP_CAL_STEP_PMOS     , /**< The code of the PMOS differential pair is searched   */
    OPAMP_CAL_STEP_CNT        /**< Count of the calibration steps                       */
}   opAmp_CalStep_t;


/** \brief Run-time state kept by the module for a single operational amplifier */
typedef struct
{
    opAmp_FunctionState_t     Used;            /**< OPAMP_FUNCTION_ACTIVE once \ref OpAmp_Init succeeded         */
    opAmp_State_t             State;           /**< State of the enabled amplifier (starting, ready, calibrating) */
    opAmp_Time_us_t           StartUpTime_us;  /**< Start-up time after the enable, in microseconds              */
    dwt_CounterValue_t        WaitStartCycle;  /**< Value of the cycle counter at the start of the running wait  */
    opAmp_Time_us_t           WaitTime_us;     /**< Length of the running wait, in microseconds                  */
    opAmp_CalibrationResult_t CalResult;       /**< Result of the last calibration                               */
    opAmp_CalStep_t           CalStep;         /**< Running step of the calibration                              */
    opAmp_SpeedMode_t         CalSpeedMode;    /**< Speed mode, which the running calibration trims              */
    opAmp_TrimCode_t          CalLow;          /**< First code of the search range which can still be the result */
    opAmp_TrimCode_t          CalHigh;         /**< Lowest code known to reset the flag, the count of codes if none */
    opAmp_Trimming_t          CalFound;        /**< Codes found by the running calibration                       */
    opAmp_Trimming_t          CalSaved;        /**< Codes of the registers before the calibration                */
    opAmp_TrimmingSource_t    CalSavedSource;  /**< Trimming source before the calibration                       */
}   opAmp_RuntimeData_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Start-up time after the enable used by the default configuration, in microseconds: the maximum of tWAKEUP of
 *  the datasheets (3.2 us in the normal and 2.8 us in the high-speed mode) rounded up */
#define OPAMP_STARTUP_TIME_DEFAULT_US        ( 4u )

/** Time for which the comparator output is verified after a trimming code is written, in microseconds: CALOUT
 *  needs up to 1 ms after a change of the trimming value to become steady (tOFFTRIMmax, RM0433 29.3.5) */
#define OPAMP_CALIBRATION_SETTLE_US          ( 1000u )

/** Module version, major component */
#define OPAMP_MODULE_VERSION_MAJOR           ( 1u )
/** Module version, minor component */
#define OPAMP_MODULE_VERSION_MINOR           ( 0u )
/** Module version, patch component */
#define OPAMP_MODULE_VERSION_PATCH           ( 0u )

/* ========================= EXPORTED MACROS ================================ */
/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

#ifdef __cplusplus
}
#endif

#endif /* OPAMP_OPAMP_H */
