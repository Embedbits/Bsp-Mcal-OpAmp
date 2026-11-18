/**
 * \author Mr.Nobody
 * \defgroup OpAmp OpAmp
 * \brief OpAmp module - operational amplifiers (OPAMP)
 */

/**
 * \author Mr.Nobody
 * \file OpAmp_Types.h
 * \ingroup OpAmp
 * \brief OpAmp module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through Port file. The lists (modes, gains,
 * inputs, speed modes, pins) contain exactly the items the hardware of the
 * STM32H7 family offers (OPAMP1 and OPAMP2; no amplifier on STM32H7R / STM32H7S).
 *
 */

#ifndef OPAMP_OPAMP_TYPES_H
#define OPAMP_OPAMP_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Stm32.h"                          /* MCU device header (OPAMP1, ...) */
#include "OpAmp_Pins.h"                     /* Input and output pin lists     */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define OPAMP_NULL_PTR                       ( ( void* ) 0u )

/** Highest trimming code of one differential pair (5-bit code of the trimming fields) */
#define OPAMP_TRIM_CODE_MAX                  ( 31u )

/* ========================== EXPORTED MACROS =============================== */
/* ============================== TYPEDEFS ================================== */

/** \brief Type signaling major version of SW module */
typedef uint8_t opAmp_MajorVersion_t;


/** \brief Type signaling minor version of SW module */
typedef uint8_t opAmp_MinorVersion_t;


/** \brief Type signaling patch version of SW module */
typedef uint8_t opAmp_PatchVersion_t;


/** \brief Type signaling actual version of SW module */
typedef struct
{
    opAmp_MajorVersion_t Major; /**< Major version */
    opAmp_MinorVersion_t Minor; /**< Minor version */
    opAmp_PatchVersion_t Patch; /**< Patch version */
}   opAmp_ModuleVersion_t;


/** Enumeration used to signal request processing state */
typedef enum
{
    OPAMP_REQUEST_ERROR = 0u, /**< Processing request failed  */
    OPAMP_REQUEST_OK          /**< Processing request succeed */
}   opAmp_RequestState_t;


/** Function status enumeration */
typedef enum
{
    OPAMP_FUNCTION_INACTIVE = 0u, /**< Function status is inactive */
    OPAMP_FUNCTION_ACTIVE         /**< Function status is active   */
}   opAmp_FunctionState_t;


/** Flag status enumeration */
typedef enum
{
    OPAMP_FLAG_RESET = 0u, /**< Flag is reset */
    OPAMP_FLAG_SET         /**< Flag is set   */
}   opAmp_FlagState_t;


/** \brief List of the operational amplifiers available on the device */
typedef enum
{
#if defined(OPAMP1)
    OPAMP_PERIPH_1 = 0u, /**< Operational amplifier OPAMP1 */
#endif
#if defined(OPAMP2)
    OPAMP_PERIPH_2     , /**< Operational amplifier OPAMP2 */
#endif
    OPAMP_PERIPH_CNT     /**< Count of available operational amplifiers */
}   opAmp_PeriphId_t;


/** \brief List of the functions of the amplifier */
typedef enum
{
    OPAMP_MODE_STANDALONE        = 0u, /**< All three terminals on the pins, the gain is set by external parts       */
    OPAMP_MODE_FOLLOWER              , /**< Output connected to the inverting input inside the chip, the gain is 1   */
    OPAMP_MODE_PGA_NON_INVERTING     , /**< Internal feedback resistors give the non-inverting gain                  */
    OPAMP_MODE_PGA_INVERTING         , /**< Internal resistors with the signal on the inverting input, negative gain */
    OPAMP_MODE_CNT                     /**< Count of the functions                                                   */
}   opAmp_Mode_t;


/**
 * \brief List of the gains of the programmable gain amplifier (PGA)
 *
 * The items 2 to 16 belong to the mode \ref OPAMP_MODE_PGA_NON_INVERTING, the negative items to the mode
 * \ref OPAMP_MODE_PGA_INVERTING. The other modes use \ref OPAMP_GAIN_UNUSED.
 */
typedef enum
{
    OPAMP_GAIN_2        = 0u, /**< Non-inverting gain 2    */
    OPAMP_GAIN_4            , /**< Non-inverting gain 4    */
    OPAMP_GAIN_8            , /**< Non-inverting gain 8    */
    OPAMP_GAIN_16           , /**< Non-inverting gain 16   */
    OPAMP_GAIN_MINUS_1      , /**< Inverting gain -1       */
    OPAMP_GAIN_MINUS_3      , /**< Inverting gain -3       */
    OPAMP_GAIN_MINUS_7      , /**< Inverting gain -7       */
    OPAMP_GAIN_MINUS_15     , /**< Inverting gain -15      */
    OPAMP_GAIN_UNUSED       , /**< No gain (no PGA mode)   */
    OPAMP_GAIN_CNT            /**< Count of the gain items */
}   opAmp_Gain_t;


/** \brief List of the speed modes of the amplifier */
typedef enum
{
    OPAMP_SPEED_NORMAL = 0u, /**< Normal mode, the highest performance of the input stage      */
    OPAMP_SPEED_HIGH       , /**< High-speed mode, a better slew rate for a higher consumption */
    OPAMP_SPEED_CNT          /**< Count of the speed modes                                     */
}   opAmp_SpeedMode_t;


/** \brief List of the sources of the offset trimming */
typedef enum
{
    OPAMP_TRIM_FACTORY = 0u, /**< Trimming values of the factory (the default)                         */
    OPAMP_TRIM_USER        , /**< Trimming values found by the calibration or given by the application */
    OPAMP_TRIM_CNT           /**< Count of the trimming sources                                        */
}   opAmp_TrimmingSource_t;


/** \brief List of the states of the amplifier */
typedef enum
{
    OPAMP_STATE_DISABLED    = 0u, /**< Disabled, the output is in the high impedance state           */
    OPAMP_STATE_STARTING        , /**< Enabled, the start-up time has not elapsed yet                */
    OPAMP_STATE_READY           , /**< Enabled, the output is valid                                  */
    OPAMP_STATE_CALIBRATING     , /**< Calibration of the input offset runs, the output is undefined */
    OPAMP_STATE_CNT               /**< Count of the states                                           */
}   opAmp_State_t;


/** \brief List of the results of the last calibration of the input offset */
typedef enum
{
    OPAMP_CALIBRATION_NONE    = 0u, /**< No calibration was started since the initialization */
    OPAMP_CALIBRATION_RUNNING     , /**< The calibration runs                                */
    OPAMP_CALIBRATION_DONE        , /**< The calibration found the trimming values           */
    OPAMP_CALIBRATION_FAILED      , /**< The calibration found no trimming values            */
    OPAMP_CALIBRATION_CNT           /**< Count of the calibration results                    */
}   opAmp_CalibrationResult_t;


/**
 * \brief Type used to signal a time expressed in microseconds
 *
 * Use this datatype where the following characteristics are sufficient:
 *  - Range of values : 0 us to 4294.967295 s
 *  - Step size        : 1 us
 */
typedef uint32_t opAmp_Time_us_t;


/**
 * \brief Type used to signal the trimming code of one differential pair
 *
 * Use this datatype where the following characteristics are sufficient:
 *  - Range of values : 0 to \ref OPAMP_TRIM_CODE_MAX
 */
typedef uint8_t opAmp_TrimCode_t;


/** \brief Trimming values of the two differential pairs of the input stage (for the speed mode of the amplifier) */
typedef struct
{
    opAmp_TrimCode_t Nmos; /**< Trimming code of the NMOS differential pair */
    opAmp_TrimCode_t Pmos; /**< Trimming code of the PMOS differential pair */
}   opAmp_Trimming_t;


/** \brief Configuration of one operational amplifier, used by \ref OpAmp_Init */
typedef struct
{
    opAmp_PeriphId_t       PeriphId;       /**< Amplifier to configure                                            */
    opAmp_Mode_t           Mode;           /**< Function of the amplifier                                         */
    opAmp_Gain_t           Gain;           /**< Gain of the PGA, \ref OPAMP_GAIN_UNUSED in the other modes        */
    opAmp_InputPlus_t      InputPlus;      /**< Source of the non-inverting input                                 */
    opAmp_InputMinus_t     InputMinus;     /**< Source of the inverting input                                     */
    opAmp_SpeedMode_t      SpeedMode;      /**< Speed mode                                                        */
    opAmp_FunctionState_t  AdcConnection;  /**< Output connected to the ADC, \ref OPAMP_FUNCTION_ACTIVE only     */
    opAmp_TrimmingSource_t TrimmingSource; /**< Source of the offset trimming                                     */
    opAmp_Trimming_t       Trimming;       /**< Trimming values written for \ref OPAMP_TRIM_USER                  */
    opAmp_OutputPin_t      OutputPin;      /**< Output pin put in the analog mode, may be unused                  */
    opAmp_FunctionState_t  Lock;           /**< Lock request, \ref OPAMP_FUNCTION_INACTIVE only (no hardware lock) */
    opAmp_Time_us_t        StartUpTime_us; /**< Start-up time of the amplifier after the enable, in microseconds  */
}   opAmp_Config_t;

/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

#endif /* OPAMP_OPAMP_TYPES_H */
