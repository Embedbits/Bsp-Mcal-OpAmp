/**
 * \author Mr.Nobody
 * \file OpAmp.c
 * \ingroup OpAmp
 * \brief OpAmp module common functionality
 *
 * # Introduction #
 * The operational amplifiers OPAMP1 and OPAMP2 of the STM32H7 lines work as a standalone amplifier, a follower or
 * a programmable gain amplifier (PGA) with the non-inverting gain 2, 4, 8, 16 and the inverting gain -1, -3, -7,
 * -15. STM32H7R / STM32H7S have no amplifier (no CMSIS definition OPAMP1): every public function checks the
 * definition and returns \ref OPAMP_REQUEST_ERROR there. Every item of the pin lists belongs to one amplifier
 * (OpAmp_Pins.h), an item of the other amplifier is rejected.
 *
 * # Shared clock and reset #
 * The two amplifiers share one clock enable bit and one reset bit of the RCC. \ref OpAmp_Init resets the
 * peripheral through the Rcc module only while no other amplifier is in use, otherwise it writes the reset value
 * of the control register of the amplifier; \ref OpAmp_Deinit resets the peripheral and disables its clock only
 * when the last amplifier in use is deinitialized, otherwise it writes the reset value of the control register.
 * The trimming registers keep their values in that case (the factory trimming is used, USERTRIM = 0).
 *
 * # Configuration #
 * The mode, the gain, the inputs and the speed mode are written to OPAMPx_CSR by \ref OpAmp_Init and left
 * disabled; they can be changed only while the amplifier is disabled (the reference manual asks to change the
 * configuration before OPAEN is set, OPAHSM only on a disabled amplifier). The pins of the selected inputs and
 * of the output are put in the analog mode through the Gpio module. The output pin is connected to the pad as
 * long as the amplifier is enabled, even when only the internal ADC channel is used.
 *
 * # Waiting with the cycle counter #
 * The amplifier has no ready flag and the calibration needs the time to verify every trimming code (tTRIM, at
 * least 50 us). The waits are measured with the cycle counter of the Dwt module: the module stores the counter
 * value at the start of a wait and \ref OpAmp_Task compares the elapsed time (\ref Dwt_Get_ElapsedTime_us) with
 * the required time, so the length of the wait does not depend on how often the task is called, it is never
 * shorter than the required time. \ref OpAmp_Init returns the error value when the cycle counter does not run
 * (\ref Dwt_Get_State). \ref OpAmp_Set_PeriphActive returns at once, the state is \ref OPAMP_STATE_STARTING until
 * the start-up time has elapsed. \ref OpAmp_Set_Calibration starts the calibration, which is driven by
 * \ref OpAmp_Task step by step (state \ref OPAMP_STATE_CALIBRATING, result by \ref OpAmp_Get_CalibrationResult).
 * When the cycle counter is stopped after the initialization, a running wait does not end.
 *
 * # Calibration #
 * The calibration follows the procedure of the reference manual (RM0433 29.3.5, RM0399, RM0455, RM0468) for the
 * differential pair NMOS (CALSEL = 11) and then PMOS (CALSEL = 01) of the speed mode of the amplifier: the
 * lowest trimming code, at which the comparator output CALOUT is reset, is found by the binary search over the
 * codes 0 to 31 (at most six codes per pair). When no code resets the flag, the calibration fails and the
 * trimming registers and the trimming source are restored. A successful calibration selects the trimming source
 * \ref OPAMP_TRIM_USER.
 *
 * # Differences against the generic specification #
 * - The output of the amplifier is permanently routed to the ADC (the Adc module selects the channel), so the ADC
 *   connection has no register: only \ref OPAMP_FUNCTION_ACTIVE is accepted.
 * - The amplifier has no lock register: \ref OpAmp_Set_Lock and \ref OpAmp_Get_LockState return
 *   \ref OPAMP_REQUEST_ERROR, a configuration with the lock request is rejected.
 * - The gain codes with the filtering node (INM1, PGA_GAIN = 01xx and 11xx) are not part of this version.
 * - The comparator output CALOUT needs up to 1 ms after a change of the trimming value (tOFFTRIMmax, RM0433
 *   29.3.5): every code of the calibration is verified after \ref OPAMP_CALIBRATION_SETTLE_US.
 *
 * # Device errata of the STM32H7 lines (bug AB#2323) #
 * ES0392 Rev 15 2.12.1 "OPAMP high-speed mode must not be used" (STM32H742 / H743 / H750 / H753, revision Y only):
 * signal limitations may be observed when OPAHSM is set, no workaround. The module does not read the silicon
 * revision, the application keeps \ref OPAMP_SPEED_NORMAL on a device of revision Y. ES0445 Rev 6, ES0478 Rev 12
 * and ES0491 Rev 9 list no OPAMP erratum.
 */
/* ============================== INCLUDES ================================== */
#include "OpAmp.h"                          /* Self include                   */
#include "OpAmp_Port.h"                     /* Own port file include          */
#include "OpAmp_Types.h"                    /* Module types definitions       */
#include "OpAmp_Reg.h"                      /* Register access                */
#include "Rcc_Port.h"                       /* RCC handler functionality      */
#include "Dwt_Port.h"                       /* Cycle counter (time base)      */
#include "Gpio_Port.h"                      /* GPIO handler functionality     */
#include "Stm32.h"                          /* OPAMP registers definition     */
/* ============================== TYPEDEFS ================================== */

#if defined(OPAMP1)

/** \brief Kind of the item of the inverting input list */
typedef enum
{
    OPAMP_MINUS_KIND_INM0 = 0u, /**< Pin INM0                                    */
    OPAMP_MINUS_KIND_INM1     , /**< Pin INM1                                    */
    OPAMP_MINUS_KIND_FEEDBACK , /**< Internal feedback, no pin                   */
    OPAMP_MINUS_KIND_CNT        /**< Count of the kinds                          */
}   opAmp_MinusKind_t;

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Divisor of the sum of the bounds of the binary search (the middle of the range) */
#define OPAMP_CAL_SEARCH_DIVISOR            ( 2u )

/** Longest start-up time accepted in a configuration, in microseconds */
#define OPAMP_TIME_MAX_US                   ( 1000000u )

/** Mask of the writable fields of OPAMPx_CSR (all fields except the read-only CALOUT and the reserved bits) */
#define OPAMP_CSR_RESET_MASK                ( OPAMP_CSR_OPAMPxEN  | \
                                              OPAMP_CSR_FORCEVP   | \
                                              OPAMP_CSR_VPSEL     | \
                                              OPAMP_CSR_VMSEL     | \
                                              OPAMP_CSR_OPAHSM    | \
                                              OPAMP_CSR_CALON     | \
                                              OPAMP_CSR_CALSEL    | \
                                              OPAMP_CSR_PGGAIN    | \
                                              OPAMP_CSR_USERTRIM  )

/** Reset value of OPAMPx_CSR (RM0433, RM0399, RM0455, RM0468: 0x0000 0000) */
#define OPAMP_CSR_RESET_VALUE               ( 0x00000000u )

/** Mask of the fields of OPAMPx_CSR which the configuration of the module writes (the amplifier stays disabled) */
#define OPAMP_CSR_CONFIG_MASK               ( OPAMP_CSR_VPSEL      | \
                                              OPAMP_CSR_VMSEL      | \
                                              OPAMP_CSR_PGGAIN     | \
                                              OPAMP_CSR_OPAHSM     | \
                                              OPAMP_CSR_USERTRIM   | \
                                              OPAMP_CSR_OPAMPxEN     )

/** Mask of the fields of OPAMP1_CSR which select the mode of the amplifier */
#define OPAMP_CSR_MODE_MASK                 ( OPAMP_CSR_VMSEL | OPAMP_CSR_PGGAIN )

/* ======================== FORWARD DECLARATIONS ============================ */

static opAmp_RequestState_t OpAmp_Check_Initialized  ( opAmp_PeriphId_t periphId );
static opAmp_RequestState_t OpAmp_Check_Disabled     ( opAmp_PeriphId_t periphId );
static opAmp_RequestState_t OpAmp_Check_NotCalibrating( opAmp_PeriphId_t periphId );
static opAmp_RequestState_t OpAmp_Check_Config       ( const opAmp_Config_t * const opAmpConfig );
static opAmp_RequestState_t OpAmp_Check_Combination  ( opAmp_Mode_t       mode,
                                                       opAmp_Gain_t       gain,
                                                       opAmp_InputMinus_t inputMinus );
static opAmp_RequestState_t OpAmp_Get_MinusKind      ( opAmp_InputMinus_t       inputMinus,
                                                       opAmp_MinusKind_t * const minusKind );
static opAmp_RequestState_t OpAmp_Set_Clock          ( opAmp_PeriphId_t periphId );
static opAmp_FunctionState_t OpAmp_Get_OtherUsed     ( opAmp_PeriphId_t periphId );
static opAmp_RequestState_t OpAmp_Set_Peripheral     ( const opAmp_Config_t * const opAmpConfig );
static opAmp_RequestState_t OpAmp_Init_Pin           ( const opAmp_PinInfo_t * const pinInfo );
static opAmp_RequestState_t OpAmp_Init_Pins          ( const opAmp_Config_t * const opAmpConfig );
static opAmp_RequestState_t OpAmp_Find_InputPlus     ( opAmp_PeriphId_t          periphId,
                                                       uint32_t                  vpSel,
                                                       opAmp_InputPlus_t * const inputPlus );
static opAmp_RequestState_t OpAmp_Find_InputMinus    ( opAmp_PeriphId_t           periphId,
                                                       uint32_t                   vmSel,
                                                       opAmp_InputMinus_t * const inputMinus );
static opAmp_SpeedMode_t    OpAmp_Read_SpeedMode     ( opAmp_PeriphId_t periphId );
static opAmp_RequestState_t OpAmp_Read_Mode          ( opAmp_PeriphId_t periphId, opAmp_Mode_t * const mode );
static opAmp_RequestState_t OpAmp_Check_TimeBase     ( void );
static void                 OpAmp_Start_Wait         ( opAmp_PeriphId_t periphId, opAmp_Time_us_t waitTimeUs );
static opAmp_FlagState_t    OpAmp_Get_WaitOver       ( opAmp_PeriphId_t periphId );
static opAmp_RequestState_t OpAmp_Write_CalCode      ( opAmp_PeriphId_t periphId );
static opAmp_RequestState_t OpAmp_Start_CalPair      ( opAmp_PeriphId_t periphId, opAmp_Pair_t pair );
static opAmp_RequestState_t OpAmp_Finish_Calibration ( opAmp_PeriphId_t periphId );
static void                 OpAmp_Restore_Calibration( opAmp_PeriphId_t periphId );
static void                 OpAmp_Task_Starting      ( opAmp_PeriphId_t periphId );
static void                 OpAmp_Task_Calibrating   ( opAmp_PeriphId_t periphId );

/* =========================== LOCAL VARIABLES ============================== */

/**
 * \brief Run-time data of every amplifier, indexed by opAmp_PeriphId_t
 *
 * The array is initialised with zero: the zero item of every enumeration is its reset state.
 */
static opAmp_RuntimeData_t opAmp_Data[ OPAMP_PERIPH_CNT ];

/* The zero initialised run-time data must hold the reset items */
_Static_assert( 0u == OPAMP_FUNCTION_INACTIVE, "OpAmp: OPAMP_FUNCTION_INACTIVE is not zero." );
_Static_assert( 0u == OPAMP_STATE_DISABLED,    "OpAmp: OPAMP_STATE_DISABLED is not zero." );
_Static_assert( 0u == OPAMP_CALIBRATION_NONE,  "OpAmp: OPAMP_CALIBRATION_NONE is not zero." );
_Static_assert( 0u == OPAMP_CAL_STEP_IDLE,     "OpAmp: OPAMP_CAL_STEP_IDLE is not zero." );
_Static_assert( 0u == OPAMP_SPEED_NORMAL,      "OpAmp: OPAMP_SPEED_NORMAL is not zero." );
_Static_assert( 0u == OPAMP_TRIM_FACTORY,      "OpAmp: OPAMP_TRIM_FACTORY is not zero." );


/** \brief Register field value of every gain, indexed by opAmp_Gain_t (OPAMP_GAIN_UNUSED writes the code 0) */
static const uint32_t opAmp_GainCodeLut[ OPAMP_GAIN_CNT ] =
{
    OPAMP_REG_GAIN_NON_INV_2 , /**< OPAMP_GAIN_2        */
    OPAMP_REG_GAIN_NON_INV_4 , /**< OPAMP_GAIN_4        */
    OPAMP_REG_GAIN_NON_INV_8 , /**< OPAMP_GAIN_8        */
    OPAMP_REG_GAIN_NON_INV_16, /**< OPAMP_GAIN_16       */
    OPAMP_REG_GAIN_INV_1     , /**< OPAMP_GAIN_MINUS_1  */
    OPAMP_REG_GAIN_INV_3     , /**< OPAMP_GAIN_MINUS_3  */
    OPAMP_REG_GAIN_INV_7     , /**< OPAMP_GAIN_MINUS_7  */
    OPAMP_REG_GAIN_INV_15    , /**< OPAMP_GAIN_MINUS_15 */
    OPAMP_REG_GAIN_NON_INV_2 , /**< OPAMP_GAIN_UNUSED   */
};

_Static_assert( ( sizeof( opAmp_GainCodeLut ) / sizeof( uint32_t ) ) == OPAMP_GAIN_CNT,
                "OpAmp: opAmp_GainCodeLut has incorrect size." );


/** \brief PGA mode of every gain, indexed by opAmp_Gain_t (OPAMP_MODE_CNT for the item without a PGA mode) */
static const opAmp_Mode_t opAmp_GainModeLut[ OPAMP_GAIN_CNT ] =
{
    OPAMP_MODE_PGA_NON_INVERTING, /**< OPAMP_GAIN_2        */
    OPAMP_MODE_PGA_NON_INVERTING, /**< OPAMP_GAIN_4        */
    OPAMP_MODE_PGA_NON_INVERTING, /**< OPAMP_GAIN_8        */
    OPAMP_MODE_PGA_NON_INVERTING, /**< OPAMP_GAIN_16       */
    OPAMP_MODE_PGA_INVERTING    , /**< OPAMP_GAIN_MINUS_1  */
    OPAMP_MODE_PGA_INVERTING    , /**< OPAMP_GAIN_MINUS_3  */
    OPAMP_MODE_PGA_INVERTING    , /**< OPAMP_GAIN_MINUS_7  */
    OPAMP_MODE_PGA_INVERTING    , /**< OPAMP_GAIN_MINUS_15 */
    OPAMP_MODE_CNT              , /**< OPAMP_GAIN_UNUSED   */
};

_Static_assert( ( sizeof( opAmp_GainModeLut ) / sizeof( opAmp_Mode_t ) ) == OPAMP_GAIN_CNT,
                "OpAmp: opAmp_GainModeLut has incorrect size." );


/** \brief Lowest gain of every mode, indexed by opAmp_Mode_t (OPAMP_GAIN_UNUSED for the modes without a PGA) */
static const opAmp_Gain_t opAmp_ModeGainLut[ OPAMP_MODE_CNT ] =
{
    OPAMP_GAIN_UNUSED   , /**< OPAMP_MODE_STANDALONE        */
    OPAMP_GAIN_UNUSED   , /**< OPAMP_MODE_FOLLOWER          */
    OPAMP_GAIN_2        , /**< OPAMP_MODE_PGA_NON_INVERTING */
    OPAMP_GAIN_MINUS_1  , /**< OPAMP_MODE_PGA_INVERTING     */
};

_Static_assert( ( sizeof( opAmp_ModeGainLut ) / sizeof( opAmp_Gain_t ) ) == OPAMP_MODE_CNT,
                "OpAmp: opAmp_ModeGainLut has incorrect size." );


/** \brief Field VM_SEL of every mode, indexed by opAmp_Mode_t (OPAMP_REG_SEL_NONE where a pin selects it) */
static const uint32_t opAmp_ModeVmSelLut[ OPAMP_MODE_CNT ] =
{
    OPAMP_REG_SEL_NONE        , /**< OPAMP_MODE_STANDALONE        */
    OPAMP_REG_VMSEL_FOLLOWER  , /**< OPAMP_MODE_FOLLOWER          */
    OPAMP_REG_VMSEL_PGA       , /**< OPAMP_MODE_PGA_NON_INVERTING */
    OPAMP_REG_VMSEL_PGA       , /**< OPAMP_MODE_PGA_INVERTING     */
};

_Static_assert( ( sizeof( opAmp_ModeVmSelLut ) / sizeof( uint32_t ) ) == OPAMP_MODE_CNT,
                "OpAmp: opAmp_ModeVmSelLut has incorrect size." );


/** \brief Bit OPAHSM of every speed mode, indexed by opAmp_SpeedMode_t */
static const uint32_t opAmp_SpeedBitLut[ OPAMP_SPEED_CNT ] =
{
    0u               , /**< OPAMP_SPEED_NORMAL */
    OPAMP_CSR_OPAHSM , /**< OPAMP_SPEED_HIGH   */
};

_Static_assert( ( sizeof( opAmp_SpeedBitLut ) / sizeof( uint32_t ) ) == OPAMP_SPEED_CNT,
                "OpAmp: opAmp_SpeedBitLut has incorrect size." );


/** \brief Bit USERTRIM of every trimming source, indexed by opAmp_TrimmingSource_t */
static const uint32_t opAmp_TrimBitLut[ OPAMP_TRIM_CNT ] =
{
    0u                  , /**< OPAMP_TRIM_FACTORY */
    OPAMP_CSR_USERTRIM  , /**< OPAMP_TRIM_USER    */
};

_Static_assert( ( sizeof( opAmp_TrimBitLut ) / sizeof( uint32_t ) ) == OPAMP_TRIM_CNT,
                "OpAmp: opAmp_TrimBitLut has incorrect size." );

#endif /* OPAMP1 */

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Returns module SW version
 *
 * \return Module SW version
 */
opAmp_ModuleVersion_t OpAmp_Get_ModuleVersion( void )
{
    opAmp_ModuleVersion_t retVersion;

    retVersion.Major = OPAMP_MODULE_VERSION_MAJOR;
    retVersion.Minor = OPAMP_MODULE_VERSION_MINOR;
    retVersion.Patch = OPAMP_MODULE_VERSION_PATCH;

    return ( retVersion );
}


/**
 * \brief Initializes an operational amplifier and leaves it disabled.
 *
 * Sequence: validation of the configuration (nothing is written on an error), activation of the peripheral
 * clock and reset of the peripheral (reset state: standalone amplifier, factory trimming), the analog mode of
 * the pins of the inputs and of the output, the trimming codes (only for \ref OPAMP_TRIM_USER) and the fields of
 * OPAMP1_CSR with the read-back verification of the result.
 *
 * \pre   The configuration shall be valid: items of the lists, the combination of the mode with the gain and
 *        the inverting input (standalone: a pin; follower and non-inverting PGA: the internal feedback; inverting
 *        PGA: the pin INM0), \ref OPAMP_FUNCTION_ACTIVE as the ADC connection, no lock request, the start-up
 *        time of 1 s at most and the cycle counter of the Dwt module running; otherwise
 *        \ref OPAMP_REQUEST_ERROR is returned and nothing is changed. A failure of a later step
 *        deinitializes the amplifier (\ref OpAmp_Deinit) and returns \ref OPAMP_REQUEST_ERROR.
 *
 * \param opAmpConfig [in]: Pointer to the configuration, see \ref opAmp_Config_t. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Init( const opAmp_Config_t * const opAmpConfig )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    if( OPAMP_NULL_PTR != opAmpConfig )
    {
        retState = OpAmp_Check_Config( opAmpConfig );

        if( OPAMP_REQUEST_OK == retState )
        {
            retState = OpAmp_Check_TimeBase();
        }
        else
        {
            /* Invalid configuration */
        }

        if( OPAMP_REQUEST_OK == retState )
        {
            retState = OpAmp_Set_Peripheral( opAmpConfig );

            if( OPAMP_REQUEST_OK == retState )
            {
                opAmp_RuntimeData_t * const data = &opAmp_Data[ opAmpConfig->PeriphId ];

                data->Used           = OPAMP_FUNCTION_ACTIVE;
                data->State          = OPAMP_STATE_DISABLED;
                data->StartUpTimeUs  = opAmpConfig->StartUpTimeUs;
                data->WaitStartCycle = 0u;
                data->WaitTimeUs     = 0u;
                data->CalResult      = OPAMP_CALIBRATION_NONE;
                data->CalStep        = OPAMP_CAL_STEP_IDLE;
            }
            else
            {
                /* Configuration or verification failed - the amplifier is returned to the reset state */
                (void)OpAmp_Deinit( opAmpConfig->PeriphId );
            }
        }
        else
        {
            /* Invalid configuration, nothing is written */
        }
    }
    else
    {
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)opAmpConfig;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Deinitializes an operational amplifier.
 *
 * Resets the peripheral (disabled, reset state of every field) and disables its clock. The function can be
 * called in any state of the amplifier, a running calibration is abandoned.
 *
 * \note  The amplifiers share the clock and the reset of the RCC: while another amplifier is in use, only the
 *        control register of this amplifier is written with its reset value (disabled), the clock stays on.
 *
 * \note  The pins are not changed, they keep the analog mode.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Deinit( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    if( OPAMP_PERIPH_CNT > periphId )
    {
        const opAmp_FunctionState_t otherUsed = OpAmp_Get_OtherUsed( periphId );
        rcc_RequestState_t          rstActState   = RCC_REQUEST_OK;
        rcc_RequestState_t          rstInactState = RCC_REQUEST_OK;
        rcc_RequestState_t          clkState      = RCC_REQUEST_OK;
        opAmp_RequestState_t        csrState      = OPAMP_REQUEST_OK;

        if( OPAMP_FUNCTION_ACTIVE == otherUsed )
        {
            /* The other amplifier runs on the shared clock and reset: only this amplifier is reset */
            csrState = OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, OPAMP_CSR_RESET_MASK, OPAMP_CSR_RESET_VALUE );
        }
        else
        {
            rstActState   = Rcc_Set_ResetActive( RCC_PERIPH_OPAMP );
            rstInactState = Rcc_Set_ResetInactive( RCC_PERIPH_OPAMP );
            clkState      = Rcc_Set_PeriphInactive( RCC_PERIPH_OPAMP );
        }

        opAmp_Data[ periphId ].Used           = OPAMP_FUNCTION_INACTIVE;
        opAmp_Data[ periphId ].State          = OPAMP_STATE_DISABLED;
        opAmp_Data[ periphId ].StartUpTimeUs  = 0u;
        opAmp_Data[ periphId ].WaitStartCycle = 0u;
        opAmp_Data[ periphId ].WaitTimeUs     = 0u;
        opAmp_Data[ periphId ].CalResult      = OPAMP_CALIBRATION_NONE;
        opAmp_Data[ periphId ].CalStep        = OPAMP_CAL_STEP_IDLE;

        if( ( RCC_REQUEST_OK   == rstActState   ) &&
            ( RCC_REQUEST_OK   == rstInactState ) &&
            ( RCC_REQUEST_OK   == clkState      ) &&
            ( OPAMP_REQUEST_OK == csrState      )    )
        {
            retState = OPAMP_REQUEST_OK;
        }
        else
        {
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Main task of module OpAmp
 *
 * Compares the time elapsed since the start of the wait with the required time (see the chapter "Waiting with
 * the cycle counter"): ends the state \ref OPAMP_STATE_STARTING and advances the calibration by one step. The
 * period of the calls does not influence the length of the waits, only the delay of the reaction after them.
 */
void OpAmp_Task( void )
{
#if defined(OPAMP1)
    for( uint32_t idx = 0u; OPAMP_PERIPH_CNT > idx; idx++ )
    {
        const opAmp_PeriphId_t periphId = (opAmp_PeriphId_t)idx;

        if( OPAMP_FUNCTION_ACTIVE == opAmp_Data[ idx ].Used )
        {
            if( OPAMP_STATE_STARTING == opAmp_Data[ idx ].State )
            {
                OpAmp_Task_Starting( periphId );
            }
            else if( OPAMP_STATE_CALIBRATING == opAmp_Data[ idx ].State )
            {
                OpAmp_Task_Calibrating( periphId );
            }
            else
            {
                /* No wait is running */
            }
        }
        else
        {
            /* Amplifier is not initialized */
        }
    }
#endif /* OPAMP1 */

    return;
}


/**
 * \brief Fills the configuration structure with the default values.
 *
 * Default configuration: OPAMP1 as the standalone amplifier on the pins of the reset state (non-inverting input
 * INP0, inverting input INM0, output pin), normal speed mode, factory trimming, the ADC connection, no lock,
 * start-up time of 4 us.
 *
 * \param opAmpConfig [out]: Pointer to store the default configuration. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Get_DefaultConfig( opAmp_Config_t * const opAmpConfig )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    if( OPAMP_NULL_PTR != opAmpConfig )
    {
        opAmpConfig->PeriphId       = OPAMP_PERIPH_1;
        opAmpConfig->Mode           = OPAMP_MODE_STANDALONE;
        opAmpConfig->Gain           = OPAMP_GAIN_UNUSED;
        opAmpConfig->InputPlus      = OPAMP_INPUT_PLUS_DEFAULT;
        opAmpConfig->InputMinus     = OPAMP_INPUT_MINUS_DEFAULT;
        opAmpConfig->SpeedMode      = OPAMP_SPEED_NORMAL;
        opAmpConfig->AdcConnection  = OPAMP_FUNCTION_ACTIVE;
        opAmpConfig->TrimmingSource = OPAMP_TRIM_FACTORY;
        opAmpConfig->Trimming.Nmos  = 0u;
        opAmpConfig->Trimming.Pmos  = 0u;
        opAmpConfig->OutputPin      = OPAMP_OUTPUT_PIN_DEFAULT;
        opAmpConfig->Lock           = OPAMP_FUNCTION_INACTIVE;
        opAmpConfig->StartUpTimeUs  = OPAMP_STARTUP_TIME_DEFAULT_US;
        retState                    = OPAMP_REQUEST_OK;
    }
    else
    {
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)opAmpConfig;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Enables an operational amplifier.
 *
 * The amplifier is enabled (OPAEN) and the state is \ref OPAMP_STATE_STARTING until the start-up time has
 * elapsed, which \ref OpAmp_Task checks; the output is valid in \ref OPAMP_STATE_READY only. The call of an
 * enabled amplifier changes nothing.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized,
 *         the enable bit did not read back as written).
 */
opAmp_RequestState_t OpAmp_Set_PeriphActive( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        const opAmp_FunctionState_t enabled = OpAmp_Reg_Get_Enable( periphId );

        if( OPAMP_FUNCTION_INACTIVE == enabled )
        {
            retState = OpAmp_Reg_Set_Enable( periphId, OPAMP_FUNCTION_ACTIVE );

            if( OPAMP_REQUEST_OK == retState )
            {
                opAmp_Data[ periphId ].State = OPAMP_STATE_STARTING;
                OpAmp_Start_Wait( periphId, opAmp_Data[ periphId ].StartUpTimeUs );
            }
            else
            {
                /* The enable bit did not read back as written */
                retState = OPAMP_REQUEST_ERROR;
            }
        }
        else
        {
            /* The amplifier is enabled already, nothing changes */
            retState = OPAMP_REQUEST_OK;
        }
    }
    else
    {
        /* Amplifier is not initialized */
    }
#else
    (void)periphId;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Disables an operational amplifier.
 *
 * The output of a disabled amplifier is in the high impedance state, the configuration and the trimming are
 * kept. A running calibration is abandoned, the trimming registers and the trimming source are restored and the
 * result is \ref OPAMP_CALIBRATION_FAILED.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized,
 *         the enable bit did not read back as cleared).
 */
opAmp_RequestState_t OpAmp_Set_PeriphInactive( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        if( OPAMP_STATE_CALIBRATING == opAmp_Data[ periphId ].State )
        {
            OpAmp_Restore_Calibration( periphId );
        }
        else
        {
            /* No calibration runs */
        }

        retState = OpAmp_Reg_Set_Enable( periphId, OPAMP_FUNCTION_INACTIVE );

        if( OPAMP_REQUEST_OK == retState )
        {
            opAmp_Data[ periphId ].State       = OPAMP_STATE_DISABLED;
            opAmp_Data[ periphId ].WaitTimeUs  = 0u;
        }
        else
        {
            /* The enable bit did not read back as cleared */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Amplifier is not initialized */
    }
#else
    (void)periphId;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the state of an operational amplifier.
 *
 * The state is \ref OPAMP_STATE_DISABLED when the enable bit is reset, otherwise the state of the start-up
 * and calibration waits kept by the module (an amplifier enabled outside of the module is reported ready).
 *
 * \param periphId   [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param opAmpState [out] : State of the amplifier, see \ref opAmp_State_t. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized).
 */
opAmp_RequestState_t OpAmp_Get_PeriphState( opAmp_PeriphId_t periphId, opAmp_State_t * const opAmpState )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState   ) &&
        ( OPAMP_NULL_PTR   != opAmpState )    )
    {
        const opAmp_FunctionState_t enabled = OpAmp_Reg_Get_Enable( periphId );

        if( OPAMP_FUNCTION_INACTIVE == enabled )
        {
            *opAmpState = OPAMP_STATE_DISABLED;
        }
        else if( OPAMP_STATE_DISABLED == opAmp_Data[ periphId ].State )
        {
            *opAmpState = OPAMP_STATE_READY;
        }
        else
        {
            *opAmpState = opAmp_Data[ periphId ].State;
        }
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)opAmpState;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Sets the function of the amplifier.
 *
 * The inverting input and the gain, which belong to the mode, are set to their defaults: the standalone
 * amplifier and the inverting PGA use the pin INM0 (the pin is put in the analog mode), the follower and the
 * non-inverting PGA the internal feedback; the PGA modes start with the lowest gain of the mode (2 or -1), the
 * other modes use no gain. The call with the present mode changes nothing.
 *
 * \pre   The amplifier shall be disabled, otherwise \ref OPAMP_REQUEST_ERROR is returned and nothing changes.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param mode     [in]: Function of the amplifier, value from \ref opAmp_Mode_t
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_Mode( opAmp_PeriphId_t periphId, opAmp_Mode_t mode )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Disabled( periphId );

    if( ( OPAMP_REQUEST_OK == retState ) &&
        ( OPAMP_MODE_CNT   >  mode     )    )
    {
        opAmp_Mode_t currentMode = OPAMP_MODE_CNT;

        retState = OpAmp_Read_Mode( periphId, &currentMode );

        if( ( OPAMP_REQUEST_OK == retState ) &&
            ( currentMode      != mode     )    )
        {
            uint32_t vmSel = opAmp_ModeVmSelLut[ mode ];

            if( OPAMP_REG_SEL_NONE == vmSel )
            {
                /* Standalone amplifier: the inverting input is the pin INM0 */
                opAmp_InputMinus_t inputMinus = OPAMP_INPUT_MINUS_UNUSED;

                vmSel    = OPAMP_REG_VMSEL_INM0;
                retState = OpAmp_Find_InputMinus( periphId, vmSel, &inputMinus );

                if( OPAMP_REQUEST_OK == retState )
                {
                    retState = OpAmp_InitInputMinusGpio( inputMinus );
                }
                else
                {
                    /* The pin INM0 is not in the list */
                }
            }
            else if( OPAMP_MODE_PGA_INVERTING == mode )
            {
                /* Inverting PGA: the signal enters the pin INM0 */
                opAmp_InputMinus_t inputMinus = OPAMP_INPUT_MINUS_UNUSED;

                retState = OpAmp_Find_InputMinus( periphId, OPAMP_REG_VMSEL_INM0, &inputMinus );

                if( OPAMP_REQUEST_OK == retState )
                {
                    retState = OpAmp_InitInputMinusGpio( inputMinus );
                }
                else
                {
                    /* The pin INM0 is not in the list */
                }
            }
            else
            {
                /* The internal feedback needs no pin */
            }

            if( OPAMP_REQUEST_OK == retState )
            {
                const uint32_t gainCode = opAmp_GainCodeLut[ opAmp_ModeGainLut[ mode ] ];

                retState = OpAmp_Reg_Set_Verified( periphId,
                                                   OPAMP_REG_CSR,
                                                   OPAMP_CSR_MODE_MASK,
                                                   ( vmSel | gainCode ) );
            }
            else
            {
                /* Pin configuration failed, the registers are not written */
            }
        }
        else
        {
            /* The present mode is requested (retState stays OK) or the mode could not be read */
        }
    }
    else
    {
        /* Amplifier is not initialized or enabled, or the mode is not in the list */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)mode;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the function of the amplifier from the registers.
 *
 * \param periphId [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param mode     [out] : Function of the amplifier, see \ref opAmp_Mode_t. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized).
 */
opAmp_RequestState_t OpAmp_Get_Mode( opAmp_PeriphId_t periphId, opAmp_Mode_t * const mode )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState ) &&
        ( OPAMP_NULL_PTR   != mode     )    )
    {
        retState = OpAmp_Read_Mode( periphId, mode );
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)mode;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Sets the gain of the programmable gain amplifier.
 *
 * \pre   The amplifier shall be disabled and in the PGA mode of the gain (the gains 2 to 16 need
 *        \ref OPAMP_MODE_PGA_NON_INVERTING, the negative gains \ref OPAMP_MODE_PGA_INVERTING), otherwise
 *        \ref OPAMP_REQUEST_ERROR is returned and nothing changes.
 *
 * \note  The input signal of a PGA shall stay below the supply divided by the gain, the module cannot check it.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param gain     [in]: Gain, value from \ref opAmp_Gain_t other than \ref OPAMP_GAIN_UNUSED
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_Gain( opAmp_PeriphId_t periphId, opAmp_Gain_t gain )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Disabled( periphId );

    if( ( OPAMP_REQUEST_OK  == retState ) &&
        ( OPAMP_GAIN_UNUSED >  gain     )    )
    {
        opAmp_Mode_t currentMode = OPAMP_MODE_CNT;

        retState = OpAmp_Read_Mode( periphId, &currentMode );

        if( ( OPAMP_REQUEST_OK          == retState    ) &&
            ( opAmp_GainModeLut[ gain ] == currentMode )    )
        {
            retState = OpAmp_Reg_Set_Verified( periphId,
                                               OPAMP_REG_CSR,
                                               OPAMP_CSR_PGGAIN,
                                               opAmp_GainCodeLut[ gain ] );
        }
        else
        {
            /* The amplifier is not in the PGA mode of the gain */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Amplifier is not initialized or enabled, or the gain is not a PGA gain */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)gain;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the gain of the amplifier from the registers.
 *
 * \param periphId [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param gain     [out] : Gain, see \ref opAmp_Gain_t, \ref OPAMP_GAIN_UNUSED outside of the PGA modes.
 *                         Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized,
 *         the gain code of the register is not a gain of the module).
 */
opAmp_RequestState_t OpAmp_Get_Gain( opAmp_PeriphId_t periphId, opAmp_Gain_t * const gain )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState ) &&
        ( OPAMP_NULL_PTR   != gain     )    )
    {
        opAmp_Mode_t mode = OPAMP_MODE_CNT;

        retState = OpAmp_Read_Mode( periphId, &mode );

        if( OPAMP_REQUEST_OK == retState )
        {
            if( ( OPAMP_MODE_PGA_NON_INVERTING == mode ) ||
                ( OPAMP_MODE_PGA_INVERTING     == mode )    )
            {
                const uint32_t gainCode = OpAmp_Get_RegVal( periphId, OPAMP_REG_CSR, OPAMP_CSR_PGGAIN );

                retState = OPAMP_REQUEST_ERROR;

                for( uint32_t idx = 0u; OPAMP_GAIN_UNUSED > idx; idx++ )
                {
                    if( gainCode == opAmp_GainCodeLut[ idx ] )
                    {
                        *gain    = (opAmp_Gain_t)idx;
                        retState = OPAMP_REQUEST_OK;
                        break;
                    }
                    else
                    {
                        /* Other gain */
                    }
                }
            }
            else
            {
                *gain = OPAMP_GAIN_UNUSED;
            }
        }
        else
        {
            /* The mode could not be read */
        }
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)gain;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Selects the source of the non-inverting input and puts its pin in the analog mode.
 *
 * \pre   The amplifier shall be disabled, otherwise \ref OPAMP_REQUEST_ERROR is returned and nothing changes.
 *
 * \param periphId  [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param inputPlus [in]: Source of the non-inverting input, value from \ref opAmp_InputPlus_t other than
 *                        \ref OPAMP_INPUT_PLUS_UNUSED
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_InputPlus( opAmp_PeriphId_t periphId, opAmp_InputPlus_t inputPlus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    const opAmp_PinInfo_t *pinInfo = OPAMP_NULL_PTR;

    retState = OpAmp_Check_Disabled( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Reg_Get_InputPlusInfo( periphId, inputPlus, &pinInfo );
    }
    else
    {
        /* Amplifier is not initialized or enabled */
    }

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Init_Pin( pinInfo );
    }
    else
    {
        /* The item is not in the list */
    }

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, OPAMP_CSR_VPSEL, pinInfo->SelValue );
    }
    else
    {
        /* Previous step failed, the register is not written */
    }
#else
    (void)periphId;
    (void)inputPlus;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the source of the non-inverting input from the registers.
 *
 * \param periphId  [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param inputPlus [out] : Source of the non-inverting input, see \ref opAmp_InputPlus_t. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized,
 *         the selection of the register is not an item of the list).
 */
opAmp_RequestState_t OpAmp_Get_InputPlus( opAmp_PeriphId_t periphId, opAmp_InputPlus_t * const inputPlus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState  ) &&
        ( OPAMP_NULL_PTR   != inputPlus )    )
    {
        const uint32_t vpSel = OpAmp_Get_RegVal( periphId, OPAMP_REG_CSR, OPAMP_CSR_VPSEL );

        retState = OpAmp_Find_InputPlus( periphId, vpSel, inputPlus );
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)inputPlus;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Selects the source of the inverting input and puts its pin in the analog mode.
 *
 * The item has to fit the mode: a pin INM0 or INM1 for the standalone amplifier, the pin INM0 for the inverting
 * PGA and the internal feedback for the follower and the non-inverting PGA (the call then changes no register,
 * the selection follows from the mode).
 *
 * \pre   The amplifier shall be disabled, otherwise \ref OPAMP_REQUEST_ERROR is returned and nothing changes.
 *
 * \param periphId   [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param inputMinus [in]: Source of the inverting input, value from \ref opAmp_InputMinus_t other than
 *                         \ref OPAMP_INPUT_MINUS_UNUSED
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_InputMinus( opAmp_PeriphId_t periphId, opAmp_InputMinus_t inputMinus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    const opAmp_PinInfo_t *pinInfo = OPAMP_NULL_PTR;
    opAmp_Mode_t           mode    = OPAMP_MODE_CNT;

    retState = OpAmp_Check_Disabled( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Reg_Get_InputMinusInfo( periphId, inputMinus, &pinInfo );
    }
    else
    {
        /* Amplifier is not initialized or enabled */
    }

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Read_Mode( periphId, &mode );
    }
    else
    {
        /* The item is not in the list */
    }

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Check_Combination( mode, opAmp_ModeGainLut[ mode ], inputMinus );
    }
    else
    {
        /* Previous step failed */
    }

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Init_Pin( pinInfo );
    }
    else
    {
        /* The item does not fit the mode */
    }

    if( OPAMP_REQUEST_OK == retState )
    {
        if( OPAMP_MODE_STANDALONE == mode )
        {
            retState = OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, OPAMP_CSR_VMSEL, pinInfo->SelValue );
        }
        else
        {
            /* The selection of the other modes follows from the mode, no register is written */
        }
    }
    else
    {
        /* Previous step failed, the register is not written */
    }
#else
    (void)periphId;
    (void)inputMinus;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the source of the inverting input.
 *
 * \param periphId   [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param inputMinus [out] : Source of the inverting input, see \ref opAmp_InputMinus_t - the pin selected by VM_SEL
 *                           of the standalone amplifier, the pin INM0 of the inverting PGA, the internal feedback
 *                           of the other modes. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized,
 *         the selection of the register is not an item of the list).
 */
opAmp_RequestState_t OpAmp_Get_InputMinus( opAmp_PeriphId_t periphId, opAmp_InputMinus_t * const inputMinus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState   ) &&
        ( OPAMP_NULL_PTR   != inputMinus )    )
    {
        opAmp_Mode_t mode = OPAMP_MODE_CNT;

        retState = OpAmp_Read_Mode( periphId, &mode );

        if( OPAMP_REQUEST_OK == retState )
        {
            if( OPAMP_MODE_STANDALONE == mode )
            {
                const uint32_t vmSel = OpAmp_Get_RegVal( periphId, OPAMP_REG_CSR, OPAMP_CSR_VMSEL );

                retState = OpAmp_Find_InputMinus( periphId, vmSel, inputMinus );
            }
            else if( OPAMP_MODE_PGA_INVERTING == mode )
            {
                retState = OpAmp_Find_InputMinus( periphId, OPAMP_REG_VMSEL_INM0, inputMinus );
            }
            else
            {
                *inputMinus = OPAMP_INPUT_MINUS_FEEDBACK;
            }
        }
        else
        {
            /* The mode could not be read */
        }
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)inputMinus;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Sets the speed mode of the amplifier.
 *
 * The trimming codes of the normal and of the high-speed mode are separate (\ref OpAmp_Get_Trimming,
 * \ref OpAmp_Set_Trimming and \ref OpAmp_Set_Calibration work on the codes of the present speed mode).
 *
 * \note  Device errata bug AB#2323 (ES0392 Rev 15 2.12.1 "OPAMP high-speed mode must not be used", STM32H742 /
 *        H743 / H750 / H753 revision Y): signal limitations may be observed in the high-speed mode, no workaround;
 *        the module does not read the silicon revision, the application keeps \ref OPAMP_SPEED_NORMAL there.
 *
 * \pre   The amplifier shall be disabled (hardware rule of OPAHSM), otherwise \ref OPAMP_REQUEST_ERROR is
 *        returned and nothing changes.
 *
 * \param periphId  [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param speedMode [in]: Speed mode, value from \ref opAmp_SpeedMode_t
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_SpeedMode( opAmp_PeriphId_t periphId, opAmp_SpeedMode_t speedMode )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Disabled( periphId );

    if( ( OPAMP_REQUEST_OK == retState  ) &&
        ( OPAMP_SPEED_CNT  >  speedMode )    )
    {
        retState = OpAmp_Reg_Set_Verified( periphId,
                                           OPAMP_REG_CSR,
                                           OPAMP_CSR_OPAHSM,
                                           opAmp_SpeedBitLut[ speedMode ] );
    }
    else
    {
        /* Amplifier is not initialized or enabled, or the speed mode is not in the list */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)speedMode;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the speed mode of the amplifier from the register.
 *
 * \param periphId  [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param speedMode [out] : Speed mode, see \ref opAmp_SpeedMode_t. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized).
 */
opAmp_RequestState_t OpAmp_Get_SpeedMode( opAmp_PeriphId_t periphId, opAmp_SpeedMode_t * const speedMode )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState  ) &&
        ( OPAMP_NULL_PTR   != speedMode )    )
    {
        *speedMode = OpAmp_Read_SpeedMode( periphId );
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)speedMode;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Sets the connection of the output to the ADC.
 *
 * The output of the amplifier is permanently routed to the ADC (the Adc module selects the channel), the
 * connection has no register. The request \ref OPAMP_FUNCTION_ACTIVE describes the hardware and is accepted,
 * the request \ref OPAMP_FUNCTION_INACTIVE cannot be carried out and returns \ref OPAMP_REQUEST_ERROR.
 *
 * \param periphId      [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param adcConnection [in]: Requested connection, only \ref OPAMP_FUNCTION_ACTIVE is accepted
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_AdcConnection( opAmp_PeriphId_t periphId, opAmp_FunctionState_t adcConnection )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK      == retState      ) &&
        ( OPAMP_FUNCTION_ACTIVE == adcConnection )    )
    {
        retState = OPAMP_REQUEST_OK;
    }
    else
    {
        /* Amplifier is not initialized or the connection cannot be removed */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)adcConnection;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the connection of the output to the ADC.
 *
 * \param periphId      [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param adcConnection [out] : Connection of the output to the ADC, always \ref OPAMP_FUNCTION_ACTIVE.
 *                              Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized).
 */
opAmp_RequestState_t OpAmp_Get_AdcConnection( opAmp_PeriphId_t periphId, opAmp_FunctionState_t * const adcConnection )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState      ) &&
        ( OPAMP_NULL_PTR   != adcConnection )    )
    {
        *adcConnection = OPAMP_FUNCTION_ACTIVE;
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)adcConnection;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Starts the calibration of the input offset.
 *
 * The calibration trims both differential pairs of the speed mode of the amplifier (see the chapter
 * "Calibration"). During it the inputs and the output are disconnected from the pins, the output is undefined.
 * The function returns after the start, \ref OpAmp_Task advances the calibration (state
 * \ref OPAMP_STATE_CALIBRATING) and \ref OpAmp_Get_CalibrationResult tells the result. Until it ends, the
 * trimming functions return \ref OPAMP_REQUEST_ERROR; \ref OpAmp_Set_PeriphInactive abandons the calibration.
 *
 * \pre   The amplifier shall be initialized and ready (\ref OPAMP_STATE_READY): enabled and the start-up time
 *        elapsed. The output current of the pin shall stay below 500 uA during the calibration. Otherwise
 *        \ref OPAMP_REQUEST_ERROR is returned and nothing changes.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (a register did not read
 *         back as written, the amplifier is restored then).
 */
opAmp_RequestState_t OpAmp_Set_Calibration( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        const opAmp_FunctionState_t enabled = OpAmp_Reg_Get_Enable( periphId );

        if( ( OPAMP_FUNCTION_ACTIVE   == enabled                      ) &&
            ( OPAMP_STATE_CALIBRATING != opAmp_Data[ periphId ].State ) &&
            ( OPAMP_STATE_STARTING    != opAmp_Data[ periphId ].State )    )
        {
            opAmp_RuntimeData_t * const data   = &opAmp_Data[ periphId ];
            const uint32_t              usrBit = OpAmp_Get_RegBit( periphId, OPAMP_REG_CSR, OPAMP_CSR_USERTRIM );

            data->CalSpeedMode = OpAmp_Read_SpeedMode( periphId );
            retState           = OpAmp_Reg_Get_Trimming( periphId, data->CalSpeedMode, &data->CalSaved );

            if( OPAMP_REQUEST_OK == retState )
            {
                if( 0u != usrBit )
                {
                    data->CalSavedSource = OPAMP_TRIM_USER;
                }
                else
                {
                    data->CalSavedSource = OPAMP_TRIM_FACTORY;
                }

                retState = OpAmp_Reg_Set_Verified( periphId,
                                                   OPAMP_REG_CSR,
                                                   OPAMP_CSR_USERTRIM,
                                                   OPAMP_CSR_USERTRIM );

                if( OPAMP_REQUEST_OK == retState )
                {
                    data->CalFound.Nmos = 0u;
                    data->CalFound.Pmos = 0u;
                    data->CalResult     = OPAMP_CALIBRATION_RUNNING;
                    retState            = OpAmp_Start_CalPair( periphId, OPAMP_PAIR_NMOS );
                }
                else
                {
                    /* The trimming source could not be selected */
                }

                if( OPAMP_REQUEST_OK == retState )
                {
                    data->State = OPAMP_STATE_CALIBRATING;
                }
                else
                {
                    /* The calibration could not be started, the registers are restored */
                    OpAmp_Restore_Calibration( periphId );
                }
            }
            else
            {
                /* The trimming codes could not be read, nothing was changed */
            }
        }
        else
        {
            /* The amplifier is disabled, starting or calibrating */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Amplifier is not initialized */
    }
#else
    (void)periphId;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the result of the last calibration.
 *
 * \param periphId          [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param calibrationResult [out] : Result of the last calibration, see \ref opAmp_CalibrationResult_t.
 *                                  Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized).
 */
opAmp_RequestState_t OpAmp_Get_CalibrationResult( opAmp_PeriphId_t periphId,
                                                  opAmp_CalibrationResult_t * const calibrationResult )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState          ) &&
        ( OPAMP_NULL_PTR   != calibrationResult )    )
    {
        *calibrationResult = opAmp_Data[ periphId ].CalResult;
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)calibrationResult;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the trimming codes of the present speed mode from the registers.
 *
 * After the reset the registers hold the factory codes, a calibration or \ref OpAmp_Set_Trimming replaces them.
 * The codes can be stored by the application and written back by \ref OpAmp_Set_Trimming after a reset.
 *
 * \param periphId [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param trimming [out] : Trimming codes of both differential pairs, see \ref opAmp_Trimming_t. Must not be
 *                         OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized).
 */
opAmp_RequestState_t OpAmp_Get_Trimming( opAmp_PeriphId_t periphId, opAmp_Trimming_t * const trimming )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState ) &&
        ( OPAMP_NULL_PTR   != trimming )    )
    {
        const opAmp_SpeedMode_t speedMode = OpAmp_Read_SpeedMode( periphId );

        retState = OpAmp_Reg_Get_Trimming( periphId, speedMode, trimming );
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)trimming;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Writes the trimming codes of the present speed mode to the registers.
 *
 * The codes are used when the trimming source is \ref OPAMP_TRIM_USER (\ref OpAmp_Set_TrimmingSource). They can
 * be written while the amplifier is enabled.
 *
 * \pre   The amplifier shall be initialized, no calibration shall run and both codes shall not exceed
 *        \ref OPAMP_TRIM_CODE_MAX, otherwise \ref OPAMP_REQUEST_ERROR is returned and nothing changes.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param trimming [in]: Trimming codes of both differential pairs, see \ref opAmp_Trimming_t. Must not be
 *                       OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_Trimming( opAmp_PeriphId_t periphId, const opAmp_Trimming_t * const trimming )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_NotCalibrating( periphId );

    if( ( OPAMP_REQUEST_OK == retState ) &&
        ( OPAMP_NULL_PTR   != trimming )    )
    {
        const opAmp_SpeedMode_t speedMode = OpAmp_Read_SpeedMode( periphId );

        retState = OpAmp_Reg_Set_Trimming( periphId, speedMode, trimming );
    }
    else
    {
        /* Amplifier is not initialized, calibrating or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)trimming;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Selects the source of the offset trimming.
 *
 * It can be changed while the amplifier is enabled.
 *
 * \pre   The amplifier shall be initialized and no calibration shall run, otherwise \ref OPAMP_REQUEST_ERROR is
 *        returned and nothing changes.
 *
 * \param periphId       [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param trimmingSource [in]: Source of the trimming, value from \ref opAmp_TrimmingSource_t
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_TrimmingSource( opAmp_PeriphId_t periphId, opAmp_TrimmingSource_t trimmingSource )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_NotCalibrating( periphId );

    if( ( OPAMP_REQUEST_OK == retState       ) &&
        ( OPAMP_TRIM_CNT   >  trimmingSource )    )
    {
        retState = OpAmp_Reg_Set_Verified( periphId,
                                           OPAMP_REG_CSR,
                                           OPAMP_CSR_USERTRIM,
                                           opAmp_TrimBitLut[ trimmingSource ] );
    }
    else
    {
        /* Amplifier is not initialized, calibrating or the source is not in the list */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)trimmingSource;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Reads the source of the offset trimming from the register.
 *
 * \param periphId       [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param trimmingSource [out] : Source of the trimming, see \ref opAmp_TrimmingSource_t. Must not be OPAMP_NULL_PTR.
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR (amplifier not initialized).
 */
opAmp_RequestState_t OpAmp_Get_TrimmingSource( opAmp_PeriphId_t                periphId,
                                               opAmp_TrimmingSource_t * const trimmingSource )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    retState = OpAmp_Check_Initialized( periphId );

    if( ( OPAMP_REQUEST_OK == retState       ) &&
        ( OPAMP_NULL_PTR   != trimmingSource )    )
    {
        const uint32_t usrBit = OpAmp_Get_RegBit( periphId, OPAMP_REG_CSR, OPAMP_CSR_USERTRIM );

        if( 0u != usrBit )
        {
            *trimmingSource = OPAMP_TRIM_USER;
        }
        else
        {
            *trimmingSource = OPAMP_TRIM_FACTORY;
        }
    }
    else
    {
        /* Amplifier is not initialized or no pointer */
        retState = OPAMP_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)trimmingSource;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Locks the configuration of the amplifier until the next reset.
 *
 * The amplifier of the STM32H5 lines has no lock: the function keeps its signature and returns
 * \ref OPAMP_REQUEST_ERROR without any action.
 *
 * \param periphId [in]: Amplifier identification, value from \ref opAmp_PeriphId_t
 *
 * \return Always \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Set_Lock( opAmp_PeriphId_t periphId )
{
    (void)periphId;

    return ( OPAMP_REQUEST_ERROR );
}


/**
 * \brief Reads the lock state of the amplifier.
 *
 * The amplifier of the STM32H5 lines has no lock: the function keeps its signature and returns
 * \ref OPAMP_REQUEST_ERROR without any action.
 *
 * \param periphId  [in]  : Amplifier identification, value from \ref opAmp_PeriphId_t
 * \param lockState [out] : Not used
 *
 * \return Always \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_Get_LockState( opAmp_PeriphId_t periphId, opAmp_FunctionState_t * const lockState )
{
    (void)periphId;
    (void)lockState;

    return ( OPAMP_REQUEST_ERROR );
}


/**
 * \brief Puts the pin of a non-inverting input in the analog mode (no pull).
 *
 * An item without a pin (the DAC output) needs no configuration and returns \ref OPAMP_REQUEST_OK.
 *
 * \param inputPlus [in]: Source of the non-inverting input, value from \ref opAmp_InputPlus_t other than
 *                        \ref OPAMP_INPUT_PLUS_UNUSED
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_InitInputPlusGpio( opAmp_InputPlus_t inputPlus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    const opAmp_PinInfo_t *pinInfo = OPAMP_NULL_PTR;

    retState = OpAmp_Reg_Get_InputPlusInfo( OPAMP_REG_PERIPH_ANY, inputPlus, &pinInfo );

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Init_Pin( pinInfo );
    }
    else
    {
        /* The item is not in the list */
    }
#else
    (void)inputPlus;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Puts the pin of an inverting input in the analog mode (no pull).
 *
 * The internal feedback has no pin and needs no configuration, it returns \ref OPAMP_REQUEST_OK.
 *
 * \param inputMinus [in]: Source of the inverting input, value from \ref opAmp_InputMinus_t other than
 *                         \ref OPAMP_INPUT_MINUS_UNUSED
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_InitInputMinusGpio( opAmp_InputMinus_t inputMinus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    const opAmp_PinInfo_t *pinInfo = OPAMP_NULL_PTR;

    retState = OpAmp_Reg_Get_InputMinusInfo( OPAMP_REG_PERIPH_ANY, inputMinus, &pinInfo );

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Init_Pin( pinInfo );
    }
    else
    {
        /* The item is not in the list */
    }
#else
    (void)inputMinus;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}


/**
 * \brief Puts the output pin of the amplifier in the analog mode (no pull).
 *
 * \param outputPin [in]: Output pin, value from \ref opAmp_OutputPin_t other than \ref OPAMP_OUTPUT_PIN_UNUSED
 *
 * \return Function processing state. Returns \ref OPAMP_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
opAmp_RequestState_t OpAmp_InitOutputGpio( opAmp_OutputPin_t outputPin )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

#if defined(OPAMP1)
    const opAmp_PinInfo_t *pinInfo = OPAMP_NULL_PTR;

    retState = OpAmp_Reg_Get_OutputPinInfo( OPAMP_REG_PERIPH_ANY, outputPin, &pinInfo );

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Init_Pin( pinInfo );
    }
    else
    {
        /* The item is not in the list */
    }
#else
    (void)outputPin;
    retState = OPAMP_REQUEST_ERROR;
#endif /* OPAMP1 */

    return ( retState );
}

#if defined(OPAMP1)

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Checks that the amplifier is a valid instance and initialized.
 *
 * \param periphId [in]: Amplifier identification
 *
 * \return \ref OPAMP_REQUEST_OK for an initialized amplifier, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Check_Initialized( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( OPAMP_PERIPH_CNT > periphId )
    {
        if( OPAMP_FUNCTION_ACTIVE == opAmp_Data[ periphId ].Used )
        {
            retState = OPAMP_REQUEST_OK;
        }
        else
        {
            /* The amplifier is not initialized */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid instance */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that the amplifier is initialized and disabled (the configuration may change).
 *
 * \param periphId [in]: Amplifier identification
 *
 * \return \ref OPAMP_REQUEST_OK for an initialized and disabled amplifier, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Check_Disabled( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t retState = OpAmp_Check_Initialized( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        const opAmp_FunctionState_t enabled = OpAmp_Reg_Get_Enable( periphId );

        if( OPAMP_FUNCTION_INACTIVE == enabled )
        {
            retState = OPAMP_REQUEST_OK;
        }
        else
        {
            /* The configuration of an enabled amplifier is not changed */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* The amplifier is not initialized */
    }

    return ( retState );
}


/**
 * \brief Checks that the amplifier is initialized and no calibration runs.
 *
 * \param periphId [in]: Amplifier identification
 *
 * \return \ref OPAMP_REQUEST_OK when the trimming may change, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Check_NotCalibrating( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t retState = OpAmp_Check_Initialized( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        if( OPAMP_STATE_CALIBRATING == opAmp_Data[ periphId ].State )
        {
            /* The calibration owns the trimming registers and the trimming source */
            retState = OPAMP_REQUEST_ERROR;
        }
        else
        {
            retState = OPAMP_REQUEST_OK;
        }
    }
    else
    {
        /* The amplifier is not initialized */
    }

    return ( retState );
}


/**
 * \brief Classifies an item of the inverting input list.
 *
 * \param inputMinus [in]  : Item of the list
 * \param minusKind  [out] : Kind of the item (pin INM0, pin INM1, internal feedback)
 *
 * \return \ref OPAMP_REQUEST_OK for an item of the list, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Get_MinusKind( opAmp_InputMinus_t inputMinus, opAmp_MinusKind_t * const minusKind )
{
    const opAmp_PinInfo_t *pinInfo  = OPAMP_NULL_PTR;
    opAmp_RequestState_t   retState = OpAmp_Reg_Get_InputMinusInfo( OPAMP_REG_PERIPH_ANY, inputMinus, &pinInfo );

    if( OPAMP_REQUEST_OK == retState )
    {
        if( OPAMP_REG_VMSEL_INM0 == pinInfo->SelValue )
        {
            *minusKind = OPAMP_MINUS_KIND_INM0;
        }
        else if( OPAMP_REG_VMSEL_INM1 == pinInfo->SelValue )
        {
            *minusKind = OPAMP_MINUS_KIND_INM1;
        }
        else
        {
            *minusKind = OPAMP_MINUS_KIND_FEEDBACK;
        }
    }
    else
    {
        /* The item is not in the list */
    }

    return ( retState );
}


/**
 * \brief Checks that the gain and the inverting input fit the mode.
 *
 * Standalone: no gain and a pin as the inverting input. Follower: no gain and the internal feedback.
 * Non-inverting PGA: a gain 2 to 16 and the internal feedback. Inverting PGA: a negative gain and the pin INM0.
 *
 * \param mode       [in]: Function of the amplifier
 * \param gain       [in]: Gain
 * \param inputMinus [in]: Source of the inverting input
 *
 * \return \ref OPAMP_REQUEST_OK for a valid combination, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Check_Combination( opAmp_Mode_t       mode,
                                                     opAmp_Gain_t       gain,
                                                     opAmp_InputMinus_t inputMinus )
{
    opAmp_RequestState_t retState  = OPAMP_REQUEST_ERROR;
    opAmp_MinusKind_t    minusKind = OPAMP_MINUS_KIND_CNT;

    if( ( OPAMP_MODE_CNT > mode ) &&
        ( OPAMP_GAIN_CNT > gain )    )
    {
        const opAmp_RequestState_t kindState = OpAmp_Get_MinusKind( inputMinus, &minusKind );

        if( OPAMP_REQUEST_OK == kindState )
        {
            const opAmp_Mode_t gainMode = opAmp_GainModeLut[ gain ];

            if( OPAMP_MODE_STANDALONE == mode )
            {
                if( ( OPAMP_MODE_CNT            == gainMode  ) &&
                    ( OPAMP_MINUS_KIND_FEEDBACK != minusKind )    )
                {
                    retState = OPAMP_REQUEST_OK;
                }
                else
                {
                    /* Standalone amplifier has no gain and uses a pin */
                    retState = OPAMP_REQUEST_ERROR;
                }
            }
            else if( OPAMP_MODE_FOLLOWER == mode )
            {
                if( ( OPAMP_MODE_CNT            == gainMode  ) &&
                    ( OPAMP_MINUS_KIND_FEEDBACK == minusKind )    )
                {
                    retState = OPAMP_REQUEST_OK;
                }
                else
                {
                    /* Follower has no gain and uses the feedback */
                    retState = OPAMP_REQUEST_ERROR;
                }
            }
            else if( OPAMP_MODE_PGA_NON_INVERTING == mode )
            {
                if( ( OPAMP_MODE_PGA_NON_INVERTING == gainMode  ) &&
                    ( OPAMP_MINUS_KIND_FEEDBACK    == minusKind )    )
                {
                    retState = OPAMP_REQUEST_OK;
                }
                else
                {
                    /* Non-inverting PGA needs a gain 2 to 16 and the feedback */
                    retState = OPAMP_REQUEST_ERROR;
                }
            }
            else
            {
                if( ( OPAMP_MODE_PGA_INVERTING == gainMode  ) &&
                    ( OPAMP_MINUS_KIND_INM0    == minusKind )    )
                {
                    retState = OPAMP_REQUEST_OK;
                }
                else
                {
                    /* Inverting PGA needs a negative gain and the pin INM0 */
                    retState = OPAMP_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* The inverting input is not in the list */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Mode or gain is not in the list */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the configuration before any register is written.
 *
 * \param opAmpConfig [in]: Pointer to the configuration
 *
 * \return \ref OPAMP_REQUEST_OK for a valid configuration, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Check_Config( const opAmp_Config_t * const opAmpConfig )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_PERIPH_CNT        >  opAmpConfig->PeriphId       ) &&
        ( OPAMP_SPEED_CNT         >  opAmpConfig->SpeedMode      ) &&
        ( OPAMP_TRIM_CNT          >  opAmpConfig->TrimmingSource ) &&
        ( OPAMP_OUTPUT_PIN_CNT    >  opAmpConfig->OutputPin      ) &&
        ( OPAMP_FUNCTION_ACTIVE   == opAmpConfig->AdcConnection  ) &&
        ( OPAMP_FUNCTION_INACTIVE == opAmpConfig->Lock           ) &&
        ( OPAMP_TIME_MAX_US       >= opAmpConfig->StartUpTimeUs  )    )
    {
        const opAmp_RequestState_t modeState = OpAmp_Check_Combination( opAmpConfig->Mode,
                                                                          opAmpConfig->Gain,
                                                                          opAmpConfig->InputMinus );
        const opAmp_PinInfo_t *    plusInfo   = OPAMP_NULL_PTR;
        const opAmp_PinInfo_t *    minusInfo  = OPAMP_NULL_PTR;
        const opAmp_PinInfo_t *    outInfo    = OPAMP_NULL_PTR;
        const opAmp_RequestState_t plusState  = OpAmp_Reg_Get_InputPlusInfo( opAmpConfig->PeriphId,
                                                                             opAmpConfig->InputPlus,
                                                                             &plusInfo );
        const opAmp_RequestState_t minusState = OpAmp_Reg_Get_InputMinusInfo( opAmpConfig->PeriphId,
                                                                              opAmpConfig->InputMinus,
                                                                              &minusInfo );
        opAmp_RequestState_t       outState   = OPAMP_REQUEST_OK;

        if( OPAMP_OUTPUT_PIN_UNUSED != opAmpConfig->OutputPin )
        {
            outState = OpAmp_Reg_Get_OutputPinInfo( opAmpConfig->PeriphId, opAmpConfig->OutputPin, &outInfo );
        }
        else
        {
            /* No output pin is configured */
        }

        if( ( OPAMP_REQUEST_OK == modeState  ) &&
            ( OPAMP_REQUEST_OK == plusState  ) &&
            ( OPAMP_REQUEST_OK == minusState ) &&
            ( OPAMP_REQUEST_OK == outState   )    )
        {
            if( ( OPAMP_TRIM_USER       == opAmpConfig->TrimmingSource     ) &&
                ( ( OPAMP_TRIM_CODE_MAX <  opAmpConfig->Trimming.Nmos ) ||
                  ( OPAMP_TRIM_CODE_MAX <  opAmpConfig->Trimming.Pmos )    )    )
            {
                /* A trimming code is out of the field */
                retState = OPAMP_REQUEST_ERROR;
            }
            else
            {
                retState = OPAMP_REQUEST_OK;
            }
        }
        else
        {
            /* The combination of the mode, gain and inverting input is invalid, or an input or the output is not
             * in the list of the amplifier */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* An item is not in the list, the connection or lock request or a time is invalid */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Activates the peripheral clock and resets the peripheral (or only the amplifier while another one is in use).
 *
 * The reset gives the reset state (disabled, standalone, factory trimming) independent of an earlier use. The
 * amplifiers share the reset of the RCC: while another amplifier is in use, the control register of this
 * amplifier is written with its reset value instead (the trimming registers are not changed).
 *
 * \param periphId [in]: Amplifier which is initialized
 *
 * \return \ref OPAMP_REQUEST_OK if the clock was activated and the reset was activated and released (or the
 *         control register reads back its reset value). Otherwise returns \ref OPAMP_REQUEST_ERROR.
 */
static opAmp_RequestState_t OpAmp_Set_Clock( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t        retState  = OPAMP_REQUEST_ERROR;
    const rcc_RequestState_t    clkState  = Rcc_Set_PeriphActive( RCC_PERIPH_OPAMP );
    const opAmp_FunctionState_t otherUsed = OpAmp_Get_OtherUsed( periphId );

    if( ( RCC_REQUEST_OK        == clkState  ) &&
        ( OPAMP_FUNCTION_ACTIVE == otherUsed )    )
    {
        /* The other amplifier runs on the shared reset: only this amplifier is reset */
        retState = OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, OPAMP_CSR_RESET_MASK, OPAMP_CSR_RESET_VALUE );
    }
    else if( RCC_REQUEST_OK == clkState )
    {
        const rcc_RequestState_t rstActState   = Rcc_Set_ResetActive( RCC_PERIPH_OPAMP );
        const rcc_RequestState_t rstInactState = Rcc_Set_ResetInactive( RCC_PERIPH_OPAMP );

        if( ( RCC_REQUEST_OK == rstActState   ) &&
            ( RCC_REQUEST_OK == rstInactState )    )
        {
            retState = OPAMP_REQUEST_OK;
        }
        else
        {
            /* Reset of the peripheral failed */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Clock of the peripheral is not available */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Puts a pin of a pin list in the analog mode without a pull (the port clock is activated by Gpio_Init).
 *
 * \param pinInfo [in]: Row of a pin list; a row without a pin needs no configuration
 *
 * \return \ref OPAMP_REQUEST_OK when the pin was configured or the row has no pin, \ref OPAMP_REQUEST_ERROR
 *         otherwise.
 */
static opAmp_RequestState_t OpAmp_Init_Pin( const opAmp_PinInfo_t * const pinInfo )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( OPAMP_NULL_PTR != pinInfo )
    {
        if( ( GPIO_PORT_CNT   > pinInfo->PortId ) &&
            ( GPIO_PIN_ID_CNT > pinInfo->PinId  )    )
        {
            gpio_Config_t gpioConfig;

            gpioConfig.PortId         = pinInfo->PortId;
            gpioConfig.PinId          = pinInfo->PinId;
            gpioConfig.PinMode        = GPIO_PIN_MODE_ANALOG;
            gpioConfig.PinPull        = GPIO_PIN_PULL_NONE;
            gpioConfig.PinSpeed       = GPIO_PIN_SPEED_LOW;
            gpioConfig.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
            gpioConfig.PinAltFunction = GPIO_ALT_FUNC_0;
            gpioConfig.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;

            const gpio_RequestState_t gpioState = Gpio_Init( &gpioConfig );

            if( GPIO_REQUEST_OK == gpioState )
            {
                retState = OPAMP_REQUEST_OK;
            }
            else
            {
                /* The pin could not be configured */
                retState = OPAMP_REQUEST_ERROR;
            }
        }
        else
        {
            /* The row has no pin (DAC output, internal feedback), nothing to configure */
            retState = OPAMP_REQUEST_OK;
        }
    }
    else
    {
        /* No row */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Puts the pins of the configured inputs and of the output in the analog mode.
 *
 * \param opAmpConfig [in]: Pointer to the configuration (valid)
 *
 * \return \ref OPAMP_REQUEST_OK when every pin was configured, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Init_Pins( const opAmp_Config_t * const opAmpConfig )
{
    opAmp_RequestState_t retState = OpAmp_InitInputPlusGpio( opAmpConfig->InputPlus );

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_InitInputMinusGpio( opAmpConfig->InputMinus );
    }
    else
    {
        /* Previous pin failed */
    }

    if( OPAMP_REQUEST_OK == retState )
    {
        if( OPAMP_OUTPUT_PIN_UNUSED != opAmpConfig->OutputPin )
        {
            retState = OpAmp_InitOutputGpio( opAmpConfig->OutputPin );
        }
        else
        {
            /* The output pin is left untouched */
        }
    }
    else
    {
        /* Previous pin failed */
    }

    return ( retState );
}


/**
 * \brief Configures the peripheral and verifies the result.
 *
 * Order: clock and reset, pins, the trimming codes (only for the application trimming, so that they are in place
 * when the trimming source is switched) and the fields of OPAMPx_CSR in one write which also keeps the amplifier
 * disabled; every write is verified by read-back.
 *
 * \param opAmpConfig [in]: Pointer to the configuration (valid)
 *
 * \return \ref OPAMP_REQUEST_OK if every step succeeded and the result read back as required. Otherwise returns
 *         \ref OPAMP_REQUEST_ERROR.
 */
static opAmp_RequestState_t OpAmp_Set_Peripheral( const opAmp_Config_t * const opAmpConfig )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    /* -1- Peripheral clock and reset */
    retState = OpAmp_Set_Clock( opAmpConfig->PeriphId );

    /* -2- Pins */
    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Init_Pins( opAmpConfig );
    }
    else
    {
        /* Previous step failed */
    }

    /* -3- Trimming codes of the application */
    if( ( OPAMP_REQUEST_OK == retState                    ) &&
        ( OPAMP_TRIM_USER  == opAmpConfig->TrimmingSource )    )
    {
        retState = OpAmp_Reg_Set_Trimming( opAmpConfig->PeriphId, opAmpConfig->SpeedMode, &opAmpConfig->Trimming );
    }
    else
    {
        /* Previous step failed or the factory trimming is kept */
    }

    /* -4- Fields of the control register, the amplifier stays disabled */
    if( OPAMP_REQUEST_OK == retState )
    {
        const opAmp_PinInfo_t * plusInfo  = OPAMP_NULL_PTR;
        const opAmp_PinInfo_t * minusInfo = OPAMP_NULL_PTR;
        uint32_t                vmSel     = opAmp_ModeVmSelLut[ opAmpConfig->Mode ];

        retState = OpAmp_Reg_Get_InputPlusInfo( opAmpConfig->PeriphId, opAmpConfig->InputPlus, &plusInfo );

        if( OPAMP_REQUEST_OK == retState )
        {
            retState = OpAmp_Reg_Get_InputMinusInfo( opAmpConfig->PeriphId, opAmpConfig->InputMinus, &minusInfo );
        }
        else
        {
            /* The non-inverting input is not in the list */
        }

        if( OPAMP_REQUEST_OK == retState )
        {
            if( OPAMP_REG_SEL_NONE == vmSel )
            {
                /* Standalone amplifier: the pin selects VM_SEL */
                vmSel = minusInfo->SelValue;
            }
            else
            {
                /* The mode selects VM_SEL */
            }

            const uint32_t csrValue = plusInfo->SelValue                                |
                                      vmSel                                              |
                                      opAmp_GainCodeLut[ opAmpConfig->Gain ]             |
                                      opAmp_SpeedBitLut[ opAmpConfig->SpeedMode ]        |
                                      opAmp_TrimBitLut[ opAmpConfig->TrimmingSource ];

            retState = OpAmp_Reg_Set_Verified( opAmpConfig->PeriphId, OPAMP_REG_CSR, OPAMP_CSR_CONFIG_MASK, csrValue );
        }
        else
        {
            /* The inverting input is not in the list */
        }
    }
    else
    {
        /* Previous step failed */
    }

    return ( retState );
}


/**
 * \brief Finds the item of the non-inverting input list by the raw value of the VP_SEL field.
 *
 * \param periphId  [in]  : Amplifier of the item
 * \param vpSel     [in]  : Raw value of the VP_SEL field
 * \param inputPlus [out] : Item of the list
 *
 * \return \ref OPAMP_REQUEST_OK when an item has the value, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Find_InputPlus( opAmp_PeriphId_t          periphId,
                                                  uint32_t                  vpSel,
                                                  opAmp_InputPlus_t * const inputPlus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    for( uint32_t idx = 0u; OPAMP_INPUT_PLUS_UNUSED > idx; idx++ )
    {
        const opAmp_PinInfo_t *    pinInfo   = OPAMP_NULL_PTR;
        const opAmp_RequestState_t infoState = OpAmp_Reg_Get_InputPlusInfo( periphId,
                                                                            (opAmp_InputPlus_t)idx,
                                                                            &pinInfo );

        if( OPAMP_REQUEST_OK == infoState )
        {
            if( vpSel == pinInfo->SelValue )
            {
                *inputPlus = (opAmp_InputPlus_t)idx;
                retState   = OPAMP_REQUEST_OK;
                break;
            }
            else
            {
                /* Other item */
            }
        }
        else
        {
            /* No row */
        }
    }

    return ( retState );
}


/**
 * \brief Finds the pin item of the inverting input list by the raw value of the VM_SEL field.
 *
 * \param periphId   [in]  : Amplifier of the item
 * \param vmSel      [in]  : Raw value of the VM_SEL field
 * \param inputMinus [out] : Item of the list
 *
 * \return \ref OPAMP_REQUEST_OK when a pin item has the value, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Find_InputMinus( opAmp_PeriphId_t           periphId,
                                                   uint32_t                   vmSel,
                                                   opAmp_InputMinus_t * const inputMinus )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    for( uint32_t idx = 0u; OPAMP_INPUT_MINUS_UNUSED > idx; idx++ )
    {
        const opAmp_PinInfo_t *    pinInfo   = OPAMP_NULL_PTR;
        const opAmp_RequestState_t infoState = OpAmp_Reg_Get_InputMinusInfo( periphId,
                                                                             (opAmp_InputMinus_t)idx,
                                                                             &pinInfo );

        if( OPAMP_REQUEST_OK == infoState )
        {
            if( vmSel == pinInfo->SelValue )
            {
                *inputMinus = (opAmp_InputMinus_t)idx;
                retState    = OPAMP_REQUEST_OK;
                break;
            }
            else
            {
                /* Other item */
            }
        }
        else
        {
            /* No row */
        }
    }

    return ( retState );
}


/**
 * \brief Reads the speed mode bit of the amplifier.
 *
 * \param periphId [in]: Amplifier identification
 *
 * \return \ref OPAMP_SPEED_HIGH when OPAHSM is set, \ref OPAMP_SPEED_NORMAL otherwise.
 */
static opAmp_SpeedMode_t OpAmp_Read_SpeedMode( opAmp_PeriphId_t periphId )
{
    opAmp_SpeedMode_t retSpeed = OPAMP_SPEED_NORMAL;
    const uint32_t    hsmBit   = OpAmp_Get_RegBit( periphId, OPAMP_REG_CSR, OPAMP_CSR_OPAHSM );

    if( 0u != hsmBit )
    {
        retSpeed = OPAMP_SPEED_HIGH;
    }
    else
    {
        retSpeed = OPAMP_SPEED_NORMAL;
    }

    return ( retSpeed );
}


/**
 * \brief Decodes the mode of the amplifier from the fields VM_SEL and PGA_GAIN.
 *
 * \param periphId [in]  : Amplifier identification
 * \param mode     [out] : Function of the amplifier
 *
 * \return \ref OPAMP_REQUEST_OK, \ref OPAMP_REQUEST_ERROR for a missing pointer.
 */
static opAmp_RequestState_t OpAmp_Read_Mode( opAmp_PeriphId_t periphId, opAmp_Mode_t * const mode )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( OPAMP_NULL_PTR != mode )
    {
        const uint32_t vmSel = OpAmp_Get_RegVal( periphId, OPAMP_REG_CSR, OPAMP_CSR_VMSEL );

        retState = OPAMP_REQUEST_OK;

        if( OPAMP_REG_VMSEL_FOLLOWER == vmSel )
        {
            *mode = OPAMP_MODE_FOLLOWER;
        }
        else if( OPAMP_REG_VMSEL_PGA == vmSel )
        {
            const uint32_t invBit = OpAmp_Get_RegBit( periphId, OPAMP_REG_CSR, OPAMP_CSR_PGGAIN_3 );

            if( 0u != invBit )
            {
                *mode = OPAMP_MODE_PGA_INVERTING;
            }
            else
            {
                *mode = OPAMP_MODE_PGA_NON_INVERTING;
            }
        }
        else
        {
            *mode = OPAMP_MODE_STANDALONE;
        }
    }
    else
    {
        /* No pointer */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that the cycle counter of the Dwt module runs, which the waits of the module need.
 *
 * \return \ref OPAMP_REQUEST_OK when the cycle counter runs, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Check_TimeBase( void )
{
    opAmp_RequestState_t     retState = OPAMP_REQUEST_ERROR;
    dwt_FunctionState_t      dwtState = DWT_FUNCTION_INACTIVE;
    const dwt_RequestState_t dwtReq   = Dwt_Get_State( &dwtState );

    if( ( DWT_REQUEST_OK      == dwtReq   ) &&
        ( DWT_FUNCTION_ACTIVE == dwtState )    )
    {
        retState = OPAMP_REQUEST_OK;
    }
    else
    {
        /* The cycle counter does not run */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Starts a wait: stores the value of the cycle counter and the length of the wait.
 *
 * \param periphId     [in]: Amplifier identification
 * \param waitTimeUs  [in]: Length of the wait, in microseconds
 */
static void OpAmp_Start_Wait( opAmp_PeriphId_t periphId, opAmp_Time_us_t waitTimeUs )
{
    opAmp_Data[ periphId ].WaitStartCycle = Dwt_Get_CycleCounter();
    opAmp_Data[ periphId ].WaitTimeUs     = waitTimeUs;
}


/**
 * \brief Tells whether the running wait is over.
 *
 * The wait is over when the time elapsed since its start is not shorter than its length. When the elapsed time
 * is not available (the cycle counter was stopped), the wait is not over: it is never cut short.
 *
 * \param periphId [in]: Amplifier identification
 *
 * \return \ref OPAMP_FLAG_SET when the wait is over, \ref OPAMP_FLAG_RESET otherwise.
 */
static opAmp_FlagState_t OpAmp_Get_WaitOver( opAmp_PeriphId_t periphId )
{
    opAmp_FlagState_t           flag    = OPAMP_FLAG_RESET;
    opAmp_Time_us_t             elapsed = 0u;
    const opAmp_RuntimeData_t * data    = &opAmp_Data[ periphId ];
    const dwt_RequestState_t    dwtReq  = Dwt_Get_ElapsedTime_us( data->WaitStartCycle, &elapsed );

    if( ( DWT_REQUEST_OK    == dwtReq  ) &&
        ( data->WaitTimeUs <= elapsed )    )
    {
        flag = OPAMP_FLAG_SET;
    }
    else
    {
        flag = OPAMP_FLAG_RESET;
    }

    return ( flag );
}


/**
 * \brief Writes the next trial code of the running calibration step and starts the settling wait.
 *
 * The trial code is the middle of the range of the codes, which can still be the result.
 *
 * \param periphId [in]: Amplifier identification
 *
 * \return \ref OPAMP_REQUEST_OK when the code read back as written, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Write_CalCode( opAmp_PeriphId_t periphId )
{
    opAmp_RequestState_t      retState = OPAMP_REQUEST_ERROR;
    opAmp_RuntimeData_t * const data   = &opAmp_Data[ periphId ];
    const uint32_t            sum      = (uint32_t)data->CalLow + (uint32_t)data->CalHigh;
    const opAmp_TrimCode_t    trial    = (opAmp_TrimCode_t)( sum / OPAMP_CAL_SEARCH_DIVISOR );
    opAmp_Pair_t              pair     = OPAMP_PAIR_NMOS;

    if( OPAMP_CAL_STEP_PMOS == data->CalStep )
    {
        pair = OPAMP_PAIR_PMOS;
    }
    else
    {
        pair = OPAMP_PAIR_NMOS;
    }

    retState = OpAmp_Reg_Set_TrimCode( periphId, data->CalSpeedMode, pair, trial );

    if( OPAMP_REQUEST_OK == retState )
    {
        OpAmp_Start_Wait( periphId, OPAMP_CALIBRATION_SETTLE_US );
    }
    else
    {
        /* The code did not read back as written */
    }

    return ( retState );
}


/**
 * \brief Starts the search of the code of a differential pair.
 *
 * The calibration mode with the reference voltage of the pair is selected, the search range is all codes and the
 * first trial code is written.
 *
 * \param periphId [in]: Amplifier identification
 * \param pair     [in]: Differential pair to calibrate
 *
 * \return \ref OPAMP_REQUEST_OK when the step was started, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Start_CalPair( opAmp_PeriphId_t periphId, opAmp_Pair_t pair )
{
    opAmp_RuntimeData_t * const data     = &opAmp_Data[ periphId ];
    opAmp_RequestState_t        retState = OpAmp_Reg_Set_CalibrationOn( periphId, pair );

    if( OPAMP_REQUEST_OK == retState )
    {
        if( OPAMP_PAIR_NMOS == pair )
        {
            data->CalStep = OPAMP_CAL_STEP_NMOS;
        }
        else
        {
            data->CalStep = OPAMP_CAL_STEP_PMOS;
        }

        data->CalLow  = 0u;
        data->CalHigh = OPAMP_REG_TRIM_CODE_CNT;
        retState      = OpAmp_Write_CalCode( periphId );
    }
    else
    {
        /* The calibration mode could not be selected */
    }

    return ( retState );
}


/**
 * \brief Ends a successful calibration: the calibration mode is left and the codes found are written.
 *
 * \param periphId [in]: Amplifier identification
 *
 * \return \ref OPAMP_REQUEST_OK when the codes read back as written, \ref OPAMP_REQUEST_ERROR otherwise.
 */
static opAmp_RequestState_t OpAmp_Finish_Calibration( opAmp_PeriphId_t periphId )
{
    opAmp_RuntimeData_t * const data     = &opAmp_Data[ periphId ];
    opAmp_RequestState_t        retState = OpAmp_Reg_Set_CalibrationOff( periphId );

    if( OPAMP_REQUEST_OK == retState )
    {
        retState = OpAmp_Reg_Set_Trimming( periphId, data->CalSpeedMode, &data->CalFound );
    }
    else
    {
        /* The calibration mode could not be left */
    }

    return ( retState );
}


/**
 * \brief Abandons a calibration: the calibration mode is left, the trimming codes and the trimming source of
 *        the start are restored, the result is "failed".
 *
 * \param periphId [in]: Amplifier identification
 */
static void OpAmp_Restore_Calibration( opAmp_PeriphId_t periphId )
{
    opAmp_RuntimeData_t * const data = &opAmp_Data[ periphId ];

    (void)OpAmp_Reg_Set_CalibrationOff( periphId );
    (void)OpAmp_Reg_Set_Trimming( periphId, data->CalSpeedMode, &data->CalSaved );
    (void)OpAmp_Reg_Set_Verified( periphId,
                                  OPAMP_REG_CSR,
                                  OPAMP_CSR_USERTRIM,
                                  opAmp_TrimBitLut[ data->CalSavedSource ] );

    data->CalStep     = OPAMP_CAL_STEP_IDLE;
    data->CalResult   = OPAMP_CALIBRATION_FAILED;
    data->WaitTimeUs  = 0u;
    data->State       = OPAMP_STATE_READY;
}


/**
 * \brief Task step of the start-up wait: ends the state "starting" when the start-up time has elapsed.
 *
 * \param periphId [in]: Amplifier identification
 */
static void OpAmp_Task_Starting( opAmp_PeriphId_t periphId )
{
    opAmp_RuntimeData_t * const data     = &opAmp_Data[ periphId ];
    const opAmp_FlagState_t     waitOver = OpAmp_Get_WaitOver( periphId );

    if( OPAMP_FLAG_SET == waitOver )
    {
        data->State = OPAMP_STATE_READY;
    }
    else
    {
        /* The start-up time has not elapsed yet */
    }
}


/**
 * \brief Task step of the calibration: when the time to verify the trial code has elapsed, evaluates the
 *        comparator output and narrows the search range of the code (binary search of the lowest code at which
 *        CALOUT is reset). A pair is done when the range is a single code; the code count means that no code
 *        resets the flag, which fails the calibration.
 *
 * \param periphId [in]: Amplifier identification
 */
static void OpAmp_Task_Calibrating( opAmp_PeriphId_t periphId )
{
    opAmp_RuntimeData_t * const data     = &opAmp_Data[ periphId ];
    const opAmp_FlagState_t     waitOver = OpAmp_Get_WaitOver( periphId );

    if( OPAMP_FLAG_SET == waitOver )
    {
        const uint32_t          sum   = (uint32_t)data->CalLow + (uint32_t)data->CalHigh;
        const opAmp_TrimCode_t  trial = (opAmp_TrimCode_t)( sum / OPAMP_CAL_SEARCH_DIVISOR );
        const opAmp_FlagState_t flag  = OpAmp_Reg_Get_CalOutFlag( periphId );

        if( OPAMP_FLAG_SET == flag )
        {
            /* The trial code is too low: the result is above it */
            data->CalLow = (opAmp_TrimCode_t)( trial + 1u );
        }
        else
        {
            /* The flag is reset: the result is the trial code or below it */
            data->CalHigh = trial;
        }

        if( data->CalLow < data->CalHigh )
        {
            const opAmp_RequestState_t codeState = OpAmp_Write_CalCode( periphId );

            if( OPAMP_REQUEST_OK == codeState )
            {
                /* The next trial code is written, the settling wait runs */
            }
            else
            {
                OpAmp_Restore_Calibration( periphId );
            }
        }
        else if( OPAMP_REG_TRIM_CODE_CNT <= data->CalLow )
        {
            /* No code resets the flag, the calibration failed */
            OpAmp_Restore_Calibration( periphId );
        }
        else if( OPAMP_CAL_STEP_NMOS == data->CalStep )
        {
            data->CalFound.Nmos = data->CalLow;

            const opAmp_RequestState_t pairState = OpAmp_Start_CalPair( periphId, OPAMP_PAIR_PMOS );

            if( OPAMP_REQUEST_OK == pairState )
            {
                /* The search of the PMOS code runs */
            }
            else
            {
                OpAmp_Restore_Calibration( periphId );
            }
        }
        else
        {
            data->CalFound.Pmos = data->CalLow;

            const opAmp_RequestState_t finishState = OpAmp_Finish_Calibration( periphId );

            if( OPAMP_REQUEST_OK == finishState )
            {
                data->CalStep     = OPAMP_CAL_STEP_IDLE;
                data->CalResult   = OPAMP_CALIBRATION_DONE;
                data->WaitTimeUs  = 0u;
                data->State       = OPAMP_STATE_READY;
            }
            else
            {
                OpAmp_Restore_Calibration( periphId );
            }
        }
    }
    else
    {
        /* The settling wait of the trial code has not elapsed yet */
    }
}



/**
 * \brief Tells whether an amplifier other than the given one is in use (initialized and not deinitialized).
 *
 * The amplifiers of the STM32H7 lines share one clock enable bit and one reset bit of the RCC (OPAMPEN,
 * OPAMPRST): the peripheral reset and the clock disable of one amplifier would stop the other one as well.
 *
 * \param periphId [in]: Amplifier which is not counted
 *
 * \return \ref OPAMP_FUNCTION_ACTIVE when another amplifier is in use, \ref OPAMP_FUNCTION_INACTIVE otherwise.
 */
static opAmp_FunctionState_t OpAmp_Get_OtherUsed( opAmp_PeriphId_t periphId )
{
    opAmp_FunctionState_t otherUsed = OPAMP_FUNCTION_INACTIVE;

    for( uint32_t idx = 0u; OPAMP_PERIPH_CNT > idx; idx++ )
    {
        if( ( (uint32_t)periphId    != idx                    ) &&
            ( OPAMP_FUNCTION_ACTIVE == opAmp_Data[ idx ].Used )    )
        {
            otherUsed = OPAMP_FUNCTION_ACTIVE;
        }
        else
        {
            /* The amplifier itself or an amplifier not in use */
        }
    }

    return ( otherUsed );
}

#endif /* OPAMP1 */
