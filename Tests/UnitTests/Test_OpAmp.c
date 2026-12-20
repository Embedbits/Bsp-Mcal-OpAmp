/**
 * \author Mr.Nobody
 * \file Test_OpAmp.c
 * \ingroup OpAmp
 * \brief Unit tests of the operational amplifier (OPAMP) module.
 *
 * OpAmp.c and OpAmp_Reg.c are compiled unchanged, the OPAMP registers are emulated by RegMem, the RCC and GPIO
 * modules (peripheral clock and reset, analog mode of the pins) are mocked by CMock. The lines with OPAMP1 and
 * OPAMP2 (the 22 STM32H7 lines) run the tests of the amplifiers, the lines without them (STM32H7R / STM32H7S) run
 * the test of the error values. Every test case exists on every line, the case of the other kind is reported as
 * ignored (the runner of the test cases ignores the preprocessor). Most tests use OPAMP1; the tests of OPAMP2
 * prove the pins of the second amplifier, the rejection of the items of the other amplifier and the shared clock
 * and reset of the RCC (the initialization and the deinitialization of one amplifier do not reset the other one).
 *
 * \note Limitations of the register emulation (RegMem registers are plain memory):
 *       - The comparator output CALOUT follows the trimming code in the hardware. It is emulated by the HW model
 *         of RegMem (UtOpAmp_HwModel_Comparator: CALOUT is set while the trimming code of the pair selected by
 *         CALSEL is below a threshold given by the test). The model is evaluated after every store, not while the
 *         module waits - the waits are measured with the cycle counter of the Dwt module, which is mocked: the
 *         tests move a simulated clock (UtOpAmp_Advance_Time) and call OpAmp_Task (the code is written at the call
 *         after the time has elapsed, not before).
 *       - A register bit which the hardware would not keep (read-back mismatch) is created by the HW models of
 *         RegMem (UtOpAmp_HwModel_xxxNotKept), which clear the bit after every store.
 *       - The factory trimming values and the reset state of the registers are not present after RegMem_Reset(),
 *         tests preset the values they need; the reset of the peripheral by RCC is a mocked call.
 *       - Every test case is executed in its own process (CTest), the run-time data of the module start from the
 *         reset state in every test.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "OpAmp_Port.h"                     /* Module under test              */
#include "OpAmp.h"                          /* Private constants of the module */
#include "OpAmp_Reg.h"                      /* Register access of the module  */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockDwt_Port.h"                   /* DWT module mock                */
#include "Stm32.h"                          /* OPAMP registers definition     */
/* ============================= TYPEDEFS =================================== */

#if defined(OPAMP1)

/** \brief Case of a pin list: the item, its pin and the raw value of the selection field of the register */
typedef struct
{
    uint32_t      Item;     /**< Enumerator of the pin list                               */
    gpio_PortId_t PortId;   /**< Port of the pin, GPIO_PORT_CNT for an item without a pin */
    gpio_PinId_t  PinId;    /**< Pin of the port, GPIO_PIN_ID_CNT for an item without a pin */
    uint32_t      SelValue; /**< Raw value of the selection field in OPAMPx_CSR           */
}   utOpAmp_PinCase_t;


/** \brief Case of a gain: the gain, the mode which it belongs to and the raw value of the field PGA_GAIN */
typedef struct
{
    opAmp_Gain_t Gain;     /**< Gain                                   */
    opAmp_Mode_t Mode;     /**< PGA mode of the gain                   */
    uint32_t     CodeBits; /**< Raw value of the field PGA_GAIN        */
}   utOpAmp_GainCase_t;

#endif /* OPAMP1 */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Instance identification used on the lines without OPAMP1 (every value is invalid there) */
#define UT_OPAMP_NO_PERIPH_ID               ( 0u )

#if defined(OPAMP1)

/** Mask of the fields of OPAMP1_CSR which the configuration of the module writes */
#define UT_OPAMP_CSR_CONFIG_MASK            ( OPAMP_CSR_VPSEL    | \
                                              OPAMP_CSR_VMSEL    | \
                                              OPAMP_CSR_PGGAIN   | \
                                              OPAMP_CSR_OPAHSM   | \
                                              OPAMP_CSR_USERTRIM | \
                                              OPAMP_CSR_OPAMPxEN )

/** Mask of the bits of OPAMP1_CSR which the calibration changes */
#define UT_OPAMP_CSR_CAL_MASK               ( OPAMP_CSR_CALON | OPAMP_CSR_CALSEL )

/** Pattern of OPAMP1_CSR which a function must not change where it rejects a request */
#define UT_OPAMP_CSR_SENTINEL               ( 0x12345678u )

/** Pattern of OPAMP1_CSR with the amplifier disabled and every other bit of the configuration set */
#define UT_OPAMP_CSR_SET_DISABLED           ( 0x7FFFFFFEu )

/** Count of the codes of one differential pair (the trial code of the first step is the middle) */
#define UT_OPAMP_CODE_CNT                   ( 32u )

/** Highest trimming code of one pair */
#define UT_OPAMP_CODE_MAX                   ( 31u )

/** Trimming code which does not fit the five-bit field */
#define UT_OPAMP_CODE_INVALID               ( 32u )

/** Trimming codes of the normal mode preset as the factory values (the hardware loads them, RegMem does not) */
#define UT_OPAMP_FACTORY_NMOS               ( 11u )
#define UT_OPAMP_FACTORY_PMOS               ( 10u )

/** Trimming codes of the high-speed mode preset as the factory values */
#define UT_OPAMP_FACTORY_HS_NMOS            ( 13u )
#define UT_OPAMP_FACTORY_HS_PMOS            ( 12u )

/** Trimming codes of the application used by the tests */
#define UT_OPAMP_APP_NMOS                   ( 7u )
#define UT_OPAMP_APP_PMOS                   ( 21u )

/** Trimming codes of the application for the high-speed mode */
#define UT_OPAMP_APP_HS_NMOS                ( 3u )
#define UT_OPAMP_APP_HS_PMOS                ( 25u )

/** Register value of OPAMP1_OTR with the given codes */
#define UT_OPAMP_OTR( NMOS, PMOS )          ( ( (uint32_t)( NMOS ) << OPAMP_OTR_TRIMOFFSETN_Pos ) | \
                                              ( (uint32_t)( PMOS ) << OPAMP_OTR_TRIMOFFSETP_Pos ) )

/** Register value of OPAMP1_HSOTR with the given codes */
#define UT_OPAMP_HSOTR( NMOS, PMOS )        ( ( (uint32_t)( NMOS ) << OPAMP_HSOTR_TRIMHSOFFSETN_Pos ) | \
                                              ( (uint32_t)( PMOS ) << OPAMP_HSOTR_TRIMHSOFFSETP_Pos ) )

/** Default start-up time of the amplifier, in microseconds */
#define UT_OPAMP_START_UP_US                ( 4u )

/** Time to verify one trimming code of the calibration (tOFFTRIMmax, RM0433 29.3.5), in microseconds */
#define UT_OPAMP_SETTLE_US                  ( 1000u )

/** Start-up time of the test of the measured wait, in microseconds */
#define UT_OPAMP_WAIT_TIME_US               ( 2500u )

/** Longest start-up time accepted by the module, in microseconds */
#define UT_OPAMP_TIME_MAX_US                ( 1000000u )

/** Start-up time beyond the longest accepted, in microseconds */
#define UT_OPAMP_TIME_TOO_LONG_US           ( 1000001u )

/** Count of the calls of the task made without time passing */
#define UT_OPAMP_MANY_CALLS                 ( 50u )

/** Upper bound of the calls of the task in the loops which wait for the end of a calibration */
#define UT_OPAMP_TASK_LIMIT                 ( 200u )

/** Size of the log of the calls of Gpio_Init */
#define UT_OPAMP_GPIO_LOG_MAX               ( 8u )

/** Size of the log of the trial codes of the calibration */
#define UT_OPAMP_TRIAL_LOG_MAX              ( 32u )

/** Bit position of the differential pair in an entry of the log of the trial codes */
#define UT_OPAMP_TRIAL_PAIR_POS             ( 8u )

/** Value which marks "no code seen yet" in the HW model */
#define UT_OPAMP_NO_CODE                    ( 0xFFFFu )

/** Entry of the log of the trial codes */
#define UT_OPAMP_TRIAL( PAIR, CODE )        ( ( (uint32_t)( PAIR ) << UT_OPAMP_TRIAL_PAIR_POS ) | (uint32_t)( CODE ) )

/** Threshold of the comparator model for which no code resets the flag */
#define UT_OPAMP_THRESHOLD_NEVER            ( 32u )

/** Threshold of the comparator model of the NMOS pair in the test of the trial sequence */
#define UT_OPAMP_SEQ_THRESHOLD              ( 10u )

/** Trial codes of the binary search for the threshold 10 (first the middle, then narrower ranges) */
#define UT_OPAMP_SEQ_TRIAL_1                ( 16u )
#define UT_OPAMP_SEQ_TRIAL_2                ( 8u )
#define UT_OPAMP_SEQ_TRIAL_3                ( 12u )
#define UT_OPAMP_SEQ_TRIAL_4                ( 10u )
#define UT_OPAMP_SEQ_TRIAL_5                ( 9u )

/** Count of the trial codes of the NMOS pair for the threshold 10 */
#define UT_OPAMP_SEQ_TRIAL_CNT              ( 5u )

/** Count of the cases of the gain list */
#define UT_OPAMP_GAIN_CASE_CNT              ( 8u )

/** Index of the case INP0 / INM0 in the pin cases */
#define UT_OPAMP_CASE_FIRST                 ( 0u )

/** Index of the case INM1 in the pin cases of the inverting input (the non-inverting input has one pin) */
#define UT_OPAMP_CASE_SECOND                ( 1u )

/** Index of the case without a pin (DAC output) in the pin cases of the non-inverting input */
#define UT_OPAMP_PLUS_CASE_NO_PIN           ( 1u )

/** Index of the case without a pin (internal feedback) in the pin cases of the inverting input */
#define UT_OPAMP_MINUS_CASE_NO_PIN          ( 2u )

/** Count of the calls of Gpio_Init of an initialization with the default configuration (INP0, INM0, output) */
#define UT_OPAMP_DEFAULT_GPIO_CNT           ( 3u )

/** Count of the calls of Gpio_Init when two pins are configured */
#define UT_OPAMP_TWO_PINS                   ( 2u )

/** Offset of the pin case of the pin list for the output (the list has one pin) */
#define UT_OPAMP_OUT_CASE                   ( 0u )

/** Item of the non-inverting input list of a pin case */
#define UT_OPAMP_PLUS( IDX )                ( (opAmp_InputPlus_t)utOpAmp_PlusCaseLut[ IDX ].Item )

/** Item of the inverting input list of a pin case */
#define UT_OPAMP_MINUS( IDX )               ( (opAmp_InputMinus_t)utOpAmp_MinusCaseLut[ IDX ].Item )

/** Item of the output pin list */
#define UT_OPAMP_OUT_PIN                    ( (opAmp_OutputPin_t)utOpAmp_OutCaseLut[ UT_OPAMP_OUT_CASE ].Item )

/** Register protocol: writes a trimming code of the instance 1 */
#define UT_OPAMP_SET_CODE( SPEED, PAIR, CODE )  OpAmp_Reg_Set_TrimCode( OPAMP_PERIPH_1, SPEED, PAIR, CODE )

/** Register protocol: writes the enable bit with the read-back verification */
#define UT_OPAMP_VERIFY_ENABLE( PERIPH, REG )   OpAmp_Reg_Set_Verified( PERIPH, \
                                                                      REG, \
                                                                      OPAMP_CSR_OPAMPxEN, \
                                                                      OPAMP_CSR_OPAMPxEN )

/** Value of the enable state which is not in the list of the states */
#define UT_OPAMP_STATE_INVALID              ( 2u )

/** Count of the calls of Gpio_Init of the test of three failing pin functions */
#define UT_OPAMP_GPIO_FAIL_CNT              ( 3u )

/** Mask of the fields of OPAMPx_CSR which the reset of the control register clears (other amplifier in use) */
#define UT_OPAMP_CSR_RESET_MASK             ( OPAMP_CSR_OPAMPxEN | \
                                              OPAMP_CSR_FORCEVP  | \
                                              OPAMP_CSR_VPSEL    | \
                                              OPAMP_CSR_VMSEL    | \
                                              OPAMP_CSR_OPAHSM   | \
                                              OPAMP_CSR_CALON    | \
                                              OPAMP_CSR_CALSEL   | \
                                              OPAMP_CSR_PGGAIN   | \
                                              OPAMP_CSR_USERTRIM )

#if defined(OPAMP2)

/** Item of the non-inverting input list of a pin case of OPAMP2 */
#define UT_OPAMP2_PLUS( IDX )               ( (opAmp_InputPlus_t)utOpAmp_Plus2CaseLut[ IDX ].Item )

/** Item of the inverting input list of a pin case of OPAMP2 */
#define UT_OPAMP2_MINUS( IDX )              ( (opAmp_InputMinus_t)utOpAmp_Minus2CaseLut[ IDX ].Item )

/** Item of the output pin list of OPAMP2 */
#define UT_OPAMP2_OUT_PIN                   ( (opAmp_OutputPin_t)utOpAmp_Out2CaseLut[ UT_OPAMP_OUT_CASE ].Item )

#endif /* OPAMP2 */

#endif /* OPAMP1 */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(OPAMP1)

static void             UtOpAmp_Expect_InitClock    ( void );
static void             UtOpAmp_Expect_Deinit       ( void );
static void             UtOpAmp_Set_Model           ( regMem_ModelCallback_t model );
static void             UtOpAmp_Reset_Log           ( void );
static gpio_RequestState_t UtOpAmp_GpioInitStub     ( gpio_Config_t * gpioConfig, int callCnt );
static dwt_RequestState_t UtOpAmp_DwtGetStateStub   ( dwt_FunctionState_t * state, int callCnt );
static dwt_CounterValue_t UtOpAmp_DwtGetCycleStub   ( int callCnt );
static dwt_RequestState_t UtOpAmp_DwtElapsedStub    ( dwt_CounterValue_t startCycle,
                                                      dwt_Time_us_t *    elapsed,
                                                      int                callCnt );
static void             UtOpAmp_Advance_Time        ( uint32_t time_us );
static void             UtOpAmp_Check_GpioLog       ( uint32_t logIdx, const utOpAmp_PinCase_t * pinCase );
static opAmp_Config_t   UtOpAmp_Get_Config          ( opAmp_Mode_t mode,
                                                      opAmp_Gain_t gain,
                                                      uint32_t     plusIdx,
                                                      uint32_t     minusIdx );
static void             UtOpAmp_Init_Module         ( const opAmp_Config_t * config );
static void             UtOpAmp_Init_Default        ( void );
static void             UtOpAmp_Run_Tasks           ( uint32_t taskCnt );
static void             UtOpAmp_Make_Ready          ( void );
static opAmp_State_t    UtOpAmp_Get_State           ( void );
static void             UtOpAmp_Check_Csr           ( uint32_t expected );
static void             UtOpAmp_Check_Getters       ( const opAmp_Config_t * config );
static void             UtOpAmp_Check_InitRejected  ( const opAmp_Config_t * config );
static void             UtOpAmp_Check_NotInitialized( void );
static void             UtOpAmp_Preset_Trimming     ( void );
static uint32_t         UtOpAmp_Run_Calibration     ( void );

static void             UtOpAmp_HwModel_Comparator  ( void );
static void             UtOpAmp_HwModel_EnableNotKept( void );
static void             UtOpAmp_HwModel_VpSelNotKept( void );
static void             UtOpAmp_HwModel_CalOnNotKept( void );

#if defined(OPAMP2)

static opAmp_Config_t   UtOpAmp_Get_Config2         ( opAmp_Mode_t mode,
                                                      opAmp_Gain_t gain,
                                                      uint32_t     plusIdx,
                                                      uint32_t     minusIdx );
static void             UtOpAmp_HwModel_VmSel2Stuck ( void );

#endif /* OPAMP2 */

#endif /* OPAMP1 */

/* ========================== LOCAL VARIABLES =============================== */

#if defined(OPAMP1)

/* Pin cases of the three pin lists (generated, the rows follow the order of the enumerators) */
#include "UtOpAmp_PinCases.inc"

/** Gain cases: the gain, its PGA mode and the raw value of the field PGA_GAIN */
static const utOpAmp_GainCase_t utOpAmp_GainCaseLut[ UT_OPAMP_GAIN_CASE_CNT ] =
{
    { OPAMP_GAIN_2       , OPAMP_MODE_PGA_NON_INVERTING, 0u                                                       },
    { OPAMP_GAIN_4       , OPAMP_MODE_PGA_NON_INVERTING, OPAMP_CSR_PGGAIN_0                                       },
    { OPAMP_GAIN_8       , OPAMP_MODE_PGA_NON_INVERTING, OPAMP_CSR_PGGAIN_1                                       },
    { OPAMP_GAIN_16      , OPAMP_MODE_PGA_NON_INVERTING, OPAMP_CSR_PGGAIN_1 | OPAMP_CSR_PGGAIN_0                  },
    { OPAMP_GAIN_MINUS_1 , OPAMP_MODE_PGA_INVERTING    , OPAMP_CSR_PGGAIN_3                                       },
    { OPAMP_GAIN_MINUS_3 , OPAMP_MODE_PGA_INVERTING    , OPAMP_CSR_PGGAIN_3 | OPAMP_CSR_PGGAIN_0                  },
    { OPAMP_GAIN_MINUS_7 , OPAMP_MODE_PGA_INVERTING    , OPAMP_CSR_PGGAIN_3 | OPAMP_CSR_PGGAIN_1                  },
    { OPAMP_GAIN_MINUS_15, OPAMP_MODE_PGA_INVERTING    , OPAMP_CSR_PGGAIN_3 | OPAMP_CSR_PGGAIN_1 | OPAMP_CSR_PGGAIN_0 },
};

/** Trial codes of the NMOS pair expected for the threshold 10 */
static const uint32_t utOpAmp_SeqTrialLut[ UT_OPAMP_SEQ_TRIAL_CNT ] =
{
    UT_OPAMP_SEQ_TRIAL_1,
    UT_OPAMP_SEQ_TRIAL_2,
    UT_OPAMP_SEQ_TRIAL_3,
    UT_OPAMP_SEQ_TRIAL_4,
    UT_OPAMP_SEQ_TRIAL_5,
};

/** Log of the calls of Gpio_Init (configuration of the pins) */
static gpio_Config_t                utOpAmp_GpioLog[ UT_OPAMP_GPIO_LOG_MAX ];

/** Count of the calls of Gpio_Init */
static uint32_t                     utOpAmp_GpioCnt;

/** Result returned by the stub of Gpio_Init */
static gpio_RequestState_t          utOpAmp_GpioResult;

/** Simulated cycle counter of the Dwt module, one cycle is one microsecond */
static volatile uint32_t            utOpAmp_NowCycle;

/** State of the simulated cycle counter of the Dwt module */
static volatile dwt_FunctionState_t utOpAmp_DwtState;

/** Threshold of the comparator model for the NMOS pair: the flag CALOUT is set while the code is below it */
static volatile uint32_t            utOpAmp_ThresholdNmos;

/** Threshold of the comparator model for the PMOS pair */
static volatile uint32_t            utOpAmp_ThresholdPmos;

/** Log of the trial codes seen by the comparator model (pair and code, see UT_OPAMP_TRIAL) */
static volatile uint32_t            utOpAmp_TrialLog[ UT_OPAMP_TRIAL_LOG_MAX ];

/** Count of the entries of the log of the trial codes */
static volatile uint32_t            utOpAmp_TrialCnt;

/** Last code of the NMOS pair seen by the comparator model */
static volatile uint32_t            utOpAmp_PrevNmos;

/** Last code of the PMOS pair seen by the comparator model */
static volatile uint32_t            utOpAmp_PrevPmos;

#endif /* OPAMP1 */

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

#if defined(OPAMP1)
    UtOpAmp_Reset_Log();
    Gpio_Init_StubWithCallback( UtOpAmp_GpioInitStub );
    utOpAmp_NowCycle = 0u;
    utOpAmp_DwtState = DWT_FUNCTION_ACTIVE;
    Dwt_Get_State_StubWithCallback( UtOpAmp_DwtGetStateStub );
    Dwt_Get_CycleCounter_StubWithCallback( UtOpAmp_DwtGetCycleStub );
    Dwt_Get_ElapsedTime_us_StubWithCallback( UtOpAmp_DwtElapsedStub );
#endif
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   OpAmp_Get_ModuleVersion() returns version of the module.
 *
 * \details Reads the module version structure (common for the lines with and without OPAMP1).
 *
 * \par Expected results
 * - Version is 1.0.0 (Major 1, Minor 0, Patch 0).
 */
void Ut_OpAmp_Get_ModuleVersion_ReturnsVersion( void )
{
    opAmp_ModuleVersion_t version = OpAmp_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* ====================== LINES WITHOUT OPAMP1 ============================== */

/**
 * \brief   Every function of a line without OPAMP1 returns the error value.
 *
 * \details Calls every public function (except the version) with sentinel values in the output parameters.
 *
 * \par Expected results
 * - Every function returns OPAMP_REQUEST_ERROR, no RCC and no GPIO function is called, the output parameters are
 *   untouched, OpAmp_Task() does nothing.
 * - Ignored on the lines with OPAMP1.
 */
void Ut_OpAmp_AllFunctions_LineWithoutOpAmp_ReturnError( void )
{
#if !defined(OPAMP1)
    opAmp_Config_t            config;
    opAmp_State_t             state         = OPAMP_STATE_CNT;
    opAmp_Mode_t              mode          = OPAMP_MODE_CNT;
    opAmp_Gain_t              gain          = OPAMP_GAIN_CNT;
    opAmp_InputPlus_t         inputPlus     = OPAMP_INPUT_PLUS_CNT;
    opAmp_InputMinus_t        inputMinus    = OPAMP_INPUT_MINUS_CNT;
    opAmp_SpeedMode_t         speedMode     = OPAMP_SPEED_CNT;
    opAmp_FunctionState_t     adcConnection = OPAMP_FUNCTION_ACTIVE;
    opAmp_FunctionState_t     lockState     = OPAMP_FUNCTION_ACTIVE;
    opAmp_CalibrationResult_t calResult     = OPAMP_CALIBRATION_CNT;
    opAmp_TrimmingSource_t    trimSource    = OPAMP_TRIM_CNT;
    opAmp_Trimming_t          trimming;
    const opAmp_PeriphId_t    periphId      = (opAmp_PeriphId_t)UT_OPAMP_NO_PERIPH_ID;

    trimming.Nmos = OPAMP_TRIM_CODE_MAX;
    trimming.Pmos = OPAMP_TRIM_CODE_MAX;

    TEST_ASSERT_EQUAL( OPAMP_PERIPH_CNT, UT_OPAMP_NO_PERIPH_ID );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Deinit( periphId ) );
    OpAmp_Task();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_PeriphActive( periphId ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_PeriphInactive( periphId ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_PeriphState( periphId, &state ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Mode( periphId, OPAMP_MODE_FOLLOWER ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Mode( periphId, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( periphId, OPAMP_GAIN_2 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Gain( periphId, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputPlus( periphId, OPAMP_INPUT_PLUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputPlus( periphId, &inputPlus ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( periphId, OPAMP_INPUT_MINUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputMinus( periphId, &inputMinus ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_SpeedMode( periphId, OPAMP_SPEED_HIGH ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_SpeedMode( periphId, &speedMode ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_AdcConnection( periphId, OPAMP_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_AdcConnection( periphId, &adcConnection ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Calibration( periphId ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_CalibrationResult( periphId, &calResult ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Trimming( periphId, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Trimming( periphId, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_TrimmingSource( periphId, OPAMP_TRIM_USER ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_TrimmingSource( periphId, &trimSource ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Lock( periphId ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_LockState( periphId, &lockState ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitInputPlusGpio( OPAMP_INPUT_PLUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitInputMinusGpio( OPAMP_INPUT_MINUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitOutputGpio( OPAMP_OUTPUT_PIN_UNUSED ) );

    TEST_ASSERT_EQUAL( OPAMP_STATE_CNT, state );
    TEST_ASSERT_EQUAL( OPAMP_MODE_CNT, mode );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_CNT, gain );
    TEST_ASSERT_EQUAL( OPAMP_INPUT_PLUS_CNT, inputPlus );
    TEST_ASSERT_EQUAL( OPAMP_INPUT_MINUS_CNT, inputMinus );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_CNT, speedMode );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_ACTIVE, adcConnection );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_ACTIVE, lockState );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_CNT, calResult );
    TEST_ASSERT_EQUAL( OPAMP_TRIM_CNT, trimSource );
    TEST_ASSERT_EQUAL_UINT8( OPAMP_TRIM_CODE_MAX, trimming.Nmos );
    TEST_ASSERT_EQUAL_UINT8( OPAMP_TRIM_CODE_MAX, trimming.Pmos );
#else
    TEST_IGNORE_MESSAGE( "MCU with OPAMP1" );
#endif
}

/* =========================== DEFAULT CONFIG =============================== */

/**
 * \brief   OpAmp_Get_DefaultConfig() fills the default configuration.
 *
 * \details Reads the default configuration, then calls the function with OPAMP_NULL_PTR.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, the standalone amplifier on the pins of the reset state (INP0, INM0, output pin), no gain,
 *   normal speed mode, ADC connection, factory trimming with zero codes, no lock, start-up time of 4 us.
 * - OPAMP_NULL_PTR pointer: OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_Get_DefaultConfig_ReturnsDefaults( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( OPAMP_PERIPH_1, config.PeriphId );
    TEST_ASSERT_EQUAL( OPAMP_MODE_STANDALONE, config.Mode );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_UNUSED, config.Gain );
    TEST_ASSERT_EQUAL( utOpAmp_PlusCaseLut[ UT_OPAMP_CASE_FIRST ].Item, config.InputPlus );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ].Item, config.InputMinus );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_NORMAL, config.SpeedMode );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_ACTIVE, config.AdcConnection );
    TEST_ASSERT_EQUAL( OPAMP_TRIM_FACTORY, config.TrimmingSource );
    TEST_ASSERT_EQUAL_UINT8( 0u, config.Trimming.Nmos );
    TEST_ASSERT_EQUAL_UINT8( 0u, config.Trimming.Pmos );
    TEST_ASSERT_EQUAL( utOpAmp_OutCaseLut[ UT_OPAMP_OUT_CASE ].Item, config.OutputPin );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_INACTIVE, config.Lock );
    TEST_ASSERT_EQUAL_UINT32( UT_OPAMP_START_UP_US, config.StartUpTimeUs );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_DefaultConfig( OPAMP_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief   OpAmp_Init() with the default configuration gives the reset state and leaves the amplifier disabled.
 *
 * \details Presets the trimming registers, initializes the module with the default configuration.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, peripheral clock activated and peripheral reset pulsed by RCC (in this order).
 * - Gpio_Init called for the pins INP0, INM0 and the output pin (in this order), analog mode without a pull.
 * - The fields of OPAMP1_CSR are zero (INP0, INM0, no gain, normal mode, factory trimming, disabled), the trimming
 *   registers are untouched, the getters return the configuration, the state is OPAMP_STATE_DISABLED.
 */
void Ut_OpAmp_Init_DefaultConfig_ResetStateAndDisabled( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    UtOpAmp_Preset_Trimming();

    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( UT_OPAMP_DEFAULT_GPIO_CNT, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_PlusCaseLut[ UT_OPAMP_CASE_FIRST ] );
    UtOpAmp_Check_GpioLog( 1u, &utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ] );
    UtOpAmp_Check_GpioLog( UT_OPAMP_TWO_PINS, &utOpAmp_OutCaseLut[ UT_OPAMP_OUT_CASE ] );

    UtOpAmp_Check_Csr( 0u );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_FACTORY_HS_NMOS, UT_OPAMP_FACTORY_HS_PMOS ), OPAMP1->HSOTR );

    UtOpAmp_Check_Getters( &config );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() writes the modes, gains and inputs of the configuration (all PGA gains).
 *
 * \details Initializes the module once per gain of the gain list with the PGA mode of the gain, the first
 *          non-inverting input and the internal feedback (non-inverting PGA) or the pin INM0 (inverting PGA).
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, VM_SEL = 10 (PGA), PGA_GAIN equal to the raw code of the gain, VP_SEL = 00, OPAEN clear.
 * - The getters return the configuration. The pin INM0 is configured for the inverting PGA only.
 */
void Ut_OpAmp_Init_PgaGains_WriteGainCodes( void )
{
#if defined(OPAMP1)
    for( uint32_t idx = 0u; UT_OPAMP_GAIN_CASE_CNT > idx; idx++ )
    {
        const utOpAmp_GainCase_t * gainCase = &utOpAmp_GainCaseLut[ idx ];
        uint32_t                   minusIdx = UT_OPAMP_MINUS_CASE_NO_PIN;
        uint32_t                   pinCnt   = UT_OPAMP_TWO_PINS;
        opAmp_Config_t             config;

        if( OPAMP_MODE_PGA_INVERTING == gainCase->Mode )
        {
            minusIdx = UT_OPAMP_CASE_FIRST;
            pinCnt   = UT_OPAMP_DEFAULT_GPIO_CNT;
        }
        else
        {
            /* The non-inverting PGA uses the internal feedback: two pins only */
        }

        config = UtOpAmp_Get_Config( gainCase->Mode, gainCase->Gain, UT_OPAMP_CASE_FIRST, minusIdx );

        UtOpAmp_Reset_Log();
        UtOpAmp_Expect_InitClock();
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

        TEST_ASSERT_EQUAL_UINT32( pinCnt, utOpAmp_GpioCnt );
        UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_1 | gainCase->CodeBits );
        UtOpAmp_Check_Getters( &config );
    }
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() configures the follower with the DAC output as the non-inverting input.
 *
 * \details Initializes the follower with the source DAC output 1 and the internal feedback.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, VP_SEL = 01, VM_SEL = 11, PGA_GAIN = 0, OPAEN clear.
 * - Gpio_Init called for the output pin only (the DAC output and the feedback have no pin).
 */
void Ut_OpAmp_Init_FollowerWithDacInput_WritesSelections( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config = UtOpAmp_Get_Config( OPAMP_MODE_FOLLOWER,
                                                OPAMP_GAIN_UNUSED,
                                                UT_OPAMP_PLUS_CASE_NO_PIN,
                                                UT_OPAMP_MINUS_CASE_NO_PIN );

    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_OutCaseLut[ UT_OPAMP_OUT_CASE ] );
    UtOpAmp_Check_Csr( OPAMP_CSR_VPSEL_0 | OPAMP_CSR_VMSEL_0 | OPAMP_CSR_VMSEL_1 );
    UtOpAmp_Check_Getters( &config );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() configures the standalone amplifier on the second pin of the inverting input.
 *
 * \details Initializes the standalone amplifier with INP0 and INM1, the output pin is left untouched.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, VP_SEL = 00, VM_SEL = 01, Gpio_Init called for the pins INP0 and INM1 only.
 */
void Ut_OpAmp_Init_StandaloneSecondMinusPin_WritesSelectionsWithoutOutputPin( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config = UtOpAmp_Get_Config( OPAMP_MODE_STANDALONE,
                                                OPAMP_GAIN_UNUSED,
                                                UT_OPAMP_CASE_FIRST,
                                                UT_OPAMP_CASE_SECOND );

    config.OutputPin = OPAMP_OUTPUT_PIN_UNUSED;

    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( UT_OPAMP_TWO_PINS, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_PlusCaseLut[ UT_OPAMP_CASE_FIRST ] );
    UtOpAmp_Check_GpioLog( 1u, &utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_SECOND ] );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_0 );
    UtOpAmp_Check_Getters( &config );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() writes the application trimming of the high-speed mode.
 *
 * \details Presets the trimming registers, initializes the high-speed mode with the application trimming.
 *
 * \note    Device errata bug AB#2323 (ES0392 Rev 15 2.12.1 "OPAMP high-speed mode must not be used", STM32H742 /
 *          H743 / H750 / H753 revision Y): signal limitations may be observed in the high-speed mode, no workaround;
 *          the module does not read the silicon revision, the application keeps the normal mode there. The test
 *          proves the register protocol of the high-speed mode only, RegMem does not emulate the signal.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, OPAHSM and USERTRIM set, OPAEN clear.
 * - OPAMP1_HSOTR holds the codes of the configuration, OPAMP1_OTR is untouched.
 * - OpAmp_Get_Trimming() returns the codes, OpAmp_Get_TrimmingSource() the application trimming.
 */
void Ut_OpAmp_Init_HighSpeedWithAppTrimming_WritesHsotr( void )
{
#if defined(OPAMP1)
    opAmp_Config_t   config;
    opAmp_Trimming_t trimming;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.SpeedMode      = OPAMP_SPEED_HIGH;
    config.TrimmingSource = OPAMP_TRIM_USER;
    config.Trimming.Nmos  = UT_OPAMP_APP_HS_NMOS;
    config.Trimming.Pmos  = UT_OPAMP_APP_HS_PMOS;
    UtOpAmp_Preset_Trimming();

    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    UtOpAmp_Check_Csr( OPAMP_CSR_OPAHSM | OPAMP_CSR_USERTRIM );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_APP_HS_NMOS, UT_OPAMP_APP_HS_PMOS ), OPAMP1->HSOTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_APP_HS_NMOS, trimming.Nmos );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_APP_HS_PMOS, trimming.Pmos );
    UtOpAmp_Check_Getters( &config );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() with the factory trimming leaves the trimming registers untouched.
 *
 * \details Presets the trimming registers and initializes with the factory trimming and codes, which would not
 *          fit the field (the codes are not used for the factory trimming).
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, both trimming registers keep the preset values, USERTRIM clear.
 */
void Ut_OpAmp_Init_FactoryTrimming_LeavesTrimmingRegisters( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.Trimming.Nmos = UT_OPAMP_CODE_INVALID;
    config.Trimming.Pmos = UT_OPAMP_CODE_INVALID;
    UtOpAmp_Preset_Trimming();

    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    UtOpAmp_Check_Csr( 0u );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_FACTORY_HS_NMOS, UT_OPAMP_FACTORY_HS_PMOS ), OPAMP1->HSOTR );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() rejects an OPAMP_NULL_PTR pointer and items out of the lists.
 *
 * \details Presets OPAMP1_CSR with a pattern, calls OpAmp_Init() with OPAMP_NULL_PTR and with every item of the
 *          configuration in turn out of its list (no RCC and no GPIO call is expected).
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, the register keeps the pattern, no pin is configured, the module stays
 *   uninitialized.
 */
void Ut_OpAmp_Init_InvalidItems_RejectedBeforeWrite( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    OPAMP1->CSR = UT_OPAMP_CSR_SENTINEL;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP1->CSR );

    config.PeriphId = OPAMP_PERIPH_CNT;
    UtOpAmp_Check_InitRejected( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.Mode = OPAMP_MODE_CNT;
    UtOpAmp_Check_InitRejected( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.Gain = OPAMP_GAIN_CNT;
    UtOpAmp_Check_InitRejected( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.InputPlus = OPAMP_INPUT_PLUS_UNUSED;
    UtOpAmp_Check_InitRejected( &config );
    config.InputPlus = OPAMP_INPUT_PLUS_CNT;
    UtOpAmp_Check_InitRejected( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.InputMinus = OPAMP_INPUT_MINUS_UNUSED;
    UtOpAmp_Check_InitRejected( &config );
    config.InputMinus = OPAMP_INPUT_MINUS_CNT;
    UtOpAmp_Check_InitRejected( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.SpeedMode = OPAMP_SPEED_CNT;
    UtOpAmp_Check_InitRejected( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.TrimmingSource = OPAMP_TRIM_CNT;
    UtOpAmp_Check_InitRejected( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.OutputPin = OPAMP_OUTPUT_PIN_CNT;
    UtOpAmp_Check_InitRejected( &config );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() rejects the combinations of the mode, the gain and the inverting input, which do not fit.
 *
 * \details Calls OpAmp_Init() with every combination which breaks one rule of the mode (no RCC and no GPIO call
 *          is expected): standalone with a gain or with the feedback, follower with a gain or with a pin,
 *          non-inverting PGA with a negative gain, with no gain or with a pin, inverting PGA with a positive gain,
 *          with no gain, with the pin INM1 or with the feedback.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, the register keeps the pattern, no pin is configured.
 */
void Ut_OpAmp_Init_InvalidCombinations_RejectedBeforeWrite( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    config = UtOpAmp_Get_Config( OPAMP_MODE_STANDALONE, OPAMP_GAIN_2, UT_OPAMP_CASE_FIRST, UT_OPAMP_CASE_FIRST );
    UtOpAmp_Check_InitRejected( &config );
    config = UtOpAmp_Get_Config( OPAMP_MODE_STANDALONE,
                                 OPAMP_GAIN_UNUSED,
                                 UT_OPAMP_CASE_FIRST,
                                 UT_OPAMP_MINUS_CASE_NO_PIN );
    UtOpAmp_Check_InitRejected( &config );

    config = UtOpAmp_Get_Config( OPAMP_MODE_FOLLOWER, OPAMP_GAIN_8, UT_OPAMP_CASE_FIRST, UT_OPAMP_MINUS_CASE_NO_PIN );
    UtOpAmp_Check_InitRejected( &config );
    config = UtOpAmp_Get_Config( OPAMP_MODE_FOLLOWER, OPAMP_GAIN_UNUSED, UT_OPAMP_CASE_FIRST, UT_OPAMP_CASE_FIRST );
    UtOpAmp_Check_InitRejected( &config );

    config = UtOpAmp_Get_Config( OPAMP_MODE_PGA_NON_INVERTING,
                                 OPAMP_GAIN_MINUS_1,
                                 UT_OPAMP_CASE_FIRST,
                                 UT_OPAMP_MINUS_CASE_NO_PIN );
    UtOpAmp_Check_InitRejected( &config );
    config = UtOpAmp_Get_Config( OPAMP_MODE_PGA_NON_INVERTING,
                                 OPAMP_GAIN_UNUSED,
                                 UT_OPAMP_CASE_FIRST,
                                 UT_OPAMP_MINUS_CASE_NO_PIN );
    UtOpAmp_Check_InitRejected( &config );
    config = UtOpAmp_Get_Config( OPAMP_MODE_PGA_NON_INVERTING, OPAMP_GAIN_4, UT_OPAMP_CASE_FIRST, UT_OPAMP_CASE_FIRST );
    UtOpAmp_Check_InitRejected( &config );

    config = UtOpAmp_Get_Config( OPAMP_MODE_PGA_INVERTING, OPAMP_GAIN_16, UT_OPAMP_CASE_FIRST, UT_OPAMP_CASE_FIRST );
    UtOpAmp_Check_InitRejected( &config );
    config = UtOpAmp_Get_Config( OPAMP_MODE_PGA_INVERTING,
                                 OPAMP_GAIN_UNUSED,
                                 UT_OPAMP_CASE_FIRST,
                                 UT_OPAMP_CASE_FIRST );
    UtOpAmp_Check_InitRejected( &config );
    config = UtOpAmp_Get_Config( OPAMP_MODE_PGA_INVERTING,
                                 OPAMP_GAIN_MINUS_3,
                                 UT_OPAMP_CASE_FIRST,
                                 UT_OPAMP_CASE_SECOND );
    UtOpAmp_Check_InitRejected( &config );
    config = UtOpAmp_Get_Config( OPAMP_MODE_PGA_INVERTING,
                                 OPAMP_GAIN_MINUS_3,
                                 UT_OPAMP_CASE_FIRST,
                                 UT_OPAMP_MINUS_CASE_NO_PIN );
    UtOpAmp_Check_InitRejected( &config );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() rejects the requests which the hardware cannot carry out and invalid times and codes.
 *
 * \details Calls OpAmp_Init() with the ADC connection removed, with a lock request, with
 *          a start-up time beyond the longest accepted and with a trimming code out of the field for the
 *          application trimming (NMOS and PMOS). The longest accepted start-up time is accepted.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR for the invalid ones, the register keeps the pattern, no pin is configured.
 * - OPAMP_REQUEST_OK for the start-up time of exactly the longest accepted time.
 */
void Ut_OpAmp_Init_InvalidRequestsTimesAndCodes_RejectedBeforeWrite( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.AdcConnection = OPAMP_FUNCTION_INACTIVE;
    UtOpAmp_Check_InitRejected( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.Lock = OPAMP_FUNCTION_ACTIVE;
    UtOpAmp_Check_InitRejected( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.StartUpTimeUs  = UT_OPAMP_TIME_TOO_LONG_US;
    UtOpAmp_Check_InitRejected( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.TrimmingSource = OPAMP_TRIM_USER;
    config.Trimming.Nmos  = UT_OPAMP_CODE_INVALID;
    UtOpAmp_Check_InitRejected( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.TrimmingSource = OPAMP_TRIM_USER;
    config.Trimming.Pmos  = UT_OPAMP_CODE_INVALID;
    UtOpAmp_Check_InitRejected( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.StartUpTimeUs  = UT_OPAMP_TIME_MAX_US;
    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() fails when the peripheral clock cannot be activated.
 *
 * \details RCC reports an error for the clock activation, so the peripheral is deinitialized.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, no pin configured, RCC called for the deinitialization (reset pulse, clock off),
 *   the module stays uninitialized.
 */
void Ut_OpAmp_Init_ClockFails_ReturnsErrorAndDeinitializes( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_ERROR );
    UtOpAmp_Expect_Deinit();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() fails when the reset of the peripheral cannot be pulsed.
 *
 * \details RCC reports an error for the reset release.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, no pin configured, the deinitialization follows, the module stays uninitialized.
 */
void Ut_OpAmp_Init_ResetFails_ReturnsErrorAndDeinitializes( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_ERROR );
    UtOpAmp_Expect_Deinit();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() fails when a pin cannot be configured.
 *
 * \details The GPIO stub reports an error for the first pin.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, only the first pin was tried, the register keeps its preset value, the deinitialization
 *   follows, the module stays uninitialized.
 */
void Ut_OpAmp_Init_GpioFails_ReturnsErrorAndDeinitializes( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    OPAMP1->CSR        = UT_OPAMP_CSR_SENTINEL;
    utOpAmp_GpioResult = GPIO_REQUEST_ERROR;

    UtOpAmp_Expect_InitClock();
    UtOpAmp_Expect_Deinit();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP1->CSR );
    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() fails when a selection does not read back as written.
 *
 * \details The HW model clears a bit of the field VP_SEL after every store (a selection which the hardware
 *          does not keep); the configuration selects the DAC output, which needs that bit.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, the deinitialization follows, the module stays uninitialized.
 */
void Ut_OpAmp_Init_SelectionNotKept_ReturnsErrorAndDeinitializes( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config = UtOpAmp_Get_Config( OPAMP_MODE_STANDALONE,
                                                OPAMP_GAIN_UNUSED,
                                                UT_OPAMP_PLUS_CASE_NO_PIN,
                                                UT_OPAMP_CASE_FIRST );

    UtOpAmp_Set_Model( UtOpAmp_HwModel_VpSelNotKept );
    UtOpAmp_Expect_InitClock();
    UtOpAmp_Expect_Deinit();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );

    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ============================ DEINITIALIZATION ============================ */

/**
 * \brief   OpAmp_Deinit() resets the peripheral and the module returns to the uninitialized state.
 *
 * \details Initializes the module, enables the amplifier, deinitializes it.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, RCC called in the order: reset active, reset inactive, clock off.
 * - Every getter and setter returns OPAMP_REQUEST_ERROR afterwards (module not initialized).
 */
void Ut_OpAmp_Deinit_Initialized_ResetsAndDisablesClock( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    UtOpAmp_Make_Ready();

    UtOpAmp_Expect_Deinit();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Deinit( OPAMP_PERIPH_1 ) );

    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Deinit() rejects an invalid instance and reports an RCC error.
 *
 * \details Calls the function with an instance out of the list (no RCC call is expected), then with an RCC
 *          which fails to pulse the reset.
 *
 * \par Expected results
 * - Invalid instance: OPAMP_REQUEST_ERROR without any RCC call.
 * - RCC error: OPAMP_REQUEST_ERROR, all three RCC functions are still called, the module is uninitialized.
 */
void Ut_OpAmp_Deinit_InvalidInstanceAndRccError_ReturnError( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Deinit( OPAMP_PERIPH_CNT ) );

    Rcc_Set_ResetActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_ERROR );
    Rcc_Set_ResetInactive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Deinit( OPAMP_PERIPH_1 ) );

    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ================================ CONTROL ================================= */

/**
 * \brief   OpAmp_Set_PeriphActive() enables the amplifier and OpAmp_Task() ends the start-up.
 *
 * \details Initializes the module with the default configuration (4 us start-up), enables the amplifier and calls
 *          the task while the simulated clock runs.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, OPAEN set, the state is OPAMP_STATE_STARTING (also for a call of the task at once) until
 *   the start-up time has elapsed, then OPAMP_STATE_READY at the next call of the task.
 */
void Ut_OpAmp_Set_PeriphActive_Initialized_StartsAndBecomesReady( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_OPAMPxEN, OPAMP1->CSR & OPAMP_CSR_OPAMPxEN );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );

    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );

    UtOpAmp_Advance_Time( UT_OPAMP_START_UP_US - 1u );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );

    UtOpAmp_Advance_Time( 1u );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The start-up wait is measured in time: it does not depend on the count or the period of the calls.
 *
 * \details Initializes three times with other start-up times (2.5 ms, 4 us, no start-up time), enables the
 *          amplifier and calls the task very often without time passing, then moves the simulated clock.
 *
 * \par Expected results
 * - Many calls of the task do not end the start-up. The state is ready at the first call after the whole time
 *   (2500 us, 4 us), a wait of 0 us ends at the first call of the task. The start of the wait is the value of
 *   the cycle counter at the enable: time spent before the enable does not count.
 */
void Ut_OpAmp_Task_StartUpTime_FollowsTimeNotCallCount( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.StartUpTimeUs  = UT_OPAMP_WAIT_TIME_US;
    UtOpAmp_Init_Module( &config );
    UtOpAmp_Advance_Time( UT_OPAMP_WAIT_TIME_US );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    UtOpAmp_Run_Tasks( UT_OPAMP_MANY_CALLS );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );
    UtOpAmp_Advance_Time( UT_OPAMP_WAIT_TIME_US - 1u );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );
    UtOpAmp_Advance_Time( 1u );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphInactive( OPAMP_PERIPH_1 ) );
    config.StartUpTimeUs  = UT_OPAMP_START_UP_US;
    UtOpAmp_Init_Module( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    UtOpAmp_Run_Tasks( UT_OPAMP_MANY_CALLS );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );
    UtOpAmp_Advance_Time( UT_OPAMP_START_UP_US );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphInactive( OPAMP_PERIPH_1 ) );
    config.StartUpTimeUs  = 0u;
    UtOpAmp_Init_Module( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() fails when the cycle counter of the Dwt module does not run, a stopped counter holds a wait.
 *
 * \details Sets the simulated counter to inactive, calls OpAmp_Init() with the default configuration. Then
 *          initializes with a running counter, enables the amplifier, stops the counter and calls the task.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, the register keeps the pattern, no pin is configured, no clock call is made.
 * - With the counter stopped after the enable, the start-up never ends (the wait is not cut short).
 */
void Ut_OpAmp_Init_CycleCounterNotRunning_ReturnsErrorWritesNothing( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    utOpAmp_DwtState = DWT_FUNCTION_INACTIVE;
    UtOpAmp_Check_InitRejected( &config );

    utOpAmp_DwtState = DWT_FUNCTION_ACTIVE;
    UtOpAmp_Init_Module( &config );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    utOpAmp_DwtState = DWT_FUNCTION_INACTIVE;
    UtOpAmp_Advance_Time( UT_OPAMP_WAIT_TIME_US );
    UtOpAmp_Run_Tasks( UT_OPAMP_MANY_CALLS );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_PeriphActive() of an enabled amplifier changes nothing.
 *
 * \details Enables the amplifier, waits until it is ready, enables it again.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, the state stays OPAMP_STATE_READY (the start-up does not restart).
 */
void Ut_OpAmp_Set_PeriphActive_Enabled_KeepsState( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    UtOpAmp_Make_Ready();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_PeriphActive() of a module which is not initialized returns an error.
 *
 * \details Presets OPAMP1_CSR with a pattern and calls the function (and OpAmp_Set_PeriphInactive()).
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR for both, the register keeps the pattern.
 */
void Ut_OpAmp_Set_PeriphActive_NotInitialized_ReturnsError( void )
{
#if defined(OPAMP1)
    OPAMP1->CSR = UT_OPAMP_CSR_SENTINEL;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_PeriphInactive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_PeriphActive( OPAMP_PERIPH_CNT ) );

    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP1->CSR );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_PeriphActive() reports an enable bit which does not read back as set.
 *
 * \details The HW model clears OPAEN after every store.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, OPAEN is clear, the state is OPAMP_STATE_DISABLED.
 */
void Ut_OpAmp_Set_PeriphActive_EnableNotKept_ReturnsError( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_EnableNotKept );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & OPAMP_CSR_OPAMPxEN );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_PeriphInactive() disables the amplifier.
 *
 * \details Enables the amplifier, waits until it is ready, disables it, then calls the task.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, OPAEN clear, the state is OPAMP_STATE_DISABLED and stays so after a call of the task, the
 *   configuration (here the non-default speed mode) is kept.
 */
void Ut_OpAmp_Set_PeriphInactive_Enabled_DisablesAndKeepsConfiguration( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_HIGH ) );
    UtOpAmp_Make_Ready();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphInactive( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & OPAMP_CSR_OPAMPxEN );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_OPAHSM, OPAMP1->CSR & OPAMP_CSR_OPAHSM );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_PeriphInactive() reports an enable bit which does not read back as cleared.
 *
 * \details Enables the amplifier, then the HW model sets OPAEN after every store and the amplifier is disabled.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_Set_PeriphInactive_DisableNotKept_ReturnsError( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_EnableNotKept );
    OPAMP1->CSR = UT_OPAMP_CSR_SET_DISABLED;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphInactive( OPAMP_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Get_PeriphState() reports the state of the amplifier.
 *
 * \details Reads the state of a disabled amplifier, of one enabled outside of the module (a direct write of
 *          OPAEN), and with invalid parameters.
 *
 * \par Expected results
 * - OPAMP_STATE_DISABLED for the disabled amplifier, OPAMP_STATE_READY for the one enabled outside of the module.
 * - OPAMP_NULL_PTR pointer and invalid instance: OPAMP_REQUEST_ERROR, the output stays unchanged.
 */
void Ut_OpAmp_Get_PeriphState_DisabledExternalAndInvalid_ReturnsState( void )
{
#if defined(OPAMP1)
    opAmp_State_t state = OPAMP_STATE_CNT;

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, state );

    OPAMP1->CSR = OPAMP_CSR_OPAMPxEN;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, state );

    state = OPAMP_STATE_CNT;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_PeriphState( OPAMP_PERIPH_CNT, &state ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_CNT, state );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Task() of a module which is not initialized does nothing.
 *
 * \details Presets OPAMP1_CSR with a pattern and calls the task.
 *
 * \par Expected results
 * - The register keeps the pattern.
 */
void Ut_OpAmp_Task_NotInitialized_DoesNothing( void )
{
#if defined(OPAMP1)
    OPAMP1->CSR = UT_OPAMP_CSR_SENTINEL;

    UtOpAmp_Run_Tasks( UT_OPAMP_MANY_CALLS );

    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP1->CSR );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ================================ MODE ==================================== */

/**
 * \brief   OpAmp_Set_Mode() changes the mode and sets the dependent items to their defaults.
 *
 * \details Starts from the standalone amplifier and steps through the follower, the non-inverting PGA (with a gain
 *          change), the inverting PGA and back to the standalone amplifier.
 *
 * \par Expected results
 * - Follower: VM_SEL = 11, no gain. Non-inverting PGA: VM_SEL = 10, gain 2 (the lowest gain), after the gain 8
 *   the same mode keeps the gain. Inverting PGA: VM_SEL = 10, gain -1, the pin INM0 configured. Standalone: VM_SEL
 *   = 00, no gain, the pin INM0 configured.
 * - OpAmp_Get_Mode(), OpAmp_Get_Gain() and OpAmp_Get_InputMinus() return the new values.
 */
void Ut_OpAmp_Set_Mode_AllModes_WriteSelectionsAndDefaults( void )
{
#if defined(OPAMP1)
    opAmp_Mode_t       mode       = OPAMP_MODE_CNT;
    opAmp_Gain_t       gain       = OPAMP_GAIN_CNT;
    opAmp_InputMinus_t inputMinus = OPAMP_INPUT_MINUS_CNT;

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_FOLLOWER ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_0 | OPAMP_CSR_VMSEL_1 );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_FOLLOWER, mode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_UNUSED, gain );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &inputMinus ) );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_MINUS_CASE_NO_PIN ].Item, inputMinus );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_NON_INVERTING ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_1 );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_2, gain );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_8 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_NON_INVERTING ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_8, gain );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_INVERTING ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_3 );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ] );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_MINUS_1, gain );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &inputMinus ) );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ].Item, inputMinus );

    UtOpAmp_Reset_Log();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_STANDALONE ) );
    UtOpAmp_Check_Csr( 0u );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ] );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_STANDALONE, mode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_UNUSED, gain );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_Mode() with the present mode changes nothing.
 *
 * \details Initializes the standalone amplifier on the second inverting pin, requests the standalone mode again.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, VM_SEL stays 01 (the pin INM1), no pin is configured.
 */
void Ut_OpAmp_Set_Mode_PresentMode_ChangesNothing( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config = UtOpAmp_Get_Config( OPAMP_MODE_STANDALONE,
                                                OPAMP_GAIN_UNUSED,
                                                UT_OPAMP_CASE_FIRST,
                                                UT_OPAMP_CASE_SECOND );

    UtOpAmp_Init_Module( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_STANDALONE ) );

    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_0 );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_Mode() rejects an enabled amplifier, a module which is not initialized and an invalid mode.
 *
 * \details Calls the function before the initialization, with an invalid mode and with an enabled amplifier.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, OPAMP1_CSR is not changed.
 */
void Ut_OpAmp_Set_Mode_EnabledNotInitializedInvalid_ReturnError( void )
{
#if defined(OPAMP1)
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_FOLLOWER ) );

    UtOpAmp_Init_Default();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_CNT ) );
    UtOpAmp_Check_Csr( 0u );

    UtOpAmp_Make_Ready();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_FOLLOWER ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_OPAMPxEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_Mode() reports a pin which cannot be configured and writes nothing then.
 *
 * \details The GPIO stub reports an error, the inverting PGA needs the pin INM0.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, OPAMP1_CSR is not changed.
 */
void Ut_OpAmp_Set_Mode_GpioFails_ReturnsErrorWithoutWrite( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    utOpAmp_GpioResult = GPIO_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_INVERTING ) );

    UtOpAmp_Check_Csr( 0u );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Get_Mode() decodes the mode from the registers.
 *
 * \details Writes the fields VM_SEL and PGA_GAIN directly and reads the mode (standalone for both pin
 *          selections, follower, PGA with the gain bit 3 clear and set); invalid parameters.
 *
 * \par Expected results
 * - Standalone, standalone, follower, non-inverting PGA, inverting PGA.
 * - OPAMP_NULL_PTR pointer, invalid instance and a module which is not initialized: OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_Get_Mode_RegisterPatterns_ReturnsMode( void )
{
#if defined(OPAMP1)
    opAmp_Mode_t mode = OPAMP_MODE_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );

    UtOpAmp_Init_Default();

    OPAMP1->CSR = 0u;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_STANDALONE, mode );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_0;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_STANDALONE, mode );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_0 | OPAMP_CSR_VMSEL_1;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_FOLLOWER, mode );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_1;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_PGA_NON_INVERTING, mode );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_3;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_PGA_INVERTING, mode );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Mode( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Mode( OPAMP_PERIPH_CNT, &mode ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ================================ GAIN ==================================== */

/**
 * \brief   OpAmp_Set_Gain() writes the code of every gain in the PGA mode of the gain.
 *
 * \details Sets the PGA mode of every gain of the list, sets the gain and reads it back.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, the field PGA_GAIN equals the raw code of the gain, OpAmp_Get_Gain() returns the gain.
 */
void Ut_OpAmp_Set_Gain_AllGains_WriteGainCodes( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();

    for( uint32_t idx = 0u; UT_OPAMP_GAIN_CASE_CNT > idx; idx++ )
    {
        const utOpAmp_GainCase_t * gainCase = &utOpAmp_GainCaseLut[ idx ];
        opAmp_Gain_t               gain     = OPAMP_GAIN_CNT;

        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, gainCase->Mode ) );
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Gain( OPAMP_PERIPH_1, gainCase->Gain ) );

        TEST_ASSERT_EQUAL_HEX32( gainCase->CodeBits, OPAMP1->CSR & OPAMP_CSR_PGGAIN );
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
        TEST_ASSERT_EQUAL( gainCase->Gain, gain );
    }
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_Gain() rejects a gain of the other PGA mode, no gain, an enabled amplifier and an invalid gain.
 *
 * \details Calls the function in the standalone mode (no PGA), with a gain which does not belong to the present
 *          PGA mode, with the items "no gain" and out of the list, and with an enabled amplifier.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, the field PGA_GAIN is not changed.
 */
void Ut_OpAmp_Set_Gain_WrongModeEnabledInvalid_ReturnError( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_2 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_MINUS_1 ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_NON_INVERTING ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_MINUS_15 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_CNT ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_1 );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_INVERTING ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_16 ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_3 );

    UtOpAmp_Make_Ready();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_MINUS_7 ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_3 | OPAMP_CSR_OPAMPxEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Get_Gain() decodes the gain from the registers.
 *
 * \details Writes the field PGA_GAIN directly: a code of the filtering node (not part of the module) in a PGA mode,
 *          a code in the standalone mode (no PGA), invalid parameters.
 *
 * \par Expected results
 * - The code of the filtering node: OPAMP_REQUEST_ERROR, the output stays unchanged.
 * - The standalone mode: OPAMP_GAIN_UNUSED whatever the code is.
 * - OPAMP_NULL_PTR pointer, invalid instance and a module which is not initialized: OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_Get_Gain_UnknownCodeAndStandalone_ReturnsErrorAndUnused( void )
{
#if defined(OPAMP1)
    opAmp_Gain_t gain = OPAMP_GAIN_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );

    UtOpAmp_Init_Default();

    OPAMP1->CSR = OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_2;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_CNT, gain );

    OPAMP1->CSR = OPAMP_CSR_PGGAIN_2 | OPAMP_CSR_PGGAIN_0;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_UNUSED, gain );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Gain( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Gain( OPAMP_PERIPH_CNT, &gain ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ============================= NON-INVERTING INPUT ======================== */

/**
 * \brief   OpAmp_Set_InputPlus() selects every source of the list and configures its pin.
 *
 * \details Selects the pin INP0 and the DAC output of OPAMP1, reads the selection back.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, VP_SEL equals the raw value of the case, Gpio_Init called once for a pin (analog mode,
 *   no pull) and not for the DAC output, OpAmp_Get_InputPlus() returns the item.
 */
void Ut_OpAmp_Set_InputPlus_AllItems_WriteSelectionAndConfigurePin( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();

    for( uint32_t idx = 0u; ( sizeof( utOpAmp_PlusCaseLut ) / sizeof( utOpAmp_PinCase_t ) ) > idx; idx++ )
    {
        const utOpAmp_PinCase_t * pinCase = &utOpAmp_PlusCaseLut[ idx ];
        opAmp_InputPlus_t         item    = OPAMP_INPUT_PLUS_CNT;

        UtOpAmp_Reset_Log();
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_InputPlus( OPAMP_PERIPH_1, (opAmp_InputPlus_t)pinCase->Item ) );

        TEST_ASSERT_EQUAL_HEX32( pinCase->SelValue, OPAMP1->CSR & OPAMP_CSR_VPSEL );
        if( GPIO_PORT_CNT > pinCase->PortId )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
            UtOpAmp_Check_GpioLog( 0u, pinCase );
        }
        else
        {
            TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
        }

        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, &item ) );
        TEST_ASSERT_EQUAL( pinCase->Item, item );
    }
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_InputPlus() rejects an enabled amplifier, an item out of the list and a pin which fails.
 *
 * \details Initializes the amplifier with the DAC output, calls the function with the items "unused" and out of the
 *          list, with an invalid instance, with the pin INP0 which the GPIO stub cannot configure and with an enabled
 *          amplifier.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, VP_SEL keeps the DAC output.
 */
void Ut_OpAmp_Set_InputPlus_EnabledInvalidGpioFails_ReturnError( void )
{
#if defined(OPAMP1)
    const opAmp_InputPlus_t pin    = UT_OPAMP_PLUS( UT_OPAMP_CASE_FIRST );
    opAmp_Config_t          config = UtOpAmp_Get_Config( OPAMP_MODE_STANDALONE,
                                                         OPAMP_GAIN_UNUSED,
                                                         UT_OPAMP_PLUS_CASE_NO_PIN,
                                                         UT_OPAMP_CASE_FIRST );

    UtOpAmp_Init_Module( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputPlus( OPAMP_PERIPH_1, OPAMP_INPUT_PLUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputPlus( OPAMP_PERIPH_1, OPAMP_INPUT_PLUS_CNT ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputPlus( OPAMP_PERIPH_CNT, pin ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VPSEL_0 );

    utOpAmp_GpioResult = GPIO_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputPlus( OPAMP_PERIPH_1, pin ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VPSEL_0 );

    utOpAmp_GpioResult = GPIO_REQUEST_OK;
    UtOpAmp_Make_Ready();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputPlus( OPAMP_PERIPH_1, pin ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VPSEL_0 | OPAMP_CSR_OPAMPxEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Get_InputPlus() decodes the selection from the register.
 *
 * \details Writes VP_SEL directly (the reserved values 10 and 11 too) and reads the source; invalid parameters.
 *
 * \par Expected results
 * - The item of the list for the values 00 and 01, OPAMP_REQUEST_ERROR for the reserved values (output
 *   unchanged).
 * - OPAMP_NULL_PTR pointer, invalid instance and a module which is not initialized: OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_Get_InputPlus_RegisterPatterns_ReturnsItemOrError( void )
{
#if defined(OPAMP1)
    opAmp_InputPlus_t item = OPAMP_INPUT_PLUS_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, &item ) );

    UtOpAmp_Init_Default();

    OPAMP1->CSR = 0u;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( utOpAmp_PlusCaseLut[ UT_OPAMP_CASE_FIRST ].Item, item );

    OPAMP1->CSR = OPAMP_CSR_VPSEL_0;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( utOpAmp_PlusCaseLut[ UT_OPAMP_PLUS_CASE_NO_PIN ].Item, item );

    item        = OPAMP_INPUT_PLUS_CNT;
    OPAMP1->CSR = OPAMP_CSR_VPSEL_1;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( OPAMP_INPUT_PLUS_CNT, item );

    OPAMP1->CSR = OPAMP_CSR_VPSEL_0 | OPAMP_CSR_VPSEL_1;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( OPAMP_INPUT_PLUS_CNT, item );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputPlus( OPAMP_PERIPH_CNT, &item ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ============================== INVERTING INPUT =========================== */

/**
 * \brief   OpAmp_Set_InputMinus() selects the pins of the standalone amplifier.
 *
 * \details Selects the pin INM1 and then the pin INM0 of the standalone amplifier, reads the selection back.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, VM_SEL = 01 and 00, the pin configured in analog mode, OpAmp_Get_InputMinus() returns the
 *   item. The internal feedback is rejected (OPAMP_REQUEST_ERROR, no register change).
 */
void Ut_OpAmp_Set_InputMinus_Standalone_SelectsPins( void )
{
#if defined(OPAMP1)
    opAmp_InputMinus_t item = OPAMP_INPUT_MINUS_CNT;

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Set_InputMinus( OPAMP_PERIPH_1, UT_OPAMP_MINUS( UT_OPAMP_CASE_SECOND ) ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_0 );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_SECOND ] );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_SECOND ].Item, item );

    UtOpAmp_Reset_Log();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Set_InputMinus( OPAMP_PERIPH_1, UT_OPAMP_MINUS( UT_OPAMP_CASE_FIRST ) ) );
    UtOpAmp_Check_Csr( 0u );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ] );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ].Item, item );

    UtOpAmp_Reset_Log();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( OPAMP_PERIPH_1, OPAMP_INPUT_MINUS_FEEDBACK ) );
    UtOpAmp_Check_Csr( 0u );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_InputMinus() accepts only the feedback in the follower and the non-inverting PGA.
 *
 * \details In the follower and in the non-inverting PGA selects the internal feedback and the pins.
 *
 * \par Expected results
 * - The feedback: OPAMP_REQUEST_OK, no register change, no pin configured, OpAmp_Get_InputMinus() returns the
 *   feedback.
 * - A pin: OPAMP_REQUEST_ERROR, no register change, no pin configured.
 */
void Ut_OpAmp_Set_InputMinus_FollowerAndNonInvertingPga_AcceptFeedbackOnly( void )
{
#if defined(OPAMP1)
    const opAmp_Mode_t modeLut[] = { OPAMP_MODE_FOLLOWER, OPAMP_MODE_PGA_NON_INVERTING };

    UtOpAmp_Init_Default();

    for( uint32_t idx = 0u; ( sizeof( modeLut ) / sizeof( opAmp_Mode_t ) ) > idx; idx++ )
    {
        opAmp_InputMinus_t item   = OPAMP_INPUT_MINUS_CNT;
        uint32_t           csrVal = OPAMP1->CSR;

        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, modeLut[ idx ] ) );
        UtOpAmp_Reset_Log();
        csrVal = OPAMP1->CSR;

        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_InputMinus( OPAMP_PERIPH_1, OPAMP_INPUT_MINUS_FEEDBACK ) );
        TEST_ASSERT_EQUAL_HEX32( csrVal, OPAMP1->CSR );
        TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
        TEST_ASSERT_EQUAL( OPAMP_INPUT_MINUS_FEEDBACK, item );

        TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                           OpAmp_Set_InputMinus( OPAMP_PERIPH_1, UT_OPAMP_MINUS( UT_OPAMP_CASE_FIRST ) ) );
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                           OpAmp_Set_InputMinus( OPAMP_PERIPH_1, UT_OPAMP_MINUS( UT_OPAMP_CASE_SECOND ) ) );
        TEST_ASSERT_EQUAL_HEX32( csrVal, OPAMP1->CSR );
        TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    }
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_InputMinus() accepts only the pin INM0 in the inverting PGA.
 *
 * \details In the inverting PGA selects the pin INM0 (the signal input), the pin INM1 and the feedback.
 *
 * \par Expected results
 * - The pin INM0: OPAMP_REQUEST_OK, the pin configured, VM_SEL stays 10 (PGA).
 * - The pin INM1 and the feedback: OPAMP_REQUEST_ERROR, nothing configured.
 */
void Ut_OpAmp_Set_InputMinus_InvertingPga_AcceptsInm0Only( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_INVERTING ) );
    UtOpAmp_Reset_Log();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Set_InputMinus( OPAMP_PERIPH_1, UT_OPAMP_MINUS( UT_OPAMP_CASE_SECOND ) ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( OPAMP_PERIPH_1, OPAMP_INPUT_MINUS_FEEDBACK ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Set_InputMinus( OPAMP_PERIPH_1, UT_OPAMP_MINUS( UT_OPAMP_CASE_FIRST ) ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_3 );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ] );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_InputMinus() rejects an enabled amplifier, an item out of the list and a failing pin.
 *
 * \details Calls the function with the items "unused" and out of the list, with a pin the GPIO stub cannot
 *          configure, and with an enabled amplifier.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, VM_SEL is not changed.
 */
void Ut_OpAmp_Set_InputMinus_EnabledInvalidGpioFails_ReturnError( void )
{
#if defined(OPAMP1)
    const opAmp_InputMinus_t second = UT_OPAMP_MINUS( UT_OPAMP_CASE_SECOND );

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( OPAMP_PERIPH_1, OPAMP_INPUT_MINUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( OPAMP_PERIPH_1, OPAMP_INPUT_MINUS_CNT ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( OPAMP_PERIPH_CNT, second ) );
    UtOpAmp_Check_Csr( 0u );

    utOpAmp_GpioResult = GPIO_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( OPAMP_PERIPH_1, second ) );
    UtOpAmp_Check_Csr( 0u );

    utOpAmp_GpioResult = GPIO_REQUEST_OK;
    UtOpAmp_Make_Ready();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_InputMinus( OPAMP_PERIPH_1, second ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_OPAMPxEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Get_InputMinus() decodes the source of every mode.
 *
 * \details Writes VM_SEL directly and reads the source (both pins of the standalone amplifier, the pin INM0 of
 *          the inverting PGA, the feedback of the follower and of the non-inverting PGA); invalid parameters.
 *
 * \par Expected results
 * - INM0, INM1, INM0 (inverting PGA), the feedback, the feedback.
 * - OPAMP_NULL_PTR pointer, invalid instance and a module which is not initialized: OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_Get_InputMinus_RegisterPatterns_ReturnsItem( void )
{
#if defined(OPAMP1)
    opAmp_InputMinus_t item = OPAMP_INPUT_MINUS_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );

    UtOpAmp_Init_Default();

    OPAMP1->CSR = 0u;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ].Item, item );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_0;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_SECOND ].Item, item );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_3;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_FIRST ].Item, item );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_1;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( OPAMP_INPUT_MINUS_FEEDBACK, item );

    OPAMP1->CSR = OPAMP_CSR_VMSEL_0 | OPAMP_CSR_VMSEL_1;
    item        = OPAMP_INPUT_MINUS_CNT;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &item ) );
    TEST_ASSERT_EQUAL( OPAMP_INPUT_MINUS_FEEDBACK, item );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_InputMinus( OPAMP_PERIPH_CNT, &item ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ============================== SPEED MODE ================================ */

/**
 * \brief   OpAmp_Set_SpeedMode() switches OPAHSM and OpAmp_Get_SpeedMode() reads it.
 *
 * \details Selects the high-speed mode and the normal mode on a disabled amplifier.
 *
 * \note    Device errata bug AB#2323 (ES0392 Rev 15 2.12.1 "OPAMP high-speed mode must not be used", STM32H742 /
 *          H743 / H750 / H753 revision Y): signal limitations may be observed in the high-speed mode, no workaround;
 *          the module does not read the silicon revision, the application keeps the normal mode there. The test
 *          proves the register protocol of the high-speed mode only, RegMem does not emulate the signal.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, OPAHSM set and clear, OpAmp_Get_SpeedMode() returns the mode.
 */
void Ut_OpAmp_Set_SpeedMode_Disabled_WritesBitAndReadsBack( void )
{
#if defined(OPAMP1)
    opAmp_SpeedMode_t speedMode = OPAMP_SPEED_CNT;

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_HIGH ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_OPAHSM );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, &speedMode ) );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_HIGH, speedMode );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_NORMAL ) );
    UtOpAmp_Check_Csr( 0u );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, &speedMode ) );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_NORMAL, speedMode );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The speed mode functions reject an enabled amplifier, an invalid mode, OPAMP_NULL_PTR and no initialization.
 *
 * \details Calls the functions before the initialization, with an invalid mode, with OPAMP_NULL_PTR and with an enabled
 *          amplifier.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, OPAHSM is not changed.
 */
void Ut_OpAmp_SpeedMode_EnabledInvalidNotInitialized_ReturnError( void )
{
#if defined(OPAMP1)
    opAmp_SpeedMode_t speedMode = OPAMP_SPEED_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_HIGH ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, &speedMode ) );

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_CNT ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    UtOpAmp_Check_Csr( 0u );

    UtOpAmp_Make_Ready();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_HIGH ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_OPAMPxEN );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, &speedMode ) );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_NORMAL, speedMode );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ======================== ADC CONNECTION AND LOCK ========================= */

/**
 * \brief   The ADC connection is permanent: only the active state is accepted and reported.
 *
 * \details Sets the connection active and inactive, reads it, calls the functions with invalid parameters and
 *          before the initialization.
 *
 * \par Expected results
 * - Active: OPAMP_REQUEST_OK, inactive: OPAMP_REQUEST_ERROR, OpAmp_Get_AdcConnection() returns the active state.
 * - Before the initialization, OPAMP_NULL_PTR pointer and invalid instance: OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_AdcConnection_ActiveOnly_AcceptedAndReported( void )
{
#if defined(OPAMP1)
    opAmp_FunctionState_t adcConnection = OPAMP_FUNCTION_INACTIVE;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_AdcConnection( OPAMP_PERIPH_1, OPAMP_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_AdcConnection( OPAMP_PERIPH_1, &adcConnection ) );

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_AdcConnection( OPAMP_PERIPH_1, OPAMP_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_AdcConnection( OPAMP_PERIPH_1, OPAMP_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_AdcConnection( OPAMP_PERIPH_CNT, OPAMP_FUNCTION_ACTIVE ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_AdcConnection( OPAMP_PERIPH_1, &adcConnection ) );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_ACTIVE, adcConnection );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_AdcConnection( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_AdcConnection( OPAMP_PERIPH_CNT, &adcConnection ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The amplifier has no lock: both lock functions return the error value without any action.
 *
 * \details Calls OpAmp_Set_Lock() and OpAmp_Get_LockState() with an initialized amplifier and presets the output.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR for both, OPAMP1_CSR and the output parameter are unchanged.
 */
void Ut_OpAmp_Lock_NoHardwareLock_ReturnError( void )
{
#if defined(OPAMP1)
    opAmp_FunctionState_t lockState = OPAMP_FUNCTION_ACTIVE;

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Lock( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_LockState( OPAMP_PERIPH_1, &lockState ) );

    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_ACTIVE, lockState );
    UtOpAmp_Check_Csr( 0u );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ================================ TRIMMING ================================ */

/**
 * \brief   OpAmp_Set_Trimming() and OpAmp_Get_Trimming() work on the register of the present speed mode.
 *
 * \details Writes the codes of the application in the normal mode and in the high-speed mode (also on an enabled
 *          amplifier), reads them back, presets the registers with the factory codes.
 *
 * \par Expected results
 * - Normal mode: OPAMP1_OTR holds the codes, OPAMP1_HSOTR is untouched. High-speed mode: the other way.
 * - OpAmp_Get_Trimming() returns the codes of the register of the present mode (factory codes included).
 */
void Ut_OpAmp_Trimming_BothSpeedModes_UseRegisterOfTheMode( void )
{
#if defined(OPAMP1)
    opAmp_Trimming_t trimming;

    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_FACTORY_NMOS, trimming.Nmos );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_FACTORY_PMOS, trimming.Pmos );

    trimming.Nmos = UT_OPAMP_APP_NMOS;
    trimming.Pmos = UT_OPAMP_APP_PMOS;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_APP_NMOS, UT_OPAMP_APP_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_FACTORY_HS_NMOS, UT_OPAMP_FACTORY_HS_PMOS ), OPAMP1->HSOTR );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_HIGH ) );
    UtOpAmp_Make_Ready();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_FACTORY_HS_NMOS, trimming.Nmos );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_FACTORY_HS_PMOS, trimming.Pmos );

    trimming.Nmos = UT_OPAMP_APP_HS_NMOS;
    trimming.Pmos = UT_OPAMP_APP_HS_PMOS;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_APP_NMOS, UT_OPAMP_APP_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_APP_HS_NMOS, UT_OPAMP_APP_HS_PMOS ), OPAMP1->HSOTR );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The trimming functions reject invalid parameters and a module which is not initialized.
 *
 * \details Calls the functions before the initialization, with codes out of the five-bit field (NMOS and PMOS),
 *          with OPAMP_NULL_PTR and with an invalid instance.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, the trimming registers are not changed.
 */
void Ut_OpAmp_Trimming_InvalidParametersNotInitialized_ReturnError( void )
{
#if defined(OPAMP1)
    opAmp_Trimming_t trimming;

    trimming.Nmos = UT_OPAMP_APP_NMOS;
    trimming.Pmos = UT_OPAMP_APP_PMOS;
    UtOpAmp_Preset_Trimming();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );

    UtOpAmp_Init_Default();

    trimming.Nmos = UT_OPAMP_CODE_INVALID;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Trimming( OPAMP_PERIPH_1, &trimming ) );
    trimming.Nmos = UT_OPAMP_APP_NMOS;
    trimming.Pmos = UT_OPAMP_CODE_INVALID;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Trimming( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Trimming( OPAMP_PERIPH_CNT, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Trimming( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Trimming( OPAMP_PERIPH_CNT, &trimming ) );

    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_FACTORY_HS_NMOS, UT_OPAMP_FACTORY_HS_PMOS ), OPAMP1->HSOTR );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_TrimmingSource() switches USERTRIM and OpAmp_Get_TrimmingSource() reads it.
 *
 * \details Selects the application trimming and the factory trimming on a disabled and on an enabled amplifier,
 *          calls the functions with invalid parameters and before the initialization.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, USERTRIM set and clear, the getter returns the source.
 * - An invalid source, OPAMP_NULL_PTR pointer, invalid instance and a module which is not initialized:
 *   OPAMP_REQUEST_ERROR.
 */
void Ut_OpAmp_TrimmingSource_SwitchesUserTrim( void )
{
#if defined(OPAMP1)
    opAmp_TrimmingSource_t source = OPAMP_TRIM_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_TrimmingSource( OPAMP_PERIPH_1, OPAMP_TRIM_USER ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_TrimmingSource( OPAMP_PERIPH_1, &source ) );

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_TrimmingSource( OPAMP_PERIPH_1, OPAMP_TRIM_USER ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_USERTRIM );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_TrimmingSource( OPAMP_PERIPH_1, &source ) );
    TEST_ASSERT_EQUAL( OPAMP_TRIM_USER, source );

    UtOpAmp_Make_Ready();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_TrimmingSource( OPAMP_PERIPH_1, OPAMP_TRIM_FACTORY ) );
    UtOpAmp_Check_Csr( OPAMP_CSR_OPAMPxEN );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_TrimmingSource( OPAMP_PERIPH_1, &source ) );
    TEST_ASSERT_EQUAL( OPAMP_TRIM_FACTORY, source );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_TrimmingSource( OPAMP_PERIPH_1, OPAMP_TRIM_CNT ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_TrimmingSource( OPAMP_PERIPH_CNT, OPAMP_TRIM_USER ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_TrimmingSource( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_TrimmingSource( OPAMP_PERIPH_CNT, &source ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ============================== CALIBRATION =============================== */

/**
 * \brief   The calibration finds the lowest trimming code at which the comparator output is reset (all codes).
 *
 * \details For every threshold of the comparator model from 0 to 31 (the NMOS pair gets the threshold, the PMOS pair
 *          the complementary one) runs the calibration of the normal mode to its end by calling the task.
 *
 * \par Expected results
 * - OpAmp_Set_Calibration() returns OPAMP_REQUEST_OK with the state OPAMP_STATE_CALIBRATING, the calibration ends
 *   within the bounded count of calls with OPAMP_STATE_READY and the result OPAMP_CALIBRATION_DONE.
 * - OPAMP1_OTR holds the thresholds as the codes of the NMOS and PMOS pair, OPAMP1_HSOTR is untouched, CALON and
 *   CALSEL are clear, the trimming source is the application trimming (USERTRIM set).
 */
void Ut_OpAmp_Set_Calibration_AllThresholds_FindsCodes( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;
    opAmp_Trimming_t          trimming;

    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );

    for( uint32_t threshold = 0u; UT_OPAMP_CODE_CNT > threshold; threshold++ )
    {
        utOpAmp_ThresholdNmos = threshold;
        utOpAmp_ThresholdPmos = UT_OPAMP_CODE_MAX - threshold;

        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
        TEST_ASSERT_EQUAL( OPAMP_STATE_CALIBRATING, UtOpAmp_Get_State() );
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
        TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_RUNNING, result );

        TEST_ASSERT_LESS_THAN_UINT32( UT_OPAMP_TASK_LIMIT, UtOpAmp_Run_Calibration() );

        TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
        TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_DONE, result );

        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );
        TEST_ASSERT_EQUAL_UINT8( threshold, trimming.Nmos );
        TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_CODE_MAX - threshold, trimming.Pmos );
        TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_FACTORY_HS_NMOS, UT_OPAMP_FACTORY_HS_PMOS ), OPAMP1->HSOTR );
        TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & UT_OPAMP_CSR_CAL_MASK );
        TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_USERTRIM, OPAMP1->CSR & OPAMP_CSR_USERTRIM );
    }
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The calibration follows the procedure of the reference manual (binary search, reference voltages).
 *
 * \details Runs the calibration with the threshold 10 for the NMOS pair and records the trial codes seen by the
 *          comparator model; checks CALON and CALSEL while the search runs.
 *
 * \par Expected results
 * - The trial codes of the NMOS pair are 16, 8, 12, 10, 9 (each step halves the range of the codes), CALON is set
 *   and CALSEL = 11 during the search of the NMOS pair, CALSEL = 01 during the search of the PMOS pair.
 * - The first trial code of the PMOS pair (threshold 10 too) is 16 again, the result is the code 10 for both pairs.
 */
void Ut_OpAmp_Set_Calibration_TrialCodes_FollowBinarySearch( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );
    utOpAmp_ThresholdNmos = UT_OPAMP_SEQ_THRESHOLD;
    utOpAmp_ThresholdPmos = UT_OPAMP_SEQ_THRESHOLD;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_CALON | OPAMP_CSR_CALSEL, OPAMP1->CSR & UT_OPAMP_CSR_CAL_MASK );
    TEST_ASSERT_LESS_THAN_UINT32( UT_OPAMP_TASK_LIMIT, UtOpAmp_Run_Calibration() );

    for( uint32_t idx = 0u; UT_OPAMP_SEQ_TRIAL_CNT > idx; idx++ )
    {
        TEST_ASSERT_EQUAL_UINT32( UT_OPAMP_TRIAL( OPAMP_PAIR_NMOS, utOpAmp_SeqTrialLut[ idx ] ),
                                  utOpAmp_TrialLog[ idx ] );
    }

    TEST_ASSERT_EQUAL_UINT32( UT_OPAMP_TRIAL( OPAMP_PAIR_PMOS, UT_OPAMP_SEQ_TRIAL_1 ),
                              utOpAmp_TrialLog[ UT_OPAMP_SEQ_TRIAL_CNT ] );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_SEQ_THRESHOLD, UT_OPAMP_SEQ_THRESHOLD ), OPAMP1->OTR );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The calibration waits 50 us per trimming code: a new trial code is written at the call after the wait.
 *
 * \details Starts the calibration, calls the task without time passing and after 49 us and 1 us more, and reads
 *          the trimming field of the NMOS pair.
 *
 * \par Expected results
 * - After the start the first trial code (16) is in the register, it is still 16 after many calls of the task
 *   and after 49 us, the call after 50 us evaluates the comparator output and writes the next trial code (8 for
 *   the threshold 10).
 */
void Ut_OpAmp_Set_Calibration_SettlingWait_FollowsTimeOfTheCode( void )
{
#if defined(OPAMP1)
    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );
    utOpAmp_ThresholdNmos = UT_OPAMP_SEQ_THRESHOLD;
    utOpAmp_ThresholdPmos = UT_OPAMP_SEQ_THRESHOLD;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_SEQ_TRIAL_1 << OPAMP_OTR_TRIMOFFSETN_Pos, OPAMP1->OTR & OPAMP_OTR_TRIMOFFSETN );

    UtOpAmp_Run_Tasks( UT_OPAMP_MANY_CALLS );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_SEQ_TRIAL_1 << OPAMP_OTR_TRIMOFFSETN_Pos, OPAMP1->OTR & OPAMP_OTR_TRIMOFFSETN );
    TEST_ASSERT_EQUAL( OPAMP_STATE_CALIBRATING, UtOpAmp_Get_State() );

    UtOpAmp_Advance_Time( UT_OPAMP_SETTLE_US - 1u );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_SEQ_TRIAL_1 << OPAMP_OTR_TRIMOFFSETN_Pos, OPAMP1->OTR & OPAMP_OTR_TRIMOFFSETN );
    TEST_ASSERT_EQUAL( OPAMP_STATE_CALIBRATING, UtOpAmp_Get_State() );

    UtOpAmp_Advance_Time( 1u );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_SEQ_TRIAL_2 << OPAMP_OTR_TRIMOFFSETN_Pos, OPAMP1->OTR & OPAMP_OTR_TRIMOFFSETN );
    TEST_ASSERT_EQUAL( OPAMP_STATE_CALIBRATING, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The calibration of the high-speed mode trims the high-speed register.
 *
 * \details Selects the high-speed mode, enables the amplifier, runs the calibration (thresholds 5 and 20).
 *
 * \note    Device errata bug AB#2323 (ES0392 Rev 15 2.12.1 "OPAMP high-speed mode must not be used", STM32H742 /
 *          H743 / H750 / H753 revision Y): signal limitations may be observed in the high-speed mode, no workaround;
 *          the module does not read the silicon revision, the application keeps the normal mode there. The test
 *          proves the register protocol of the high-speed mode only, RegMem does not emulate the signal.
 *
 * \par Expected results
 * - OPAMP_CALIBRATION_DONE, OPAMP1_HSOTR holds the codes 5 and 20, OPAMP1_OTR is untouched, the codes of
 *   OpAmp_Get_Trimming() are those of the high-speed mode.
 */
void Ut_OpAmp_Set_Calibration_HighSpeedMode_TrimsHighSpeedRegister( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;
    opAmp_Trimming_t          trimming;

    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_HIGH ) );
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );
    utOpAmp_ThresholdNmos = UT_OPAMP_APP_HS_NMOS;
    utOpAmp_ThresholdPmos = UT_OPAMP_APP_HS_PMOS;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_LESS_THAN_UINT32( UT_OPAMP_TASK_LIMIT, UtOpAmp_Run_Calibration() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_DONE, result );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_APP_HS_NMOS, UT_OPAMP_APP_HS_PMOS ), OPAMP1->HSOTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_APP_HS_NMOS, trimming.Nmos );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_APP_HS_PMOS, trimming.Pmos );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   A failing calibration restores the trimming registers and the trimming source.
 *
 * \details Presets the registers, selects the factory trimming, runs the calibration with a comparator which
 *          never resets the flag (NMOS pair), then once with a flag which is never reset for the PMOS pair only.
 *
 * \par Expected results
 * - The result is OPAMP_CALIBRATION_FAILED, the state is OPAMP_STATE_READY, the trimming registers hold the preset
 *   codes again, USERTRIM is clear (the source of the start), CALON and CALSEL are clear.
 * - A failure of the PMOS pair (after the NMOS pair was found) restores the codes of the NMOS pair too.
 */
void Ut_OpAmp_Set_Calibration_NoCodeResetsFlag_FailsAndRestores( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;

    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );

    utOpAmp_ThresholdNmos = UT_OPAMP_THRESHOLD_NEVER;
    utOpAmp_ThresholdPmos = UT_OPAMP_SEQ_THRESHOLD;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_LESS_THAN_UINT32( UT_OPAMP_TASK_LIMIT, UtOpAmp_Run_Calibration() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_FAILED, result );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & ( UT_OPAMP_CSR_CAL_MASK | OPAMP_CSR_USERTRIM ) );

    utOpAmp_ThresholdNmos = UT_OPAMP_SEQ_THRESHOLD;
    utOpAmp_ThresholdPmos = UT_OPAMP_THRESHOLD_NEVER;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_LESS_THAN_UINT32( UT_OPAMP_TASK_LIMIT, UtOpAmp_Run_Calibration() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_FAILED, result );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & ( UT_OPAMP_CSR_CAL_MASK | OPAMP_CSR_USERTRIM ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   A failing calibration restores the application trimming source.
 *
 * \details Selects the application trimming, writes application codes, runs a calibration which fails.
 *
 * \par Expected results
 * - OPAMP_CALIBRATION_FAILED, the codes and USERTRIM (the source of the start) are restored.
 */
void Ut_OpAmp_Set_Calibration_FailsWithAppTrimming_RestoresSource( void )
{
#if defined(OPAMP1)
    opAmp_Trimming_t          trimming;
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;

    UtOpAmp_Init_Default();
    trimming.Nmos = UT_OPAMP_APP_NMOS;
    trimming.Pmos = UT_OPAMP_APP_PMOS;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_TrimmingSource( OPAMP_PERIPH_1, OPAMP_TRIM_USER ) );
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );
    utOpAmp_ThresholdNmos = UT_OPAMP_THRESHOLD_NEVER;
    utOpAmp_ThresholdPmos = UT_OPAMP_THRESHOLD_NEVER;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_LESS_THAN_UINT32( UT_OPAMP_TASK_LIMIT, UtOpAmp_Run_Calibration() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_FAILED, result );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_APP_NMOS, UT_OPAMP_APP_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_USERTRIM, OPAMP1->CSR & OPAMP_CSR_USERTRIM );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Set_Calibration() needs an initialized amplifier which is enabled and has started up.
 *
 * \details Calls the function before the initialization, with a disabled amplifier, during the start-up and
 *          during a running calibration.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, the calibration bits stay clear, the result of the module stays "none" until
 *   a calibration was started.
 */
void Ut_OpAmp_Set_Calibration_NotReady_ReturnsError( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Calibration( OPAMP_PERIPH_CNT ) );

    UtOpAmp_Init_Default();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_NONE, result );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & ( UT_OPAMP_CSR_CAL_MASK | OPAMP_CSR_USERTRIM ) );

    UtOpAmp_Advance_Time( UT_OPAMP_START_UP_US );
    UtOpAmp_Run_Tasks( 1u );
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );
    utOpAmp_ThresholdNmos = UT_OPAMP_SEQ_THRESHOLD;
    utOpAmp_ThresholdPmos = UT_OPAMP_SEQ_THRESHOLD;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   During a calibration the trimming cannot be changed and disabling the amplifier abandons it.
 *
 * \details Starts a calibration, calls the trimming functions, then disables the amplifier.
 *
 * \par Expected results
 * - OpAmp_Set_Trimming() and OpAmp_Set_TrimmingSource() return OPAMP_REQUEST_ERROR, OpAmp_Get_Trimming() works.
 * - OpAmp_Set_PeriphInactive() returns OPAMP_REQUEST_OK, the result is OPAMP_CALIBRATION_FAILED, the trimming
 *   registers hold the preset codes, CALON, CALSEL and USERTRIM are clear, OPAEN is clear, the state is
 *   OPAMP_STATE_DISABLED.
 */
void Ut_OpAmp_Set_Calibration_DuringRun_TrimmingLockedAndDisableAbandons( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;
    opAmp_Trimming_t          trimming;

    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_Comparator );
    utOpAmp_ThresholdNmos = UT_OPAMP_SEQ_THRESHOLD;
    utOpAmp_ThresholdPmos = UT_OPAMP_SEQ_THRESHOLD;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );

    trimming.Nmos = UT_OPAMP_APP_NMOS;
    trimming.Pmos = UT_OPAMP_APP_PMOS;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_TrimmingSource( OPAMP_PERIPH_1, OPAMP_TRIM_FACTORY ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphInactive( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_FAILED, result );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & ( UT_OPAMP_CSR_CAL_MASK | OPAMP_CSR_USERTRIM | OPAMP_CSR_OPAMPxEN ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The calibration is not started when the calibration mode is not kept by the hardware.
 *
 * \details The HW model clears CALON after every store, so the first step of the calibration fails.
 *
 * \par Expected results
 * - OpAmp_Set_Calibration() returns OPAMP_REQUEST_ERROR, the result is OPAMP_CALIBRATION_FAILED, the state is
 *   OPAMP_STATE_READY, the trimming registers and the trimming source are as before.
 */
void Ut_OpAmp_Set_Calibration_CalibrationModeNotKept_ReturnsErrorAndRestores( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;

    UtOpAmp_Init_Default();
    UtOpAmp_Preset_Trimming();
    UtOpAmp_Make_Ready();
    UtOpAmp_Set_Model( UtOpAmp_HwModel_CalOnNotKept );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_FAILED, result );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & ( UT_OPAMP_CSR_CAL_MASK | OPAMP_CSR_USERTRIM ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Get_CalibrationResult() reports the result and rejects invalid parameters.
 *
 * \details Reads the result before the initialization, after it, with OPAMP_NULL_PTR and with an invalid instance.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR before the initialization, with OPAMP_NULL_PTR and with an invalid instance.
 * - OPAMP_CALIBRATION_NONE after the initialization.
 */
void Ut_OpAmp_Get_CalibrationResult_InvalidParameters_ReturnError( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );

    UtOpAmp_Init_Default();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_NONE, result );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_CNT, &result ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ================================= PINS =================================== */

/**
 * \brief   The pin functions put the pin of an item in the analog mode and accept the items without a pin.
 *
 * \details Calls OpAmp_InitInputPlusGpio(), OpAmp_InitInputMinusGpio() and OpAmp_InitOutputGpio() with every item
 *          of the lists.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK every time, Gpio_Init called with the port and pin of the item in the analog mode without a
 *   pull (high-speed output parameters of the configuration are not relevant), not called for the DAC output and
 *   for the internal feedback.
 */
void Ut_OpAmp_InitGpio_AllItems_ConfigureAnalogPins( void )
{
#if defined(OPAMP1)
    for( uint32_t idx = 0u; ( sizeof( utOpAmp_PlusCaseLut ) / sizeof( utOpAmp_PinCase_t ) ) > idx; idx++ )
    {
        const utOpAmp_PinCase_t * pinCase = &utOpAmp_PlusCaseLut[ idx ];

        UtOpAmp_Reset_Log();
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_InitInputPlusGpio( (opAmp_InputPlus_t)pinCase->Item ) );
        if( GPIO_PORT_CNT > pinCase->PortId )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
            UtOpAmp_Check_GpioLog( 0u, pinCase );
        }
        else
        {
            TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
        }
    }

    for( uint32_t idx = 0u; ( sizeof( utOpAmp_MinusCaseLut ) / sizeof( utOpAmp_PinCase_t ) ) > idx; idx++ )
    {
        const utOpAmp_PinCase_t * pinCase = &utOpAmp_MinusCaseLut[ idx ];

        UtOpAmp_Reset_Log();
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_InitInputMinusGpio( (opAmp_InputMinus_t)pinCase->Item ) );
        if( GPIO_PORT_CNT > pinCase->PortId )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
            UtOpAmp_Check_GpioLog( 0u, pinCase );
        }
        else
        {
            TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
        }
    }

    UtOpAmp_Reset_Log();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_InitOutputGpio( UT_OPAMP_OUT_PIN ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_OutCaseLut[ UT_OPAMP_OUT_CASE ] );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The pin functions reject the items out of the lists and report a pin which cannot be configured.
 *
 * \details Calls the three functions with the items "unused" and out of the list, then with a failing GPIO stub.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, Gpio_Init is not called for the invalid items.
 */
void Ut_OpAmp_InitGpio_InvalidItemsAndGpioError_ReturnError( void )
{
#if defined(OPAMP1)
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitInputPlusGpio( OPAMP_INPUT_PLUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitInputPlusGpio( OPAMP_INPUT_PLUS_CNT ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitInputMinusGpio( OPAMP_INPUT_MINUS_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitInputMinusGpio( OPAMP_INPUT_MINUS_CNT ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitOutputGpio( OPAMP_OUTPUT_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_InitOutputGpio( OPAMP_OUTPUT_PIN_CNT ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );

    utOpAmp_GpioResult = GPIO_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_InitInputPlusGpio( UT_OPAMP_PLUS( UT_OPAMP_CASE_FIRST ) ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_InitInputMinusGpio( UT_OPAMP_MINUS( UT_OPAMP_CASE_FIRST ) ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_InitOutputGpio( UT_OPAMP_OUT_PIN ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OPAMP_GPIO_FAIL_CNT, utOpAmp_GpioCnt );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ============================ SECOND AMPLIFIER ============================ */

/**
 * \brief   OpAmp_Init() of OPAMP2 writes the register of OPAMP2 and configures the pins of OPAMP2.
 *
 * \details Presets OPAMP1_CSR with a pattern, initializes OPAMP2 as the standalone amplifier on its pins INP0 and
 *          INM0 and its output pin (OPAMP1 is not in use).
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK, peripheral clock activated and peripheral reset pulsed by RCC (no other amplifier in use).
 * - Gpio_Init called for the pins PE9, PE8 and PE7 (in this order), the fields of OPAMP2_CSR are zero, OPAMP1_CSR
 *   keeps the pattern, the getters of OPAMP2 return the configuration, OPAMP1 stays uninitialized.
 */
void Ut_OpAmp_Init_SecondAmplifier_WritesItsRegisterAndPins( void )
{
#if defined(OPAMP2)
    opAmp_Config_t config = UtOpAmp_Get_Config2( OPAMP_MODE_STANDALONE,
                                                 OPAMP_GAIN_UNUSED,
                                                 UT_OPAMP_CASE_FIRST,
                                                 UT_OPAMP_CASE_FIRST );

    OPAMP1->CSR = UT_OPAMP_CSR_SENTINEL;

    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( UT_OPAMP_DEFAULT_GPIO_CNT, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_Plus2CaseLut[ UT_OPAMP_CASE_FIRST ] );
    UtOpAmp_Check_GpioLog( 1u, &utOpAmp_Minus2CaseLut[ UT_OPAMP_CASE_FIRST ] );
    UtOpAmp_Check_GpioLog( UT_OPAMP_TWO_PINS, &utOpAmp_Out2CaseLut[ UT_OPAMP_OUT_CASE ] );

    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP2->CSR & UT_OPAMP_CSR_CONFIG_MASK );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP1->CSR );
    UtOpAmp_Check_Getters( &config );
    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}


/**
 * \brief   The input and mode functions of OPAMP2 select and decode the items of OPAMP2.
 *
 * \details Initializes OPAMP2, selects the DAC output 2 and the pin INM1 (PG1) and reads them back, then sets the
 *          inverting PGA (default inverting input: INM0 of OPAMP2).
 *
 * \par Expected results
 * - VP_SEL = 01 decodes to the DAC output 2 (not to the DAC output 1 of OPAMP1), VM_SEL = 01 to the pin PG1, the
 *   pin PG1 is configured; the inverting PGA selects the pin PE8 (VM_SEL = 10, PGA_GAIN = 1000) and configures
 *   it. OPAMP1_CSR keeps its pattern.
 */
void Ut_OpAmp_SecondAmplifier_InputsAndMode_UseItemsOfOpamp2( void )
{
#if defined(OPAMP2)
    opAmp_Config_t     config     = UtOpAmp_Get_Config2( OPAMP_MODE_STANDALONE,
                                                         OPAMP_GAIN_UNUSED,
                                                         UT_OPAMP_CASE_FIRST,
                                                         UT_OPAMP_CASE_FIRST );
    opAmp_InputPlus_t  inputPlus  = OPAMP_INPUT_PLUS_CNT;
    opAmp_InputMinus_t inputMinus = OPAMP_INPUT_MINUS_CNT;

    OPAMP1->CSR = UT_OPAMP_CSR_SENTINEL;
    UtOpAmp_Init_Module( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Set_InputPlus( OPAMP_PERIPH_2, UT_OPAMP2_PLUS( UT_OPAMP_PLUS_CASE_NO_PIN ) ) );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_VPSEL_0, OPAMP2->CSR & OPAMP_CSR_VPSEL );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputPlus( OPAMP_PERIPH_2, &inputPlus ) );
    TEST_ASSERT_EQUAL( UT_OPAMP2_PLUS( UT_OPAMP_PLUS_CASE_NO_PIN ), inputPlus );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Set_InputMinus( OPAMP_PERIPH_2, UT_OPAMP2_MINUS( UT_OPAMP_CASE_SECOND ) ) );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_VMSEL_0, OPAMP2->CSR & OPAMP_CSR_VMSEL );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_Minus2CaseLut[ UT_OPAMP_CASE_SECOND ] );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_2, &inputMinus ) );
    TEST_ASSERT_EQUAL( UT_OPAMP2_MINUS( UT_OPAMP_CASE_SECOND ), inputMinus );

    UtOpAmp_Reset_Log();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_2, OPAMP_MODE_PGA_INVERTING ) );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_VPSEL_0 | OPAMP_CSR_VMSEL_1 | OPAMP_CSR_PGGAIN_3,
                             OPAMP2->CSR & UT_OPAMP_CSR_CONFIG_MASK );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_Minus2CaseLut[ UT_OPAMP_CASE_FIRST ] );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_2, &inputMinus ) );
    TEST_ASSERT_EQUAL( UT_OPAMP2_MINUS( UT_OPAMP_CASE_FIRST ), inputMinus );

    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP1->CSR );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}


/**
 * \brief   OpAmp_Init(), OpAmp_Set_InputPlus() and OpAmp_Set_InputMinus() reject an item of the other amplifier.
 *
 * \details Calls OpAmp_Init() of OPAMP1 with the inputs and the output pin of OPAMP2 in turn and OpAmp_Init() of
 *          OPAMP2 with the inputs and the output pin of OPAMP1 (no RCC and no GPIO call is expected), then
 *          initializes OPAMP1 and selects the inputs of OPAMP2.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR every time, the registers keep their values, no pin is configured, the getters of OPAMP1
 *   return the items of the configuration.
 */
void Ut_OpAmp_ItemsOfOtherAmplifier_RejectedBeforeWrite( void )
{
#if defined(OPAMP2)
    opAmp_Config_t     config;
    opAmp_Config_t     config2    = UtOpAmp_Get_Config2( OPAMP_MODE_STANDALONE,
                                                         OPAMP_GAIN_UNUSED,
                                                         UT_OPAMP_CASE_FIRST,
                                                         UT_OPAMP_CASE_FIRST );
    opAmp_InputPlus_t  inputPlus  = OPAMP_INPUT_PLUS_CNT;
    opAmp_InputMinus_t inputMinus = OPAMP_INPUT_MINUS_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.InputPlus = UT_OPAMP2_PLUS( UT_OPAMP_CASE_FIRST );
    UtOpAmp_Check_InitRejected( &config );
    config.InputPlus = UT_OPAMP2_PLUS( UT_OPAMP_PLUS_CASE_NO_PIN );
    UtOpAmp_Check_InitRejected( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.InputMinus = UT_OPAMP2_MINUS( UT_OPAMP_CASE_SECOND );
    UtOpAmp_Check_InitRejected( &config );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.OutputPin = UT_OPAMP2_OUT_PIN;
    UtOpAmp_Check_InitRejected( &config );

    OPAMP2->CSR      = UT_OPAMP_CSR_SENTINEL;
    config           = config2;
    config.InputPlus = UT_OPAMP_PLUS( UT_OPAMP_CASE_FIRST );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );
    config            = config2;
    config.InputMinus = UT_OPAMP_MINUS( UT_OPAMP_CASE_FIRST );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );
    config           = config2;
    config.OutputPin = UT_OPAMP_OUT_PIN;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP2->CSR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );

    UtOpAmp_Init_Default();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Set_InputPlus( OPAMP_PERIPH_1, UT_OPAMP2_PLUS( UT_OPAMP_CASE_FIRST ) ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Set_InputPlus( OPAMP_PERIPH_1, UT_OPAMP2_PLUS( UT_OPAMP_PLUS_CASE_NO_PIN ) ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Set_InputMinus( OPAMP_PERIPH_1, UT_OPAMP2_MINUS( UT_OPAMP_CASE_SECOND ) ) );
    UtOpAmp_Check_Csr( 0u );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputPlus( OPAMP_PERIPH_1, &inputPlus ) );
    TEST_ASSERT_EQUAL( UT_OPAMP_PLUS( UT_OPAMP_CASE_FIRST ), inputPlus );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( OPAMP_PERIPH_1, &inputMinus ) );
    TEST_ASSERT_EQUAL( UT_OPAMP_MINUS( UT_OPAMP_CASE_FIRST ), inputMinus );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}


/**
 * \brief   The initialization and the deinitialization of one amplifier do not reset the other one (shared RCC).
 *
 * \details Initializes and enables OPAMP1, presets OPAMP2_CSR with every bit of the configuration set (amplifier
 *          disabled), initializes OPAMP2, enables and deinitializes it, deinitializes OPAMP1; then initializes
 *          OPAMP2 and OPAMP1 (preset in the same way) and deinitializes OPAMP1 and OPAMP2.
 *
 * \par Expected results
 * - An amplifier while the other one is in use: OpAmp_Init() activates the clock without a reset pulse and clears
 *   the fields of its control register which the reset clears, OpAmp_Deinit() makes no RCC call and clears the
 *   same fields (amplifier disabled); the register and the state of the other amplifier do not change.
 * - The last amplifier in use: OpAmp_Deinit() pulses the reset and disables the clock; OpAmp_Init() of an
 *   amplifier without the other one in use pulses the reset.
 */
void Ut_OpAmp_SharedClockAndReset_OtherAmplifierNotReset( void )
{
#if defined(OPAMP2)
    opAmp_Config_t config1 = UtOpAmp_Get_Config( OPAMP_MODE_STANDALONE,
                                                 OPAMP_GAIN_UNUSED,
                                                 UT_OPAMP_CASE_FIRST,
                                                 UT_OPAMP_CASE_FIRST );
    opAmp_Config_t config2 = UtOpAmp_Get_Config2( OPAMP_MODE_STANDALONE,
                                                  OPAMP_GAIN_UNUSED,
                                                  UT_OPAMP_CASE_FIRST,
                                                  UT_OPAMP_CASE_FIRST );
    opAmp_State_t  state   = OPAMP_STATE_CNT;
    uint32_t       csr1    = 0u;

    UtOpAmp_Init_Module( &config1 );
    UtOpAmp_Make_Ready();
    csr1 = OPAMP1->CSR;

    OPAMP2->CSR = UT_OPAMP_CSR_SET_DISABLED;
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config2 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP2->CSR & UT_OPAMP_CSR_RESET_MASK );
    TEST_ASSERT_EQUAL_HEX32( csr1, OPAMP1->CSR );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_2 ) );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_OPAMPxEN, OPAMP2->CSR & OPAMP_CSR_OPAMPxEN );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Deinit( OPAMP_PERIPH_2 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP2->CSR & UT_OPAMP_CSR_RESET_MASK );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_PeriphState( OPAMP_PERIPH_2, &state ) );
    TEST_ASSERT_EQUAL_HEX32( csr1, OPAMP1->CSR );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );

    UtOpAmp_Expect_Deinit();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Deinit( OPAMP_PERIPH_1 ) );

    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config2 ) );

    OPAMP1->CSR = UT_OPAMP_CSR_SET_DISABLED;
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config1 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR & UT_OPAMP_CSR_RESET_MASK );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Deinit( OPAMP_PERIPH_1 ) );
    UtOpAmp_Expect_Deinit();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Deinit( OPAMP_PERIPH_2 ) );
    UtOpAmp_Check_NotInitialized();
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}


/**
 * \brief   OpAmp_Init() fails when the control register does not take its reset value while the other amplifier
 *          is in use.
 *
 * \details Initializes OPAMP1, activates a HW model which sets a bit of the field VM_SEL of OPAMP2_CSR after every
 *          store, initializes OPAMP2.
 *
 * \par Expected results
 * - OPAMP_REQUEST_ERROR, only the clock activation of RCC is called (no reset pulse, no clock off), no pin is
 *   configured, OPAMP2 stays uninitialized, OPAMP1 stays initialized and disabled.
 */
void Ut_OpAmp_Init_SharedResetNotKept_ReturnsErrorWithoutRcc( void )
{
#if defined(OPAMP2)
    opAmp_Config_t config = UtOpAmp_Get_Config2( OPAMP_MODE_STANDALONE,
                                                 OPAMP_GAIN_UNUSED,
                                                 UT_OPAMP_CASE_FIRST,
                                                 UT_OPAMP_CASE_FIRST );
    opAmp_State_t  state  = OPAMP_STATE_CNT;

    UtOpAmp_Init_Default();

    UtOpAmp_Set_Model( UtOpAmp_HwModel_VmSel2Stuck );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_PeriphState( OPAMP_PERIPH_2, &state ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_CNT, state );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, UtOpAmp_Get_State() );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}


/**
 * \brief   The pin functions configure the pins of OPAMP2 (they accept the items of both amplifiers).
 *
 * \details Calls OpAmp_InitInputPlusGpio(), OpAmp_InitInputMinusGpio() and OpAmp_InitOutputGpio() with every item
 *          of OPAMP2.
 *
 * \par Expected results
 * - OPAMP_REQUEST_OK every time, Gpio_Init called with the port and pin of the item in the analog mode without a
 *   pull, not called for the DAC output 2 and for the internal feedback.
 */
void Ut_OpAmp_InitGpio_ItemsOfOpamp2_ConfigureAnalogPins( void )
{
#if defined(OPAMP2)
    for( uint32_t idx = 0u; ( sizeof( utOpAmp_Plus2CaseLut ) / sizeof( utOpAmp_PinCase_t ) ) > idx; idx++ )
    {
        const utOpAmp_PinCase_t * pinCase = &utOpAmp_Plus2CaseLut[ idx ];

        UtOpAmp_Reset_Log();
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_InitInputPlusGpio( (opAmp_InputPlus_t)pinCase->Item ) );
        if( GPIO_PORT_CNT > pinCase->PortId )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
            UtOpAmp_Check_GpioLog( 0u, pinCase );
        }
        else
        {
            TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
        }
    }

    for( uint32_t idx = 0u; ( sizeof( utOpAmp_Minus2CaseLut ) / sizeof( utOpAmp_PinCase_t ) ) > idx; idx++ )
    {
        const utOpAmp_PinCase_t * pinCase = &utOpAmp_Minus2CaseLut[ idx ];

        UtOpAmp_Reset_Log();
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_InitInputMinusGpio( (opAmp_InputMinus_t)pinCase->Item ) );
        if( GPIO_PORT_CNT > pinCase->PortId )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
            UtOpAmp_Check_GpioLog( 0u, pinCase );
        }
        else
        {
            TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
        }
    }

    UtOpAmp_Reset_Log();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_InitOutputGpio( UT_OPAMP2_OUT_PIN ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOpAmp_GpioCnt );
    UtOpAmp_Check_GpioLog( 0u, &utOpAmp_Out2CaseLut[ UT_OPAMP_OUT_CASE ] );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}

/* ============================ REGISTER COMPONENT ========================== */

/**
 * \brief   The generic register accessors change the right register and reject invalid identifications.
 *
 * \details Calls the accessors with valid identifications (CSR, OTR, HSOTR) and with an instance and a register
 *          out of the lists.
 *
 * \par Expected results
 * - Set / reset / read of bits and of masked values work on the register of the identification.
 * - Invalid instance or register: nothing is written, the read functions return 0.
 */
void Ut_OpAmp_Reg_Accessors_ValidAndInvalidIds_WorkOnRightRegister( void )
{
#if defined(OPAMP1)
    OPAMP1->CSR   = 0u;
    OPAMP1->OTR   = 0u;
    OPAMP1->HSOTR = 0u;

    OpAmp_Set_RegBit( OPAMP_PERIPH_1, OPAMP_REG_CSR, OPAMP_CSR_OPAHSM );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_OPAHSM, OPAMP1->CSR );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_OPAHSM, OpAmp_Get_RegBit( OPAMP_PERIPH_1, OPAMP_REG_CSR, OPAMP_CSR_OPAHSM ) );
    OpAmp_Reset_RegBit( OPAMP_PERIPH_1, OPAMP_REG_CSR, OPAMP_CSR_OPAHSM );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR );

    OpAmp_Set_RegVal( OPAMP_PERIPH_1,
                      OPAMP_REG_OTR,
                      OPAMP_OTR_TRIMOFFSETN,
                      UT_OPAMP_OTR( UT_OPAMP_APP_NMOS, UT_OPAMP_APP_PMOS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_APP_NMOS, 0u ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( UT_OPAMP_APP_NMOS, 0u ),
                             OpAmp_Get_RegVal( OPAMP_PERIPH_1, OPAMP_REG_OTR, OPAMP_OTR_TRIMOFFSETN ) );

    OpAmp_Set_RegBit( OPAMP_PERIPH_1, OPAMP_REG_HSOTR, OPAMP_HSOTR_TRIMHSOFFSETP );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_HSOTR_TRIMHSOFFSETP, OPAMP1->HSOTR );

    OpAmp_Set_RegBit( OPAMP_PERIPH_CNT, OPAMP_REG_CSR, OPAMP_CSR_OPAHSM );
    OpAmp_Set_RegBit( OPAMP_PERIPH_1, OPAMP_REG_CNT, OPAMP_CSR_OPAHSM );
    OpAmp_Reset_RegBit( OPAMP_PERIPH_CNT, OPAMP_REG_HSOTR, OPAMP_HSOTR_TRIMHSOFFSETP );
    OpAmp_Set_RegVal( OPAMP_PERIPH_1, OPAMP_REG_CNT, OPAMP_CSR_OPAHSM, OPAMP_CSR_OPAHSM );
    TEST_ASSERT_EQUAL_HEX32( 0u, OPAMP1->CSR );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_HSOTR_TRIMHSOFFSETP, OPAMP1->HSOTR );
    TEST_ASSERT_EQUAL_HEX32( 0u, OpAmp_Get_RegBit( OPAMP_PERIPH_CNT, OPAMP_REG_HSOTR, OPAMP_HSOTR_TRIMHSOFFSETP ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, OpAmp_Get_RegVal( OPAMP_PERIPH_1, OPAMP_REG_CNT, OPAMP_HSOTR_TRIMHSOFFSETP ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The register protocols write the trimming codes, the calibration mode and verify them.
 *
 * \details Calls the protocol functions with valid and invalid parameters (instance, speed mode, pair, code,
 *          pointer) and presets the comparator output.
 *
 * \par Expected results
 * - The codes of both pairs are written for both speed modes into the right fields and read back.
 * - CALON and CALSEL = 11 (NMOS) or 01 (PMOS) are written and cleared; CALOUT is reported as the flag.
 * - Invalid parameters: OPAMP_REQUEST_ERROR, nothing is written.
 * - A bit which is not kept makes OpAmp_Reg_Set_Verified() return OPAMP_REQUEST_ERROR after the bounded loop.
 */
void Ut_OpAmp_Reg_Protocols_ValidAndInvalidParameters_WriteAndVerify( void )
{
#if defined(OPAMP1)
    opAmp_Trimming_t trimming;

    OPAMP1->CSR   = 0u;
    OPAMP1->OTR   = 0u;
    OPAMP1->HSOTR = 0u;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, UT_OPAMP_SET_CODE( OPAMP_SPEED_NORMAL, OPAMP_PAIR_PMOS, UT_OPAMP_APP_PMOS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_OTR( 0u, UT_OPAMP_APP_PMOS ), OPAMP1->OTR );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, UT_OPAMP_SET_CODE( OPAMP_SPEED_HIGH, OPAMP_PAIR_NMOS, UT_OPAMP_APP_NMOS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_HSOTR( UT_OPAMP_APP_NMOS, 0u ), OPAMP1->HSOTR );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Get_Trimming( OPAMP_PERIPH_1, OPAMP_SPEED_NORMAL, &trimming ) );
    TEST_ASSERT_EQUAL_UINT8( 0u, trimming.Nmos );
    TEST_ASSERT_EQUAL_UINT8( UT_OPAMP_APP_PMOS, trimming.Pmos );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Set_TrimCode( OPAMP_PERIPH_CNT, OPAMP_SPEED_NORMAL, OPAMP_PAIR_NMOS, 0u ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, UT_OPAMP_SET_CODE( OPAMP_SPEED_CNT, OPAMP_PAIR_NMOS, 0u ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, UT_OPAMP_SET_CODE( OPAMP_SPEED_NORMAL, OPAMP_PAIR_CNT, 0u ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       UT_OPAMP_SET_CODE( OPAMP_SPEED_NORMAL, OPAMP_PAIR_NMOS, UT_OPAMP_CODE_INVALID ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Reg_Set_Trimming( OPAMP_PERIPH_1, OPAMP_SPEED_NORMAL, OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Reg_Set_Trimming( OPAMP_PERIPH_1, OPAMP_SPEED_CNT, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Reg_Get_Trimming( OPAMP_PERIPH_1, OPAMP_SPEED_CNT, &trimming ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Reg_Get_Trimming( OPAMP_PERIPH_1, OPAMP_SPEED_NORMAL, OPAMP_NULL_PTR ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Set_CalibrationOn( OPAMP_PERIPH_1, OPAMP_PAIR_NMOS ) );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_CALON | OPAMP_CSR_CALSEL, OPAMP1->CSR );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Set_CalibrationOn( OPAMP_PERIPH_1, OPAMP_PAIR_PMOS ) );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_CALON | OPAMP_CSR_CALSEL_0, OPAMP1->CSR );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Reg_Set_CalibrationOn( OPAMP_PERIPH_1, OPAMP_PAIR_CNT ) );

    TEST_ASSERT_EQUAL( OPAMP_FLAG_RESET, OpAmp_Reg_Get_CalOutFlag( OPAMP_PERIPH_1 ) );
    OPAMP1->CSR |= OPAMP_CSR_CALOUT;
    TEST_ASSERT_EQUAL( OPAMP_FLAG_SET, OpAmp_Reg_Get_CalOutFlag( OPAMP_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Set_CalibrationOff( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( OPAMP_CSR_CALOUT, OPAMP1->CSR );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Set_Enable( OPAMP_PERIPH_1, (opAmp_FunctionState_t)UT_OPAMP_STATE_INVALID ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Set_Enable( OPAMP_PERIPH_1, OPAMP_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_ACTIVE, OpAmp_Reg_Get_Enable( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Set_Enable( OPAMP_PERIPH_1, OPAMP_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_INACTIVE, OpAmp_Reg_Get_Enable( OPAMP_PERIPH_1 ) );

    UtOpAmp_Set_Model( UtOpAmp_HwModel_EnableNotKept );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       UT_OPAMP_VERIFY_ENABLE( OPAMP_PERIPH_1, OPAMP_REG_CSR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       UT_OPAMP_VERIFY_ENABLE( OPAMP_PERIPH_CNT, OPAMP_REG_CSR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       UT_OPAMP_VERIFY_ENABLE( OPAMP_PERIPH_1, OPAMP_REG_CNT ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The pin list accessors return the row of an item and reject invalid items and a missing pointer.
 *
 * \details Reads the rows of an item of each list of OPAMP1 and calls the accessors with invalid items and
 *          OPAMP_NULL_PTR.
 *
 * \par Expected results
 * - The row holds the amplifier, the port, the pin and the raw selection value of the case.
 * - The items "unused" and out of the list and an OPAMP_NULL_PTR pointer: OPAMP_REQUEST_ERROR, the output is untouched.
 */
void Ut_OpAmp_Reg_PinInfo_ValidAndInvalidItems_ReturnRowOrError( void )
{
#if defined(OPAMP1)
    const opAmp_PinInfo_t * pinInfo = OPAMP_NULL_PTR;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Reg_Get_InputPlusInfo( OPAMP_PERIPH_1,
                                                    UT_OPAMP_PLUS( UT_OPAMP_PLUS_CASE_NO_PIN ),
                                                    &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_PERIPH_1, pinInfo->PeriphId );
    TEST_ASSERT_EQUAL( utOpAmp_PlusCaseLut[ UT_OPAMP_PLUS_CASE_NO_PIN ].PortId, pinInfo->PortId );
    TEST_ASSERT_EQUAL( utOpAmp_PlusCaseLut[ UT_OPAMP_PLUS_CASE_NO_PIN ].PinId, pinInfo->PinId );
    TEST_ASSERT_EQUAL_HEX32( utOpAmp_PlusCaseLut[ UT_OPAMP_PLUS_CASE_NO_PIN ].SelValue, pinInfo->SelValue );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Reg_Get_InputMinusInfo( OPAMP_PERIPH_1,
                                                     UT_OPAMP_MINUS( UT_OPAMP_CASE_SECOND ),
                                                     &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_PERIPH_1, pinInfo->PeriphId );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_SECOND ].PortId, pinInfo->PortId );
    TEST_ASSERT_EQUAL( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_SECOND ].PinId, pinInfo->PinId );
    TEST_ASSERT_EQUAL_HEX32( utOpAmp_MinusCaseLut[ UT_OPAMP_CASE_SECOND ].SelValue, pinInfo->SelValue );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Get_OutputPinInfo( OPAMP_PERIPH_1, UT_OPAMP_OUT_PIN, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_PERIPH_1, pinInfo->PeriphId );
    TEST_ASSERT_EQUAL( utOpAmp_OutCaseLut[ UT_OPAMP_OUT_CASE ].PortId, pinInfo->PortId );
    TEST_ASSERT_EQUAL( utOpAmp_OutCaseLut[ UT_OPAMP_OUT_CASE ].PinId, pinInfo->PinId );

    pinInfo = OPAMP_NULL_PTR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_InputPlusInfo( OPAMP_PERIPH_1, OPAMP_INPUT_PLUS_UNUSED, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_InputPlusInfo( OPAMP_REG_PERIPH_ANY, OPAMP_INPUT_PLUS_CNT, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_InputMinusInfo( OPAMP_PERIPH_1, OPAMP_INPUT_MINUS_UNUSED, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_InputMinusInfo( OPAMP_REG_PERIPH_ANY, OPAMP_INPUT_MINUS_CNT, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_OutputPinInfo( OPAMP_PERIPH_1, OPAMP_OUTPUT_PIN_UNUSED, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_OutputPinInfo( OPAMP_REG_PERIPH_ANY, OPAMP_OUTPUT_PIN_CNT, &pinInfo ) );
    TEST_ASSERT_NULL( pinInfo );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_InputPlusInfo( OPAMP_PERIPH_1, UT_OPAMP_PLUS( UT_OPAMP_CASE_FIRST ), OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_InputMinusInfo( OPAMP_PERIPH_1, UT_OPAMP_MINUS( UT_OPAMP_CASE_FIRST ), OPAMP_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_OutputPinInfo( OPAMP_PERIPH_1, UT_OPAMP_OUT_PIN, OPAMP_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/**
 * \brief   The pin list accessors return a row for the amplifier of the item or for any amplifier only.
 *
 * \details Requests the rows of the items of OPAMP2 for OPAMP1, for OPAMP2 and for any amplifier, an item of
 *          OPAMP1 for OPAMP2 and the internal feedback for both amplifiers.
 *
 * \par Expected results
 * - An item of the other amplifier: OPAMP_REQUEST_ERROR, the output is untouched.
 * - The amplifier of the item or OPAMP_REG_PERIPH_ANY: OPAMP_REQUEST_OK, the row of the item (its amplifier, port
 *   and pin); the row of the internal feedback belongs to every amplifier.
 */
void Ut_OpAmp_Reg_PinInfo_ItemOfOtherAmplifier_ReturnsErrorOrRow( void )
{
#if defined(OPAMP2)
    const opAmp_InputPlus_t  plus2   = UT_OPAMP2_PLUS( UT_OPAMP_CASE_FIRST );
    const opAmp_InputMinus_t minus2  = UT_OPAMP2_MINUS( UT_OPAMP_CASE_SECOND );
    const opAmp_PinInfo_t *  pinInfo = OPAMP_NULL_PTR;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Reg_Get_InputPlusInfo( OPAMP_PERIPH_1, plus2, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Reg_Get_InputMinusInfo( OPAMP_PERIPH_1, minus2, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_OutputPinInfo( OPAMP_PERIPH_1, UT_OPAMP2_OUT_PIN, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR,
                       OpAmp_Reg_Get_InputPlusInfo( OPAMP_PERIPH_2, UT_OPAMP_PLUS( UT_OPAMP_CASE_FIRST ), &pinInfo ) );
    TEST_ASSERT_NULL( pinInfo );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Get_InputPlusInfo( OPAMP_PERIPH_2, plus2, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_PERIPH_2, pinInfo->PeriphId );
    TEST_ASSERT_EQUAL( utOpAmp_Plus2CaseLut[ UT_OPAMP_CASE_FIRST ].PortId, pinInfo->PortId );
    TEST_ASSERT_EQUAL( utOpAmp_Plus2CaseLut[ UT_OPAMP_CASE_FIRST ].PinId, pinInfo->PinId );

    pinInfo = OPAMP_NULL_PTR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Get_InputMinusInfo( OPAMP_REG_PERIPH_ANY, minus2, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_PERIPH_2, pinInfo->PeriphId );
    TEST_ASSERT_EQUAL( utOpAmp_Minus2CaseLut[ UT_OPAMP_CASE_SECOND ].PortId, pinInfo->PortId );
    TEST_ASSERT_EQUAL( utOpAmp_Minus2CaseLut[ UT_OPAMP_CASE_SECOND ].PinId, pinInfo->PinId );
    TEST_ASSERT_EQUAL_HEX32( utOpAmp_Minus2CaseLut[ UT_OPAMP_CASE_SECOND ].SelValue, pinInfo->SelValue );

    pinInfo = OPAMP_NULL_PTR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Reg_Get_OutputPinInfo( OPAMP_PERIPH_2, UT_OPAMP2_OUT_PIN, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_PERIPH_2, pinInfo->PeriphId );
    TEST_ASSERT_EQUAL( utOpAmp_Out2CaseLut[ UT_OPAMP_OUT_CASE ].PortId, pinInfo->PortId );
    TEST_ASSERT_EQUAL( utOpAmp_Out2CaseLut[ UT_OPAMP_OUT_CASE ].PinId, pinInfo->PinId );

    pinInfo = OPAMP_NULL_PTR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Reg_Get_InputMinusInfo( OPAMP_PERIPH_1, OPAMP_INPUT_MINUS_FEEDBACK, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REG_PERIPH_ANY, pinInfo->PeriphId );
    pinInfo = OPAMP_NULL_PTR;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK,
                       OpAmp_Reg_Get_InputMinusInfo( OPAMP_PERIPH_2, OPAMP_INPUT_MINUS_FEEDBACK, &pinInfo ) );
    TEST_ASSERT_EQUAL( OPAMP_REG_PERIPH_ANY, pinInfo->PeriphId );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}


/* ============================ HELPER FUNCTIONS ============================ */

#if defined(OPAMP1)

/** \brief Expects the RCC calls of an initialization (clock on, reset pulse) */
static void UtOpAmp_Expect_InitClock( void )
{
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
}


/** \brief Expects the RCC calls of a deinitialization (reset pulse, clock off) */
static void UtOpAmp_Expect_Deinit( void )
{
    Rcc_Set_ResetActive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_OPAMP, RCC_REQUEST_OK );
}


/** \brief Activates a HW model of RegMem */
static void UtOpAmp_Set_Model( regMem_ModelCallback_t model )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( model ) );
}


/** \brief Clears the log of the calls of Gpio_Init and the result of the stub */
static void UtOpAmp_Reset_Log( void )
{
    utOpAmp_GpioCnt    = 0u;
    utOpAmp_GpioResult = GPIO_REQUEST_OK;
}


/** \brief Stub of Gpio_Init: logs the configuration, returns the result set by the test */
static gpio_RequestState_t UtOpAmp_GpioInitStub( gpio_Config_t * gpioConfig, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( gpioConfig );

    if( UT_OPAMP_GPIO_LOG_MAX > utOpAmp_GpioCnt )
    {
        utOpAmp_GpioLog[ utOpAmp_GpioCnt ] = *gpioConfig;
    }
    else
    {
        /* The log is full, the call is only counted */
    }

    utOpAmp_GpioCnt++;

    return ( utOpAmp_GpioResult );
}


/** \brief Checks an entry of the log of Gpio_Init: the pin of the case in the analog mode without a pull */
static void UtOpAmp_Check_GpioLog( uint32_t logIdx, const utOpAmp_PinCase_t * pinCase )
{
    TEST_ASSERT_LESS_THAN_UINT32( utOpAmp_GpioCnt, logIdx );
    TEST_ASSERT_EQUAL( pinCase->PortId, utOpAmp_GpioLog[ logIdx ].PortId );
    TEST_ASSERT_EQUAL( pinCase->PinId, utOpAmp_GpioLog[ logIdx ].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ANALOG, utOpAmp_GpioLog[ logIdx ].PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utOpAmp_GpioLog[ logIdx ].PinPull );
}


/** \brief Builds a configuration from the default one: mode, gain and the cases of the inputs */
static opAmp_Config_t UtOpAmp_Get_Config( opAmp_Mode_t mode,
                                          opAmp_Gain_t gain,
                                          uint32_t     plusIdx,
                                          uint32_t     minusIdx )
{
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.Mode       = mode;
    config.Gain       = gain;
    config.InputPlus  = UT_OPAMP_PLUS( plusIdx );
    config.InputMinus = UT_OPAMP_MINUS( minusIdx );

    return ( config );
}

#if defined(OPAMP2)

/** \brief Builds a configuration of OPAMP2 from the default one: mode, gain, the cases of the inputs, its output pin */
static opAmp_Config_t UtOpAmp_Get_Config2( opAmp_Mode_t mode,
                                           opAmp_Gain_t gain,
                                           uint32_t     plusIdx,
                                           uint32_t     minusIdx )
{
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );

    config.PeriphId   = OPAMP_PERIPH_2;
    config.Mode       = mode;
    config.Gain       = gain;
    config.InputPlus  = UT_OPAMP2_PLUS( plusIdx );
    config.InputMinus = UT_OPAMP2_MINUS( minusIdx );
    config.OutputPin  = UT_OPAMP2_OUT_PIN;

    return ( config );
}

#endif /* OPAMP2 */


/** \brief Initializes the module with a configuration (RCC calls expected), clears the log of the pins */
static void UtOpAmp_Init_Module( const opAmp_Config_t * config )
{
    UtOpAmp_Expect_InitClock();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( config ) );
    UtOpAmp_Reset_Log();
}


/** \brief Initializes the module with the default configuration */
static void UtOpAmp_Init_Default( void )
{
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    UtOpAmp_Init_Module( &config );
}


/** \brief Simulated cycle counter of the Dwt module: one cycle is one microsecond */
static dwt_CounterValue_t UtOpAmp_DwtGetCycleStub( int callCnt )
{
    (void)callCnt;

    return ( utOpAmp_NowCycle );
}


/** \brief Simulated state of the cycle counter of the Dwt module */
static dwt_RequestState_t UtOpAmp_DwtGetStateStub( dwt_FunctionState_t * state, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( state );
    *state = utOpAmp_DwtState;

    return ( DWT_REQUEST_OK );
}


/** \brief Simulated elapsed time of the Dwt module: the error value while the counter does not run */
static dwt_RequestState_t UtOpAmp_DwtElapsedStub( dwt_CounterValue_t startCycle, dwt_Time_us_t * elapsed, int callCnt )
{
    dwt_RequestState_t retState = DWT_REQUEST_ERROR;

    (void)callCnt;

    TEST_ASSERT_NOT_NULL( elapsed );

    if( DWT_FUNCTION_ACTIVE == utOpAmp_DwtState )
    {
        *elapsed = (dwt_Time_us_t)( utOpAmp_NowCycle - startCycle );
        retState = DWT_REQUEST_OK;
    }
    else
    {
        retState = DWT_REQUEST_ERROR;
    }

    return ( retState );
}


/** \brief Moves the simulated clock by a given time in microseconds */
static void UtOpAmp_Advance_Time( uint32_t time_us )
{
    utOpAmp_NowCycle = utOpAmp_NowCycle + time_us;
}


/** \brief Calls OpAmp_Task() a given count of times */
static void UtOpAmp_Run_Tasks( uint32_t taskCnt )
{
    for( uint32_t idx = 0u; taskCnt > idx; idx++ )
    {
        OpAmp_Task();
    }
}


/** \brief Enables the amplifier and calls the task until the start-up is over */
static void UtOpAmp_Make_Ready( void )
{
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    UtOpAmp_Advance_Time( UT_OPAMP_START_UP_US );
    UtOpAmp_Run_Tasks( 1u );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, UtOpAmp_Get_State() );
}


/** \brief Reads the state of the amplifier */
static opAmp_State_t UtOpAmp_Get_State( void )
{
    opAmp_State_t state = OPAMP_STATE_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );

    return ( state );
}


/** \brief Checks the fields of OPAMP1_CSR which the configuration writes (and the enable bit) */
static void UtOpAmp_Check_Csr( uint32_t expected )
{
    TEST_ASSERT_EQUAL_HEX32( expected, OPAMP1->CSR & UT_OPAMP_CSR_CONFIG_MASK );
}


/** \brief Checks that the getters return the items of a configuration */
static void UtOpAmp_Check_Getters( const opAmp_Config_t * config )
{
    opAmp_Mode_t           mode       = OPAMP_MODE_CNT;
    opAmp_Gain_t           gain       = OPAMP_GAIN_CNT;
    opAmp_InputPlus_t      inputPlus  = OPAMP_INPUT_PLUS_CNT;
    opAmp_InputMinus_t     inputMinus = OPAMP_INPUT_MINUS_CNT;
    opAmp_SpeedMode_t      speedMode  = OPAMP_SPEED_CNT;
    opAmp_TrimmingSource_t source     = OPAMP_TRIM_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( config->PeriphId, &mode ) );
    TEST_ASSERT_EQUAL( config->Mode, mode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( config->PeriphId, &gain ) );
    TEST_ASSERT_EQUAL( config->Gain, gain );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputPlus( config->PeriphId, &inputPlus ) );
    TEST_ASSERT_EQUAL( config->InputPlus, inputPlus );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_InputMinus( config->PeriphId, &inputMinus ) );
    TEST_ASSERT_EQUAL( config->InputMinus, inputMinus );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_SpeedMode( config->PeriphId, &speedMode ) );
    TEST_ASSERT_EQUAL( config->SpeedMode, speedMode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_TrimmingSource( config->PeriphId, &source ) );
    TEST_ASSERT_EQUAL( config->TrimmingSource, source );
}


/** \brief Checks that OpAmp_Init() rejects a configuration: nothing is written or configured */
static void UtOpAmp_Check_InitRejected( const opAmp_Config_t * config )
{
    OPAMP1->CSR = UT_OPAMP_CSR_SENTINEL;
    UtOpAmp_Reset_Log();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Init( config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_OPAMP_CSR_SENTINEL, OPAMP1->CSR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOpAmp_GpioCnt );
    UtOpAmp_Check_NotInitialized();
}


/** \brief Checks that the module is not initialized: the functions of the amplifier return the error value */
static void UtOpAmp_Check_NotInitialized( void )
{
    opAmp_Mode_t mode = OPAMP_MODE_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_CNT, mode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_ERROR, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
}


/** \brief Presets the trimming registers with the factory codes (the hardware loads them, RegMem does not) */
static void UtOpAmp_Preset_Trimming( void )
{
    OPAMP1->OTR   = UT_OPAMP_OTR( UT_OPAMP_FACTORY_NMOS, UT_OPAMP_FACTORY_PMOS );
    OPAMP1->HSOTR = UT_OPAMP_HSOTR( UT_OPAMP_FACTORY_HS_NMOS, UT_OPAMP_FACTORY_HS_PMOS );
}


/** \brief Calls the task until the calibration ends, returns the count of the calls */
static uint32_t UtOpAmp_Run_Calibration( void )
{
    uint32_t taskCnt = 0u;

    for( taskCnt = 0u; UT_OPAMP_TASK_LIMIT > taskCnt; taskCnt++ )
    {
        const opAmp_State_t state = UtOpAmp_Get_State();

        if( OPAMP_STATE_CALIBRATING == state )
        {
            UtOpAmp_Advance_Time( UT_OPAMP_SETTLE_US );
            OpAmp_Task();
        }
        else
        {
            break;
        }
    }

    return ( taskCnt );
}

/* ============================ HW MODELS OF REGMEM ========================= */

/**
 * \brief HW model of the comparator mode: CALOUT is set while the trimming code of the pair selected by CALSEL is
 *        below the threshold of the test; the trial codes of the calibration are logged.
 */
static void UtOpAmp_HwModel_Comparator( void )
{
    const uint32_t csr       = OPAMP1->CSR;
    const uint32_t otr       = OPAMP1->OTR;
    const uint32_t hsotr     = OPAMP1->HSOTR;
    uint32_t       nmosCode  = ( otr & OPAMP_OTR_TRIMOFFSETN ) >> OPAMP_OTR_TRIMOFFSETN_Pos;
    uint32_t       pmosCode  = ( otr & OPAMP_OTR_TRIMOFFSETP ) >> OPAMP_OTR_TRIMOFFSETP_Pos;
    uint32_t       calOut    = 0u;
    uint32_t       trialCode = UT_OPAMP_NO_CODE;
    uint32_t       trialPair = OPAMP_PAIR_CNT;

    if( 0u != ( csr & OPAMP_CSR_OPAHSM ) )
    {
        nmosCode = ( hsotr & OPAMP_HSOTR_TRIMHSOFFSETN ) >> OPAMP_HSOTR_TRIMHSOFFSETN_Pos;
        pmosCode = ( hsotr & OPAMP_HSOTR_TRIMHSOFFSETP ) >> OPAMP_HSOTR_TRIMHSOFFSETP_Pos;
    }
    else
    {
        /* Normal mode: the codes of OPAMP1_OTR */
    }

    if( 0u != ( csr & OPAMP_CSR_CALON ) )
    {
        const uint32_t calSel = ( csr & OPAMP_CSR_CALSEL );

        if( ( OPAMP_CSR_CALSEL_0 | OPAMP_CSR_CALSEL_1 ) == calSel )
        {
            trialPair = OPAMP_PAIR_NMOS;
            trialCode = nmosCode;

            if( nmosCode < utOpAmp_ThresholdNmos )
            {
                calOut = OPAMP_CSR_CALOUT;
            }
            else
            {
                /* The code resets the comparator output */
            }
        }
        else if( OPAMP_CSR_CALSEL_0 == calSel )
        {
            trialPair = OPAMP_PAIR_PMOS;
            trialCode = pmosCode;

            if( pmosCode < utOpAmp_ThresholdPmos )
            {
                calOut = OPAMP_CSR_CALOUT;
            }
            else
            {
                /* The code resets the comparator output */
            }
        }
        else
        {
            /* No reference voltage of a differential pair */
        }
    }
    else
    {
        /* Functional mode: the comparator output is reset */
    }

    if( 0u != calOut )
    {
        (void)__atomic_or_fetch( &OPAMP1->CSR, (uint32_t)OPAMP_CSR_CALOUT, __ATOMIC_SEQ_CST );
    }
    else
    {
        (void)__atomic_and_fetch( &OPAMP1->CSR, (uint32_t)~OPAMP_CSR_CALOUT, __ATOMIC_SEQ_CST );
    }

    if( OPAMP_PAIR_NMOS == trialPair )
    {
        if( ( nmosCode               != utOpAmp_PrevNmos ) &&
            ( UT_OPAMP_TRIAL_LOG_MAX >  utOpAmp_TrialCnt )    )
        {
            utOpAmp_TrialLog[ utOpAmp_TrialCnt ] = UT_OPAMP_TRIAL( trialPair, trialCode );
            utOpAmp_TrialCnt++;
        }
        else
        {
            /* The code did not change or the log is full */
        }
    }
    else if( OPAMP_PAIR_PMOS == trialPair )
    {
        if( ( pmosCode               != utOpAmp_PrevPmos ) &&
            ( UT_OPAMP_TRIAL_LOG_MAX >  utOpAmp_TrialCnt )    )
        {
            utOpAmp_TrialLog[ utOpAmp_TrialCnt ] = UT_OPAMP_TRIAL( trialPair, trialCode );
            utOpAmp_TrialCnt++;
        }
        else
        {
            /* The code did not change or the log is full */
        }
    }
    else
    {
        /* No pair under calibration, nothing is logged */
    }

    utOpAmp_PrevNmos = nmosCode;
    utOpAmp_PrevPmos = pmosCode;
}


/** \brief HW model: the enable bit is not kept (cleared after every store while the model is active) */
static void UtOpAmp_HwModel_EnableNotKept( void )
{
    (void)__atomic_and_fetch( &OPAMP1->CSR, (uint32_t)~OPAMP_CSR_OPAMPxEN, __ATOMIC_SEQ_CST );
}


/** \brief HW model: a bit of the field VP_SEL is not kept (cleared after every store) */
static void UtOpAmp_HwModel_VpSelNotKept( void )
{
    (void)__atomic_and_fetch( &OPAMP1->CSR, (uint32_t)~OPAMP_CSR_VPSEL_0, __ATOMIC_SEQ_CST );
}


/** \brief HW model: the calibration mode bit CALON is not kept (cleared after every store) */
static void UtOpAmp_HwModel_CalOnNotKept( void )
{
    (void)__atomic_and_fetch( &OPAMP1->CSR, (uint32_t)~OPAMP_CSR_CALON, __ATOMIC_SEQ_CST );
}

#if defined(OPAMP2)

/** \brief HW model: a bit of the field VM_SEL of OPAMP2_CSR is stuck at one (set after every store) */
static void UtOpAmp_HwModel_VmSel2Stuck( void )
{
    (void)__atomic_or_fetch( &OPAMP2->CSR, (uint32_t)OPAMP_CSR_VMSEL_0, __ATOMIC_SEQ_CST );
}

#endif /* OPAMP2 */

#endif /* OPAMP1 */
