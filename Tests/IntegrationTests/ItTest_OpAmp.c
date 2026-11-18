/**
 * \author Mr.Nobody
 * \file ItTest_OpAmp.c
 * \ingroup OpAmp
 * \brief Integration tests of the operational amplifier (OPAMP) module on target.
 *
 * OpAmp module runs on the MCU together with the real RCC, NVIC, GPIO, DWT, DAC and ADC modules and the real
 * amplifiers. The tests verify what the unit tests (emulated registers) cannot: the configuration read back
 * from the real peripheral, the shared clock and reset of the two amplifiers (the initialization and the
 * deinitialization of OPAMP2 keep the configuration of OPAMP1), the start-up and the calibration paced by the
 * calls of OpAmp_Task (driven by the SysTick period, the waits measured by the DWT cycle counter), and the analog
 * behaviour measured by the ADC with the DAC as the stimulus: the follower, every non-inverting gain of the PGA,
 * the high-speed mode and the offset before and after the calibration.
 *
 * Used resources: OPAMP1, OPAMP2 (configuration only), DAC1 output 1 (connected to the on-chip peripherals only,
 * the non-inverting input of OPAMP1 through VP_SEL; its pad PA4 is not driven), ADC1 channel 4 (the output pad PC4
 * of OPAMP1, ADC12_INP4 on every STM32H7 line), SysTick, DWT cycle counter.
 *
 * \note Fixture feature OPAMP_OUT (IT_FEATURE_OPAMP_OUT): the output pad PC4 of OPAMP1 is free on the board. An
 *       enabled amplifier drives its output pad (the pad is connected while OPAEN is set, whatever the GPIO
 *       configuration), so every test which enables OPAMP1 runs on the boards with the fixture feature (or without
 *       the fixture definition) and is ignored on the others - on NUCLEO-H723ZG and NUCLEO-H755ZI-Q PC4 is
 *       ETH_RMII_RXD0 of the Ethernet PHY. The tests of the configuration need no wiring and enable no amplifier.
 *
 * \note The ADC reads the output through its pin channel, the amplifier and the DAC share the analog supply, so the
 *       comparison is made in the units of the converter (no reference voltage is needed).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "OpAmp_Port.h"                     /* Module under test              */
#include "Dac_Port.h"                       /* Stimulus of the amplifier      */
#include "Adc_Port.h"                       /* Measurement of the output      */
#include "Dwt_Port.h"                       /* Time base of the module waits  */
#include "Rcc_Port.h"                       /* SysTick interval               */
#include "Nvic_Port.h"                      /* SysTick handler                */
/* ============================= TYPEDEFS =================================== */

#if defined(OPAMP1)

/** \brief Case of a non-inverting gain: the gain, its factor and the DAC code of the stimulus */
typedef struct
{
    opAmp_Gain_t Gain;    /**< Gain of the PGA                                  */
    uint32_t     Factor;  /**< Value of the gain                                */
    dac_Data_t   DacCode; /**< DAC code which gives an output in the mid range  */
}   itOpAmp_GainCase_t;

#endif /* OPAMP1 */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(OPAMP1)

static void         ItOpAmp_SysTickHandler  ( void );
static void         ItOpAmp_Start_Tick      ( void );
static void         ItOpAmp_Wait_Tick       ( void );
static opAmp_State_t ItOpAmp_Wait_State     ( opAmp_State_t wantedState );
static opAmp_State_t ItOpAmp_Wait_CalibrationEnd( void );
static void         ItOpAmp_Require_Output  ( void );
static void         ItOpAmp_Init_Dac        ( void );
static void         ItOpAmp_Init_Adc        ( void );
static adc_Data_t   ItOpAmp_Measure         ( void );
static uint32_t     ItOpAmp_Get_Diff        ( uint32_t valueA, uint32_t valueB );
static void         ItOpAmp_Start_Amplifier ( opAmp_Mode_t mode, opAmp_Gain_t gain, opAmp_SpeedMode_t speedMode );
static void         ItOpAmp_Check_Config    ( const opAmp_Config_t * const config );
static void         ItOpAmp_AdcCompleteCallback ( void );
static void         ItOpAmp_AdcErrorCallback    ( adc_ErrorId_t errorId );

#endif /* OPAMP1 */

/* ========================= SYMBOLIC CONSTANTS ============================= */

#if defined(OPAMP1)

/** DAC peripheral and channel which feed the non-inverting input of OPAMP1 (dac1_out1, VP_SEL = 01) */
#define IT_OPAMP_DAC_PERIPH                 ( DAC_PERIPH_1 )
#define IT_OPAMP_DAC_CHANNEL                ( DAC_CHANNEL_1 )

/** ADC peripheral and channel which read the output pad of OPAMP1 (PC4, ADC12_INP4 on every STM32H7 line) */
#define IT_OPAMP_ADC_PERIPH                 ( ADC_PERIPH_1 )
#define IT_OPAMP_ADC_CHANNEL                ( ADC_CHANNEL_4 )

/** Sampling time of the output pad (the output of the amplifier has a low impedance) */
#define IT_OPAMP_ADC_SAMPLING               ( ADC_CHANNEL_SAMPLING_387_5_CYCLES )

/** Kernel clock of the ADC: HCLK / 4, as the integration tests of the Adc module */
#define IT_OPAMP_ADC_CLK_SRC                ( ADC_CLK_SRC_HCLK )
#define IT_OPAMP_ADC_CLK_DIV                ( ADC_CLK_DIV_4 )

/** DAC code of the mid range (follower tests), the ADC result is expected near the same code */
#define IT_OPAMP_DAC_MID                    ( 2048u )

/** Tolerance of the follower in ADC codes (offset of the amplifier and the DAC, ADC error) */
#define IT_OPAMP_TOL_BASE_LSB               ( 60u )

/** Tolerance added for every unit of the gain in ADC codes (the offset is amplified) */
#define IT_OPAMP_TOL_PER_GAIN_LSB           ( 20u )

/** Slack of the comparison of the offset before and after the calibration in ADC codes (noise of a single result) */
#define IT_OPAMP_NOISE_LSB                  ( 20u )

/** Period of SysTick in milliseconds, equal to the default task period of the module (1 ms) */
#define IT_OPAMP_SYSTICK_MS                 ( 1u )

/** Periods of SysTick waited after a change of the DAC output before a conversion (settling of the output) */
#define IT_OPAMP_SETTLE_TICKS               ( 2u )

/** Bounded count of the periods of the task which the tests wait for a state of the amplifier */
#define IT_OPAMP_TICK_LIMIT                 ( 200u )

/** Bounded count of the iterations of the wait loops (a tick, a conversion) */
#define IT_OPAMP_WAIT_LOOPS                 ( 2000000u )

/** Interrupt priority of the ADC (the polling mode does not use the interrupt) */
#define IT_OPAMP_ADC_IRQ_PRIO               ( 5u )

/** Pattern which the ADC buffer holds before a conversion */
#define IT_OPAMP_ADC_PATTERN                ( 0xFFFFu )

/** Count of the gain cases */
#define IT_OPAMP_GAIN_CASE_CNT              ( 4u )

/** Gain factors */
#define IT_OPAMP_FACTOR_2                   ( 2u )
#define IT_OPAMP_FACTOR_4                   ( 4u )
#define IT_OPAMP_FACTOR_8                   ( 8u )
#define IT_OPAMP_FACTOR_16                  ( 16u )

/** DAC codes of the gain cases: 2 x 600 = 1200, 4 x 400 = 1600, 8 x 300 = 2400, 16 x 150 = 2400 ADC codes at the
 *  output */
#define IT_OPAMP_DAC_FOR_GAIN_2             ( 600u )
#define IT_OPAMP_DAC_FOR_GAIN_4             ( 400u )
#define IT_OPAMP_DAC_FOR_GAIN_8             ( 300u )
#define IT_OPAMP_DAC_FOR_GAIN_16            ( 150u )

/** Gain of the inverting PGA used by the tests of the configuration */
#define IT_OPAMP_INVERTING_GAIN             ( OPAMP_GAIN_MINUS_3 )

#endif /* OPAMP1 */

/* ========================== LOCAL VARIABLES =============================== */

#if defined(OPAMP1)

/** Gain cases of the non-inverting PGA (the unbuffered DAC output reaches the low codes) */
static const itOpAmp_GainCase_t itOpAmp_GainCaseLut[ IT_OPAMP_GAIN_CASE_CNT ] =
{
    { OPAMP_GAIN_2 , IT_OPAMP_FACTOR_2 , IT_OPAMP_DAC_FOR_GAIN_2  },
    { OPAMP_GAIN_4 , IT_OPAMP_FACTOR_4 , IT_OPAMP_DAC_FOR_GAIN_4  },
    { OPAMP_GAIN_8 , IT_OPAMP_FACTOR_8 , IT_OPAMP_DAC_FOR_GAIN_8  },
    { OPAMP_GAIN_16, IT_OPAMP_FACTOR_16, IT_OPAMP_DAC_FOR_GAIN_16 },
};

/** Count of the periods of SysTick */
static volatile uint32_t    itOpAmp_TickCnt;

/** ADC conversion result */
static adc_Data_t           itOpAmp_AdcBuffer[ 1u ];

/** Counts of the callback calls of the ADC */
static volatile uint32_t    itOpAmp_AdcCompleteCnt;
static volatile uint32_t    itOpAmp_AdcErrorCnt;

#endif /* OPAMP1 */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
#if defined(OPAMP1)
    dwt_Config_t dwtConfig;

    itOpAmp_TickCnt         = 0u;
    itOpAmp_AdcCompleteCnt  = 0u;
    itOpAmp_AdcErrorCnt     = 0u;
    itOpAmp_AdcBuffer[ 0u ] = IT_OPAMP_ADC_PATTERN;

    /* The waits of the module are measured by the cycle counter (OpAmp_Init checks that it runs) */
    TEST_ASSERT_EQUAL( DWT_REQUEST_OK, Dwt_Get_DefaultConfig( &dwtConfig ) );
    dwtConfig.CycleCounterState = DWT_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( DWT_REQUEST_OK, Dwt_Init( &dwtConfig ) );
#endif
}


void tearDown( void )
{
#if defined(OPAMP2)
    (void)OpAmp_Deinit( OPAMP_PERIPH_2 );
#endif
#if defined(OPAMP1)
    (void)OpAmp_Deinit( OPAMP_PERIPH_1 );
#endif
    /* Every test case runs after system reset */
}

/* =============================== TESTS ==================================== */

/*------------------------------ Configuration -------------------------------*/

/**
 * \brief   OpAmp_Init() on target configures the amplifier and the getters read it back from the peripheral.
 *
 * \details Initializes the amplifier with the default configuration (standalone, pins of the reset state) and reads
 *          the configuration, the state and the trimming back. Needs no wiring.
 *
 * \par Expected results
 * - OpAmp_Init() returns OPAMP_REQUEST_OK, the state is OPAMP_STATE_DISABLED.
 * - Mode standalone, no gain, normal speed mode, factory trimming, ADC connection active, no lock.
 * - The trimming codes of the factory (read from the registers) do not exceed the highest code.
 */
void It_OpAmp_Init_DefaultConfig_ReadBackMatches( void )
{
#if defined(OPAMP1)
    opAmp_Config_t         config;
    opAmp_State_t          state         = OPAMP_STATE_CNT;
    opAmp_Mode_t           mode          = OPAMP_MODE_CNT;
    opAmp_Gain_t           gain          = OPAMP_GAIN_CNT;
    opAmp_SpeedMode_t      speedMode     = OPAMP_SPEED_CNT;
    opAmp_TrimmingSource_t source        = OPAMP_TRIM_CNT;
    opAmp_FunctionState_t  adcConnection = OPAMP_FUNCTION_INACTIVE;
    opAmp_Trimming_t       trimming;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, state );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_STANDALONE, mode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_UNUSED, gain );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, &speedMode ) );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_NORMAL, speedMode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_TrimmingSource( OPAMP_PERIPH_1, &source ) );
    TEST_ASSERT_EQUAL( OPAMP_TRIM_FACTORY, source );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_AdcConnection( OPAMP_PERIPH_1, &adcConnection ) );
    TEST_ASSERT_EQUAL( OPAMP_FUNCTION_ACTIVE, adcConnection );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Trimming( OPAMP_PERIPH_1, &trimming ) );
    TEST_ASSERT_LESS_OR_EQUAL_UINT8( OPAMP_TRIM_CODE_MAX, trimming.Nmos );
    TEST_ASSERT_LESS_OR_EQUAL_UINT8( OPAMP_TRIM_CODE_MAX, trimming.Pmos );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   OpAmp_Init() on target configures the inverting PGA and changes of the disabled amplifier read back.
 *
 * \details Initializes the inverting PGA with the gain -3 and the pin INM0, then changes the amplifier to the
 *          follower, the non-inverting PGA with the gain 4 and the high-speed mode while it is disabled. Needs no
 *          wiring.
 *
 * \par Expected results
 * - Every call returns OPAMP_REQUEST_OK and the getters return the new mode, gain and speed mode.
 */
void It_OpAmp_Init_PgaInverting_ChangesReadBack( void )
{
#if defined(OPAMP1)
    opAmp_Config_t    config;
    opAmp_Mode_t      mode      = OPAMP_MODE_CNT;
    opAmp_Gain_t      gain      = OPAMP_GAIN_CNT;
    opAmp_SpeedMode_t speedMode = OPAMP_SPEED_CNT;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.Mode       = OPAMP_MODE_PGA_INVERTING;
    config.Gain       = IT_OPAMP_INVERTING_GAIN;
    config.InputPlus  = OPAMP_INPUT_PLUS_DAC1_OUT1;
    config.InputMinus = OPAMP_INPUT_MINUS_DEFAULT;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_PGA_INVERTING, mode );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( IT_OPAMP_INVERTING_GAIN, gain );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_FOLLOWER ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Mode( OPAMP_PERIPH_1, &mode ) );
    TEST_ASSERT_EQUAL( OPAMP_MODE_FOLLOWER, mode );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Mode( OPAMP_PERIPH_1, OPAMP_MODE_PGA_NON_INVERTING ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Gain( OPAMP_PERIPH_1, OPAMP_GAIN_4 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_Gain( OPAMP_PERIPH_1, &gain ) );
    TEST_ASSERT_EQUAL( OPAMP_GAIN_4, gain );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_SpeedMode( OPAMP_PERIPH_1, OPAMP_SPEED_HIGH ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, &speedMode ) );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_HIGH, speedMode );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The initialization and the deinitialization of OPAMP2 keep the configuration of OPAMP1 (shared RCC).
 *
 * \details Initializes OPAMP1 as the inverting PGA with the gain -3, initializes OPAMP2 on its own pins (standalone,
 *          PE9 and PE8, output pin PE7), reads both configurations back, deinitializes OPAMP2 and reads OPAMP1
 *          again. No amplifier is enabled, needs no wiring.
 *
 * \par Expected results
 * - Every call returns OPAMP_REQUEST_OK, OPAMP2 reads back standalone, no gain and its inputs PE9 and PE8.
 * - OPAMP1 reads back the inverting PGA with the gain -3 after OpAmp_Init() and OpAmp_Deinit() of OPAMP2 (a reset
 *   of the peripheral by RCC would clear the control register of OPAMP1).
 */
void It_OpAmp_SecondAmplifier_InitDeinit_FirstKeepsConfig( void )
{
#if defined(OPAMP2)
    opAmp_Config_t config1;
    opAmp_Config_t config2;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config1 ) );
    config1.Mode       = OPAMP_MODE_PGA_INVERTING;
    config1.Gain       = IT_OPAMP_INVERTING_GAIN;
    config1.InputPlus  = OPAMP_INPUT_PLUS_DAC1_OUT1;
    config1.InputMinus = OPAMP_INPUT_MINUS_DEFAULT;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config1 ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config2 ) );
    config2.PeriphId   = OPAMP_PERIPH_2;
    config2.InputPlus  = OPAMP_INPUT_PLUS_PIN_OPAMP2_PE9;
    config2.InputMinus = OPAMP_INPUT_MINUS_PIN_OPAMP2_PE8;
    config2.OutputPin  = OPAMP_OUTPUT_PIN_OPAMP2_PE7;
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config2 ) );

    ItOpAmp_Check_Config( &config2 );
    ItOpAmp_Check_Config( &config1 );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Deinit( OPAMP_PERIPH_2 ) );
    ItOpAmp_Check_Config( &config1 );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP2" );
#endif
}

/*--------------------------------- Start-up ---------------------------------*/

/**
 * \brief   The start-up of the amplifier ends after the calls of OpAmp_Task paced by SysTick.
 *
 * \details Initializes the amplifier, starts SysTick with the period of the task (1 ms), enables the amplifier and
 *          calls OpAmp_Task() once per period until the state is ready, then disables it. Needs the fixture feature
 *          OPAMP_OUT (the enabled amplifier drives its output pad).
 *
 * \par Expected results
 * - After OpAmp_Set_PeriphActive() the state is OPAMP_STATE_STARTING, within the bounded count of periods it
 *   becomes OPAMP_STATE_READY, after OpAmp_Set_PeriphInactive() it is OPAMP_STATE_DISABLED.
 */
void It_OpAmp_Set_PeriphActive_TaskPaced_BecomesReadyAndDisables( void )
{
#if defined(OPAMP1)
    opAmp_Config_t config;
    opAmp_State_t  state = OPAMP_STATE_CNT;

    ItOpAmp_Require_Output();
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );
    ItOpAmp_Start_Tick();

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_STARTING, state );

    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, ItOpAmp_Wait_State( OPAMP_STATE_READY ) );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphInactive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_DISABLED, state );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/*------------------------------ Analog behaviour ----------------------------*/

/**
 * \brief   The follower copies the DAC output to its output pad.
 *
 * \details The DAC output 1 (mid range) feeds the non-inverting input inside the chip, the amplifier is a follower,
 *          the ADC reads the output pad. Needs the fixture feature OPAMP_OUT.
 *
 * \par Expected results
 * - The ADC result is within the tolerance of the DAC code (gain 1).
 * - No ADC error is reported.
 */
void It_OpAmp_Follower_DacInput_OutputFollowsDac( void )
{
#if defined(OPAMP1)
    ItOpAmp_Require_Output();
    ItOpAmp_Init_Dac();
    ItOpAmp_Init_Adc();
    ItOpAmp_Start_Tick();
    ItOpAmp_Start_Amplifier( OPAMP_MODE_FOLLOWER, OPAMP_GAIN_UNUSED, OPAMP_SPEED_NORMAL );

    TEST_ASSERT_EQUAL( DAC_REQUEST_OK, Dac_Set_Data( IT_OPAMP_DAC_PERIPH, IT_OPAMP_DAC_CHANNEL, IT_OPAMP_DAC_MID ) );

    TEST_ASSERT_LESS_THAN_UINT32( IT_OPAMP_TOL_BASE_LSB, ItOpAmp_Get_Diff( IT_OPAMP_DAC_MID, ItOpAmp_Measure() ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, itOpAmp_AdcErrorCnt );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The non-inverting PGA multiplies the DAC output by the gain 2, 4, 8 and 16.
 *
 * \details For every non-inverting gain (the inverting gains need an external bias of the non-inverting input and
 *          are not measured) the amplifier is initialized as the non-inverting PGA with the DAC input, the DAC code
 *          is set so that the output is in the mid range and the ADC reads the output pad. Needs the fixture feature
 *          OPAMP_OUT.
 *
 * \par Expected results
 * - The ADC result is within the tolerance (a base value plus a part per unit of the gain, the offset is amplified)
 *   of the DAC code multiplied by the gain.
 */
void It_OpAmp_Pga_NonInvertingGains_OutputMatchesGain( void )
{
#if defined(OPAMP1)
    ItOpAmp_Require_Output();
    ItOpAmp_Init_Dac();
    ItOpAmp_Init_Adc();
    ItOpAmp_Start_Tick();

    for( uint32_t idx = 0u; IT_OPAMP_GAIN_CASE_CNT > idx; idx++ )
    {
        const itOpAmp_GainCase_t * gainCase  = &itOpAmp_GainCaseLut[ idx ];
        const uint32_t             expected  = gainCase->Factor * gainCase->DacCode;
        const uint32_t             tolerance = IT_OPAMP_TOL_BASE_LSB + ( gainCase->Factor * IT_OPAMP_TOL_PER_GAIN_LSB );

        ItOpAmp_Start_Amplifier( OPAMP_MODE_PGA_NON_INVERTING, gainCase->Gain, OPAMP_SPEED_NORMAL );

        TEST_ASSERT_EQUAL( DAC_REQUEST_OK,
                           Dac_Set_Data( IT_OPAMP_DAC_PERIPH, IT_OPAMP_DAC_CHANNEL, gainCase->DacCode ) );

        TEST_ASSERT_LESS_THAN_UINT32( tolerance, ItOpAmp_Get_Diff( expected, ItOpAmp_Measure() ) );
    }

    TEST_ASSERT_EQUAL_UINT32( 0u, itOpAmp_AdcErrorCnt );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The follower works in the high-speed mode.
 *
 * \details Like the follower test with the high-speed mode selected before the amplifier is enabled. Needs the
 *          fixture feature OPAMP_OUT.
 *
 * \note    Device errata bug AB#2323 (ES0392 Rev 15 2.12.1 "OPAMP high-speed mode must not be used", STM32H742 /
 *          H743 / H750 / H753 revision Y): signal limitations may be observed in the high-speed mode, no workaround;
 *          the module does not read the silicon revision, the application keeps the normal mode there. The boards of
 *          the tests (STM32H723, STM32H7A3, STM32H755) are not affected.
 *
 * \par Expected results
 * - The ADC result is within the tolerance of the DAC code, the speed mode reads back as high-speed.
 */
void It_OpAmp_Follower_HighSpeedMode_OutputFollowsDac( void )
{
#if defined(OPAMP1)
    opAmp_SpeedMode_t speedMode = OPAMP_SPEED_CNT;

    ItOpAmp_Require_Output();
    ItOpAmp_Init_Dac();
    ItOpAmp_Init_Adc();
    ItOpAmp_Start_Tick();
    ItOpAmp_Start_Amplifier( OPAMP_MODE_FOLLOWER, OPAMP_GAIN_UNUSED, OPAMP_SPEED_HIGH );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_SpeedMode( OPAMP_PERIPH_1, &speedMode ) );
    TEST_ASSERT_EQUAL( OPAMP_SPEED_HIGH, speedMode );

    TEST_ASSERT_EQUAL( DAC_REQUEST_OK, Dac_Set_Data( IT_OPAMP_DAC_PERIPH, IT_OPAMP_DAC_CHANNEL, IT_OPAMP_DAC_MID ) );

    TEST_ASSERT_LESS_THAN_UINT32( IT_OPAMP_TOL_BASE_LSB, ItOpAmp_Get_Diff( IT_OPAMP_DAC_MID, ItOpAmp_Measure() ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}


/**
 * \brief   The calibration finishes on the real amplifier and the offset is not worse than with the factory trimming.
 *
 * \details The follower with the DAC input in the mid range: measures the output with the factory trimming, runs the
 *          calibration (OpAmp_Task paced by SysTick, every trimming code verified after 1 ms) and measures again.
 *          Needs the fixture feature OPAMP_OUT.
 *
 * \par Expected results
 * - OpAmp_Set_Calibration() returns OPAMP_REQUEST_OK, the calibration ends within the bounded count of periods, the
 *   result is OPAMP_CALIBRATION_DONE and the trimming source is the application trimming.
 * - The distance of the output from the DAC code after the calibration is not larger than before it (plus the
 *   noise of a single result).
 */
void It_OpAmp_Set_Calibration_Follower_OffsetNotWorse( void )
{
#if defined(OPAMP1)
    opAmp_CalibrationResult_t result = OPAMP_CALIBRATION_CNT;
    opAmp_TrimmingSource_t    source = OPAMP_TRIM_CNT;
    uint32_t                  errorBefore = 0u;
    uint32_t                  errorAfter  = 0u;

    ItOpAmp_Require_Output();
    ItOpAmp_Init_Dac();
    ItOpAmp_Init_Adc();
    ItOpAmp_Start_Tick();
    ItOpAmp_Start_Amplifier( OPAMP_MODE_FOLLOWER, OPAMP_GAIN_UNUSED, OPAMP_SPEED_NORMAL );

    TEST_ASSERT_EQUAL( DAC_REQUEST_OK, Dac_Set_Data( IT_OPAMP_DAC_PERIPH, IT_OPAMP_DAC_CHANNEL, IT_OPAMP_DAC_MID ) );
    errorBefore = ItOpAmp_Get_Diff( IT_OPAMP_DAC_MID, ItOpAmp_Measure() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_Calibration( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, ItOpAmp_Wait_CalibrationEnd() );

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_CalibrationResult( OPAMP_PERIPH_1, &result ) );
    TEST_ASSERT_EQUAL( OPAMP_CALIBRATION_DONE, result );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_TrimmingSource( OPAMP_PERIPH_1, &source ) );
    TEST_ASSERT_EQUAL( OPAMP_TRIM_USER, source );

    errorAfter = ItOpAmp_Get_Diff( IT_OPAMP_DAC_MID, ItOpAmp_Measure() );
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( errorBefore + IT_OPAMP_NOISE_LSB, errorAfter );
#else
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#endif
}

/* ========================== LOCAL HELPERS ================================== */

#if defined(OPAMP1)

/** \brief SysTick handler: counts the periods of the task */
static void ItOpAmp_SysTickHandler( void )
{
    itOpAmp_TickCnt++;
}


/** \brief Registers the SysTick handler and starts SysTick with the period of the task */
static void ItOpAmp_Start_Tick( void )
{
    TEST_ASSERT_EQUAL( NVIC_REQUEST_OK, Nvic_Set_CoreIrq_Handler( NVIC_CORE_IRQ_SYSTICK, ItOpAmp_SysTickHandler ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_SysTickInterval( IT_OPAMP_SYSTICK_MS ) );
}


/** \brief Waits (bounded) until the next period of SysTick has started */
static void ItOpAmp_Wait_Tick( void )
{
    const uint32_t startCnt = itOpAmp_TickCnt;

    for( uint32_t loopIdx = 0u;
         ( IT_OPAMP_WAIT_LOOPS > loopIdx         ) &&
         ( startCnt            == itOpAmp_TickCnt )    ;
         loopIdx++ )
    {
        /* Wait for the next period of SysTick */
    }
}


/** \brief Calls OpAmp_Task() once per period until the amplifier is in the wanted state (bounded), returns the state */
static opAmp_State_t ItOpAmp_Wait_State( opAmp_State_t wantedState )
{
    opAmp_State_t state = OPAMP_STATE_CNT;

    for( uint32_t tickIdx = 0u; IT_OPAMP_TICK_LIMIT > tickIdx; tickIdx++ )
    {
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );

        if( wantedState == state )
        {
            break;
        }
        else
        {
            ItOpAmp_Wait_Tick();
            OpAmp_Task();
        }
    }

    return ( state );
}


/** \brief Calls OpAmp_Task() once per period until the calibration is over (bounded), returns the state */
static opAmp_State_t ItOpAmp_Wait_CalibrationEnd( void )
{
    opAmp_State_t state = OPAMP_STATE_CALIBRATING;

    for( uint32_t tickIdx = 0u; IT_OPAMP_TICK_LIMIT > tickIdx; tickIdx++ )
    {
        TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_PeriphState( OPAMP_PERIPH_1, &state ) );

        if( OPAMP_STATE_CALIBRATING == state )
        {
            ItOpAmp_Wait_Tick();
            OpAmp_Task();
        }
        else
        {
            break;
        }
    }

    return ( state );
}


/** \brief Runs the test only on a board with the fixture feature OPAMP_OUT (output pad PC4 of OPAMP1 free) */
static void ItOpAmp_Require_Output( void )
{
#if defined(IT_FEATURE_OPAMP_OUT) || \
    !defined(IT_FIXTURE)
    /* The output pad of the amplifier is free: the test runs */
#else
    TEST_IGNORE_MESSAGE( "Board without the fixture OPAMP_OUT (output pad PC4 of OPAMP1 not free)" );
#endif
}


/** \brief Initializes the DAC: output 1 connected to the on-chip peripherals only (the pad is not driven) */
static void ItOpAmp_Init_Dac( void )
{
    dac_Config_t config;

    TEST_ASSERT_EQUAL( DAC_REQUEST_OK, Dac_Get_DefaultConfig( &config ) );
    config.PeriphConfig[ IT_OPAMP_DAC_PERIPH ].Channels[ IT_OPAMP_DAC_CHANNEL ].OutputMode = DAC_OUTPUT_INTERNAL;
    TEST_ASSERT_EQUAL( DAC_REQUEST_OK, Dac_Init( &config ) );
}


/** \brief Initializes the ADC: one regular channel (the output pad of the amplifier), polling, 12 bits */
static void ItOpAmp_Init_Adc( void )
{
    adc_Config_t config = { 0u };

    for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        adc_PeriphConfig_t * const periphCfg = &config.PeriphConfig[ periphIdx ];

        periphCfg->PeriphId       = periphIdx;
        periphCfg->Resolution     = ADC_RESOLUTION_12BIT;
        periphCfg->RegTriggerMode = ADC_REG_TRIGGER_MODE_SINGLE;
        periphCfg->RegTriggerEdge = ADC_TRIGGER_EDGE_RISING;
        periphCfg->RegTriggerId   = ADC_REG_TRIGGER_SOFTWARE;
        periphCfg->RegChannelsCnt = 0u;
        periphCfg->InjTriggerMode = ADC_INJ_TRIGGER_MODE_CONTINUOUS;
        periphCfg->InjTriggerId   = ADC_INJ_TRIGGER_SOFTWARE;
        periphCfg->InjTriggerEdge = ADC_TRIGGER_EDGE_RISING;
        periphCfg->InjChannelsCnt = 0u;

        periphCfg->DataConfig.TransferMode             = ADC_TRANSFER_MODE_POLL;
        periphCfg->DataConfig.DataBuffer               = itOpAmp_AdcBuffer;
        periphCfg->DataConfig.BufferSize               = 1u;
        periphCfg->DataConfig.BufferMode               = ADC_BUFFER_MODE_ONE_SHOT;
        periphCfg->DataConfig.DmaPeriphId              = ADC_DMA_PERIPH_2;
        periphCfg->DataConfig.DmaChannelId             = ADC_DMA_CHANNEL_0;
        periphCfg->DataConfig.DmaPriority              = ADC_DMA_PRIORITY_LOW;
        periphCfg->DataConfig.IrqPriority              = IT_OPAMP_ADC_IRQ_PRIO;
        periphCfg->DataConfig.HalfTransferCallback     = ADC_NULL_PTR;
        periphCfg->DataConfig.TransferCompleteCallback = ItOpAmp_AdcCompleteCallback;
        periphCfg->DataConfig.ErrorCallback            = ItOpAmp_AdcErrorCallback;
        periphCfg->DataConfig.InjCompleteCallback      = ADC_NULL_PTR;
    }

    adc_PeriphConfig_t * const periphCfg = &config.PeriphConfig[ IT_OPAMP_ADC_PERIPH ];

    periphCfg->RegChannelsCnt                    = 1u;
    periphCfg->RegChannels[ 0u ].ChannelId       = IT_OPAMP_ADC_CHANNEL;
    periphCfg->RegChannels[ 0u ].ChannelInput    = ADC_CHANNEL_INPUT_PIN_SINGLE;
    periphCfg->RegChannels[ 0u ].ChannelSampling = IT_OPAMP_ADC_SAMPLING;

    config.ClockSource  = IT_OPAMP_ADC_CLK_SRC;
    config.ClockDivider = IT_OPAMP_ADC_CLK_DIV;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );
}


/** \brief Waits for the settling of the output, converts the output pad once (polling, bounded), returns the result */
static adc_Data_t ItOpAmp_Measure( void )
{
    const uint32_t expectedCnt = itOpAmp_AdcCompleteCnt + 1u;

    for( uint32_t tickIdx = 0u; IT_OPAMP_SETTLE_TICKS > tickIdx; tickIdx++ )
    {
        ItOpAmp_Wait_Tick();
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_OPAMP_ADC_PERIPH ) );

    for( uint32_t loopIdx = 0u;
         ( IT_OPAMP_WAIT_LOOPS > loopIdx                ) &&
         ( expectedCnt         > itOpAmp_AdcCompleteCnt )    ;
         loopIdx++ )
    {
        Adc_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( expectedCnt, itOpAmp_AdcCompleteCnt );

    return ( itOpAmp_AdcBuffer[ 0u ] );
}


/** \brief Distance of two values */
static uint32_t ItOpAmp_Get_Diff( uint32_t valueA, uint32_t valueB )
{
    uint32_t diff = 0u;

    if( valueA > valueB )
    {
        diff = valueA - valueB;
    }
    else
    {
        diff = valueB - valueA;
    }

    return ( diff );
}


/** \brief Initializes the amplifier with the DAC output as the non-inverting input, enables it, waits for ready */
static void ItOpAmp_Start_Amplifier( opAmp_Mode_t mode, opAmp_Gain_t gain, opAmp_SpeedMode_t speedMode )
{
    opAmp_Config_t config;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Get_DefaultConfig( &config ) );
    config.Mode       = mode;
    config.Gain       = gain;
    config.InputPlus  = OPAMP_INPUT_PLUS_DAC1_OUT1;
    config.InputMinus = OPAMP_INPUT_MINUS_FEEDBACK;
    config.SpeedMode  = speedMode;

    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Init( &config ) );
    TEST_ASSERT_EQUAL( OPAMP_REQUEST_OK, OpAmp_Set_PeriphActive( OPAMP_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OPAMP_STATE_READY, ItOpAmp_Wait_State( OPAMP_STATE_READY ) );
}


/** \brief Checks that the getters of the amplifier of a configuration return its mode, gain, inputs and speed mode */
static void ItOpAmp_Check_Config( const opAmp_Config_t * const config )
{
    opAmp_Mode_t       mode       = OPAMP_MODE_CNT;
    opAmp_Gain_t       gain       = OPAMP_GAIN_CNT;
    opAmp_InputPlus_t  inputPlus  = OPAMP_INPUT_PLUS_CNT;
    opAmp_InputMinus_t inputMinus = OPAMP_INPUT_MINUS_CNT;
    opAmp_SpeedMode_t  speedMode  = OPAMP_SPEED_CNT;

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
}


/** \brief Transfer complete callback of the ADC */
static void ItOpAmp_AdcCompleteCallback( void )
{
    itOpAmp_AdcCompleteCnt++;
}


/** \brief Error callback of the ADC */
static void ItOpAmp_AdcErrorCallback( adc_ErrorId_t errorId )
{
    (void)errorId;
    itOpAmp_AdcErrorCnt++;
}

#endif /* OPAMP1 */
