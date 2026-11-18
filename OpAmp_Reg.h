/**
 * \author Mr.Nobody
 * \file OpAmp_Reg.h
 * \ingroup OpAmp
 * \brief OpAmp module Reg component header file
 *
 * This component contains the functionality for register operations. It is
 * private to the module (the register access is not shared with other
 * modules). The operational amplifiers are multi-instance: every accessor
 * takes the instance identification and addresses the register of that one
 * instance only.
 *
 */

#ifndef OPAMP_REG_OPAMP_REG_H
#define OPAMP_REG_OPAMP_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "OpAmp_Types.h"                    /* Module types definition        */
#include "Gpio_Types.h"                     /* Port and pin identifications   */
#include "Stm32.h"                          /* OPAMP registers definition     */
/* ============================= TYPEDEFS =================================== */

/** \brief List of the OPAMP registers used by the module (one set per instance) */
typedef enum
{
    OPAMP_REG_CSR   = 0u, /**< OPAMP control and status register                  */
    OPAMP_REG_OTR       , /**< OPAMP trimming register of the normal mode         */
    OPAMP_REG_HSOTR     , /**< OPAMP trimming register of the high-speed mode     */
    OPAMP_REG_CNT         /**< Count of available registers                       */
}   opAmp_RegId_t;


/** \brief List of the differential pairs of the input stage, which are trimmed separately */
typedef enum
{
    OPAMP_PAIR_NMOS = 0u, /**< NMOS differential pair (calibrated with the high reference voltage) */
    OPAMP_PAIR_PMOS     , /**< PMOS differential pair (calibrated with the low reference voltage)  */
    OPAMP_PAIR_CNT        /**< Count of the differential pairs                                      */
}   opAmp_Pair_t;


/** \brief Row of a pin list: the amplifier of the item, the pin and the raw value of the selection field of the
 *         register */
typedef struct
{
    opAmp_PeriphId_t PeriphId; /**< Amplifier of the item, \ref OPAMP_REG_PERIPH_ANY for an item of every amplifier */
    gpio_PortId_t    PortId;   /**< Port of the pin, \ref GPIO_PORT_CNT for an item without a pin                */
    gpio_PinId_t     PinId;    /**< Pin of the port, \ref GPIO_PIN_ID_CNT for an item without a pin              */
    uint32_t         SelValue; /**< Raw value of the selection field (VP_SEL or VM_SEL) in the register          */
}   opAmp_PinInfo_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Amplifier of a pin list row which belongs to every amplifier (internal feedback, unused item); as the amplifier
 *  of a request of the pin lists it accepts the items of every amplifier */
#define OPAMP_REG_PERIPH_ANY                ( OPAMP_PERIPH_CNT )

#if defined(OPAMP1)

/** Row value of an item which has no value in the selection field of the register */
#define OPAMP_REG_SEL_NONE                  ( 0xFFFFFFFFu )

/** VP_SEL field: pin INP0 is connected to the non-inverting input (00) */
#define OPAMP_REG_VPSEL_INP0                ( 0u )

/** VP_SEL field: the DAC output of the amplifier (dac_outx: dac1_out1 for OPAMP1, dac1_out2 for OPAMP2) is
 *  connected to the non-inverting input (01) */
#define OPAMP_REG_VPSEL_DAC_OUT             ( OPAMP_CSR_VPSEL_0 )

/** VM_SEL field: pin INM0 is connected to the inverting input (00) */
#define OPAMP_REG_VMSEL_INM0                ( 0u )

/** VM_SEL field: pin INM1 is connected to the inverting input (01) */
#define OPAMP_REG_VMSEL_INM1                ( OPAMP_CSR_VMSEL_0 )

/** VM_SEL field: internal feedback resistors, PGA mode (10) */
#define OPAMP_REG_VMSEL_PGA                 ( OPAMP_CSR_VMSEL_1 )

/** VM_SEL field: output connected to the inverting input, follower mode (11) */
#define OPAMP_REG_VMSEL_FOLLOWER            ( OPAMP_CSR_VMSEL_0 | OPAMP_CSR_VMSEL_1 )

/** PGA_GAIN field: gain code of the non-inverting gain 2 without filtering (0000) */
#define OPAMP_REG_GAIN_NON_INV_2            ( 0u )

/** PGA_GAIN field: gain code of the non-inverting gain 4 without filtering (0001) */
#define OPAMP_REG_GAIN_NON_INV_4            ( OPAMP_CSR_PGGAIN_0 )

/** PGA_GAIN field: gain code of the non-inverting gain 8 without filtering (0010) */
#define OPAMP_REG_GAIN_NON_INV_8            ( OPAMP_CSR_PGGAIN_1 )

/** PGA_GAIN field: gain code of the non-inverting gain 16 without filtering (0011) */
#define OPAMP_REG_GAIN_NON_INV_16           ( OPAMP_CSR_PGGAIN_0 | OPAMP_CSR_PGGAIN_1 )

/** PGA_GAIN field: gain code of the inverting gain -1 with the signal on INM0 (1000) */
#define OPAMP_REG_GAIN_INV_1                ( OPAMP_CSR_PGGAIN_3 )

/** PGA_GAIN field: gain code of the inverting gain -3 with the signal on INM0 (1001) */
#define OPAMP_REG_GAIN_INV_3                ( OPAMP_CSR_PGGAIN_3 | OPAMP_CSR_PGGAIN_0 )

/** PGA_GAIN field: gain code of the inverting gain -7 with the signal on INM0 (1010) */
#define OPAMP_REG_GAIN_INV_7                ( OPAMP_CSR_PGGAIN_3 | OPAMP_CSR_PGGAIN_1 )

/** PGA_GAIN field: gain code of the inverting gain -15 with the signal on INM0 (1011) */
#define OPAMP_REG_GAIN_INV_15               ( OPAMP_CSR_PGGAIN_3 | OPAMP_CSR_PGGAIN_1 | OPAMP_CSR_PGGAIN_0 )

/** CALSEL field: 0.9 x VDDA is applied to the inputs, calibration of the NMOS pair (11) */
#define OPAMP_REG_CALSEL_NMOS               ( OPAMP_CSR_CALSEL_0 | OPAMP_CSR_CALSEL_1 )

/** CALSEL field: 0.1 x VDDA is applied to the inputs, calibration of the PMOS pair (01) */
#define OPAMP_REG_CALSEL_PMOS               ( OPAMP_CSR_CALSEL_0 )

/** Count of the trimming codes of one differential pair (the codes 0 to \ref OPAMP_TRIM_CODE_MAX) */
#define OPAMP_REG_TRIM_CODE_CNT             ( OPAMP_TRIM_CODE_MAX + 1u )

#endif /* OPAMP1 */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                  OpAmp_Set_RegBit            ( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t bitMask );
void                  OpAmp_Reset_RegBit          ( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t bitMask );
uint32_t              OpAmp_Get_RegBit            ( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t bitMask );

void                  OpAmp_Set_RegVal            ( opAmp_PeriphId_t periphId,
                                                    opAmp_RegId_t    regId,
                                                    uint32_t         regMask,
                                                    uint32_t         regValue );
uint32_t              OpAmp_Get_RegVal            ( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t regMask );

/* ----------------------------- Register protocol -------------------------- */

opAmp_RequestState_t  OpAmp_Reg_Set_Verified      ( opAmp_PeriphId_t periphId,
                                                    opAmp_RegId_t    regId,
                                                    uint32_t         regMask,
                                                    uint32_t         regValue );

opAmp_RequestState_t  OpAmp_Reg_Set_Enable        ( opAmp_PeriphId_t periphId, opAmp_FunctionState_t enable );
opAmp_FunctionState_t OpAmp_Reg_Get_Enable        ( opAmp_PeriphId_t periphId );

opAmp_RequestState_t  OpAmp_Reg_Set_Trimming      ( opAmp_PeriphId_t         periphId,
                                                    opAmp_SpeedMode_t        speedMode,
                                                    const opAmp_Trimming_t * const trimming );
opAmp_RequestState_t  OpAmp_Reg_Get_Trimming      ( opAmp_PeriphId_t  periphId,
                                                    opAmp_SpeedMode_t speedMode,
                                                    opAmp_Trimming_t * const trimming );
opAmp_RequestState_t  OpAmp_Reg_Set_TrimCode      ( opAmp_PeriphId_t  periphId,
                                                    opAmp_SpeedMode_t speedMode,
                                                    opAmp_Pair_t      pair,
                                                    opAmp_TrimCode_t  trimCode );

opAmp_RequestState_t  OpAmp_Reg_Set_CalibrationOn ( opAmp_PeriphId_t periphId, opAmp_Pair_t pair );
opAmp_RequestState_t  OpAmp_Reg_Set_CalibrationOff( opAmp_PeriphId_t periphId );
opAmp_FlagState_t     OpAmp_Reg_Get_CalOutFlag    ( opAmp_PeriphId_t periphId );

/* ------------------------------- Pin lists -------------------------------- */

opAmp_RequestState_t  OpAmp_Reg_Get_InputPlusInfo ( opAmp_PeriphId_t               periphId,
                                                    opAmp_InputPlus_t              inputPlus,
                                                    const opAmp_PinInfo_t ** const pinInfo );
opAmp_RequestState_t  OpAmp_Reg_Get_InputMinusInfo( opAmp_PeriphId_t               periphId,
                                                    opAmp_InputMinus_t             inputMinus,
                                                    const opAmp_PinInfo_t ** const pinInfo );
opAmp_RequestState_t  OpAmp_Reg_Get_OutputPinInfo ( opAmp_PeriphId_t               periphId,
                                                    opAmp_OutputPin_t              outputPin,
                                                    const opAmp_PinInfo_t ** const pinInfo );

#ifdef __cplusplus
}
#endif

#endif /* OPAMP_REG_OPAMP_REG_H */
