/**
 * \author Mr.Nobody
 * \file OpAmp_Reg.c
 * \ingroup OpAmp
 * \brief OpAmp module Reg component source file
 *
 * This component contains the functionality for register operations of the
 * multi-instance OPAMP peripheral: every accessor takes the instance
 * identification in addition to the register identification, the address is
 * built from the instance base address and the byte offset of the register
 * inside the CMSIS OPAMP_TypeDef structure. The registers are written only
 * here, the masks come from the CMSIS device header.
 *
 * Properties of the registers, which the protocols respect (RM0433, RM0399, RM0455
 * and RM0468, chapter Operational amplifiers):
 * - OPAMPx_CSR: OPAEN enables the amplifier, the other fields are changed before
 *   the enable (OPAHSM only on a disabled amplifier). CALON opens all switches and
 *   makes the amplifier a comparator, CALSEL selects the reference voltage of the
 *   differential pair under calibration, CALOUT (read only) is the comparator output.
 *   USERTRIM selects the trimming registers instead of the factory values.
 * - OPAMPx_OTR / OPAMPx_HSOTR: the 5-bit trimming codes of the NMOS and PMOS
 *   differential pairs for the normal and for the high-speed mode. The registers hold
 *   the factory values after the reset.
 *
 * The lines without the amplifier (no CMSIS definition OPAMP1) have no code in this
 * component, the public functions of OpAmp.c return the error value there.
 *
 */

/* ============================= INCLUDES =================================== */
#include "OpAmp_Reg.h"                      /* Module Reg component header    */
#include "stddef.h"                         /* offsetof() definition          */
/* ========================== PRIVATE DECLARATIONS =========================== */

/** \brief Count of read-back iterations of a written register value */
#define OPAMP_REG_READBACK_TIMEOUT_RAW      ( 0x1000u )

/** \brief Register value without any bit set */
#define OPAMP_REG_BITS_CLEAR                ( 0u )

#if defined(OPAMP1)
/* ============================== TYPEDEFS ================================== */

/** \brief Position of one trimming code in the trimming registers */
typedef struct
{
    opAmp_RegId_t RegId; /**< Trimming register of the speed mode                    */
    uint32_t      Mask;  /**< Mask of the trimming field of the differential pair    */
    uint32_t      Pos;   /**< Position of the trimming field of the differential pair */
}   opAmp_TrimField_t;

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Base address of every available OPAMP instance, indexed by opAmp_PeriphId_t */
static OPAMP_TypeDef * const opAmp_InstanceBase[ OPAMP_PERIPH_CNT ] =
{
    OPAMP1, /**< OPAMP_PERIPH_1 base address */
#if defined(OPAMP2)
    OPAMP2, /**< OPAMP_PERIPH_2 base address */
#endif
};

_Static_assert( ( sizeof( opAmp_InstanceBase ) / sizeof( OPAMP_TypeDef * ) ) == OPAMP_PERIPH_CNT,
                "OpAmp_Reg: opAmp_InstanceBase has incorrect size." );


/** \brief Byte offset of every used OPAMP register inside OPAMP_TypeDef, indexed by opAmp_RegId_t */
static const uint32_t opAmp_RegOffset[ OPAMP_REG_CNT ] =
{
    offsetof( OPAMP_TypeDef, CSR   ), /**< OPAMP_REG_CSR   */
    offsetof( OPAMP_TypeDef, OTR   ), /**< OPAMP_REG_OTR   */
    offsetof( OPAMP_TypeDef, HSOTR ), /**< OPAMP_REG_HSOTR */
};

_Static_assert( ( sizeof( opAmp_RegOffset ) / sizeof( uint32_t ) ) == OPAMP_REG_CNT,
                "OpAmp_Reg: opAmp_RegOffset has incorrect size." );


/** \brief Trimming field of every speed mode and differential pair, indexed by speed mode and pair */
static const opAmp_TrimField_t opAmp_TrimFieldLut[ OPAMP_SPEED_CNT ][ OPAMP_PAIR_CNT ] =
{
    {
        { OPAMP_REG_OTR  , OPAMP_OTR_TRIMOFFSETN_Msk      , OPAMP_OTR_TRIMOFFSETN_Pos       }, /**< Normal, NMOS     */
        { OPAMP_REG_OTR  , OPAMP_OTR_TRIMOFFSETP_Msk      , OPAMP_OTR_TRIMOFFSETP_Pos       }, /**< Normal, PMOS     */
    },
    {
        { OPAMP_REG_HSOTR, OPAMP_HSOTR_TRIMHSOFFSETN_Msk  , OPAMP_HSOTR_TRIMHSOFFSETN_Pos   }, /**< High-speed, NMOS */
        { OPAMP_REG_HSOTR, OPAMP_HSOTR_TRIMHSOFFSETP_Msk  , OPAMP_HSOTR_TRIMHSOFFSETP_Pos   }, /**< High-speed, PMOS */
    },
};

_Static_assert( OPAMP_TRIM_CODE_MAX == ( OPAMP_OTR_TRIMOFFSETN_Msk >> OPAMP_OTR_TRIMOFFSETN_Pos ),
                "OpAmp_Reg: OPAMP_TRIM_CODE_MAX does not match the field TRIMOFFSETN." );
_Static_assert( OPAMP_TRIM_CODE_MAX == ( OPAMP_OTR_TRIMOFFSETP_Msk >> OPAMP_OTR_TRIMOFFSETP_Pos ),
                "OpAmp_Reg: OPAMP_TRIM_CODE_MAX does not match the field TRIMOFFSETP." );
_Static_assert( OPAMP_TRIM_CODE_MAX == ( OPAMP_HSOTR_TRIMHSOFFSETN_Msk >> OPAMP_HSOTR_TRIMHSOFFSETN_Pos ),
                "OpAmp_Reg: OPAMP_TRIM_CODE_MAX does not match the field TRIMHSOFFSETN." );
_Static_assert( OPAMP_TRIM_CODE_MAX == ( OPAMP_HSOTR_TRIMHSOFFSETP_Msk >> OPAMP_HSOTR_TRIMHSOFFSETP_Pos ),
                "OpAmp_Reg: OPAMP_TRIM_CODE_MAX does not match the field TRIMHSOFFSETP." );


/** \brief Calibration selection field of every differential pair, indexed by opAmp_Pair_t */
static const uint32_t opAmp_CalSelLut[ OPAMP_PAIR_CNT ] =
{
    OPAMP_REG_CALSEL_NMOS, /**< OPAMP_PAIR_NMOS */
    OPAMP_REG_CALSEL_PMOS, /**< OPAMP_PAIR_PMOS */
};

_Static_assert( ( sizeof( opAmp_CalSelLut ) / sizeof( uint32_t ) ) == OPAMP_PAIR_CNT,
                "OpAmp_Reg: opAmp_CalSelLut has incorrect size." );

/* ======================= PIN LISTS (GENERATED) ============================ */
#include "OpAmp_PinLut.h"                   /* Rows of the pin lists          */

/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Builds the register address of an instance / register pair
 *
 * \param periphId [in] : Instance identification.
 * \param regId    [in] : Register identification.
 *
 * \return Address of the register, or OPAMP_NULL_PTR for an invalid parameter.
 */
static volatile uint32_t * OpAmp_Reg_GetAddr( opAmp_PeriphId_t periphId, opAmp_RegId_t regId )
{
    volatile uint32_t *regAddr = OPAMP_NULL_PTR;

    if( ( OPAMP_PERIPH_CNT > periphId ) &&
        ( OPAMP_REG_CNT    > regId    )    )
    {
        regAddr = (volatile uint32_t *)( (uint8_t *)opAmp_InstanceBase[periphId] + opAmp_RegOffset[regId] );
    }
    else
    {
        /* Invalid instance or register ID, no address is built */
        regAddr = OPAMP_NULL_PTR;
    }

    return ( regAddr );
}

/* ========================= EXPORTED FUNCTIONS =============================== */

/**
 * \brief Sets the register bit(s) with the given mask.
 *
 * \param periphId [in] : OPAMP instance ID
 * \param regId    [in] : OPAMP register ID
 * \param bitMask  [in] : Mask to apply to the register
 */
void OpAmp_Set_RegBit( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t bitMask )
{
    volatile uint32_t *regAddr = OpAmp_Reg_GetAddr( periphId, regId );

    if( OPAMP_NULL_PTR != regAddr )
    {
        *regAddr |= bitMask;
    }
    else
    {
        /* Invalid instance or register ID, no action required */
    }
}


/**
 * \brief Resets the register bit(s) with the given mask.
 *
 * \param periphId [in] : OPAMP instance ID
 * \param regId    [in] : OPAMP register ID
 * \param bitMask  [in] : Mask to apply to the register
 */
void OpAmp_Reset_RegBit( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t bitMask )
{
    volatile uint32_t *regAddr = OpAmp_Reg_GetAddr( periphId, regId );

    if( OPAMP_NULL_PTR != regAddr )
    {
        *regAddr &= ~bitMask;
    }
    else
    {
        /* Invalid instance or register ID, no action required */
    }
}


/**
 * \brief Gets the register bit value with the given mask.
 *
 * \param periphId [in] : OPAMP instance ID
 * \param regId    [in] : OPAMP register ID
 * \param bitMask  [in] : Mask to apply to the register
 *
 * \return Register value with the applied mask, 0 for an invalid instance or register ID.
 */
uint32_t OpAmp_Get_RegBit( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t bitMask )
{
    uint32_t                 retValue = OPAMP_REG_BITS_CLEAR;
    const volatile uint32_t *regAddr  = OpAmp_Reg_GetAddr( periphId, regId );

    if( OPAMP_NULL_PTR != regAddr )
    {
        retValue = ( *regAddr & bitMask );
    }
    else
    {
        /* Invalid instance or register ID, no bit is reported */
        retValue = OPAMP_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Writes a value into the masked bits of the register (read, modify, write).
 *
 * \param periphId [in] : OPAMP instance ID
 * \param regId    [in] : OPAMP register ID
 * \param regMask  [in] : Mask of the bits which are changed
 * \param regValue [in] : New value of the masked bits (bits outside the mask are ignored)
 */
void OpAmp_Set_RegVal( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    volatile uint32_t *regAddr = OpAmp_Reg_GetAddr( periphId, regId );

    if( OPAMP_NULL_PTR != regAddr )
    {
        const uint32_t current = *regAddr;

        *regAddr = ( current & ~regMask ) | ( regValue & regMask );
    }
    else
    {
        /* Invalid instance or register ID, no action required */
    }
}


/**
 * \brief Reads the masked bits of the register.
 *
 * \param periphId [in] : OPAMP instance ID
 * \param regId    [in] : OPAMP register ID
 * \param regMask  [in] : Mask of the bits which are read
 *
 * \return Value of the masked bits (not shifted), 0 for an invalid instance or register ID.
 */
uint32_t OpAmp_Get_RegVal( opAmp_PeriphId_t periphId, opAmp_RegId_t regId, uint32_t regMask )
{
    return ( OpAmp_Get_RegBit( periphId, regId, regMask ) );
}


/**
 * \brief Writes the masked bits of a register and verifies them by read-back.
 *
 * Bounded loop on the register state (never a blind delay): the loop ends as soon as the
 * masked bits read back as written.
 *
 * \param periphId [in] : OPAMP instance ID
 * \param regId    [in] : OPAMP register ID
 * \param regMask  [in] : Mask of the bits which are changed
 * \param regValue [in] : New value of the masked bits
 *
 * \return OPAMP_REQUEST_OK when the bits read back as written, OPAMP_REQUEST_ERROR for an
 *         invalid instance or register ID or when the read-back does not match.
 */
opAmp_RequestState_t OpAmp_Reg_Set_Verified( opAmp_PeriphId_t periphId,
                                             opAmp_RegId_t    regId,
                                             uint32_t         regMask,
                                             uint32_t         regValue )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_PERIPH_CNT > periphId ) &&
        ( OPAMP_REG_CNT    > regId    )    )
    {
        const uint32_t expected = ( regValue & regMask );

        OpAmp_Set_RegVal( periphId, regId, regMask, regValue );

        for( uint32_t idx = 0u; OPAMP_REG_READBACK_TIMEOUT_RAW > idx; idx++ )
        {
            const uint32_t actual = OpAmp_Get_RegVal( periphId, regId, regMask );

            if( expected == actual )
            {
                retState = OPAMP_REQUEST_OK;
                break;
            }
            else
            {
                /* The bits do not read back as written (yet), keep the error state */
                retState = OPAMP_REQUEST_ERROR;
            }
        }
    }
    else
    {
        /* Invalid instance or register ID, nothing is written */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Enables or disables the amplifier (OPAEN) and verifies the bit by read-back.
 *
 * \param periphId [in] : OPAMP instance ID
 * \param enable   [in] : OPAMP_FUNCTION_ACTIVE to enable, OPAMP_FUNCTION_INACTIVE to disable
 *
 * \return OPAMP_REQUEST_OK when OPAEN reads back as written, OPAMP_REQUEST_ERROR otherwise.
 */
opAmp_RequestState_t OpAmp_Reg_Set_Enable( opAmp_PeriphId_t periphId, opAmp_FunctionState_t enable )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( OPAMP_FUNCTION_ACTIVE == enable )
    {
        retState = OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, OPAMP_CSR_OPAMPxEN, OPAMP_CSR_OPAMPxEN );
    }
    else if( OPAMP_FUNCTION_INACTIVE == enable )
    {
        retState = OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, OPAMP_CSR_OPAMPxEN, OPAMP_REG_BITS_CLEAR );
    }
    else
    {
        /* Invalid state, nothing is written */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the enable bit of the amplifier (OPAEN).
 *
 * \param periphId [in] : OPAMP instance ID
 *
 * \return OPAMP_FUNCTION_ACTIVE when the amplifier is enabled, OPAMP_FUNCTION_INACTIVE otherwise.
 */
opAmp_FunctionState_t OpAmp_Reg_Get_Enable( opAmp_PeriphId_t periphId )
{
    opAmp_FunctionState_t retState = OPAMP_FUNCTION_INACTIVE;
    const uint32_t        enabled  = OpAmp_Get_RegBit( periphId, OPAMP_REG_CSR, OPAMP_CSR_OPAMPxEN );

    if( OPAMP_REG_BITS_CLEAR != enabled )
    {
        retState = OPAMP_FUNCTION_ACTIVE;
    }
    else
    {
        retState = OPAMP_FUNCTION_INACTIVE;
    }

    return ( retState );
}


/**
 * \brief Writes the trimming codes of both differential pairs for a speed mode (one register write).
 *
 * \param periphId  [in] : OPAMP instance ID
 * \param speedMode [in] : Speed mode, which selects the trimming register
 * \param trimming  [in] : Trimming codes to write, the codes must not exceed OPAMP_TRIM_CODE_MAX
 *
 * \return OPAMP_REQUEST_OK when the codes read back as written, OPAMP_REQUEST_ERROR otherwise
 *         (also for an invalid parameter, then nothing is written).
 */
opAmp_RequestState_t OpAmp_Reg_Set_Trimming( opAmp_PeriphId_t         periphId,
                                             opAmp_SpeedMode_t        speedMode,
                                             const opAmp_Trimming_t * const trimming )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_PERIPH_CNT >  periphId  ) &&
        ( OPAMP_SPEED_CNT  >  speedMode ) &&
        ( OPAMP_NULL_PTR   != trimming  )    )
    {
        const opAmp_TrimField_t * const nmos = &opAmp_TrimFieldLut[ speedMode ][ OPAMP_PAIR_NMOS ];
        const opAmp_TrimField_t * const pmos = &opAmp_TrimFieldLut[ speedMode ][ OPAMP_PAIR_PMOS ];

        if( ( OPAMP_TRIM_CODE_MAX >= trimming->Nmos ) &&
            ( OPAMP_TRIM_CODE_MAX >= trimming->Pmos )    )
        {
            const uint32_t regValue = ( (uint32_t)trimming->Nmos << nmos->Pos ) |
                                      ( (uint32_t)trimming->Pmos << pmos->Pos );

            retState = OpAmp_Reg_Set_Verified( periphId, nmos->RegId, ( nmos->Mask | pmos->Mask ), regValue );
        }
        else
        {
            /* A trimming code is out of the field, nothing is written */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid instance, speed mode or pointer, nothing is written */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the trimming codes of both differential pairs for a speed mode.
 *
 * \param periphId  [in]  : OPAMP instance ID
 * \param speedMode [in]  : Speed mode, which selects the trimming register
 * \param trimming  [out] : Trimming codes read from the register
 *
 * \return OPAMP_REQUEST_OK when the codes were read, OPAMP_REQUEST_ERROR for an invalid parameter.
 */
opAmp_RequestState_t OpAmp_Reg_Get_Trimming( opAmp_PeriphId_t  periphId,
                                             opAmp_SpeedMode_t speedMode,
                                             opAmp_Trimming_t * const trimming )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_PERIPH_CNT >  periphId  ) &&
        ( OPAMP_SPEED_CNT  >  speedMode ) &&
        ( OPAMP_NULL_PTR   != trimming  )    )
    {
        const opAmp_TrimField_t * const nmos = &opAmp_TrimFieldLut[ speedMode ][ OPAMP_PAIR_NMOS ];
        const opAmp_TrimField_t * const pmos = &opAmp_TrimFieldLut[ speedMode ][ OPAMP_PAIR_PMOS ];
        const uint32_t nmosCode = OpAmp_Get_RegVal( periphId, nmos->RegId, nmos->Mask ) >> nmos->Pos;
        const uint32_t pmosCode = OpAmp_Get_RegVal( periphId, pmos->RegId, pmos->Mask ) >> pmos->Pos;

        trimming->Nmos = (opAmp_TrimCode_t)nmosCode;
        trimming->Pmos = (opAmp_TrimCode_t)pmosCode;
        retState       = OPAMP_REQUEST_OK;
    }
    else
    {
        /* Invalid instance, speed mode or pointer, nothing is read */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes the trimming code of one differential pair for a speed mode.
 *
 * \param periphId  [in] : OPAMP instance ID
 * \param speedMode [in] : Speed mode, which selects the trimming register
 * \param pair      [in] : Differential pair
 * \param trimCode  [in] : Trimming code, must not exceed OPAMP_TRIM_CODE_MAX
 *
 * \return OPAMP_REQUEST_OK when the code reads back as written, OPAMP_REQUEST_ERROR otherwise
 *         (also for an invalid parameter, then nothing is written).
 */
opAmp_RequestState_t OpAmp_Reg_Set_TrimCode( opAmp_PeriphId_t  periphId,
                                             opAmp_SpeedMode_t speedMode,
                                             opAmp_Pair_t      pair,
                                             opAmp_TrimCode_t  trimCode )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_PERIPH_CNT    >  periphId  ) &&
        ( OPAMP_SPEED_CNT     >  speedMode ) &&
        ( OPAMP_PAIR_CNT      >  pair      ) &&
        ( OPAMP_TRIM_CODE_MAX >= trimCode  )    )
    {
        const opAmp_TrimField_t * const field = &opAmp_TrimFieldLut[ speedMode ][ pair ];

        retState = OpAmp_Reg_Set_Verified( periphId, field->RegId, field->Mask, ( (uint32_t)trimCode << field->Pos ) );
    }
    else
    {
        /* Invalid instance, speed mode, pair or code, nothing is written */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Starts the calibration of a differential pair: the switches are opened (CALON) and the
 *        reference voltage of the pair is selected (CALSEL).
 *
 * \param periphId [in] : OPAMP instance ID
 * \param pair     [in] : Differential pair under calibration
 *
 * \return OPAMP_REQUEST_OK when CALON and CALSEL read back as written, OPAMP_REQUEST_ERROR otherwise.
 */
opAmp_RequestState_t OpAmp_Reg_Set_CalibrationOn( opAmp_PeriphId_t periphId, opAmp_Pair_t pair )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( OPAMP_PAIR_CNT > pair )
    {
        const uint32_t calMask  = ( OPAMP_CSR_CALON | OPAMP_CSR_CALSEL );
        const uint32_t calValue = ( OPAMP_CSR_CALON | opAmp_CalSelLut[ pair ] );

        retState = OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, calMask, calValue );
    }
    else
    {
        /* Invalid differential pair, nothing is written */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Ends the calibration mode: CALON and CALSEL are cleared, the inputs are connected again.
 *
 * \param periphId [in] : OPAMP instance ID
 *
 * \return OPAMP_REQUEST_OK when CALON and CALSEL read back as cleared, OPAMP_REQUEST_ERROR otherwise.
 */
opAmp_RequestState_t OpAmp_Reg_Set_CalibrationOff( opAmp_PeriphId_t periphId )
{
    const uint32_t calMask = ( OPAMP_CSR_CALON | OPAMP_CSR_CALSEL );

    return ( OpAmp_Reg_Set_Verified( periphId, OPAMP_REG_CSR, calMask, OPAMP_REG_BITS_CLEAR ) );
}


/**
 * \brief Reads the comparator output of the calibration mode (CALOUT).
 *
 * \param periphId [in] : OPAMP instance ID
 *
 * \return OPAMP_FLAG_SET when the non-inverting input is above the inverting input,
 *         OPAMP_FLAG_RESET otherwise.
 */
opAmp_FlagState_t OpAmp_Reg_Get_CalOutFlag( opAmp_PeriphId_t periphId )
{
    opAmp_FlagState_t retState = OPAMP_FLAG_RESET;
    const uint32_t    calOut   = OpAmp_Get_RegBit( periphId, OPAMP_REG_CSR, OPAMP_CSR_CALOUT );

    if( OPAMP_REG_BITS_CLEAR != calOut )
    {
        retState = OPAMP_FLAG_SET;
    }
    else
    {
        retState = OPAMP_FLAG_RESET;
    }

    return ( retState );
}


/**
 * \brief Returns the row of the non-inverting input list for an amplifier.
 *
 * \param periphId  [in]  : Amplifier which uses the item, \ref OPAMP_REG_PERIPH_ANY for an item of any amplifier
 * \param inputPlus [in]  : Item of the list, never OPAMP_INPUT_PLUS_UNUSED
 * \param pinInfo   [out] : Pointer to the row (pin and raw value of the VP_SEL field)
 *
 * \return OPAMP_REQUEST_OK for an item of the list which belongs to the amplifier (or to every amplifier),
 *         OPAMP_REQUEST_ERROR otherwise (no row is returned).
 */
opAmp_RequestState_t OpAmp_Reg_Get_InputPlusInfo( opAmp_PeriphId_t               periphId,
                                                  opAmp_InputPlus_t              inputPlus,
                                                  const opAmp_PinInfo_t ** const pinInfo )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_INPUT_PLUS_CNT    >  inputPlus ) &&
        ( OPAMP_INPUT_PLUS_UNUSED != inputPlus ) &&
        ( OPAMP_NULL_PTR          != pinInfo   )    )
    {
        const opAmp_PinInfo_t * const row = &opAmp_InputPlusLut[ inputPlus ];

        if( ( OPAMP_REG_PERIPH_ANY == periphId      ) ||
            ( OPAMP_REG_PERIPH_ANY == row->PeriphId ) ||
            ( periphId             == row->PeriphId )    )
        {
            *pinInfo = row;
            retState = OPAMP_REQUEST_OK;
        }
        else
        {
            /* The item belongs to another amplifier, no row is returned */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Item not in the list or no pointer, no row is returned */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the row of the inverting input list for an amplifier.
 *
 * \param periphId   [in]  : Amplifier which uses the item, \ref OPAMP_REG_PERIPH_ANY for an item of any amplifier
 * \param inputMinus [in]  : Item of the list, never OPAMP_INPUT_MINUS_UNUSED
 * \param pinInfo    [out] : Pointer to the row (pin and raw value of the VM_SEL field)
 *
 * \return OPAMP_REQUEST_OK for an item of the list which belongs to the amplifier (or to every amplifier),
 *         OPAMP_REQUEST_ERROR otherwise (no row is returned).
 */
opAmp_RequestState_t OpAmp_Reg_Get_InputMinusInfo( opAmp_PeriphId_t               periphId,
                                                   opAmp_InputMinus_t             inputMinus,
                                                   const opAmp_PinInfo_t ** const pinInfo )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_INPUT_MINUS_CNT    >  inputMinus ) &&
        ( OPAMP_INPUT_MINUS_UNUSED != inputMinus ) &&
        ( OPAMP_NULL_PTR           != pinInfo    )    )
    {
        const opAmp_PinInfo_t * const row = &opAmp_InputMinusLut[ inputMinus ];

        if( ( OPAMP_REG_PERIPH_ANY == periphId      ) ||
            ( OPAMP_REG_PERIPH_ANY == row->PeriphId ) ||
            ( periphId             == row->PeriphId )    )
        {
            *pinInfo = row;
            retState = OPAMP_REQUEST_OK;
        }
        else
        {
            /* The item belongs to another amplifier, no row is returned */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Item not in the list or no pointer, no row is returned */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the row of the output pin list for an amplifier.
 *
 * \param periphId  [in]  : Amplifier which uses the item, \ref OPAMP_REG_PERIPH_ANY for an item of any amplifier
 * \param outputPin [in]  : Item of the list, never OPAMP_OUTPUT_PIN_UNUSED
 * \param pinInfo   [out] : Pointer to the row (pin)
 *
 * \return OPAMP_REQUEST_OK for an item of the list which belongs to the amplifier (or to every amplifier),
 *         OPAMP_REQUEST_ERROR otherwise (no row is returned).
 */
opAmp_RequestState_t OpAmp_Reg_Get_OutputPinInfo( opAmp_PeriphId_t               periphId,
                                                  opAmp_OutputPin_t              outputPin,
                                                  const opAmp_PinInfo_t ** const pinInfo )
{
    opAmp_RequestState_t retState = OPAMP_REQUEST_ERROR;

    if( ( OPAMP_OUTPUT_PIN_CNT    >  outputPin ) &&
        ( OPAMP_OUTPUT_PIN_UNUSED != outputPin ) &&
        ( OPAMP_NULL_PTR          != pinInfo   )    )
    {
        const opAmp_PinInfo_t * const row = &opAmp_OutputPinLut[ outputPin ];

        if( ( OPAMP_REG_PERIPH_ANY == periphId      ) ||
            ( OPAMP_REG_PERIPH_ANY == row->PeriphId ) ||
            ( periphId             == row->PeriphId )    )
        {
            *pinInfo = row;
            retState = OPAMP_REQUEST_OK;
        }
        else
        {
            /* The item belongs to another amplifier, no row is returned */
            retState = OPAMP_REQUEST_ERROR;
        }
    }
    else
    {
        /* Item not in the list or no pointer, no row is returned */
        retState = OPAMP_REQUEST_ERROR;
    }

    return ( retState );
}

#endif /* OPAMP1 */
