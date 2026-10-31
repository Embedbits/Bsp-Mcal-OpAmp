/**
 * \author Mr.Nobody
 * \file OpAmp_Port.h
 * \ingroup OpAmp
 * \brief OpAmp module public interface header file
 *
 * This file contains the public interface of the module, identical for all
 * supported families. Include this file to use the module from an application
 * or from another module. Every function is documented at its definition in
 * OpAmp.c.
 *
 */

#ifndef OPAMP_OPAMP_PORT_H
#define OPAMP_OPAMP_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "OpAmp_Types.h"                    /* Module types definition        */
/* ============================= TYPEDEFS =================================== */
/* ========================= SYMBOLIC CONSTANTS ============================= */
/* ========================= EXPORTED MACROS ================================ */
/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

/* --------------------------- Module management ----------------------------- */

opAmp_ModuleVersion_t OpAmp_Get_ModuleVersion  ( void );

opAmp_RequestState_t  OpAmp_Init               ( const opAmp_Config_t * const opAmpConfig );
opAmp_RequestState_t  OpAmp_Deinit             ( opAmp_PeriphId_t periphId );
void                  OpAmp_Task               ( void );
opAmp_RequestState_t  OpAmp_Get_DefaultConfig  ( opAmp_Config_t * const opAmpConfig );

/* -------------------------------- Control ------------------------------------ */

opAmp_RequestState_t  OpAmp_Set_PeriphActive   ( opAmp_PeriphId_t periphId );
opAmp_RequestState_t  OpAmp_Set_PeriphInactive ( opAmp_PeriphId_t periphId );
opAmp_RequestState_t  OpAmp_Get_PeriphState    ( opAmp_PeriphId_t periphId, opAmp_State_t * const opAmpState );

/* ------------------------------- Function ------------------------------------ */

opAmp_RequestState_t  OpAmp_Set_Mode           ( opAmp_PeriphId_t periphId, opAmp_Mode_t mode );
opAmp_RequestState_t  OpAmp_Get_Mode           ( opAmp_PeriphId_t periphId, opAmp_Mode_t * const mode );
opAmp_RequestState_t  OpAmp_Set_Gain           ( opAmp_PeriphId_t periphId, opAmp_Gain_t gain );
opAmp_RequestState_t  OpAmp_Get_Gain           ( opAmp_PeriphId_t periphId, opAmp_Gain_t * const gain );
opAmp_RequestState_t  OpAmp_Set_InputPlus      ( opAmp_PeriphId_t periphId, opAmp_InputPlus_t inputPlus );
opAmp_RequestState_t  OpAmp_Get_InputPlus      ( opAmp_PeriphId_t periphId, opAmp_InputPlus_t * const inputPlus );
opAmp_RequestState_t  OpAmp_Set_InputMinus     ( opAmp_PeriphId_t periphId, opAmp_InputMinus_t inputMinus );
opAmp_RequestState_t  OpAmp_Get_InputMinus     ( opAmp_PeriphId_t periphId, opAmp_InputMinus_t * const inputMinus );
opAmp_RequestState_t  OpAmp_Set_SpeedMode      ( opAmp_PeriphId_t periphId, opAmp_SpeedMode_t speedMode );
opAmp_RequestState_t  OpAmp_Get_SpeedMode      ( opAmp_PeriphId_t periphId, opAmp_SpeedMode_t * const speedMode );
opAmp_RequestState_t  OpAmp_Set_AdcConnection  ( opAmp_PeriphId_t periphId, opAmp_FunctionState_t adcConnection );
opAmp_RequestState_t  OpAmp_Get_AdcConnection  ( opAmp_PeriphId_t periphId,
                                                 opAmp_FunctionState_t * const adcConnection );

/* ------------------------------ Calibration ---------------------------------- */

opAmp_RequestState_t  OpAmp_Set_Calibration    ( opAmp_PeriphId_t periphId );
opAmp_RequestState_t  OpAmp_Get_CalibrationResult( opAmp_PeriphId_t periphId,
                                                   opAmp_CalibrationResult_t * const calibrationResult );
opAmp_RequestState_t  OpAmp_Get_Trimming       ( opAmp_PeriphId_t periphId, opAmp_Trimming_t * const trimming );
opAmp_RequestState_t  OpAmp_Set_Trimming       ( opAmp_PeriphId_t periphId, const opAmp_Trimming_t * const trimming );
opAmp_RequestState_t  OpAmp_Set_TrimmingSource ( opAmp_PeriphId_t periphId, opAmp_TrimmingSource_t trimmingSource );
opAmp_RequestState_t  OpAmp_Get_TrimmingSource ( opAmp_PeriphId_t periphId,
                                                 opAmp_TrimmingSource_t * const trimmingSource );

/* --------------------------------- Lock -------------------------------------- */

opAmp_RequestState_t  OpAmp_Set_Lock           ( opAmp_PeriphId_t periphId );
opAmp_RequestState_t  OpAmp_Get_LockState      ( opAmp_PeriphId_t periphId, opAmp_FunctionState_t * const lockState );

/* --------------------------------- Pins -------------------------------------- */

opAmp_RequestState_t  OpAmp_InitInputPlusGpio  ( opAmp_InputPlus_t inputPlus );
opAmp_RequestState_t  OpAmp_InitInputMinusGpio ( opAmp_InputMinus_t inputMinus );
opAmp_RequestState_t  OpAmp_InitOutputGpio     ( opAmp_OutputPin_t outputPin );

#ifdef __cplusplus
}
#endif

#endif /* OPAMP_OPAMP_PORT_H */
