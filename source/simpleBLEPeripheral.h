/**************************************************************************************************
*******
**************************************************************************************************/

/**************************************************************************************************
  Filename:       simpleBLEperipheral.h
  Revised:         
  Revision:        

  Description:    This file contains the Simple BLE Peripheral sample application
                  definitions and prototypes.

 
**************************************************************************************************/

#ifndef SIMPLEBLEPERIPHERAL_H
#define SIMPLEBLEPERIPHERAL_H

#ifdef __cplusplus
extern "C"
{
#endif

/*********************************************************************
 * INCLUDES
 */
 #include "adc.h"

/*********************************************************************
 * CONSTANTS
 */


// Simple BLE Peripheral Task Events
#define SBP_START_DEVICE_EVT      (1 << 0)
#define SBP_RESET_ADV_EVT         (1 << 1)
#define SBP_DEALDATA              (1 << 2)
#define SBP_ROTATE_MAC_EVT        (1 << 3)
#define adcMeasureTask_EVT        (1 << 4)
#define adcStopHal_EVT            (1 << 5)
#define BUTTON_DEBOUNCE_EVENT     (1 << 6)
#define BUTTON_LONG_EVENT         (1 << 7)
#define Save_ID_evt								(1 << 8)
#define Read_ID_evt								(1 << 9)

/*********************************************************************
 * MACROS
 */
#define FIVE_SECONDS              5000
#define MAC_DATA_LEN							6

extern	uint8	dev_mac_data[MAC_DATA_LEN];
extern	uint8	simpleBLEPeripheral_TaskID;
/*********************************************************************
 * FUNCTIONS
 */

/*
 * Task Initialization for the BLE Application
 */
extern void SimpleBLEPeripheral_Init( uint8 task_id );

/*
 * Task Event Processor for the BLE Application
 */
extern uint16 SimpleBLEPeripheral_ProcessEvent( uint8 task_id, uint16 events );

/*********************************************************************
*********************************************************************/

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEBLEPERIPHERAL_H */
