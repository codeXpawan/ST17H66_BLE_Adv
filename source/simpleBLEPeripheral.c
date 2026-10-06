/**************************************************************************************************
*******
**************************************************************************************************/

/**************************************************************************************************
  Filename:       simpleBLEPeripheral.c
  Revised:        
  Revision:       

  Description:    This file contains the Simple BLE Peripheral sample application
                  

**************************************************************************************************/
/*********************************************************************
 * INCLUDES
 */
#include "bcomdef.h"
#include "rf_phy_driver.h"
#include "global_config.h"
#include "OSAL.h"
#include "OSAL_PwrMgr.h"
#include "gatt.h"
#include "hci.h"
#include "gapgattserver.h"
#include "gattservapp.h"
#include "devinfoservice.h"
#include "sbpProfile_ota.h"
#include "ota_app_service.h"
#include "peripheral.h"
#include "gapbondmgr.h"
#include "pwrmgr.h"
#include "gpio.h"
#include "simpleBLEPeripheral.h"
#include "ll.h"
#include "ll_hw_drv.h"
#include "ll_def.h"
#include "hci_tl.h"
#include "flash.h"
#include "adc.h"
#include "fs.h"
/*********************************************************************
 * MACROS
 */
//#define LOG(...)  
/*********************************************************************
 * CONSTANTS
 */

// How often to perform periodic event
#define SBP_PERIODIC_EVT_PERIOD					5000

#define DEVINFO_SYSTEM_ID_LEN					8
#define DEVINFO_SYSTEM_ID						0
 
#define DEFAULT_DISCOVERABLE_MODE				GAP_ADTYPE_FLAGS
// Minimum connection interval (units of 1.25ms, 80=100ms) if automatic parameter update request is enabled
#define DEFAULT_DESIRED_MIN_CONN_INTERVAL		8//32//80
// Maximum connection interval (units of 1.25ms, 800=1000ms) if automatic parameter update request is enabled
#define DEFAULT_DESIRED_MAX_CONN_INTERVAL		16//48//800
// Slave latency to use if automatic parameter update request is enabled
#define DEFAULT_DESIRED_SLAVE_LATENCY			0
// Supervision timeout value (units of 10ms, 1000=10s) if automatic parameter update request is enabled
#define DEFAULT_DESIRED_CONN_TIMEOUT			300//1000
// Whether to enable automatic parameter update request when a connection is formed
#define DEFAULT_ENABLE_UPDATE_REQUEST			TRUE
// Connection Pause Peripheral time value (in seconds)
#define DEFAULT_CONN_PAUSE_PERIPHERAL			6
#define INVALID_CONNHANDLE						0xFFFF
// Default passcode
#define DEFAULT_PASSCODE						0//19655
// Length of bd addr as a string
#define B_ADDR_STR_LEN							15
#define RESOLVING_LIST_ENTRY_NUM				10
// Offset of advertData&scanRspData
#define	RSP_OFFSET_MAC							4

/*********************************************************************
 * build define
 */

/*********************************************************************
 * TYPEDEFS
 */

/*********************************************************************
 * GLOBAL VARIABLES
 */
#define MAX_SAMPLE_POINT    64
uint16_t adc_debug[6][MAX_SAMPLE_POINT];
static uint8_t channel_done_flag = 0;
uint16_t current_voltage = 0;
uint8_t key[16] = {
    0x00,0x01,0x02,0x03,
    0x04,0x05,0x06,0x07,
    0x08,0x09,0x0A,0x0B,
    0x0C,0x0D,0x0E,0x0F
};

uint8_t plain[16] = {
    0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00
};

uint8_t extracted[16] = {0};
uint16 id_len = 0;

uint8_t cipher[16];


perStatsByChan_t g_perStatsByChanTest;

#define UART_RX_BUFFER_SIZE 64

static uint8_t uart_rx_buffer[UART_RX_BUFFER_SIZE];
static uint16_t uart_rx_length = 0;


/*********************************************************************
 * EXTERNAL VARIABLES
 */
volatile uint8_t g_current_advType = LL_ADV_NONCONNECTABLE_UNDIRECTED_EVT;


/*********************************************************************
 * EXTERNAL FUNCTIONS
 */


/*********************************************************************
 * LOCAL VARIABLES
 */
uint8	simpleBLEPeripheral_TaskID;   // Task ID for internal task/event processing

static	gaprole_States_t	gapProfileState	=	GAPROLE_INIT;


//for button
typedef enum
{
    IDLE,
    PRESS_DEBOUNCE,
    PRESSED,
    RELEASE_DEBOUNCE
} ButtonState;

ButtonState state = IDLE;

bool buttonPressed = false;
uint32_t pressTick;


//for UART cmd
typedef enum
{
    UART_HeaderPos0 = 0x00,
    UART_HeaderPos1 = 0x01,
    UART_CommandPos = 0x02,
    UART_PayloadLengthMSBPos = 0x03,
    UART_PayloadLengthLSBPos = 0x04,
    UART_PayloadPos = 0x05
} UART_FrameStructure;

typedef enum
{
    UART_FrameHeader0 = 0x52,
    UART_FrameHeader1 = 0x45
} UART_FrameControl;

typedef enum
{
    CMD_SaveNewId = 0x49,
    CMD_CurrentId = 0x44
} UART_Command;

#define UART_FRAME_MIN_SIZE       6       // Header(2) + CMD(1) + LEN(2) + CHECKSUM(1)
#define UART_ID_SIZE              16

#define UART_CHECKSUM_POS(len)    (5 + (len))

/* ADC internal monitor setting
    channel:
    is_differential_mode:
    is_high_resolution:
    [bit7~bit2]=[p20,p15~p11],ignore[bit1,bit0]
    when measure adc(not battery),we'd better use high_resolution.
    when measure battery,we'd better use no high_resolution and keep the gpio alone.

    differential_mode is rarely used,
    if use please config channel as one of [ADC_CH3DIFF,ADC_CH2DIFF,ADC_CH1DIFF],
    and is_high_resolution as one of [0x80,0x20,0x08],
    then the pair of [P20~P15,P14~P13,P12~P11] will work.
    other adc channel cannot work.
*/
adc_Cfg_t adc_cfg =
{
    .channel = ADC_BIT(ADC_CH3P_P20),
    .is_continue_mode = FALSE,
    .is_differential_mode = 0x00,
    .is_high_resolution = 0x7f,
};

uint8	dev_mac_data[MAC_DATA_LEN]	=	{0x00,0x00,0x00,0x00,0x00,0x00};
// GAP - SCAN RSP data (max size = 31 bytes)
static uint8 scanRspData[] =
{
	0x0E, 
	GAP_ADTYPE_MANUFACTURER_SPECIFIC, 
	0xFF, 0xFF, 
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0x66,
    0xFF,
    0x03, 0x04,
	0x00,
};

// advert data for iBeacon
static uint8 advertData[] =
{
    // Flags
    0x02,
    GAP_ADTYPE_FLAGS,
    DEFAULT_DISCOVERABLE_MODE | GAP_ADTYPE_FLAGS_BREDR_NOT_SUPPORTED,
	
    // Service Data
    0x19,                           // 23 bytes follow
    GAP_ADTYPE_SERVICE_DATA,
    HI_UINT16(SIMPLEPROFILE_SERV_UUID2),
		LO_UINT16(SIMPLEPROFILE_SERV_UUID2),
    HI_UINT16(SIMPLEPROFILE_SERV_UUID),
		LO_UINT16(SIMPLEPROFILE_SERV_UUID),

    0xFF,0xFF,                      // Battery
    0xFF,0xFF,                      // Random

    0x01,0x02,0x03,0x04,
    0x05,0x06,0x07,0x08,
    0x09,0x0A,0x0B,0x0C,
    0x0D,0x0E,0x0F,0x00,
};
// GAP GATT Attributes
static uint8 attDeviceName[GAP_DEVICE_NAME_LEN] = "REPL";
/*********************************************************************
 * LOCAL FUNCTIONS
 */
static void simpleBLEPeripheral_ProcessOSALMsg( osal_event_hdr_t *pMsg );
static void peripheralStateNotificationCB( gaprole_States_t newState );
static void simpleProfileChangeCB( uint8 paramID );
static void peripheralStateReadRssiCB( int8 rssi  );
static void adcMeasureTask( void );
void encryptUniqueId(uint16 random_num);
void gpio_init_example(void);
void init_uart();
static uint8_t UART_CalculateChecksum(uint8_t *data, uint16_t len);
static void UART_SendFrame(uint8_t cmd, uint8_t *payload, uint16_t payload_len);

/*********************************************************************
 * PROFILE CALLBACKS
 */

// GAP Role Callbacks
static gapRolesCBs_t simpleBLEPeripheral_PeripheralCBs =
{
    peripheralStateNotificationCB,  // Profile State Change Callbacks
    peripheralStateReadRssiCB       // When a valid RSSI is read from controller (not used by application)
};
#if (DEF_GAPBOND_MGR_ENABLE==1)
// GAP Bond Manager Callbacks, add 2017-11-15
static gapBondCBs_t simpleBLEPeripheral_BondMgrCBs =
{
	NULL,                     // Passcode callback (not used by application)
	NULL                      // Pairing / Bonding state Callback (not used by application)
};
#endif
// Simple GATT Profile Callbacks
static simpleProfileCBs_t simpleBLEPeripheral_SimpleProfileCBs =
{
    simpleProfileChangeCB    // Charactersitic value change callback
};

/*********************************************************************
 * PUBLIC FUNCTIONS
 */

/*********************************************************************
 * @fn      SimpleBLEPeripheral_Init
 *
 * @brief   Initialization function for the Simple BLE Peripheral App Task.
 *          This is called during initialization and should contain
 *          any application specific initialization (ie. hardware
 *          initialization/setup, table initialization, power up
 *          notificaiton ... ).
 *
 * @param   task_id - the ID assigned by OSAL.  This ID should be
 *                    used to send messages and set timers.
 *
 * @return  none
 */
void SimpleBLEPeripheral_Init( uint8 task_id )
{
    simpleBLEPeripheral_TaskID = task_id;
	
		//starting the adc measure task
		adcMeasureTask();
		//making pin 14 as a button
		gpio_init_example();
		//initializing uart
		init_uart();
	// hal_pwrmgr_lock(MOD_UART1);
		
//	uint8	i	=	0;

    // Setup the GAP
    VOID GAP_SetParamValue( TGAP_CONN_PAUSE_PERIPHERAL, DEFAULT_CONN_PAUSE_PERIPHERAL );
  
    // Setup the GAP Peripheral Role Profile
    {
        // device starts advertising upon initialization
        uint8 initial_advertising_enable	=	FALSE;

        uint8 enable_update_request			=	DEFAULT_ENABLE_UPDATE_REQUEST;
        uint8 advChnMap						=	GAP_ADVCHAN_37 | GAP_ADVCHAN_38 | GAP_ADVCHAN_39; 
        
        // By setting this to zero, the device will go into the waiting state after
        // being discoverable for 30.72 second, and will not being advertising again
        // until the enabler is set back to TRUE
        uint16 gapRole_AdvertOffTime	=	1;
    
        uint16 desired_min_interval		=	DEFAULT_DESIRED_MIN_CONN_INTERVAL;
        uint16 desired_max_interval		=	DEFAULT_DESIRED_MAX_CONN_INTERVAL;
        uint16 desired_slave_latency	=	DEFAULT_DESIRED_SLAVE_LATENCY;
        uint16 desired_conn_timeout		=	DEFAULT_DESIRED_CONN_TIMEOUT;
		
        uint8 peerPublicAddr[] = {
			0x01,
			0x02,
			0x03,
			0x04,
			0x05,
			0x06
		};

		{
			hal_flash_read(0x4004, dev_mac_data, 2);
			hal_flash_read(0x4000, dev_mac_data+2, 4);
			LOG("dev_mac_data: 0x");
			LOG_DUMP_BYTE(dev_mac_data, MAC_DATA_LEN);
			VOID osal_memcpy(scanRspData + RSP_OFFSET_MAC, dev_mac_data, MAC_DATA_LEN);
		}

        uint8 advType =g_current_advType;// LL_ADV_NONCONNECTABLE_UNDIRECTED_EVT;//LL_ADV_SCANNABLE_UNDIRECTED_EVT;//LL_ADV_CONNECTABLE_LDC_DIRECTED_EVT;//;    // it seems a  bug to set GAP_ADTYPE_ADV_NONCONN_IND = 0x03
        GAPRole_SetParameter( GAPROLE_ADV_EVENT_TYPE,	sizeof( uint8 ),		&advType );
				GAPRole_SetParameter( GAPROLE_ADV_DIRECT_ADDR,	sizeof(peerPublicAddr), peerPublicAddr);
        // set adv channel map
        GAPRole_SetParameter( GAPROLE_ADV_CHANNEL_MAP,	sizeof( uint8 ),		&advChnMap);        
        // Set the GAP Role Parameters
        GAPRole_SetParameter( GAPROLE_ADVERT_ENABLED,	sizeof( uint8 ),		&initial_advertising_enable );
        GAPRole_SetParameter( GAPROLE_ADVERT_OFF_TIME,	sizeof( uint16 ),		&gapRole_AdvertOffTime 	);
        //GAPRole_SetParameter( GAPROLE_SCAN_RSP_DATA,	sizeof( scanRspData),	scanRspData	);
        GAPRole_SetParameter( GAPROLE_ADVERT_DATA,		sizeof( advertData ),	advertData	);
        //GAPRole_SetParameter( GAPROLE_PARAM_UPDATE_ENABLE,	sizeof( uint8  ),	&enable_update_request	);
        //GAPRole_SetParameter( GAPROLE_MIN_CONN_INTERVAL,	sizeof( uint16 ),	&desired_min_interval	);
        //GAPRole_SetParameter( GAPROLE_MAX_CONN_INTERVAL,	sizeof( uint16 ),	&desired_max_interval	);
        //GAPRole_SetParameter( GAPROLE_SLAVE_LATENCY,		sizeof( uint16 ),	&desired_slave_latency	);
        //GAPRole_SetParameter( GAPROLE_TIMEOUT_MULTIPLIER,	sizeof( uint16 ),	&desired_conn_timeout	);
    }

	// Set the GAP Characteristics
	GGS_SetParameter( GGS_DEVICE_NAME_ATT, GAP_DEVICE_NAME_LEN, attDeviceName );

    // Set advertising interval
    {
        uint16 advInt = 1600;//400;//2400;//1600;//1600;//800;//1600;   // actual time = advInt * 625us

        GAP_SetParamValue( TGAP_LIM_DISC_ADV_INT_MIN, advInt );
        GAP_SetParamValue( TGAP_LIM_DISC_ADV_INT_MAX, advInt );
        GAP_SetParamValue( TGAP_GEN_DISC_ADV_INT_MIN, advInt );
        GAP_SetParamValue( TGAP_GEN_DISC_ADV_INT_MAX, advInt );
    }
#if (DEF_GAPBOND_MGR_ENABLE==1)    
    // Setup the GAP Bond Manager, add 2017-11-15
    {
		uint32 passkey = DEFAULT_PASSCODE;
		uint8 pairMode = GAPBOND_PAIRING_MODE_WAIT_FOR_REQ;
		uint8 mitm = TRUE;
		uint8 ioCap = GAPBOND_IO_CAP_NO_INPUT_NO_OUTPUT;
		uint8 bonding = TRUE;
		GAPBondMgr_SetParameter( GAPBOND_DEFAULT_PASSCODE, sizeof ( uint32 ), &passkey );
		GAPBondMgr_SetParameter( GAPBOND_PAIRING_MODE, sizeof ( uint8 ), &pairMode );
		GAPBondMgr_SetParameter( GAPBOND_MITM_PROTECTION, sizeof ( uint8 ), &mitm );
		GAPBondMgr_SetParameter( GAPBOND_IO_CAPABILITIES, sizeof ( uint8 ), &ioCap );
		GAPBondMgr_SetParameter( GAPBOND_BONDING_ENABLED, sizeof ( uint8 ), &bonding );
    }
#endif    
    // Initialize GATT attributes
	GGS_AddService( GATT_ALL_SERVICES );            	// 	GAP
	GATTServApp_AddService( GATT_ALL_SERVICES );    	// 	GATT attributes
//	DevInfo_AddService();                           	// 	Device Information Service
	SimpleProfile_AddService( GATT_ALL_SERVICES );  	// 	Simple GATT Profile
	uint8	OTA_Passward_AscII[8]	=	{'R','G','B','L','i','g','h','t'};
	//ota_app_AddService_UseKey(8,OTA_Passward_AscII);
	ota_app_AddService();

    #if (0)
    {
		uint8_t mtuSet = 247;
		llInitFeatureSet2MPHY(TRUE);
		llInitFeatureSetDLE(TRUE);
		ATT_SetMTUSizeMax(mtuSet);
//		LOG("[2Mbps | DLE | MTU %d] \n",mtuSet);
    }
    #else
	    ATT_SetMTUSizeMax(23);
	    llInitFeatureSet2MPHY(FALSE);
	    llInitFeatureSetDLE(FALSE);
    #endif
    // Setup a delayed profile startup
    osal_set_event( simpleBLEPeripheral_TaskID, SBP_START_DEVICE_EVT );
    // for receive HCI complete message
    GAP_RegisterForHCIMsgs(simpleBLEPeripheral_TaskID);

	LL_PLUS_PerStats_Init(&g_perStatsByChanTest);

	LOG("=====SimpleBLEPeripheral_Init Done=======\n");

}

/*********************************************************************
 * @fn      SimpleBLEPeripheral_ProcessEvent
 *
 * @brief   Simple BLE Peripheral Application Task event processor.  This function
 *          is called to process all events for the task.  Events
 *          include timers, messages and any other user defined events.
 *
 * @param   task_id  - The OSAL assigned task ID.
 * @param   events - events to process.  This is a bit map and can
 *                   contain more than one event.
 *
 * @return  events not processed
 */
uint16 SimpleBLEPeripheral_ProcessEvent( uint8 task_id, uint16 events )
{
    VOID task_id; // OSAL required parameter that isn't used in this function

    if ( events & SYS_EVENT_MSG )
    {
        uint8 *pMsg;

        if ( (pMsg = osal_msg_receive( simpleBLEPeripheral_TaskID )) != NULL )
        {
            simpleBLEPeripheral_ProcessOSALMsg( (osal_event_hdr_t *)pMsg );

            // Release the OSAL message
            VOID osal_msg_deallocate( pMsg );
        }

        // return unprocessed events
        return (events ^ SYS_EVENT_MSG);
    }

    if ( events & SBP_START_DEVICE_EVT )
    {
        // Start the Device
        VOID GAPRole_StartDevice( &simpleBLEPeripheral_PeripheralCBs );
    #if (DEF_GAPBOND_MGR_ENABLE==1)
        // Start Bond Manager, 2017-11-15
        VOID GAPBondMgr_Register( &simpleBLEPeripheral_BondMgrCBs );
    #endif
        HCI_LE_ReadResolvingListSizeCmd();

        return ( events ^ SBP_START_DEVICE_EVT );
    }
    // enable adv
    if ( events & SBP_RESET_ADV_EVT )
    {
        uint8 initial_advertising_enable = TRUE;
        GAPRole_SetParameter( GAPROLE_ADVERT_ENABLED, sizeof( uint8 ), &initial_advertising_enable );
        return ( events ^ SBP_RESET_ADV_EVT );
    } 
		
		if(events & SBP_ROTATE_MAC_EVT)
		{
				LOG("Rotate MAC Timer\n");

				uint8 adv = FALSE;

				GAPRole_SetParameter(
						GAPROLE_ADVERT_ENABLED,
						sizeof(uint8),
						&adv);

				return (events ^ SBP_ROTATE_MAC_EVT);
		}
		
		if ( events & adcStopHal_EVT )
    {
        // Perform periodic heart rate task
				 hal_adc_stop();
				 hal_clk_reset(MOD_ADCC); 						
        return (events ^ adcStopHal_EVT);
    }

    if ( events & adcMeasureTask_EVT )
    {
        // Perform periodic heart rate task
        //LOG("adcMeasureTask_EVT\n");
        adcMeasureTask();
        return (events ^ adcMeasureTask_EVT);
    }
		
		 if ( events & BUTTON_DEBOUNCE_EVENT )
    {
        if(state == PRESS_DEBOUNCE)
				{
						if(hal_gpio_read(P14))
						{
								state = PRESSED;

								pressTick = getMcuPrecisionCount();

								osal_start_timerEx(simpleBLEPeripheral_TaskID,
																	 BUTTON_LONG_EVENT,
																	 5000);

								LOG("Button Pressed");
						}
						else
						{
								state = IDLE;
						}
				}
				if(state == RELEASE_DEBOUNCE)
				{
						if(!hal_gpio_read(P14))
						{
								state = IDLE;

								osal_stop_timerEx(simpleBLEPeripheral_TaskID,
																	BUTTON_LONG_EVENT);

								uint32_t hold =
										(getMcuPrecisionCount() - pressTick);

								if(hold >= FIVE_SECONDS)
								{
										LOG("Long Release");
								}
								else
								{
										LOG("Short Release");
								}
						}
						else
						{
								state = PRESSED;
						}
				}
        return (events ^ BUTTON_DEBOUNCE_EVENT);
    }
		
		if(events & BUTTON_LONG_EVENT)
		{
			if(state == PRESSED)
				{
						LOG("Held for 5 seconds");

						// Perform action immediately while still pressed
				}
				return (events ^ BUTTON_LONG_EVENT);
		}

	if(events & SBP_DEALDATA){
		LOG("\ndeal app datas in events!!!\n");
		return(events ^ SBP_DEALDATA);
	}
	
	if(events & Save_ID_evt)
	{
		uint8_t ret = hal_fs_item_write(0x0001, plain, sizeof(plain));
		LOG("ret in save evt : %d",ret);
		return(events ^ Save_ID_evt);
	}
	
	if(events & Read_ID_evt)
	{
		uint8_t ret = hal_fs_item_read(0x0001,extracted, sizeof(extracted), &id_len);
		LOG("ret in read evt : %d",ret);
		UART_SendFrame(
							CMD_CurrentId,
							extracted,
							16
						);
		return(events ^ Read_ID_evt);
	}
    // Discard unknown events
    return 0;
}

/*********************************************************************
 * @fn      simpleBLEPeripheral_ProcessOSALMsg
 *
 * @brief   Process an incoming task message.
 *
 * @param   pMsg - message to process
 *
 * @return  none
 */
static void simpleBLEPeripheral_ProcessOSALMsg( osal_event_hdr_t *pMsg )
{
	hciEvt_CmdComplete_t *pHciMsg;

	switch ( pMsg->event ){  
		case HCI_GAP_EVENT_EVENT:{
			switch( pMsg->status ){
				case HCI_COMMAND_COMPLETE_EVENT_CODE:
					pHciMsg = (hciEvt_CmdComplete_t *)pMsg;
					LOG("==> HCI_COMMAND_COMPLETE_EVENT_CODE: %x\n", pHciMsg->cmdOpcode);
					//safeToDealloc = gapProcessHCICmdCompleteEvt( (hciEvt_CmdComplete_t *)pMsg );
				break;
				
				default:
					//safeToDealloc = FALSE;  // Send to app
				break;
			}
		}
	}
}
/*********************************************************************
 * @fn      peripheralStateReadRssiCB
 *
 * @brief   Notification from the profile of a state change.
 *
 * @param   newState - new state
 *
 * @return  none
 */
static void peripheralStateReadRssiCB( int8  rssi )
{
}

/*********************************************************************
 * @fn      peripheralStateNotificationCB
 *
 * @brief   Notification from the profile of a state change.
 *
 * @param   newState - new state
 *
 * @return  none
 */
 static void peripheralStateNotificationCB( gaprole_States_t newState )
{
    switch ( newState )
    {
        case GAPROLE_STARTED:
        {
            #if(0) 
            uint8 systemId[DEVINFO_SYSTEM_ID_LEN];
            // use 6 bytes of device address for 8 bytes of system ID value
            systemId[0] = ownAddress[0];
            systemId[1] = ownAddress[1];
            systemId[2] = ownAddress[2];
        
            // set middle bytes to zero
            systemId[4] = 0x00;
            systemId[3] = 0x00;
        
            // shift three bytes up
            systemId[7] = ownAddress[5];
            systemId[6] = ownAddress[4];
            systemId[5] = ownAddress[3];
        
            DevInfo_SetParameter(DEVINFO_SYSTEM_ID, DEVINFO_SYSTEM_ID_LEN, systemId);
            #endif    
			extern uint8 ownPublicAddr[LL_DEVICE_ADDR_LEN];
			// update MAC.Attention to the sequence of MAC address!!!
			//for(uint8 i = 0;i < LL_DEVICE_ADDR_LEN;i++){
				//ownPublicAddr[i]	=	i;
			//}
			GAP_ConfigDeviceAddr(ADDRTYPE_PRIVATE_NONRESOLVE, NULL);

            LOG("Gaprole_start:\n");
			osal_start_timerEx(simpleBLEPeripheral_TaskID, SBP_ROTATE_MAC_EVT, 30000);        // 30 seconds
			osal_set_event(simpleBLEPeripheral_TaskID, SBP_RESET_ADV_EVT);                                     
        }
        break;
        
        case GAPROLE_ADVERTISING:
		{
			LOG("Gaprole_adversting:\n");
			adcMeasureTask();
		}   
        break;
        
        case GAPROLE_CONNECTED:
            HCI_PPLUS_ConnEventDoneNoticeCmd(simpleBLEPeripheral_TaskID, NULL); 
            LOG("Gaprole_Connected:\n");
        break;
        
        case GAPROLE_CONNECTED_ADV:
	    break;      
        case GAPROLE_WAITING:
        	LOG("Gaprole_Disconnection:\n");
					uint16 random_num = osal_rand();
					encryptUniqueId(random_num);
					GAP_ConfigDeviceAddr(ADDRTYPE_PRIVATE_NONRESOLVE, NULL);
					advertData[9] = LO_UINT16(current_voltage);
					advertData[10] = HI_UINT16(current_voltage);
					advertData[11] = LO_UINT16(random_num);
					advertData[12] = HI_UINT16(random_num);
				  osal_memcpy(&advertData[13],cipher,16);
					GAPRole_SetParameter( GAPROLE_ADVERT_DATA,		sizeof( advertData ),	advertData	);
					uint8 adv = TRUE;
					GAPRole_SetParameter(
							GAPROLE_ADVERT_ENABLED,
							sizeof(adv),
							&adv);
					osal_start_timerEx(simpleBLEPeripheral_TaskID, SBP_ROTATE_MAC_EVT, 30000);        // 30 seconds
        break;
        
        case GAPROLE_WAITING_AFTER_TIMEOUT:
        	LOG("Gaprole_waitting_after_timerout:\n");
        break;
        
        case GAPROLE_ERROR:
        break;
        
        default:
        break;        
    }  
    gapProfileState = newState;
	LOG("[GAP ROLE %d]\n",newState);
     
    VOID gapProfileState;     
}


/*********************************************************************
 * @fn      simpleProfileChangeCB
 *
 * @brief   Callback from SimpleBLEProfile indicating a value change
 *
 * @param   paramID - parameter ID of the value that was changed.
 *
 * @return  none
 */
static void simpleProfileChangeCB( uint8 paramID )
{
    
	switch( paramID )
	{
		case SIMPLEPROFILE_CHAR1:
 
		break;

		default:
			// not process other attribute change
		break;
	}
}

static void adc_evt(adc_Evt_t* pev)
{
    float value = 0;
    int i = 0;
    bool is_high_resolution = FALSE;
    bool is_differential_mode = FALSE;
    uint8_t ch = 0;
	
		//LOG("%d\t%d",pev->ch, pev->type);

    if((pev->type != HAL_ADC_EVT_DATA) || (pev->ch < 2))
        return;

    osal_memcpy(adc_debug[pev->ch-2],pev->data,2*(pev->size));
    channel_done_flag |= BIT(pev->ch);

    if(channel_done_flag == adc_cfg.channel)
    {
        for(i=2; i<8; i++)
        {
            if(channel_done_flag & BIT(i))
            {
                is_high_resolution = (adc_cfg.is_high_resolution & BIT(i))?TRUE:FALSE;
                is_differential_mode = (adc_cfg.is_differential_mode & BIT(i))?TRUE:FALSE;
                value = hal_adc_value_cal((adc_CH_t)i,adc_debug[i-2], pev->size, is_high_resolution,is_differential_mode);

                switch(i)
                {
                case ADC_CH1N_P11:
                    ch=11;
                    break;

                case ADC_CH1P_P23:
                    ch=23;
                    break;

                case ADC_CH2N_P24:
                    ch=24;
                    break;

                case ADC_CH2P_P14:
                    ch=14;
                    break;

                case ADC_CH3N_P15:
                    ch=15;
                    break;

                case ADC_CH3P_P20:
                    ch=20;
										current_voltage = (uint16_t)(value*1000);
                    break;

                default:
                    break;
                }

                if(ch!=0)
                {
                    LOG("P%d %d mv ",ch,(int)(value*1000));
                }
                else
                {
                    LOG("invalid channel\n");
                }
            }
        }

        LOG(" mode:%d \n",adc_cfg.is_continue_mode);
        channel_done_flag = 0;

        //if(adc_cfg.is_continue_mode == FALSE)
        //{
        //    osal_start_timerEx(adcDemo_TaskID, adcMeasureTask_EVT,1000);
        //}
    }
}

/*********************************************************************
 * @fn      adcMeasureTask
 *
 * @brief   Initializing the measuring task
 *
 * @param   none
 *
 * @return  none
 */
static void adcMeasureTask( void )
{
    int ret;
    bool batt_mode = TRUE;
    uint8_t batt_ch = ADC_CH3P_P20;
    GPIO_Pin_e pin;

    LOG("adcMeasureTask\n");
    if(FALSE == batt_mode)
    {
        ret = hal_adc_config_channel(adc_cfg, adc_evt);
    }
    else
    {
        if((((1 << batt_ch) & adc_cfg.channel) == 0) || (adc_cfg.is_differential_mode != 0x00))
            return;

        pin = s_pinmap[batt_ch];
        hal_gpio_cfg_analog_io(pin,Bit_DISABLE);
        hal_gpio_write(pin, 1);
        ret = hal_adc_config_channel(adc_cfg, adc_evt);
        hal_gpio_cfg_analog_io(pin,Bit_DISABLE);
    }

    if(ret)
    {
        LOG("ret = %d\n",ret);
        return;
    }

    hal_adc_start();
		osal_start_timerEx(simpleBLEPeripheral_TaskID, adcStopHal_EVT,50);
		LOG("Hal Started");
}

/*********************************************************************
*********************************************************************/


void encryptUniqueId(uint16_t random_num)
	{
		uint8_t session_key[16];
		uint16_t random_num_XOR = random_num ^ 0xC0DE;
		uint8_t blk[16] = {0};
	  blk[0] = random_num_XOR & 0xFF;
	  blk[1] = random_num_XOR >> 8;
	  LL_Encrypt(key, blk, session_key);
		LL_Encrypt(session_key, plain, cipher);
		
		LOG("Plain: ");
		for (int i = 0; i < 16; i++)
		{
				LOG("%02X ", plain[i]);
		}
		LOG("\r\n");
		
		LOG("Cipher: ");
		for (int i = 0; i < 16; i++)
		{
				LOG("%02X ", cipher[i]);
		}
		LOG("\r\n");
	}
	
void posedge_callback(GPIO_Pin_e pin, IO_Wakeup_Pol_e type)
{
		LOG("Posedge state=%d\n", state);
    if(state == IDLE)
    {
        state = PRESS_DEBOUNCE;

        uint8_t ret = osal_start_timerEx(simpleBLEPeripheral_TaskID,
                           BUTTON_DEBOUNCE_EVENT,
                           20);
			LOG("Timer ret=%d\n", ret);
			
    }
}

void negedge_callback(GPIO_Pin_e pin, IO_Wakeup_Pol_e type)
{
		 LOG("Negedge state=%d\n", state);
    if(state == PRESSED)
    {
        state = RELEASE_DEBOUNCE;

        uint8_t ret = osal_start_timerEx(simpleBLEPeripheral_TaskID,
                           BUTTON_DEBOUNCE_EVENT,
                           20);
			LOG("Timer ret=%d\n", ret);
			
    }
}

void gpio_init_example(void)
{
    hal_gpio_init();

    hal_gpio_pull_set(P14, PULL_DOWN);

    hal_gpioin_register(
        GPIO_P14,
        posedge_callback,
        negedge_callback);
}


static void my_uart_handler(uart_Evt_t *evt)
{
    switch(evt->type)
    {
        case UART_EVT_TYPE_RX_DATA:
		case UART_EVT_TYPE_RX_DATA_TO:
		{
			LOG("UART RX : Received %d bytes\n", evt->len);

			for (int i = 0; i < evt->len; i++)
			{
				LOG("%02X ", evt->data[i]);
			}

			LOG("\n");

			// ---------------------------------------------------------
			// Append received bytes to persistent buffer
			// ---------------------------------------------------------

			if ((uart_rx_length + evt->len) > UART_RX_BUFFER_SIZE)
			{
				LOG("UART RX buffer overflow\n");

				uart_rx_length = 0;

				break;
			}

			osal_memcpy(
				&uart_rx_buffer[uart_rx_length],
				evt->data,
				evt->len
			);

			uart_rx_length += evt->len;

			LOG("UART accumulated = %d bytes\n", uart_rx_length);


			// ---------------------------------------------------------
			// We need at least:
			//
			// 52 45 CMD LEN_MSB LEN_LSB
			//
			// ---------------------------------------------------------

			if (uart_rx_length < 5)
			{
				LOG("UART: Waiting for header/length\n");
				break;
			}


			// ---------------------------------------------------------
			// Check header
			// ---------------------------------------------------------

			if (uart_rx_buffer[UART_HeaderPos0] != UART_FrameHeader0 ||
				uart_rx_buffer[UART_HeaderPos1] != UART_FrameHeader1)
			{
				LOG("UART: Invalid header\n");

				uart_rx_length = 0;

				break;
			}


			// ---------------------------------------------------------
			// Get payload length
			// ---------------------------------------------------------

			uint8_t cmd = uart_rx_buffer[UART_CommandPos];

			uint16_t payload_len =
				((uint16_t)uart_rx_buffer[UART_PayloadLengthMSBPos] << 8) |
				uart_rx_buffer[UART_PayloadLengthLSBPos];


			LOG("UART: CMD=%02X PayloadLen=%d\n",
				cmd,
				payload_len);


			// ---------------------------------------------------------
			// Calculate complete frame length
			//
			// 2 header
			// 1 command
			// 2 length
			// N payload
			// 1 checksum
			//
			// = 6 + payload_len
			// ---------------------------------------------------------

			uint16_t expected_frame_len =
				UART_PayloadPos + payload_len + 1;


			// ---------------------------------------------------------
			// WAIT FOR MORE DATA
			// ---------------------------------------------------------

			if (uart_rx_length < expected_frame_len)
			{
				LOG("UART: Incomplete frame. Have=%d Need=%d\n",
					uart_rx_length,
					expected_frame_len);

				break;
			}


			// ---------------------------------------------------------
			// We have a complete frame
			// ---------------------------------------------------------

			LOG("UART: Complete frame received\n");

			for (uint16_t i = 0; i < expected_frame_len; i++)
			{
				LOG("%02X ", uart_rx_buffer[i]);
			}

			LOG("\n");


			// ---------------------------------------------------------
			// Validate command
			// ---------------------------------------------------------

			if (cmd != CMD_SaveNewId &&
				cmd != CMD_CurrentId)
			{
				LOG("UART: Invalid command %02X\n", cmd);

				uart_rx_length = 0;

				break;
			}


			// ---------------------------------------------------------
			// Validate payload length
			// ---------------------------------------------------------

			if (cmd == CMD_SaveNewId)
			{
				if (payload_len != 16)
				{
					LOG("UART: Invalid SaveNewId length=%d\n",
						payload_len);

					uart_rx_length = 0;

					break;
				}
			}

			if (cmd == CMD_CurrentId)
			{
				if (payload_len != 0)
				{
					LOG("UART: Invalid CurrentId length=%d\n",
						payload_len);

					uart_rx_length = 0;

					break;
				}
			}


			// ---------------------------------------------------------
			// Check checksum
			// ---------------------------------------------------------

			uint8_t received_checksum =
				uart_rx_buffer[UART_PayloadPos + payload_len];

			uint8_t calculated_checksum =
				UART_CalculateChecksum(
					&uart_rx_buffer[UART_CommandPos],
					3 + payload_len
				);


			LOG("UART: Checksum RX=%02X CALC=%02X\n",
				received_checksum,
				calculated_checksum);


			if (received_checksum != calculated_checksum)
			{
				LOG("UART: CHECKSUM ERROR\n");

				uart_rx_length = 0;

				break;
			}


			// ---------------------------------------------------------
			// Process command
			// ---------------------------------------------------------

			switch (cmd)
			{
				case CMD_SaveNewId:
				{
					osal_memcpy(
						plain,
						&uart_rx_buffer[UART_PayloadPos],
						16
					);

					LOG("UART: Saving ID\n");

					for (int i = 0; i < 16; i++)
					{
						LOG("%02X ", plain[i]);
					}

					LOG("\n");
					
					osal_set_event(simpleBLEPeripheral_TaskID, Save_ID_evt);
					//uint8_t ret = hal_fs_item_write(
					//	0x0001,
					//	plain,
					//	sizeof(plain)
					//);
						//LOG("\nret after saving to flash : %d\r\n",ret);

					UART_SendFrame(
						CMD_SaveNewId,
						plain,
						16
					);

					break;
				}


				case CMD_CurrentId:
				{
					//uint8_t extracted[16];
					//uint16 id_len = 0;

					//uint8_t ret = hal_fs_item_read(
					//	0x0001,
					//	extracted,
					//	sizeof(extracted),
					//	&id_len
					//);
						//LOG("\nret after saving to flash : %d\r\n",ret);
					osal_set_event(simpleBLEPeripheral_TaskID, Read_ID_evt);
					

					//LOG("UART: Current ID length=%d\n",
					//	id_len);

					//if (id_len == 16)
					//{
					//	UART_SendFrame(
					//		CMD_CurrentId,
					//		extracted,
					//		16
					//	);
					//}

					break;
				}
			}


			// ---------------------------------------------------------
			// Frame processed
			// ---------------------------------------------------------

			uart_rx_length = 0;

			break;
		}

        case UART_EVT_TYPE_TX_COMPLETED:
            // Transmission finished
            break;
    }
}

void init_uart()
{
	uart_Cfg_t cfg = {
			.tx_pin = P15,
			.rx_pin = P11,
			.rts_pin = GPIO_DUMMY,
      .cts_pin = GPIO_DUMMY,
			.baudrate = 9600,
			.use_fifo = true,
			.hw_fwctrl = false,
			.use_tx_buf = false,
			.parity = false,
			.evt_handler = my_uart_handler
	};

	uint8_t ret = hal_uart_init(cfg, UART1);
	LOG("\r\nret = %d", ret);
	LOG("Handler      = 0x%08X\r\n", (uint32_t)hal_UART1_IRQHandler);
	LOG("Jump Handler = 0x%08X\r\n", JUMP_FUNCTION(UART1_IRQ_HANDLER));
	uint8_t msg[] = "UART1 OK\r\n";
  hal_uart_send_buff(UART1, msg, sizeof(msg) - 1);
	//hal_pwrmgr_lock(MOD_UART1);
}

static uint8_t UART_CalculateChecksum(uint8_t *data, uint16_t len)
{
    uint16_t sum = 0;

    for (uint16_t i = 0; i < len; i++)
    {
        sum += data[i];
    }

    return (uint8_t)(sum & 0xFF);
}

static void UART_SendFrame(uint8_t cmd, uint8_t *payload, uint16_t payload_len)
{
    uint16_t frame_len = 6 + payload_len;

    uint8_t frame[6 + UART_ID_SIZE];

    frame[UART_HeaderPos0] = UART_FrameHeader0;
    frame[UART_HeaderPos1] = UART_FrameHeader1;
    frame[UART_CommandPos] = cmd;

    frame[UART_PayloadLengthMSBPos] = (uint8_t)(payload_len >> 8);
    frame[UART_PayloadLengthLSBPos] = (uint8_t)(payload_len & 0xFF);

    for (uint16_t i = 0; i < payload_len; i++)
    {
        frame[UART_PayloadPos + i] = payload[i];
    }

    // Checksum from Command through Payload
    frame[UART_PayloadPos + payload_len] =
        UART_CalculateChecksum(&frame[UART_CommandPos],
                               1 + 2 + payload_len);

    // Replace this with your UART transmit API
    hal_uart_send_buff(UART1, frame, frame_len);
}