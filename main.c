/**
  ******************************************************************************
  * @file    Lmobile
  * @author  DAS 6-10 F/W Team
  * @version V0.87
  * @date    2023/06/xx
  * @brief   Main program 100KRF 
  *****************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT 2013 STMicroelectronics</center></h2>
  *
  * Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
  * You may not use this file except in compliance with the License.
  * You may obtain a copy of the License at:
  *
  *        http://www.st.com/software_license_agreement_liberty_v2
  *
  * Unless required by applicable law or agreed to in writing, software
  * distributed under the License is distributed on an "AS IS" BASIS,
  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  * See the License for the specific language governing permissions and
  * limitations under the License.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include <stdio.h>
#include <ctype.h>
#include "crypto.h"
#include "main.h"
#include "eeprom.h"
#include "uart.h"
#include <string.h>
#include "time.h"
#include "event.h"
#include "rtc.h"
#include "at32f4xx_flash.h"
#include "at32f4xx_iwdg.h"
#include "OTA.h"
#include "APP_NBIOT.h"
#include "../AT32F403_NBIOT_RT581_LM/versionLMNB.h"



//#include "rf.h"
#include "Delay.h"
#include "function.h"
//#include "si4463.h"



#define GPIO_HIGH(a,b) 		a->BSRRL = b
#define GPIO_LOW(a,b)		a->BSRRH = b

#define L151_TEST 1
unsigned char saveSETdata[2000]={0x00};
unsigned char uart_read_data1[1500], uart_read_data2[1500], uart_read_data3[1500], uart_read_data7[1500];
char Meter_ID[8]={0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
uint32_t uart_wait_cnt1=0, uart_wait_cnt2=0, uart_wait_cnt3=0, uart_wait_cnt7=0;
uint16_t uart_len1=0, uart_len2=0, uart_len3=0, uart_len7=0, blockAddress = 0, waitNextBlockCount = 0, auto_read_loadprofile_lengthCount = 0, auto_read_Midnight_lengthCount = 0,auto_read_ALT_lengthCount = 0;
uint8_t uart_done_flag1=0, uart_done_flag2=0, uart_done_flag3=0, uart_done_flag7=0, auto_settime=0,uart_wait_doneflag3 =0;
uint8_t gettime_flag=0, MC_done=0;
unsigned char Meter_ALL_ID[48]={0x00};
uint8_t actionkey_response[128], Key_Restart =0;
int KEYresponse_len = 0;
uint16_t KeyResCount =0, MAAFLAGN3 = 0;
//unsigned char read_flash[256];

#define  WAIT_MAX1  10 // frank,systick
#define  WAIT_MAX2  10
#define  WAIT_MAX3  100
#define  WAIT_MAX7  10
#define  AOTU_READ_LOAD_PROFILE 3
#define  AOTU_READ_MIDNIGHT 4
#define  AOTU_READ_ALT 5
#define  AOTU_READ_EVENT_LOG 6
#define  AOTU_READ_REG 7
#define  REG_AM1 1
#define  REG_AM2 2
#define  SST_OFF 0
#define  SST_ON 1
#define  VER 20230666
#define  LOGLEVEL2CLOSE 0
#define  LOGLEVEL2OPEN 1
int otatestcount = 0 ,otatestcount1 = 0;
u8 testcount = 0;
//Charles define
//This is the frimware code for AM2! The AMType should be 2.
//#define AMType 2//1: AM1, 2: AM2
#define RF_BLOCKLENGTH 50 // frank,201810
#define WAIT_MAX_RF 20

////////////////////////////////////////////////////////////////////////////////
#define RegisterAddress 0x080FF800//register flash address 080ff800						//
#define ConfigurationPage 0x080FFC00
#define SETDATA_C3_PAGE 0x080FC000																						//0626
#define RegisterAddressNum 256																								//
#define MeterIdLen 30																											  	//
																						//
unsigned char SQBbuf[1600] ={0}; 																							//
unsigned char Initial_Value[256]; 																						//
unsigned char Configuration_Page[200];
//
uint8_t LOGLEVEL2 = LOGLEVEL2CLOSE;
int Continue_TASK_ID = 0;
uint8_t SQB_MQcount=0;
uint8_t AAcheck =0, A2_TIMESynchronize = 0,SETOUpket = 0,SETACTION=0,hitHANDguN=0,SQBsettingNUM=0,SQBCT=0,A1_TIMESynchronize =0;
int setdataLen=0,SQBsetStart =0,SETQBtmp=1,HANDSQB=0,SQBCTLEN=0;
void AMobile_Register(uint8_t AMcheck, uint8_t sst);	//
u8  RESTART_FLAG = 0;
u16  RESTART_COUNT = 0;
volatile FLASH_Status FLASHStatus = FLASH_BSY;																//
////////////////////////////////////////////////////////////////////////////////
uint8_t SET_TOU_C2_Start = 0,SET_TOU_C1_INDEX = 0,SET_TIME_C0_INDEX = 0;//0621
uint16_t SETdata_index = 0,SETdata_RECEIVE_Tatol_LEN = 0;

void Set_Command_Select(uint8_t type_Cx,char* command_pk);//bob//0614
void Set_TOU_C2(u8 start);//bob//0614
void SQBspecial(void);
void SetTouQuanBu(void);
void SQBrespone(uint8_t type,unsigned char *auto_data);
//////////////////////////////flash//////////////////////////////////////////
void ReadFlashData_Normal(uint32_t ReadAddress, uint8_t *dest_Data, uint32_t num);
void WriteFlashData(uint32_t WriteAddress, unsigned char data[], uint32_t num);
void WatchDog1(void);
	//dog wongwong
__IO uint32_t LsiFreq = 40000;
//////////////////////////////flash//////////////////////////////////////////

#define Management_Client_P1 1 //define uartport
#define Verification_Client_P1 2
#define Optical_Client_P1 3
#define Verification_Client_P5 4
#define Optical_Client_P5 5


void TMR_Configuration(void);
void RCC_Configuration(void);
void RCC_Configuration2(void);
void SysTickConfig(void);
void uart_set(void);
void udf_LCD_Simulator(uint16_t index);
void udf_LCD_FlagClean(void);
void udf_LCD_ShowFloat(float value, uint8_t float_pos, uint8_t zero_pos);
void udf_LCD_ShowNumber_AllPos(long value, int uid, uint8_t zero_pos);
void udf_LCD_ShowText(uint8_t *buff);
void udf_LCD_Symbol_Set(void);
void udf_WDE_Update(void);
void udf_Get_NoEN_ID(uint8_t type);
/////////////PIN2///////////////////
void udf_Send_DISC(u8 type);
void udf_Send_SNRM(uint8_t type);
void udf_Send_AARQ(uint8_t type);
void udf_Management_Client(uint8_t type);
void udf_Han_Client(void);
void udf_Get_Time(void);
void udf_ID_Info(uint8_t id_p);
void udf_SetTime_Request(uint8_t * octet_data, uint16_t ic_index);
void udf_Set_Time(void);
void udf_Poll_Set_Time(void);
int32_t AES_GCM_Test(void);
int32_t udf_AES_GCM_Encrypt(uint8_t * gcm_ek, uint8_t * gcm_aad, uint8_t * gcm_iv, 
  uint8_t * gcm_pt, uint8_t * gcm_ct, uint8_t * gcm_tag, uint16_t gcm_ptlen, uint16_t gcm_aadlen);
void udf_Meter_Process(uint8_t *meter_data, uint16_t data_len);
/////////////PIN2///////////////////
/////////////TEST_FUNC//////////////
void udf_get(unsigned char *octet_data, uint16_t ic_index, uint16_t datalen);
void udf_get_test(unsigned char *obis_data, uint8_t source);
void udf_get_noEn(unsigned char *obis_data);
void udf_Action_Request(unsigned char *octet_data, uint16_t ic_index, uint16_t datalen);
void udf_CT_Request(uint8_t * octet_data, uint16_t ic_index,uint16_t inputLen);
void udf_Set_Transmit(unsigned char obisTXT[],unsigned char plainTXT[], uint16_t plainTXT_Len, uint32_t frameNum, uint8_t lastNum);
void udf_Get_Resume(uint16_t index);
void udf_Action_Transmit(unsigned char obisTXT[],unsigned char plainTXT[], uint16_t plainTXT_Len, uint32_t frameNum, uint8_t lastNum);
u8 ACTION_CHANGE_KEY = 0;
uint8_t Get_Init_METER_ID(void);
uint16_t Resume_index = 1,RFCOUNT = 0,WaitBlockCount = 0,Refuse_Command = 0;
uint64_t MAAFlagNot3,Rafael_time,NBIOT_Abnormal_State_Starttime;
uint16_t ic_count=0,continueFlag=0;
uint8_t continueNum = 1;
uint64_t RTC_CNT = 0;
uint64_t now_time;
uint64_t MAAFlagNot3,Rafael_time,CAVLI_Abnormal_State_Starttime;
uint64_t now_timer;
uint64_t RT581_state_check;
int flag_now_time = 0,flag_Power_Off_fifteen = 0,flag_loadprofile_it = 0,flag_midnight_it = 0, flag_Alt_it = 0,flag_MAA = 0 , flag_event_notification = 0;
//斷電紀錄0:上電 1:斷電 ,1:斷電 15 秒 , 每小時主動讀loadprofile 午夜12點讀取midnight 每兩小時讀取ALT notification while 只跑一次
uint8_t EVENT_LOG_POWER_ON = 0, NOT_COMPLETELY_POWER_OFF = 0,FIRST_NOT_COMPLETELY_POWER_ON_FLAG = 1,auto_read_loadprofile = 0 ,auto_read_Midnight = 0, auto_read_ALT = 0, POWERONFLAG = 0 , POWER_ON_NOTIFICATION_FLAG =0, POWERON_Restart =0; 
//復電LOG 未完全斷電 	執行一次未完全斷電 		自動儲存loadprofile Midnight ALT 自動讀表開始時 未完全斷電FLAG 0:斷電 1:未完全斷電 未完全斷電復電後判斷NOTIFICATION 0:斷電 1:未完全斷電
u8 AUTO_AA = 0, AUTO_AA_FLAG = 1;//自動讀表時先做AA   只做一次AA 1:代表開始動作 0:代表進入
u8 FIRST_POWER_ON_FLAG = 1, POWERONDATAREADY = 0;//首次上電 復電buff組裝完成
int event_Power_Off_time = 0;//斷電時間
u8 Wdog_Power_Off = 0; // 1:上電 0:斷電
u8 flag_Power_Off = 0;//1:斷電 0:上電
u8 flag_snrm = 0;
void udf_Power_Off_action(void);//斷電動作
//任務代碼 自動讀表 任務筆數 讀取任務 A3前先做AA
u8 Tesk_ID = 0, On_Demand_ID = 0, Auto_Reading = 0,Task_count = 0, On_Demand_Reading_Type = 0, Task_count_all = 0, ON_DEMAND_AA_FLAG = 0;
unsigned char On_Demand_Task_Command[200]={0},On_Demand_Task_Buff[1000] = {0};//A3一堆命令 A3一堆回應  
void 	auto_read_data(void);
void udf_Get_continue(void);
void Check_Demand_Type(unsigned char *obis);
void On_Demand_date(uint16_t ic_count,unsigned char *obis_time_data);//時間區段
u8 STEP_CONTINUE_FLAG = 0;//while裡面慢慢做
u8 On_Demand_Type = 0;//On Demand 資料type 3: Load Profile, 4: Midnight, 5: ALT, 6: Event Log, 7:即時REG
u8 CONTINUE_BUSY = 0;//續傳flag
u8 RF_QUEUE_SWTICH = 1;
u8 RESETFLAG = 0,RE_AA = 0;
void Decide_Once(unsigned char *pt, unsigned char *meter_data);//每天notification只傳一次
u8 NOTIFICATION_CODE[6]={0,0,0,0,0,0};
#define TEST_NOTIFICATION 1 // test 1:每次產生就發生 0:每天產生一次 
void Network_Traffic(void);//網路流量
void false_data(unsigned char *cmdbuf,u16 len,u8 type);
u32 PowerTime = 0;
void Firewall_Set_Check(void);
void Ping_FAN(void);
void SET_FAN_TIME(void);
void Ping_Meter(void);

unsigned char VersionNumber[3]={0x13,0x0B,0x01},FirewallSetData[2] = {0}, FlowSetData[2]={0};//版本號 Firewall設定值 流量設定值
u8 CheckFirewall = 1 , FLAG_PING_METER = 0, PingCheckMeter = 1;//firewall 設定 0:成功 1:失敗  ping meter PingCheckMeter 0:成功 1:失敗
u32 PingMeterSec = 0;
u16 On_Demand_length = 0;//群組命令長度
u8 On_Demand_Retry = 0;//on demand 重傳
u8 DISC_FLAG = 0;
unsigned char Not_Completely_Power_On_Buff[75],Event_Power_On_Buff[74],Power_Off_buff[1500],auto_read_loadprofile_data[779],auto_read_Midnight_data[779],auto_read_ALT_data[779],event_notification_data[80],event_notification_data1[60];
int Power_Off_length = 18;



void on_Demand_Task_Assembly(unsigned char *auto_data,uint16_t ct_len,unsigned char *pt_confirm);
void Notification_Buff(unsigned char *auto_data);
void udf_Get_Midnight(void);
void udf_Get_Loadprofile(void);//20200917
void udf_Get_ALT(void);
void udf_Get_loadprofile_date(uint16_t ic_count,u32 now_time,uint8_t *obis,u8 type);
void udf_Get_New_Number_of_pens(uint16_t ic_count,uint8_t *obis, u8 obis_number);// obis number 0:是正常筆數  1:發送復電
void Power_On_Event_Log_Return(unsigned char *Notification_pt);//回傳負電訊息轉成notification
void Auto_MAA(void);
void LSE_Enable(void);
void RTC_NVIC_Config(void);
void Power_Off_Function(void);
uint8_t ReadFlash_DEBUG = CLOSE;
/////////////TEST_FUNC//////////////
u8 auto_read_command = 0;
////////////AUTO_SCHEDULE
struct tm *auto_read_timer;
u8 auto_read_schedule_lock=0,auto_read_alt_lock=0,auto_read_midnight_lock=0,auto_read_king_key=0,auto_read_loadprofile_lock = 0, auto_read_csq_lock = 0;
u8 auto_read_shchedule_done=0,auto_read_schedule_done=0;
u8 auto_read_node_count=0,auto_NODE=0,auto_NODE_2Layer=0,auto_NODE_2Layer_Index=0;;
u8 auto_read_retry_count=0;
u8 auto_read_timestart=0;
u8 auto_read_timeout=0;
u8 auto_read_alt_timeout=0;
u8 auto_read_mid_timeout=0;
u8 auto_read_csq_timeout=0;
u8 auto_reading_node[4]={0x00,0x00,0x00,0x00};
/////////////KEY////////////////////
u8 TPC_GUK_FLAG = 0,TPC_AK_FLAG = 0,TPC_MK_FLAG = 0;
u8 new_tpc_guk[16] = {0x00};
u8 new_tpc_gcm_ak[17]= {0x30};
u8 new_tpc_gmac_ak[25]=
  {0x10, // SC
	0x90,0x68,0x41,0x85,0x03,0x9F,0x8C,0xAB,0x7B,0x4E,0x86,0x64,0xB1,0x41,0x25,0x3C,//GD18667593	
	0x8F, 0x45, 0x32, 0xC8, 0x79, 0x5B, 0xFA, 0x3C}; // StoC (Change data from AARE)
u8 new_tpc_mkey[16] = {0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1A,0x1B,0x1C,0x1D,0x1F,0x20};
u8 system_ekey[16] = {0x2d,0x53,0x45,0xcb,0x0c,0x5b,0xfe,0x81,0xab,0xb0,0xbe,0xa9,0x2e,0xc6,0x07,0x73};
u8 system_add[17] = {0x30,0x1a,0x13,0x2e,0xe5,0x58,0xcb,0xc7,0xb7,0x8f,0xc3,0x28,0xcc,0x0f,0x23,0xb7,0x06};
u8 system_ic[12] = {0xbd,0xb9,0x78,0xae,0x5d,0xdb,0xf4,0x68,0xda,0xa1,0x83,0x3c};

u8 tpc_mkey[16] = {0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1A,0x1B,0x1C,0x1D,0x1F,0x20};
uint8_t tpc_guk[16]=
	//{0xCD,0x78,0x12,0xE5,0xAA,0xD6,0xE9,0x9E,0xA1,0x52,0xD0,0xA6,0x20,0x1D,0x0A,0x4C};	//Meter 70 GUK  18701666
	//{0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f}; // test
	//{0xDC,0xB0,0x06,0xB9,0x82,0xE8,0xEC,0xF9,0x69,0xA6,0x6B,0x5D,0x55,0x81,0x22,0x31};	// GD18667512
	{0x03,0x4E,0x49,0x0E,0xA9,0x33,0xE0,0xA7,0xA9,0xBC,0x40,0xAA,0xCE,0xB5,0x14,0xD8};	//GD18667593
	//{0xEE, 0x67, 0xEB, 0x5F, 0xAF, 0xB7, 0x1A, 0x39, 0xD5, 0xFF, 0x41, 0x34, 0x3C, 0xED, 0x76, 0x30};//GD18667515
	//{0x94,0x12,0xd1,0xd7,0xb0,0x5e,0x47,0x5a,0xbb,0xeb,0x65,0xe1,0x92,0x47,0x47,0x27};	//tpc test 00030040
uint8_t tpc_dk[16]=
	{0xB5, 0x07, 0xE3, 0x86, 0xEB, 0x00, 0x66, 0xF4, 0xFA, 0x0B, 0xDB, 0x14, 0x63, 0xB6, 0x69, 0xFB}; // DK

uint8_t tpc_c_iv[12]=
  {0x4D, 0x41, 0x4E, 0x01, 0x23, 0x45, 0x67, 0x89, // Client System Title
   0x00, 0x00, 0x00, 0x01}; // IC

uint8_t tpc_c_iv_h[12]=
  {0x48, 0x41, 0x4E, 0x01, 0x21, 0xA8, 0x8C, 0x02, // Client System Title
   0x00, 0x00, 0x00, 0x01}; // IC
	
uint8_t tpc_s_iv[12]=
  {0x20, 0x54, 0x30, 0x00, 0x00, 0xBC, 0x61, 0x4E, // Server System Title
   0x00, 0x00, 0x00, 0x01}; // IC

uint8_t tpc_s_iv_h[12]=
	{0x20, 0x54, 0x30, 0x00, 0x00, 0xBC, 0x61, 0x4E, // Server System Title
   0x00, 0x00, 0x00, 0x01};

uint8_t tpc_gcm_ak[17]=
  {0x30, // SC
	//0xB3,0xC2,0x99,0x5E,0x4A,0x63,0x75,0xDE,0x5F,0x05,0x04,0xD2,0x06,0x1F,0x68,0x48};//18701666	
	//0xE6,0x9C,0xD0,0xFF,0x07,0xB8,0x05,0x32,0x9E,0xB1,0x23,0x64,0x0B,0x9B,0x2F,0x8B};//GD18667512	
	//0xd0, 0xd1, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde, 0xdf}; // test
	//0xD2, 0xCB, 0xCC, 0xA5, 0x04, 0xBC, 0x0C, 0x8A, 0xC8, 0xED, 0x60, 0xDD, 0xDF, 0xB1, 0xA7, 0x78};//GD18667515
	0x90,0x68,0x41,0x85,0x03,0x9F,0x8C,0xAB,0x7B,0x4E,0x86,0x64,0xB1,0x41,0x25,0x3C};//GD18667593
	//0x0e,0x09,0x90,0x5c,0x1d,0x09,0xed,0xdf,0x90,0xda,0xf0,0xf9,0x95,0xed,0x30,0x62 };//tpc test 00030040
uint8_t tpc_gmac_ak[25]=
  {0x10, // SC
	//0xd0, 0xd1, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde, 0xdf, // Meter 70 AK
  //0xD2, 0xCB, 0xCC, 0xA5, 0x04, 0xBC, 0x0C, 0x8A, 0xC8, 0xED, 0x60, 0xDD, 0xDF, 0xB1, 0xA7, 0x78,//GD18667515
	//0xB3,0xC2,0x99,0x5E,0x4A,0x63,0x75,0xDE,0x5F,0x05,0x04,0xD2,0x06,0x1F,0x68,0x48,//18701666 
	//0xE6,0x9C,0xD0,0xFF,0x07,0xB8,0x05,0x32,0x9E,0xB1,0x23,0x64,0x0B,0x9B,0x2F,0x8B,//GD18667512	
	0x90,0x68,0x41,0x85,0x03,0x9F,0x8C,0xAB,0x7B,0x4E,0x86,0x64,0xB1,0x41,0x25,0x3C,//GD18667593	
	//0x0e,0x09,0x90,0x5c,0x1d,0x09,0xed,0xdf,0x90,0xda,0xf0,0xf9,0x95,0xed,0x30,0x62,//tpc test 00030040
	0x8F, 0x45, 0x32, 0xC8, 0x79, 0x5B, 0xFA, 0x3C}; // StoC (Change data from AARE)
////////////////////////KEY////////////////////
	
void udf_USART1_Process(void);
void udf_USART2_Process(void);
void udf_USART3_Process(void);
void udf_UART7_Process(void);
void udf_Refresh_RTC(struct tm *p, int index);
void udf_Read_RTC_Buff(uint8_t *rtcbuf);
uint8_t Check_Meter_Res(char *recv_buff, uint16_t len);
uint8_t Check_OBIS(char *recv_buff,uint16_t len,uint8_t type_uart);
uint8_t Check_Times(uint8_t *pt);
void udf_Alarm_Register1(void);
void udf_SMIP_TIME(void);
void udf_SMIP_AARE(void);
void udf_SMIP_UA(void);
void udf_SMIP_TIME_ZONE(void);
void udf_SMIP_daylights_savings_enabled(void);
void udf_SMIP_SetTime_Res(void);
void udf_Interrup(void);
uint8_t CheckCRC(char *recv_buff);
uint16_t CRC_COMPUTE(char *recv_buff, uint16_t len);
unsigned short UpdateCRC16(unsigned short crc, unsigned char value);
void udf_Meter_Dis(void);
void udf_SMIP_Res(uint8_t *meter_data);
void udf_Disconnect_Control_Log(void);
void udf_uart1_disable(void);

uint8_t riva_fix_cnt=0;
uint8_t meter_fix_cnt=0x41;
uint8_t riva_mark=0x30;
uint8_t meter_mark=0;
uint8_t ucMeterPacket[350];
char res_data[256];
uint16_t res_cnt;
int flag_continue=0;//續傳flag
uint8_t booleanNum=0;
uint8_t func1=0, func2=0;
uint16_t func_cnt=0;
uint8_t get_id_done=1,start_dis=0,Verification_AA_done=1;

uint8_t lcd_p6_on=0, lcd_p7_on=0, lcd_p8_on=0, lcd_p9_on=0;
uint8_t lcd_s1_on=0, lcd_s2_on=0, lcd_s3_on=0, lcd_s4_on=0, lcd_s5_on=0;
uint8_t lcd_s6_on=0, lcd_s7_on=0, lcd_s8_on=0, lcd_s9_on=0, lcd_s10_on=0;
uint8_t lcd_s11_on=0, lcd_s12_on=0, lcd_s13_on=0, lcd_s14_on=0, lcd_s15_on=0;
uint8_t lcd_s16_on=0, lcd_s17_on=0, lcd_s18_on=0, lcd_s19_on=0, lcd_s20_on=0;
uint8_t lcd_s21_on=0, lcd_s22_on=0, lcd_s23_on=0;
uint8_t lcd_s27_on=0, lcd_s28_on=0, lcd_s29_on=0, lcd_s30_on=0, lcd_s31_on=0, lcd_s32_on=0;

uint8_t wde_cnt=0, lcd_uid=0, display_alternate=0, photo_busy=0;
uint8_t meter_clock_sync=0;
int continue_number=0,continue_mod=0;
// stm32 inter eeprom
#define EEPROM_START_ADDR   0x08080000
#define EEPROM_END_ADDR     0x08080FFF

void write_stm32_eeprom(uint64_t address, uint16_t data);
uint16_t read_stm32_eeprom(uint32_t address);
void GPIO_Configuration(void);
void SPI_Configuration(void);
//KEK
int32_t udf_AES_KEK_Encrypt(void);
int32_t udf_AES_KEK_Decrypt(void);
uint8_t kek_chipher[24]={0x8E,0xAC,0x01,0x11,0x05,0x21,0x15,0xAA,0x3A,0x99,0x22,0x06,0xF8,0x7D,0x63,0x9B,0x80,0xC6,0xE5,0x07,0xD8,0xB1,0xDC,0x99},kek_plaint[16];	 
// ELS61
int udf_get_ip(unsigned char *data);

void ELS61_Message_Queue(unsigned char *blockTXT, uint16_t blockTXT_Length, uint8_t IOType);
uint8_t ELS61IOType = 0, ELS61inPointer = 0, ELS61outPointer = 0, ELS61_IO_Difference = 0,ELS61_MESSAGE_LOCK = 0;//, Cavli_CSQ = 0;
void RTC_Config(void);
u8 udf_Cavli_Send(unsigned char *data);
uint16_t CAVLI_Data_Len;
u32 ELS61_TX_DATA = 0, CAVLI_RX_DATA = 0;
int els61_init=0;

char els61_txbuff[128];
unsigned char els61_now[128];
int read_4g_signal=0; // 20211207,#100

int flag_bilateral_continue = 0;//雙向續傳
int event_continue=0;
uint8_t getevent_flag=0;
void set_Test(void);
void udf_Get_LoadProfile_Resume(void);
void udf_CT_Request(uint8_t * octet_data, uint16_t ic_index, uint16_t inputLen);
//ken test end
#define CMD_TEMP_HUM	1
#define CMD_ACK			2

void frameProcess( u8 *buf, u8 size );
CustomTm  begin={7,16,00,16,11-1,2022-1900};
int test_level=1;

//Charles Functions AM2 & AM1
unsigned char selfAddress[4] = {0}; //for AM2 address now
unsigned char rememberAddress[4] = {0}; //Block used for reTransmit
unsigned char blockTXT[793] = {0}; //Block used for reconstruction
unsigned char cmdTXT[793] = {0};//Store data generated from all the function and Will be inserted into the RF_MessageQueue
//unsigned char RF_Block_Queue[30][793] = {{0}}; //Block used for Message Queue
//char RFCommandLog[100][21] = {{0}};//Record the RF command



uint8_t waitNextBlockFlag = 0, requestNextBlockCount = 0/*, reSendFlag = 0*/;

uint8_t RFbusy = 0, busyType = 0, lastBlock = 0;
uint8_t rememberAddressFlag = 0 ;
uint8_t OthersSendFlag = 0, LBTdelayCount = 0, LBTdelayCountFlag = 0, LBTWaitCount = 0;
uint8_t transmissionModeFlag = 1;
uint16_t cmdTXT_Len = 0, blockType = 0, lengthCount = 0, rfWaitCount = 0, logAddress = 0, logCount = 0, frameNum = 0;
uint16_t RFdataTXT_Len = 0, sendType = 0, transmittCount = 0;
int8_t RSSIValue = 0, LoadprofileAB = 0;
unsigned char RT581version[200];
uint8_t RT581version_length = 0;



uint64_t CSQ_Starttime = 0;
uint8_t Flag_CSQ = 0;
u8 sst_flag=0, MAA_flag=0, init_read_step=0, led_sst=0, led_maa=0,MAAFIRST = 0/*First AA*/;
u8 ELS61_reset=0;



#define APP_SIZE		(480*1024)
#define OTA_SIZE		(16*1024)
#define PAGE_SIZE		(2*1024)
#define ADDR_SIZE		4



int sec_old=0; // frank,201810
int printf_off = OPEN;
int hes_conn=0, cavli_idle2=0;
int ondemand_idle=0;
int ping_wait=0, ping_fail=0, test_en=0;

int han_send_cnt=0; // frank,han
uint8_t SET_BUSY_FLAG = 0;

int ondemand_busy=0;
int reg_fail=0;
int sst_count=0;
//ken test
//am1
int SF_old=0, reg_task=0; // frank,201810
u32 StartTime = 0,EndTime = 0;
//
int is_hex_digit(char c);
int find_first_ipv6(char *input_str, char *ipv6_output);

int childdata_len =0;
void Set_IP(char *data,u8 len);
unsigned short calculate_checksum(char *data, int len);
void udf_DAS_Transmit(char *meter_data, u16 RF_len);
void udf_Rafael_data(u16 task_id,u8 type,char *meter_data,u8 Rafael_command,u16 meter_len);
void send_Rafael_command(char *command_data,u8 Rafael_command,u16 command_len);
int TASK_ID;									
u8 GPIO_30=0;
u8 Rafael_flag = 0;//若target_pos != 1 || 2 || 3 設定時間重製模組flag 
char Serial_Number[13]={0x41, 0x43, 0x31, 0x30, 0x31, 0x30, 0x30, 0x30, 0x30, 0x32, 0x33, 0x34,0x00};	
u8 register_steps = 0;//am1 註冊flag
void RFSTART(void);
void Setchannel(void);
/////////queue test///////////////
#define QUEUE_SIZE 35
#define ELS61QUEUE_SIZE 20
unsigned char ELS61_Block_Queue[ELS61QUEUE_SIZE][COMMAND_LENGTH];
unsigned char RF_Block_Queue[QUEUE_SIZE][COMMAND_LENGTH];
int receiveIndex = 0;
int sendIndex = 0,els61closeflag = 0;
u8 sendrfbusyflag = 0,receivebusyflag = 0 ,sendels61busyflag = 0, RF_command_current_flag = 0, RF_send_retry = 0,RF_command_retry_count = 0;
u8 Bootup_AA = 0;//開機時先AA若是沒抓到KEY再次註冊
//RFretrytime(10sec) receivebusytime(min) sendbusytime(min) continuebusytime(min)
int RFretrytime = 3, receivebusytime = 3, sendbusytime = 3, continuebusytime = 3,ondemandreadingtime = 3,keyObtainedStatusIncorrecttimeout = 5,registerRetrytime = 1,Rafael_reset = 1 ;//flag 解除時間 
void receive_queue(unsigned char *recvbuf, int receive_length);
void Queue_processing(void);
void processCommand(unsigned char* recvbuf);
void evaluate_commandAM1(char* recvbuf); 
void Change_the_Virtual_Leader_IPv6(void);
void SaveKey(void); 
void Key_Information(void);
void flash_Information(void);
void ACK_function(u8 num);
void WriteFlashData_Word(uint32_t flashAddress, unsigned char *data, uint16_t dataLength);
///////////////////////////////////
uint16_t Continue_lastindex = 0;
uint16_t Continue_index = 0;
u8 Assemble_RF_flag = 0;
u8 target_pos = 0;//Disabled: 0, Detached: 1, Child: 2, Router: 3, Leader: 4 	
u8 read_targetpos = 0;//1:讀取過狀態 0:未讀取過狀態
u8 Leadergetip_Reply = 0;//0:未接收到ip 1:接收到ip後回復
/////////basic_settings//////////////////
u8 Last_target_pos = 0;//上次的狀態
int PANID_num = 0,Networkidtime_num = 0,Virtual_Num = 0;
u8	Channel_num = 0,Leaderweight_num = 0;//備用leader
u8  basic_role = 0;//1:leader 2.備用leader 3.router || child
size_t ipv6_length,virtual_ipv6_length;
u8 Broadcast_savebuff_flag = 0,Broadcast_flag = 0;
char Broadcast_buffer[1500]={0};
uint64_t Broadcast_delaysend_start = 0;
void flag_based_time_counting_funtion(void);
u8 denominator_flag = 0;
int denominator = 0; 
///////////////////////
void evaluate_commandAM2(unsigned char  *recvbuf);
//flag-based time counting //////////
void flag_based_time_counting_funtion(void);
uint64_t receivebusyflagstart , sendrfbusyflagstart,sendels61busyflagstart,continuebusyflagstart,sendindextimestart,ondemandreadingstart,ObtainIPv6StartTime,UART7InitializationSTART,UART3InitializationSTART;
u8 UART7Initializationflag = 0;
u8 UART3Initializationflag = 0;
char Send_RF_lastcommand[1500];
char FACTORY_ID[12] ={0x41, 0x43, 0x31, 0x30, 0x38, 0x32, 0x31, 0x30, 0x38, 0x30, 0x32, 0x30};
char ipv6_output[40],LAST_IPv6[40],Virtual_IPv6[40];
char Virtual_leader_ipv6[40]={0};
/////////////////////////////////////
void basic_settings(void);
void Rafael_Register(void);
u8 ack_flag = 0;//回傳註冊ack

void Broadcast_delay(void);
int registertestcount = 0;
void AC_Command(char *recvbuf);
void calculate_Virtual_Num(void);
void register_command(void);

char Broadcast_ip[7] = {0x66, 0x66, 0x30, 0x33, 0x3a, 0x3a, 0x31};
void udf_Broadcast_Rafael_data(u16 task_id,u8 type,char *meter_data,u8 Rafael_command,u16 meter_len);
/////////批次命令處理//////////////
void Scheduled_batch_reading(u8 type,char *data);
void batch_reading_Rafael_data(u16 task_id,u8 type,char *batch_ipv6,char *meter_data,u8 Rafael_command,u16 meter_len,u8 batch_index,u8 testLength);
unsigned char Reading_command_buffer[50][100];
void batch_command_processing(void);
u8 allbatchreadingcount = 0,currentBatchReading = 0;
uint64_t registartimestart,RegistrationprocessStart;
uint64_t Batch_reading_of_delay_start,Batch_reading_of_delay_end;
u8 Batch_reading_of_delay = 0;
void BroadcastsendFuntion(void);
void flag_status(void);
int Broadcastmeterdelay = 0;
//////////////////////////////////
void basic_settings(void);
void udf_RF_atcmd(char *cmd);
unsigned char flash_test[200] = 
	{0x41, 0x43, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x31, 0x30, 0x30,					 /*出廠ID  			0~11*/
		0x80, 																																					 /*leader weight 12*/
		0x00, 0x3c,																																			 /*networkid 13~14*/
		0x01, 0x2c, 																																		 /*PANid 		15~16*/
		0x07, 																																					 /*Channel  17*/
		0x00, 0x24, 																																		 /*send els61 timeout 18~19*/ 
		0x00, 0x01, 																																		 /*send rf  timeout   20~21*/
		0x00, 0x01, 																																		 /*receive timeout    22~23*/
		0x00, 0x3C,		 																																	 /*continue timeout		24~25*/
		0X0F, 																																					 /*loadprofile        26*/
		0x64, 0x61, 0x73, 0x00, 																												 /*server ip					27~30*/
		0x07, 0xD3,	/*socket port					31~32*/
		0x0A,	0x65,	0x6e,	0x74,	0x65,	0x72,	0x70,	0x72,	0x69,	0x73, 0x65,		
	//0x04, 0x64, 0x61, 0x73, 0x38, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,								 /*APN				33~47*/	
		0xff, 0xff,	0xff, 0xff, 0x61, 0x73, 0x38, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,		 								
		0x07, 0xD1,	0x04, 0x64, 0x61, 0x73, 0x38, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
		0x07, 0xD1,	0x04, 0x64, 0x61, 0x73, 0x38, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 
		0x07, 0xD1,	0x04, 0x64, 0x61, 0x73,	0x00, /*tpc mk 80~95*/
		0x00, 0x03, /*ondemandreadingtime 96~97*/
		0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 
		0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
		0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 
		0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
		0xFF, 0xFF,
		0x05, /*keyObtainedStatusIncorrecttimeout 138*/
	  0x01, /*registerRetrytime 139*/
	  0x01,   /*Rafael_reset 140*/
		0x96, /*Broadcastmeterdelay 141*/
		 0xff	};
/// OTA /////////////
uint8_t OTACRCERRORCOUNT = 0;
void OTA_C2_AckCheck(int rebuf);
void OTA_C3_AckCheck(int rebuf);
void OTA_C4_AckCheck(int rebuf);
uint8_t OTA_IPv6_len = 0;
char OTA_IPv6[40];
uint8_t OTA_ERASE_Count = 0;
//////////////////////
uint64_t Configuration_processtimestart,ChangeLeaderstart,ResetRFstart;
u8 SETTING_FLAG=0,step_count = 0,last_step_cout = 0,setp_retry_count = 0,Basic_setting_ok = 0,IPv6Flag = 0, SuccessRole = 0,KeyErrorflag = 0,Firstgettime_flag = 0,ChangeLeaderFlag = 0,ResetRF_Flag = 0,HESKEY = 0;
uint8_t uart_done_flag7_pending = 0,uart_done_flag3_pending = 0;
void sendAscii(char *str,u8 type );
void change_state(unsigned char *state_change);
void Broadcast_delay(void);
unsigned char UART7Handler_Queue[UART7QUEUE_SIZE][COMMAND_LENGTH];
UART7_State state = IDLE;
uint16_t queueIndex = 0;
int uart7flagclearcount =0;
void Light_control(void);
uint8_t greenlight = 0,redlight = 0; 
int bootupcount = 0;
void flashsetfuntion(unsigned char *flashdata);	 
void reset_buffer(void);
uint8_t Socket_CONNECT = 0;
uint64_t Socket_CONNECT_StartTime = 0,CFUN_flag_StartTime;	 
u8 COMMAND_ERROR_COUNT = 0;
void Auto_Read_AMobile2(void);
uint8_t NBdebug = CLOSE;
uint8_t UART7Errordebug = CLOSE;
void RTC_Configuration(void);
void NVIC_Configuration(void);
uint8_t firstRegistrationPacketSent = 0;
uint8_t RegisterFlag = 1;
uint8_t First_Count = 0;
uint64_t  Register_StartTime;
int8_t Cavli_CSQ = 0;
uint64_t Continueflagstarttime = 0;
///////////////////////// EVK ////////////////////
uint8_t EVK_READ_FLAG = 0;
uint8_t EVK_BOARDCAST_READ_FLAG = 0;
void udf_Rafael_Evkdata(char *meter_data,u8 Rafael_command,u16 meter_len);
static uint8_t evk_addr[8] = {0xff, 0xff, 0xee, 0xee, 0xaa, 0xbb, 0xcc, 0xdd};
//static uint8_t evk_addr[8] = {0xDD, 0xCC, 0xBB, 0xAA, 0xEE, 0xEE, 0xFF, 0xFF};
static char evk_boardcastbuffer[1000];
uint64_t EVKREADSTART;
uint64_t EVK_Broadcast_delaysend_start;
//////////////////////////////////////////////////
#define SCB_VTOR_ADDRESS 0xE000ED08  
#define APP_START_ADDRESS 0x08004000 
void CommandCheck(unsigned char *data, uint8_t Source_TYPE);
void SourceDestinationCheck(unsigned char *data,uint8_t Source_TYPE);
void convertToHex(const char* asciiStr, unsigned char* hexArray, int* hexLen);
unsigned long long combineHexValues(unsigned char* hexArray, int hexLen);
void processHexData(const unsigned char* data, int len, unsigned char* hexArray, int* hexLen);
int isHexDigit(char c);   
void process_uart_data(void);
  
CircularBuffer uartBuffer;
CircularBuffer uart3_buffer;
int is_leap_year(int year);
int days_in_month(int month, int year);
uint8_t SrtDst_flag = CLOSE;
uint64_t mktime64(CustomTm *timeptr);
void custom_localtime(uint64_t seconds, CustomTm  *time);

void buffer_init(CircularBuffer *cb) 
{
    cb->head = 0;
    cb->tail = 0;;
	
}

void buffer_write(CircularBuffer *cb, uint8_t data) 
{
    uint16_t next = (cb->head + 1) % BUFFER_SIZE;
    if (next != cb->tail) 
		{ 
        cb->buffer[cb->head] = data;
        cb->head = next;
    } 
		else 
		{
        
    }
		
}

bool buffer_read(CircularBuffer *cb, uint8_t *data)
{
    if (cb->tail != cb->head) {  
        *data = cb->buffer[cb->tail];
        cb->tail = (cb->tail + 1) % BUFFER_SIZE;
        return true;
    }
    return false;
}
uint8_t POLLING_FLAG = 0;
/////////////
		 /**
		 

  * @brief  Main program.
  * @param  None
  * @retval None
  */
int main(void)
{
	int i = 0;//,RF_Frequence_set=1
	uint64_t test_count=0;
	u8 time_cnt=0;
	uint8_t timecnt = 0;
	 // frank,201810
	char power_flag=0;
	int outage_wait=0;
	CustomTm  result_time = {0};
	CustomTm *p = &result_time;	
	uint16_t processingIndex = 0;
	// Mika Edit -- 09/25  
//#define SCB_VTOR_ADDRESS 0xE000ED08  
//#define APP_START_ADDRESS 0x08004000 	
//	*(volatile uint64_t *)SCB_VTOR_ADDRESS = APP_START_ADDRESS;
	
	SCB->VTOR = FLASH_BASE | 0x00004000;
	if((*(u32*)APP_UPGRADE_FLAG_ADDR)==APP_UPGRADE_FLAG)
	{
		FLASH_Unlock();
		FLASH_ErasePage(APP_UPGRADE_FLAG_ADDR);
		FLASH_Lock();
	}
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);


	LSE_Enable();


	GPIO_Configuration();
//	TMR_Configuration();
//	RTC_Configuration();
	WatchDog1();
	
	
	/* DeInitialize STM32 Cryptographic Library */
	Crypto_DeInit();

	uart_set();
	
  /* Config SysTick */
  if (SysTick_Config(SystemCoreClock / 2000)) // frank,systick
  {
    /* Capture error */
    while (1);
  }
	NVIC_Configuration();
  //RTC_Init();
	IWDG_ReloadCounter();
	now_time = mktime64(&begin); // frank,201810
	GPIO_SetBits(GPIOB, GPIO_Pins_6);
	
	printf("***AM2 Start***\n***Ver = %s***\n***Flash_Config***\n",VERSION);
	
#if CLOSEWAIT == 1	
	printf("Counting down 3 seconds to turn off debug...\n");
	RTC_CNT = 0;

	while(now_time + 3  >= now_time + RTC_CNT)
	{
		IWDG_ReloadCounter();
		if (RTC_CNT != sec_old) // frank,201810
		{	
			sec_old = RTC_CNT;
			timecnt++;
			printf("%d....\n",timecnt);
			
		}
		if (uart_done_flag2 == 1)
		{
		 if (strstr((const char *)uart_read_data2, "debug 1") != NULL)
			{
				if (printf_off == OPEN)
				{
					printf_off= OPEN;
					printf("DEBUG OPEN!!\n");
					goto open;
				}
			}
		}
		if(printf_off == CLOSE)
			break;
	}
	if(printf_off == OPEN)
	{
		printf("Automatically turn off debug.....\n");
		printf_off = CLOSE;
	}
	
	open:	
#endif
	
	Get_Init_METER_ID();//20240422 test 
	Broadcast_delay();
	led_maa = 1;

	IWDG_ReloadCounter();
	
	
	
//	ReadFlashData_Normal(RegisterAddress, Initial_Value, 111);
	printf("\nConfiguration_Page\n");
	ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 180);//0615
	if(Configuration_Page[17] == 0xFF)
	{
		printf("no flash!\n");
		printf("\n\rflash_set_test\n\r");
		WriteFlashData(ConfigurationPage, flash_test ,180);
		Delay2(200);
		ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 180);//0615
	}
	
	//出廠id
	for(i = 0; i < 12; i++)
		Serial_Number[i] = Configuration_Page[i];
	/*
	int PANID_num = 600,Networkidtime_num = 60,Virtual_Num = 0;
u8	Channel_num = 1,Leaderweight_num = 128;//備用leader
u8  basic_role = 1;//1:leader 2.備用leader 3.router || child
size_t ipv6_length,virtual_ipv6_length;
int RFretrytime = 10, receivebusytime = 3, sendbusytime = 10, continuebusytime = 120;//flag 解除時間 */
	//Leaderweight
	Leaderweight_num = Configuration_Page[12];
	
	//networkid
	Networkidtime_num = Configuration_Page[13]*256 +  Configuration_Page[14];
	
	//panid
	PANID_num = Configuration_Page[15]*256 +  Configuration_Page[16];
	
	//channel
	Channel_num = Configuration_Page[17];
	
	//send els61 timeout
	sendbusytime = Configuration_Page[18]*256 +  Configuration_Page[19];
		
	//send rf timeout
	RFretrytime =  Configuration_Page[20]*256 +  Configuration_Page[21];	
	
	//receive timeout
	receivebusytime = Configuration_Page[22]*256 +  Configuration_Page[23];	
	
	//continue busy timeout
	continuebusytime =	Configuration_Page[24]*256 +  Configuration_Page[25];	
	
	LoadprofileAB = Configuration_Page[26];//0616
	
	ondemandreadingtime = Configuration_Page[96]*256 + Configuration_Page[97];
	
	keyObtainedStatusIncorrecttimeout = Configuration_Page[138];
	
	registerRetrytime = Configuration_Page[139];
	
	Rafael_reset = Configuration_Page[140];
	
	Broadcastmeterdelay = Configuration_Page[141];
	
	SOCKET_PORT = Configuration_Page[31]*256 + Configuration_Page[32];

	//GPIO_ResetBits(GPIOB, GPIO_Pins_0);  //GPIO30 =1
	RFSTART();
	
	now_time = mktime64(&begin); // frank,201810
	
	

	 //fifo_init();
  /* Infinite loop */
  while (1)
  {
		
	  custom_localtime(now_timer, &result_time);
		p = &result_time;
		test_count++; // frank,201810
		
		
		if (test_count >= 10000)
		{
			test_count=0;
		}
		
		if(FLAG_PING_METER == 1 && RTC_CNT >= PingMeterSec + 3)
		{
			Ping_Meter();
			FLAG_PING_METER = 0;
		}
		IWDG_ReloadCounter();
		udf_Power_Off_action();

		if ((test_count %50) == 0) // frank,201810
		{			
			Auto_Read_AMobile2();
		}
		

		if(CONTINUE_BUSY == 0 && NBINDEX == 0)
			Queue_processing();//queue 處理
		process_uart_data();
	
		
		if (p->tm_sec != sec_old) // frank,201810
		{	
			//printf("%d\n\r", p->tm_sec);	
			if(SETTING_FLAG >= 1 && Basic_setting_ok == 0)	
				basic_settings();
			flag_based_time_counting_funtion();//flag解除時間		
			NBIOT_flag_based_time_counting_funtion();	
			
			Rafael_Register();//register to server 	
			batch_command_processing();//批次命令存進queue動作
			BroadcastsendFuntion();//廣播delay
			sec_old=p -> tm_sec;
			func2=1;
			
			OTA_Action();
			
						
			NBIOTPeriodicDetection();
			if (ON_DEMAND_AA_FLAG == 1 || AUTO_AA != 0 || AUTO_AA_FLAG != 1 || On_Demand_Reading_Type != 0 ||  SET_BUSY_FLAG != 0)
			{
				ondemand_idle++;
				if (ondemand_idle >60)
				{
					ON_DEMAND_AA_FLAG=0;
					On_Demand_Reading_Type=0;
					AUTO_AA=0;
					AUTO_AA_FLAG=1;
					SET_BUSY_FLAG=0;
					ondemand_idle=0;
					On_Demand_length = 0;
				}
			}



			
			if (ondemand_busy >0) // On Demand control
			{
				ondemand_busy++;
				if (ondemand_busy >15)
					ondemand_busy=0;
			}
			
			
			
			
			
			if (led_sst == 0 && MAA_flag == STATUS_REGISTRATION_COMPLETE && NBIOTReady == STATUS_4G_Ready)
				led_sst=1;
			
			if (sst_flag == 1)
			{

				sst_count++;
				if (sst_count >3600) // matt 0211 key error 1hr restart
				{
					sst_count=0;
					log_info("sst_count Reset");
					printf("NVIC_SystemReset:2\n");
					NVIC_SystemReset();
				}
			}
			else
			{
				if (sst_count >0)
					sst_count=0;
			}
		}

			
		//udf_Check_USART1_MAIN(); // frank,systick
		if (uart_done_flag1 == 1)
		{
			udf_USART1_Process();
		}
		
		//udf_Check_USART2_MAIN(); // frank,systick
		if (uart_done_flag2 == 1)
		{
			udf_USART2_Process();
		}
		
		//udf_Check_USART3_MAIN(); // frank,systick

		if (uart_done_flag3 == 1 )
		{
			process_uart3_data();
			reset_buffer();
		}
		//		if(uart_done_flag7 == 1)
//		{
			// somewhere in your main loop or the function that handles received data
		if (queueIndex > 0)
		{
				// Reset uart_len7 before starting a new packet
				uart_len7 = 0;
				printf("uart7 queue : %d/%d\n",queueIndex,UART7QUEUE_SIZE);
				

				// The length of data in the packet. Adjust this according to how your data is formatted.
				uart_len7 = UART7Handler_Queue[processingIndex][1]*256 + UART7Handler_Queue[processingIndex][2] + 3;
				
				// Copy the data from the queue to uart_read_data7
				for (i = 0; i < uart_len7; i++)
				{
						uart_read_data7[i] = UART7Handler_Queue[processingIndex][i];
				}

				
				// Process the received data
				udf_UART7_Process();

				// Decrease the queueIndex
				queueIndex--;

				// Shift all packets in the queue to the front
				for ( i = 0; i < queueIndex; i++)
				{
						memcpy(UART7Handler_Queue[i], UART7Handler_Queue[i + 1], COMMAND_LENGTH);
				}
		}

//			udf_UART7_Process();
//		}
		NBQUEUE_function();
		// LED OFF
		if (power_flag == 1 && GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_8) == 0)
		{
			GPIO_ResetBits(GPIOA, GPIO_Pins_7); //green light off
			GPIO_ResetBits(GPIOB, GPIO_Pins_6); //red light off
			
			udf_uart1_disable(); // frank
			
			//if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_8) == 0)
			//{
				if(flag_now_time == 0)
				{	
					flag_Power_Off = 1;//斷電
					event_Power_Off_time = now_timer;
					printf("event_Power_Off_time1 =");
					printf("%02d\n\t",event_Power_Off_time);
					
					
					printf("GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_8) == ");
					printf(" %0d\n\r",GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_8));
					
					flag_now_time = 1;
					EVENT_LOG_POWER_ON = 0;
					NOT_COMPLETELY_POWER_OFF = 1;
					FIRST_NOT_COMPLETELY_POWER_ON_FLAG = 1;
					
					Power_Off_Function();///2023/5/10
					
					if(Wdog_Power_Off == 0)
						Wdog_Power_Off = 1;
				}	
				power_flag=0;
				outage_wait=10;
				PowerTime = RTC_CNT;
				printf("PowerTime = %d\n",PowerTime);
				
				//}
		}

		if (func2 == 1)
		{
			func2 = 0;
			

				
			
			
			time_cnt++;
			if (time_cnt >5)
			{		
				time_cnt=0;
#if 1
				if (outage_wait >0)
				{
					outage_wait--;
					printf( "wait:%llu\n", RTC_CNT - PowerTime);
					
				}	
				if(RTC_CNT >= PowerTime + 35 && power_flag == 0 && 
					GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_8) == 1 &&
					GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_9) == 1)//outage_wait == 0
				{
					//GPIO_SetBits(GPIOB, GPIO_Pins_6); //red light on	
					printf("power on\n");
					flag_now_time = 0;
					flag_Power_Off = 0;
					
					UartInit(USART1); // FAN, 19200
					power_flag=1;		
					EVENT_LOG_POWER_ON = 1;
					
				}
#endif
			}			
			if (flag_now_time == 0)
				Light_control();	

			if(waitNextBlockFlag == 1) // frank,201810
			{
				waitNextBlockCount++;
			}
		}
		
	
			
		if ((test_count %10) == 0) // frank,201810
		{
			
			if(target_pos == 4 && CONTINUE_BUSY == 1 && /*NBIOT_BUSY == 0 &&*/ STEP_CONTINUE_FLAG == 0 && flag_Power_Off == 0 /*&& NBIOT_Send == INIT*/)
			{
				udf_Get_continue();
				STEP_CONTINUE_FLAG = 1;
				Continueflagstarttime = (uint64_t)now_time + RTC_CNT;
			}
			if((target_pos == 2 || target_pos  == 3) && CONTINUE_BUSY == 1 && STEP_CONTINUE_FLAG == 0 && flag_Power_Off == 0 )
			{
				udf_Get_continue();
				STEP_CONTINUE_FLAG = 1;
			}
		}
	}
}
#if 0
#endif

#if 0
#endif
void udf_Check_USART1_IT(void)
{
	uint16_t chg;

	//if (USART_GetFlagStatus(USART1, USART_INT_RDNE) == SET)
	{	
	  chg = USART_ReceiveData(USART1);
	  //USART_ClearFlag(USART1, USART_INT_RDNE);

	  uart_read_data1[uart_len1] = (char)chg &0xff;
	  uart_len1++;

	  if (uart_len1 >= 1000)
			uart_wait_cnt1=WAIT_MAX1;
		else
	    uart_wait_cnt1=0;
	}
}

void udf_Check_USART1_MAIN(void)
{
  uart_wait_cnt1++;

  if (uart_wait_cnt1 >= WAIT_MAX1)
  {
    uart_wait_cnt1=0;

    if (uart_len1 >0)
    {
			uart_done_flag1=1; // send response (main)
	  }
  }
}

void udf_USART1_Process(void)
{
//  char recv_c, strbuf[128];
	u16  test_len, test_len2;//, i=0;

#if 0
	printf("Meter recv:\n");
	for (i=0; i<uart_len1; i++)
  {
    recv_c=uart_read_data1[i];
		printf( "%02X ", recv_c);
			
  }
	printf("\n\r");
#endif

#if 1
  if (uart_read_data1[0] == 0x7E)
	{
		test_len = (uart_read_data1[1] &0x0F) *256 +uart_read_data1[2] +2;
		
		udf_Meter_Process(&uart_read_data1[0], test_len);
		
		if (uart_len1 >test_len)
		{
			if (uart_read_data1[test_len] == 0x7E)
			{
				test_len2 = (uart_read_data1[test_len +1] &0x0F) *256 +uart_read_data1[test_len +2] +2;
				
				udf_Meter_Process(&uart_read_data1[test_len], test_len2);
			}
		}
	}
#endif	



	uart_len1=0;
  uart_wait_cnt1=0;
	uart_done_flag1=0; // continue other action
}

int alt_hh=0, alt_mm=0, alt_ss=0;

#if 1
void udf_Systick_AMobile2(void)
{
    CustomTm p = {0};

    if (MAA_flag == STATUS_REGISTRATION_COMPLETE)
    {
        custom_localtime(now_timer, &p);

        if (p.tm_min == 0 && p.tm_sec == 0) // every hour
        {
            if (AUTO_AA == 0)
            {
                if (p.tm_hour != alt_hh || p.tm_min != alt_mm || p.tm_sec != alt_ss)
                {
                    AUTO_AA = 1;
                    alt_hh = p.tm_hour;
                    alt_mm = p.tm_min;
                    alt_ss = p.tm_sec;
                }
            }
        }

        if (p.tm_hour == 0 || p.tm_hour == 2 || p.tm_hour == 4 ||  
            p.tm_hour == 6 || p.tm_hour == 7 || p.tm_hour == 8) // 0000 touch
        {
            if (p.tm_min == 1 && p.tm_sec == 0)
            {
                if (flag_midnight_it == 0)
                {
                    if (p.tm_hour != alt_hh || p.tm_min != alt_mm || p.tm_sec != alt_ss)
                    {
                        flag_midnight_it = 1;
                        alt_hh = p.tm_hour;
                        alt_mm = p.tm_min;
                        alt_ss = p.tm_sec;
                    }
                }
            }

            if ((p.tm_min%LoadprofileAB) == 4 && p.tm_sec == 0)
            {
                if (flag_loadprofile_it == 0)
                {
                    if (p.tm_hour != alt_hh || p.tm_min != alt_mm || p.tm_sec != alt_ss)
                    {
                        flag_loadprofile_it = 1;
                        alt_hh = p.tm_hour;
                        alt_mm = p.tm_min;
                        alt_ss = p.tm_sec;
                    }
                }
            }
        }
        else // every hour
        {
            if ((p.tm_min%LoadprofileAB) == 1 && p.tm_sec == 0)
            {
                if (flag_loadprofile_it == 0)
                {
                    if (p.tm_hour != alt_hh || p.tm_min != alt_mm || p.tm_sec != alt_ss)
                    {
                        flag_loadprofile_it = 1;
                        alt_hh = p.tm_hour;
                        alt_mm = p.tm_min;
                        alt_ss = p.tm_sec;
                    }
                }
            }
        }

        if ((p.tm_hour % 2) == 0 && p.tm_min == 0 && p.tm_sec == 32)
        {
            if (AUTO_AA == 0)
            {
                if (p.tm_hour != alt_hh || p.tm_min != alt_mm || p.tm_sec != alt_ss)
                {
                    AUTO_AA = 1;
                    alt_hh = p.tm_hour;
                    alt_mm = p.tm_min;
                    alt_ss = p.tm_sec;
                }
            }
        }

        if (p.tm_min == 34 && p.tm_sec == 30)
        {
            if (flag_Alt_it == 0)
            {
                if (p.tm_hour != alt_hh || p.tm_min != alt_mm || p.tm_sec != alt_ss)
                {
                    flag_Alt_it = 1;
                    alt_hh = p.tm_hour;
                    alt_mm = p.tm_min;
                    alt_ss = p.tm_sec;
                }
            }
        }
    }
}
#endif

void Auto_MAA(void)
{
//	if( p->tm_min == 59 && p->tm_sec == 00 && flag_MAA == 0)
//	{
		udf_Send_DISC(2);
		flag_MAA = 1;
//		flag_snrm = 0;
	//}
	
}

void udf_Get_loadprofile_date(uint16_t ic_count, uint32_t now_time, uint8_t *obis, uint8_t type) {
    uint16_t CRC_check;
    unsigned char cmdbuf[] = {
        0x7E, 0xA0, 0x5D, 0x03, 0x23, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, // [0-9]
        0x00, 0xD0, 0x4F, 0x30, 0x00, 0x00, 0x00, 0x05, // [10-17]
        0xC0, 0x01, 0x42, 0x00, // [18-21]
        0x07, 0x01, 0x00, 0x63, 0x01, 0x00, 0xFF, 0x02, // [22-29]
        0x01, 0x01, // [30-31]
        0x02, 0x04, // [32-33]
        0x02, 0x04, // [34-35]
        0x12, 0x00, 0x08, // [36-38]
        0x09, 0x06, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x0F, 0x02, 0x12, 0x00, 0x00, // [39-51]
        0x19, 0x07, 0xE2, 0x07, 0x01, 0xFF, 0x01, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, // [52-65]
        0x19, 0x07, 0xE2, 0x07, 0x0a, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, // [66-79]
        0x01, 0x00, // [80-81]
        0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, 0x12,
        0xE3, 0x1E, 0x7E
    };
    int i;
    uint64_t last_hours_time;

    unsigned char cipher[128], tag[16];
    unsigned short crc16;
    unsigned char ch;
    uint8_t pt_len;
    CustomTm p_last_hours_time = {0};
    CustomTm p = {0};

    if (type == 3)
        last_hours_time = now_time - (LoadprofileAB * 60 + 20); // 3620
    if (type == 5)
        last_hours_time = now_time - 7232;

    // ?????? custom_localtime ??
    custom_localtime(last_hours_time, &p_last_hours_time);
    custom_localtime(now_time, &p);

    for (i = 0; i <= 7; i++)
        cmdbuf[i + 22] = obis[i];

    cmdbuf[53] = ((p_last_hours_time.tm_year + 1900) >> 8) & 0xFF;
    cmdbuf[54] = (p_last_hours_time.tm_year + 1900) & 0xFF;
    cmdbuf[55] = p_last_hours_time.tm_mon + 1;
    cmdbuf[56] = p_last_hours_time.tm_mday;
    cmdbuf[58] = p_last_hours_time.tm_hour;
    cmdbuf[59] = p_last_hours_time.tm_min;
    cmdbuf[60] = p_last_hours_time.tm_sec;

    cmdbuf[66] = ((p.tm_year + 1900) >> 8) & 0xFF;
    cmdbuf[67] = (p.tm_year + 1900) & 0xFF;
    cmdbuf[68] = p.tm_mon + 1;
    cmdbuf[69] = p.tm_mday;
    cmdbuf[71] = p.tm_hour;
    cmdbuf[72] = p.tm_min;
    cmdbuf[73] = p.tm_sec - 20;

    printf("loadprofile %d hours %d min %d sec \n", p.tm_hour, p.tm_min, p.tm_sec);

    CRC_check = CRC_COMPUTE((char *)&cmdbuf[1], 5);
    cmdbuf[6] = CRC_check & 0xff;
    cmdbuf[7] = (CRC_check >> 8) & 0xff;

    // update buffer
    cmdbuf[16] = (ic_count >> 8) & 0xFF;
    cmdbuf[17] = ic_count & 0xFF;
    cmdbuf[20] = ((ic_count - 3) % 0x40) + 0x40;

    pt_len = cmdbuf[12] - 17;

    for (i = 0; i < 4; i++)
        tpc_c_iv[8 + i] = cmdbuf[14 + i];

    udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);

    for (i = 0; i < pt_len; i++) // update cipher to buffer
        cmdbuf[18 + i] = cipher[i];

    for (i = 0; i < 12; i++) // update tag to buffer
        cmdbuf[18 + pt_len + i] = tag[i];

    crc16 = 0xFFFF;
    for (i = 1; i < sizeof(cmdbuf) - 3; i++) {
        ch = cmdbuf[i];
        crc16 = UpdateCRC16(crc16, ch);
    }

    crc16 = ~crc16;
    cmdbuf[sizeof(cmdbuf) - 3] = crc16 & 0xFF;
    cmdbuf[sizeof(cmdbuf) - 2] = (crc16 >> 8) & 0xFF;

    log_info("Send to Meter:");
    for (i = 0; i < sizeof(cmdbuf); i++) {
        printf("%02X ", cmdbuf[i]);
    }
    printf("\n\r");

    for (i = 0; i < sizeof(cmdbuf); i++) {
        USART_SendData(USART1, cmdbuf[i]);
        while (!(USART1->STS & USART_FLAG_TXE));
    }
}
void udf_Get_Loadprofile(void)
{
	unsigned char obis_data[]={ 0x07, 0x01, 0x00, 0x63, 0x01, 0x00, 0xFF, 0x02,
															0x02, 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x04};
	//obis_data[18] = LoadprofileAB/15;
	udf_Get_New_Number_of_pens(ic_count,&obis_data[0],0);
}
void udf_Get_Midnight(void)
{
	unsigned char obis_data[]={ 0x07, 0x00, 0x00, 0x15, 0x00, 0x05, 0xFF, 0x02,
															0x02, 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x01};
	udf_Get_New_Number_of_pens(ic_count,&obis_data[0],0);
}
void udf_Get_ALT()
{
	unsigned char obis_data[]={ 0x07, 0x00, 0x00, 0x15, 0x00, 0x08, 0xFF, 0x02,
															0x02, 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x01};
	udf_Get_New_Number_of_pens(ic_count,&obis_data[0],0);
}
void udf_Meter_Process(uint8_t *meter_data, uint16_t data_len)
{
  int i=0;
	
	uint8_t tag[12], pt[1024] = {0};
	uint8_t ex_byte=0, Res_type;
	uint16_t ct_len=0;
	uint8_t EN_done=0;
	uint16_t evk_buffer_length = 0;
	unsigned char obis_notification_data[]={ 0x07, 0x00, 0x00, 0x63, 0x62, 0x00, 0xFF, 0x02};
	unsigned char obis_data[10]={	0x00, 0x07, 0x01, 0x00,  0x63, 0x01, 0x00, 0xFF, 0x02, 0x00};
	if (meter_data[3] == 0x27)	//PASS HAN // frank,201810
	{
		for (i=0; i<data_len; i++)
		{
			USART_SendData(USART2, meter_data[i]);
			while(!(USART2->STS & USART_FLAG_TXE));
		}
		
//		uart_len1=0;
//		uart_wait_cnt1=0;
//		uart_done_flag1=0;
		return;
	}
	
	///////////////////////////Event Notification///////////////////////////////////////////////
	if (MC_done == 1 && data_len == 60 && meter_data[11] == 0xCA) // Event Notification
	{
		printf("send notification\n");
//		printf("RTC_CNT = %d",RTC_CNT);
//		
//	  i= RTC_CNT;	
		EN_done=1;

//#elif AMType == 2
#if TEST_NOTIFICATION == 1
			if(flag_Power_Off == 0)
			{

				for(i=0;i <60 ;i++)
					event_notification_data[i] = meter_data[i];		
				udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);			
				//Notification_Buff(&event_notification_data[0]);
			}	
			if(flag_Power_Off == 1)//斷電
			{
			}
			if(MAA_flag == STATUS_NOT_OBTAINED_KEY)
			{
				AAcheck = 1;//start AA
				flag_MAA=0;
				MAAFIRST = 1;
			}	
#elif  TEST_NOTIFICATION == 0//每天發生過的只產生一次
			// Replace IV
			for (i=0; i<4; i++)
				tpc_s_iv[8+i] = meter_data[14+i];

			// Replace Tag
			for (i=0; i<12; i++)
				tag[i] = meter_data[45+i];
			udf_AES_GCM_Decrypt(tpc_guk, tpc_gcm_ak, tpc_s_iv, (uint8_t *)&meter_data[18], tag, &pt[0], 27, 17);
			if(flag_Power_Off == 0)
			{
				Decide_Once(&pt[0],&meter_data[0]);
			}
			if(flag_Power_Off == 1)//斷電
			{
			
			}
#endif

			

	}

	else if (EN_done == 0 && meter_data[0]== 0x7E)
	{
		if (ic_count == 65535)
			ic_count=5;
		else
			ic_count++;
		log_info("Meter data:");
		for(i = 0;i < data_len; i++)
		{
			printf( "%02X ", meter_data[i]);
				
		}
		printf("\n\r");
		Res_type=Check_Meter_Res((char *)&meter_data[0], data_len);
		printf( "Res Type: %d\n\r", Res_type);
			
		if (EVK_READ_FLAG == EVK_NOT_READ)	
		{
			switch (Res_type)
			{
				case 73:
					printf("Meter_UA\n\r");
					if(meter_data[3]==0x23)
					{
						udf_Send_AARQ(2);
					}
					if(meter_data[3]==0x21)
					{
						if(FLAG_PING_METER == 1)
						{
							PingCheckMeter = 0;		
							udf_Send_AARQ(1);
						}
						else
							udf_Send_AARQ(1);
					}
					if(meter_data[3]==0x27)
						udf_Send_AARQ(4);
					MC_done=1;
					break;
					
				case 61://RES-UA
					if(meter_data[3]==0x23)	
					{
						printf("Meter_AARE_M\n\r");
							// Replace GMAC_AK
						for (i=0; i<8; i++)
							tpc_gmac_ak[17+i] = meter_data[65+i];
								
						// Replace Server Sys-T
						for (i=0; i<8; i++)
							tpc_s_iv[i] = meter_data[40 +i];
					
						// Replace IV
						for (i=0; i<4; i++)
							tpc_s_iv[8+i] = meter_data[80+i];
			
						// Replace Tag
						for (i=0; i<12; i++)
							tag[i] = meter_data[98+i];
				
						udf_AES_GCM_Decrypt(tpc_guk, tpc_gcm_ak, tpc_s_iv, (uint8_t *)&meter_data[84], tag, &pt[0], 14, 17);
						udf_Management_Client(1);
					}
					else if(meter_data[3]==0x27)
					{
						printf("Meter_AARE_H\n\r");
						// Replace GMAC_AK
						for (i=0; i<8; i++)
							tpc_gmac_ak[17+i] = meter_data[65+i];
								
						// Replace Server Sys-T
						for (i=0; i<8; i++)
							tpc_s_iv_h[i] = meter_data[40 +i];
					
						// Replace IV
						for (i=0; i<4; i++)
							tpc_s_iv_h[8+i] = meter_data[80+i];//80
			
						// Replace Tag
						for (i=0; i<12; i++)
							tag[i] = meter_data[98+i];//98
				
						udf_AES_GCM_Decrypt(tpc_guk, tpc_gcm_ak, tpc_s_iv_h, (uint8_t *)&meter_data[84], tag, &pt[0], 14, 17);
						udf_Han_Client();
					}
					else if(meter_data[3]==0x21)
						printf("Meter_AARE_V\n\r");
				
					break;
							
				case 11://RES-Client AA & Change Key RES
					if ((unsigned char)meter_data[12] >128)
						ex_byte = meter_data[12] &0x0F;
					else
						ex_byte = 0;

					if (ex_byte == 2)
						ct_len = (meter_data[11+ex_byte] *256) + meter_data[12+ex_byte] - 17;
					else
						ct_len = meter_data[12+ex_byte] - 17;
					if(meter_data[3]==0x23)
					{
						// Replace IV
						for (i=0; i<4; i++)
							tpc_s_iv[8+i] = meter_data[14+ex_byte+i];
			
						// Replace Tag
						for (i=0; i<12; i++)
							tag[i] = meter_data[18+ex_byte+ct_len+i];
				
						udf_AES_GCM_Decrypt(tpc_guk, tpc_gcm_ak, tpc_s_iv, (uint8_t *)&meter_data[18], tag, &pt[0], ct_len, 17);
						if(RE_AA == 1)
						{
								MAA_flag = STATUS_REGISTRATION_COMPLETE;
								RE_AA = 0;
						}
						if(MAAFIRST == 1)
						{
							MAA_flag = STATUS_OBTAINED_KEY;
							RegistrationprocessStart = (uint64_t)now_time + RTC_CNT;
							sst_flag = 1;
							if (memcmp(tpc_guk, &Configuration_Page[48], 16) == 0 &&
									memcmp(&tpc_gcm_ak[1], &Configuration_Page[64], 16) == 0 &&
									memcmp(tpc_mkey, &Configuration_Page[80], 16) == 0)
							{
									printf("No need to write the same key into flash if it is already the same.\n");
								
							}
							else
							{
								SaveKey();
							}
							KeyErrorflag = 0;
							if(target_pos == 2 || target_pos == 3)
							{
								read_targetpos = 0;							
							}
							register_steps = 2;
							MAAFIRST = 2;
						}
						if(ACTION_CHANGE_KEY == 1)
						{
							if( pt[0] == 0xC7 && pt[3] == 0x00 && pt[4] == 0x00) // right key and change
							{
								if(TPC_AK_FLAG == 1)
								{
	//								for(i=0;i<17;i++)
	//								{
	//									tpc_gcm_ak[i] = new_tpc_gcm_ak[i];
	//									tpc_gmac_ak[i] = new_tpc_gmac_ak[i];
	//								}
									TPC_AK_FLAG = 2;
								}
								if(TPC_GUK_FLAG == 1)
								{
	//								for(i = 0;i < 16; i++)
	//									tpc_guk[i] = new_tpc_guk[i];
									TPC_GUK_FLAG = 2;
								}
								if(TPC_MK_FLAG == 1)
								{
	//								for(i=0 ;i<16 ;i++)
	//									tpc_mkey[i] = new_tpc_mkey[i];
									TPC_MK_FLAG = 2;
								}
								for(i=0 ; i < meter_data[2]+2 ;i++)	//copy response
									actionkey_response[i] = meter_data[i];
								KEYresponse_len = meter_data[2]+2; 
								udf_Rafael_data(TASK_ID,0x1A,(char *)&meter_data[0],3,uart_len1);
								RE_AA = 1;
								//udf_Send_SNRM(2);
							}
							else
							{
								for(i=0 ;i < meter_data[2]+2 ;i++)	//copy response
									actionkey_response[i] = meter_data[i];
								TPC_GUK_FLAG = 0;
								TPC_AK_FLAG = 0;
								TPC_MK_FLAG = 0;
								udf_Rafael_data(TASK_ID,0x1A,(char *)&meter_data[0],3,uart_len1);
							}
							ACTION_CHANGE_KEY = 0;
							MAA_flag = STATUS_REGISTRATION_COMPLETE;
						}
						else if(ON_DEMAND_AA_FLAG == 1)
						{
							On_Demand_Reading_Type = 1;
							ondemandreadingstart = (uint64_t)now_time + RTC_CNT;
							for(i = 14 ;i <= 22; i++)
								obis_data[i-13] = On_Demand_Task_Command[i-14];
							//Task_count --;
							udf_GetData_Request(obis_data, ic_count,1);
							MAA_flag = STATUS_REGISTRATION_COMPLETE;
							ON_DEMAND_AA_FLAG = 0; // frank,201811
							AUTO_AA = 0;
							AUTO_AA_FLAG = 1;
							ondemand_idle=0; // frank,201811
						}
						else if(AUTO_AA == 1)
						{
							AUTO_AA = 0;
							AUTO_AA_FLAG = 1;
							ondemand_idle=0; // frank,201811
							MAA_flag = STATUS_REGISTRATION_COMPLETE;
						}
						
						
						if(NOT_COMPLETELY_POWER_OFF == 1)
						{
							printf("NOT_COMPLETELY_POWER_OFF = 1\n");
							udf_Get_New_Number_of_pens(ic_count,&obis_notification_data[0],1);
						}
					}
					if(meter_data[3]==0x27)
					{
						// Replace IV
						for (i=0; i<4; i++)
							tpc_s_iv_h[8+i] = meter_data[14+ex_byte+i];
			
						// Replace Tag
						for (i=0; i<12; i++)
							tag[i] = meter_data[18+ex_byte+ct_len+i];
				
						udf_AES_GCM_Decrypt(tpc_guk, tpc_gcm_ak, tpc_s_iv_h, (uint8_t *)&meter_data[18], tag, &pt[0], ct_len, 17);
					}
					MC_done=1;
					break;
					
				case 1:
					if (get_id_done == 0) ////////////保留暫時不用 未取得V AA連線之ID之前 進此IF
					{
						printf("Meter_ID\n\r");
						udf_SMIP_Res(meter_data);
						Verification_AA_done=1;
						get_id_done=1;
					}
					else
					{
						printf("Send_Meter_Res\n\r");
						udf_SMIP_Res(meter_data);
					}
					break;
					
				case 2:	//Read_RES
					if ((unsigned char)meter_data[12] >128)
						ex_byte = meter_data[12] &0x0F;
					else
						ex_byte = 0;

					if (ex_byte == 2)
						ct_len = (meter_data[11+ex_byte] *256) + meter_data[12+ex_byte] - 17;
					else
						ct_len = meter_data[12+ex_byte] - 17;
					if(meter_data[3] == 0x23)
					{	
						// Replace IV
						for (i=0; i<4; i++)
							tpc_s_iv[8+i] = meter_data[14+ex_byte+i];
			
						// Replace Tag
						for (i=0; i<12; i++)
							tag[i] = meter_data[18+ex_byte+ct_len+i];
						
						udf_AES_GCM_Decrypt(tpc_dk, tpc_gcm_ak, tpc_s_iv, (uint8_t *)&meter_data[18+ex_byte], tag, &pt[0], ct_len, 17);
						Refuse_Command = 0;
						if(pt[1] == 0x02  && MAA_flag == STATUS_REGISTRATION_COMPLETE && flag_Power_Off == 0)//續傳
						{
							CONTINUE_BUSY = (pt[3] == 0x00) ? 1:0;
							if(pt[6] == 0 && pt[7] == 0x01)
							{
								continuebusyflagstart = (uint64_t)now_time + RTC_CNT;
								Resume_index = 1;
								Continue_TASK_ID = TASK_ID;
								Continue_lastindex = 0;
							}
							log_info("====== continuable transmission ======");
							Continue_index = pt[6] * 256 + pt[7];
							log_info("continue transfer to: %d",Continue_index);
							if(CONTINUE_BUSY == 1)
							{
								
								ELS61_MESSAGE_LOCK = 1;				//LOCK 4G QUEUE
								if(On_Demand_Reading_Type == 1)
								{
									on_Demand_Task_Assembly(&pt[4],ct_len,&pt[0]);
								}
								else if(Auto_Reading == 1 && On_Demand_Reading_Type == 0)
								{
									udf_Rafael_data(Continue_TASK_ID,On_Demand_Type,(char *)&meter_data[0],3,uart_len1);
									//auto_send_type_buff(On_Demand_Type,&meter_data[0]);
								}
								else if(On_Demand_ID == 1 && On_Demand_Reading_Type == 0)
								{
									udf_Rafael_data(Continue_TASK_ID,On_Demand_Type,(char *)&meter_data[0],3,uart_len1);
									//On_Demand_type_buff(On_Demand_Type,&meter_data[0]);
								}
								else
								{
									printf("\nERROR\n");
									CONTINUE_BUSY=0;
									ELS61_MESSAGE_LOCK=0;
									Resume_index = 1;
								}
							}
							else
							{
								CONTINUE_BUSY = 1;							
								if(On_Demand_Reading_Type == 1)
								{
									on_Demand_Task_Assembly(&pt[4],ct_len,&pt[0]);
								}
								else if(Auto_Reading == 1 && On_Demand_Reading_Type == 0)
								{
									
									udf_Rafael_data(Continue_TASK_ID,On_Demand_Type,(char *)&meter_data[0],3,uart_len1);
									//auto_send_type_buff(On_Demand_Type,&meter_data[0]);
									Auto_Reading = 0;
								}
								else if(On_Demand_ID == 1 && On_Demand_Reading_Type == 0)
								{
									udf_Rafael_data(Continue_TASK_ID,On_Demand_Type,(char *)&meter_data[0],3,uart_len1);
									//On_Demand_type_buff(On_Demand_Type,&meter_data[0]);
									On_Demand_ID = 0;
								}
								else
								{
									printf("\nERROR COMMAND\n");
								}
								printf("last buff:\n\r");
								els61closeflag = 0;
								CONTINUE_BUSY = 0;
							}
							if (Continue_index == (Continue_lastindex + 1))
							{
									Continue_lastindex = Continue_index;
									STEP_CONTINUE_FLAG = 0;							
							}
							else
							{
									log_info("packet resumption error");
									CONTINUE_BUSY = 0;
									continuebusyflagstart = 0;
									Resume_index = 1;
							}

													
							if(CONTINUE_BUSY == 0)
							{
								Resume_index = 1;
								ELS61_MESSAGE_LOCK = 0; 			//UNLOCK 4G QUEUE
							}
						}
						else if(MAA_flag == STATUS_REGISTRATION_COMPLETE && flag_Power_Off == 0 && NOT_COMPLETELY_POWER_OFF == 0)
						{
							if(On_Demand_Reading_Type == 1)
							{
								on_Demand_Task_Assembly(&pt[4],ct_len,&pt[0]);
							}
							else if(Auto_Reading == 1 && On_Demand_Reading_Type == 0)
							{
								udf_Rafael_data(TASK_ID,On_Demand_Type,(char *)&meter_data[0],3,uart_len1);
								//auto_send_type_buff(On_Demand_Type,&meter_data[0]);
								Auto_Reading = 0;
							}
							else if(On_Demand_ID == 1 && On_Demand_Reading_Type == 0)
							{
								udf_Rafael_data(TASK_ID,On_Demand_Type,(char *)&meter_data[0],3,uart_len1);
								//On_Demand_type_buff(On_Demand_Type,&meter_data[0]);
								On_Demand_ID = 0;
							}
							
							else
							{
								printf("\nERROR COMMAND2\n");
							}
							CONTINUE_BUSY = 0;
							ELS61_MESSAGE_LOCK=0;
							Resume_index = 1;
						}
						if((MAA_flag == STATUS_SENT_ACK || NOT_COMPLETELY_POWER_OFF == 1))
						{
							MAA_flag = STATUS_REGISTRATION_COMPLETE;
							log_info("Send power on eventnotification");
							Power_On_Event_Log_Return(&pt[0]);//回傳負電資料
							NOT_COMPLETELY_POWER_OFF = 0;
							printf_off = CLOSE;
							
						}
						
					}
					if(meter_data[3] == 0x27)
					{	
						// Replace IV
						for (i=0; i<4; i++)
							tpc_s_iv_h[8+i] = meter_data[14+ex_byte+i];
			
						// Replace Tag
						for (i=0; i<12; i++)
							tag[i] = meter_data[18+ex_byte+ct_len+i];
				
						udf_AES_GCM_Decrypt(tpc_dk, tpc_gcm_ak, tpc_s_iv_h, (uint8_t *)&meter_data[18+ex_byte], tag, &pt[0], ct_len, 17);
					}
					break;
					
				case 21://SET_RES
					if ((unsigned char)meter_data[12] >128)
						ex_byte = meter_data[12] &0x0F;
					else
						ex_byte = 0;

					if (ex_byte == 2)
						ct_len = (meter_data[11+ex_byte] *256) + meter_data[12+ex_byte] - 17;
					else
						ct_len = meter_data[12+ex_byte] - 17;
				
					// Replace IV
					for (i=0; i<4; i++)
						tpc_s_iv[8+i] = meter_data[14+ex_byte+i];
			
					// Replace Tag
					for (i=0; i<12; i++)
						tag[i] = meter_data[18+ex_byte+ct_len+i];
				
					udf_AES_GCM_Decrypt(tpc_dk, tpc_gcm_ak, tpc_s_iv, (uint8_t *)&meter_data[18+ex_byte], tag, &pt[0], ct_len, 17);
					SETACTION++;
					Refuse_Command = 0;
						//0615//bob
					if(pt[0] == 0xC5 && pt[3] == 0 && SET_TOU_C2_Start != 0 && SET_TOU_C2_Start <= saveSETdata[0]/*0620*/ )//tou_c2 ok
					{//0617
						printf("\n\ragain\n\r");
						Set_TOU_C2(SET_TOU_C2_Start);
					}
					else if(pt[0] == 0xC5 && pt[3] == 0 && SET_TOU_C2_Start > saveSETdata[0]/*0620*/)//tou_c2 last, ok sent ack
					{
						printf("\n\rSET_TOU_C2 OK!!!!\n\r");
						SET_TOU_C2_Start=0;
						SETdata_index=0;
						memset(saveSETdata,0,sizeof(saveSETdata));
						udf_Rafael_data(TASK_ID,0xB2,(char *)&meter_data[0],3,uart_len1);//打包給4g
					}
					else if(pt[0] == 0xC5 && pt[3] != 0 && SET_TOU_C2_Start != 0)//tou_c2 ok
					{					
						printf("\n\rSET_TOU_C2 errrrrrr!!!!\n\r");
						udf_Rafael_data(TASK_ID,0xB2,(char *)&meter_data[0],3,uart_len1);//0717

						SET_TOU_C2_Start=0;
						SETdata_index=0;
						memset(saveSETdata,0,sizeof(saveSETdata));
					}
					//0615//bob
					//0617//bob
					if(pt[0] == 0xC5 && pt[3] == 0 && SET_TOU_C1_INDEX == 1)//tou_c1 last, ok sent ack
					{//SET_TOU_C1_INDEX
						printf("\n\rSET_TOU_C1 OK!!!!\n\r");
						SET_TOU_C1_INDEX=0;
						udf_Rafael_data(TASK_ID,0xB1,(char *)&meter_data[0],3,meter_data[2]+2);//打包給4g
					}
					else	if(pt[0] == 0xC5 && pt[3] != 0 && SET_TOU_C1_INDEX == 1)//tou_c1 error
					{
						printf("\n\rSET_TOU_C1 error!!!!\n\r");
						SET_TOU_C1_INDEX=0;
						udf_Rafael_data(TASK_ID,0xB1,(char *)&meter_data[0],3,meter_data[2]+2);//打包給4g
					}
					//0617//bob
					//0621
					if(pt[0] == 0xC5 && pt[3] == 0 && SET_TIME_C0_INDEX == 1)//set time
					{//SET_TOU_C1_INDEX
						printf("\n\rSET_TIME_C0_INDEX OK!!!!\n\r");
						SET_TIME_C0_INDEX=0;
						udf_Rafael_data(TASK_ID,0xB0,(char *)&meter_data[0],3,uart_len1);//打包給4g
					}
					else	if(pt[0] == 0xC5 && pt[3] != 0 && SET_TIME_C0_INDEX == 1)
					{
						printf("\n\rSET_TIME_C0_INDEX error!!!!\n\r");
						SET_TIME_C0_INDEX=0;
						udf_Rafael_data(TASK_ID,0xB0,(char *)&meter_data[0],3,uart_len1);//打包給4g
					}
					//0621
					if(	pt[3] != 0  && pt[0] == 0xC5 && SQBsetStart == 1)//error
					{
						SQBrespone(0x1B,&meter_data[0] );
						SQBsettingNUM = 0xFF;//break 
						SQBsetStart = 0;
						
						SETQBtmp = 1;
						HANDSQB = 0;
						memset( saveSETdata   ,0,sizeof(saveSETdata));
				//		memset( SaveSETheader ,0,sizeof(SaveSETheader));//bob
					}

					if(SETACTION != 0 && hitHANDguN == 1)
						set_Test();
					break;
					
				case 3:
					printf("GET Alarm\n\r");
					udf_Alarm_Register1();
					break;
				case 99://ACTION_RES
					printf("GET Action_res\n\r");
					if(Auto_Reading == 1)
					{
						auto_read_loadprofile = 0;
						auto_read_Midnight = 0;
						auto_read_ALT  = 0;
						Auto_Reading = 0;
					}
					if(POWERON_Restart == 1)	//0205 matt
						POWERON_Restart =0;
					if ((unsigned char)meter_data[12] >128)
						ex_byte = meter_data[12] &0x0F;
					else
						ex_byte = 0;

					if (ex_byte == 2)
						ct_len = (meter_data[11+ex_byte] *256) + meter_data[12+ex_byte] - 17;
					else
						ct_len = meter_data[12+ex_byte] - 17;
				
					// Replace IV
					for (i=0; i<4; i++)
						tpc_s_iv[8+i] = meter_data[14+ex_byte+i];
			
					// Replace Tag
					for (i=0; i<12; i++)
						tag[i] = meter_data[18+ex_byte+ct_len+i];
				
					udf_AES_GCM_Decrypt(tpc_dk, tpc_gcm_ak, tpc_s_iv, (uint8_t *)&meter_data[18+ex_byte], tag, &pt[0], ct_len, 17);
					udf_Rafael_data(TASK_ID,19,(char *)&meter_data[0],3,uart_len1);
					//On_Demand_type_buff(0x19,&meter_data[0]);//20191104
					break;	
				case 33://Error
					if(MAA_flag == STATUS_NOT_OBTAINED_KEY && sst_flag == 1)
					{
						//NVIC_SystemReset(); // 0211 matt
						printf("Key_Error or SST Fail\n\r");
						//udf_Rafael_data(TASK_ID,1,(char *)&ack_buff[0],3,1);
				
						RESTART_FLAG = 1; 		// key error 1hr restart 0211 matt
					}
					if(TPC_GUK_FLAG == 1 || TPC_AK_FLAG == 1 || TPC_MK_FLAG == 1)
					{
						TPC_GUK_FLAG = 0;
						TPC_AK_FLAG = 0;
						TPC_MK_FLAG = 0;
					}
					if(POWERON_Restart == 1)	//0205 matt
					{
						log_info("POWERON_Restart");
						printf("NVIC_SystemReset:4\n\r");
						NVIC_SystemReset();
					}
					
					if(MAA_flag == STATUS_REGISTRATION_COMPLETE)
					{
						Refuse_Command ++;
						if(CONTINUE_BUSY == 1 || ELS61_MESSAGE_LOCK == 1)
						{
							CONTINUE_BUSY = 0;
							ELS61_MESSAGE_LOCK = 0;
						}
						
						if(Refuse_Command >= 3)
						{
							log_info("Refuse_Command Reset");
							printf("NVIC_SystemReset:5\n\r");
							NVIC_SystemReset(); 
						}
						
						udf_Send_DISC(2);
					}
				break;
				case 12://EVENT NOTIFICATION  
					if(meter_data[3] == 0x27)
					{	
						// Replace IV
						for (i=0; i<4; i++)
							tpc_s_iv_h[8+i] = meter_data[14+i];
			
						// Replace Tag
						for (i=0; i<12; i++)
							tag[i] = meter_data[45+i];
						printf("\r\nGET Event Notification\r\n");
						Event_Notification=1;
						MC_done = 1;
						udf_AES_GCM_Decrypt(tpc_guk, tpc_gcm_ak, tpc_s_iv_h, (uint8_t *)&meter_data[18], tag, &pt[0], 27, 17);
					}
					if(AUTO_AA == 1)
					{
						udf_Send_DISC(2);
					}
					break;
				case 88:
					udf_Send_SNRM(2);	
					DISC_FLAG = 0;
					break;
				default:
					break;	
			}
			
		}
		else
	  {
			if (EVK_BOARDCAST_READ_FLAG)
			{
					log_info("evk boardcast");
					memcpy(evk_boardcastbuffer, meter_data, data_len);
	//                EVK_READ_FLAG = EVK_NOT_READ;
			}
			else
			{
				log_info("evk unicast send");
				evk_buffer_length = ((meter_data[1] - 0xA0) << 8) + meter_data[2] + 2;
				log_info("evk_buffer_length = %d, data_len = %d", evk_buffer_length, data_len);
				udf_Rafael_Evkdata((char *)&meter_data[0], 0xD1,evk_buffer_length);
	//              EVK_READ_FLAG = EVK_NOT_READ;
			}
	  } 
		gettime_flag=0;
	}
}

void udf_Check_USART2_IT(void)
{
	uint16_t chg;

	if (USART_GetFlagStatus(USART2, USART_INT_RDNE) == SET)
	{	
	  chg = USART_ReceiveData(USART2);
	  USART_ClearFlag(USART2, USART_INT_RDNE);

	  uart_read_data2[uart_len2] = (char)chg &0xff;
	  uart_len2++;

	  if (uart_len2 >= 1000)
			uart_wait_cnt2=WAIT_MAX2;
		else
	    uart_wait_cnt2=0;
	}
}
/*
void udf_Check_USART3_IT(void)
{
	uint16_t chg;

	if (USART_GetFlagStatus(USART3, USART_INT_RDNE) == SET)
	{	
	  chg = USART_ReceiveData(USART3);
	  USART_ClearFlag(USART3, USART_INT_RDNE);
		if(uart_len3 <1500)
		{
			uart_read_data3[uart_len3] = (char)chg &0xff;
			uart_len3++;
		}
	  if (uart_len3 >= 1500)
			uart_wait_cnt3=WAIT_MAX3;
		else
	    uart_wait_cnt3=0;
	}
}
*/
void udf_Check_USART3_IT(void)
{
	uint16_t chg;
	if (USART_GetFlagStatus(USART3, USART_INT_RDNE) == SET)
	{	
	  chg = USART_ReceiveData(USART3);
	  USART_ClearFlag(USART3, USART_INT_RDNE);
		if(uart_len3 <= 1500)
		{
			uart_read_data3[uart_len3++] = (char)chg &0xff;
			uart_wait_cnt3=0;			
			uart_wait_doneflag3 = 1;		
		}
		
		else
		{
				uart_wait_cnt3=WAIT_MAX3;
				// Buffer overflow error handling
				reset_buffer();
		}

	}
}

void udf_Check_USART3_MAIN(void)
{
  uart_wait_cnt3++;
  if (uart_wait_cnt3 >= WAIT_MAX3)
  {
    uart_wait_cnt3=0;
    if (uart_len3 >0)
    {
			uart_done_flag3 = 1;
			uart_wait_doneflag3 =0;
	  }
  }
}
void parseLengthAndData(const unsigned char *data, size_t dataSize) 
{
    const unsigned char *p = data; // Pointer to traverse the data
    const unsigned char *end = data + dataSize; // End pointer for boundary check
    int length = 0; // To store the parsed length value
		
		// Read the length value until we encounter "0D 0A"
    char lengthStr[10] = {0}; // Assume the length number will not exceed 9 digits
    char *lenPtr; // Pointer to fill the lengthStr array
    // Find the start of "+CIPRECEIVE:"
    while (p < end) {
        if (strncmp((const char *)p, "+CIPRECEIVE:", 12) == 0) {
            p += 12; // Skip past "+CIPRECEIVE:"
            break;
        }
        p++; // Move to the next character
    }

    // Find the comma "," that precedes the length value
    while (p < end && *p != ',') p++;
    if (p < end) p++; // Skip past the comma ","

    
    while (p < end && *p != 0x0D && *(p+1) != 0x0A && (lenPtr - lengthStr) < (int)sizeof(lengthStr) - 1) {
        *lenPtr++ = *p++; // Copy the length digit
    }
		lenPtr = lengthStr; // Pointer to fill the lengthStr array
    length = atoi(lengthStr); // Convert length string to integer
		printf("Length: %d\n", length);
     // Print the parsed length value
}
void printHex(unsigned char* buf, int len) 
{
	
	int i = 0;
    for(i = 0; i < len; i++) 
		{
			 printf("%02X ", buf[i] );
        
        if ((i + 1) % 16 == 0) 
				{ 
            printf("\n");
        }
    }
    printf("\n"); 
}
int parseLength(const char* data, int* id, int* length) 
{
		int foundCipreceive = 0;

		
    const char* prefix = "+CIPRECEIVE:";
//	  const char* closeOk = "CLOSE OK";
//		const char* sendOk = "SEND OK";
//		const char* connectOk = "CONNECT OK";
    char* start = strstr(data, prefix);
    if (start != NULL) {

        start += strlen(prefix);
        if (sscanf(start, " %d,%d", id, length) == 2) 
				{
             foundCipreceive = 1;
        }
    }

//    if (strstr(data, closeOk) != NULL) 
//		{
//				log_info("Close Hes channel ok");
//        sendels61busyflagstart = (uint64_t)now_time + RTC_CNT;
//        sendels61busyflag = 0;
//        Cavli_Send = INIT;
//        CavliSend_Respond = _SUCCESS;
//    }
//		if (strstr(data, sendOk) != NULL) 
//		{
//		 if(Cavli_Send == CIPSEND)
//		 {

//			 log_info("Sent to Hes Ok");
//				if(sendIndex > 0)
//				{	
////					log_info("SendIndex > 0 Channel NO CLOSE");
//					Cavli_Send = CIPSENDLEN;
//					CavliSend_Respond = _SUCCESS;
//					sendels61busyflagstart = (uint64_t)now_time + RTC_CNT;
//					sendels61busyflag = 0;
//					
//					
//					
//				}
//				else 
//					Cavli_Send = CIPCLOSE;
//			 }
//    }
//		if (strstr(data, connectOk) != NULL) 
//		{
//		 if(Cavli_Send == CIPSTART)
//		 {
//				log_info("Open Hes channel ok");
//				Cavli_Send = CIPSENDLEN;
//		 }
//    }
    if (foundCipreceive ) 
		{
        return 1; 
    }
		 return 0;
}
/*
void findAndProcessData(const unsigned char* data, size_t dataSize, char *recvbuf)
{
    int foundCR = 0; // Flag to mark the occurrence of 0D 0A
    int foundCIPRECEIVE = 0; // Flag to mark the occurrence of +CIPRECEIVE:

    size_t i = 0;
    size_t j;
    size_t startIndex = 0; // Initialize startIndex to 0
    int length = dataSize; // Use dataSize directly
		
		// Adjust length based on dataSize
			if(dataSize >= 1000 && dataSize <= 1500)
			{
					length = dataSize + 23;                
			}
			else if(dataSize >= 100 && dataSize <= 999)
			{
					length = dataSize + 22;
			}
			else if(dataSize >= 10 && dataSize <= 99)
			{
					length = dataSize + 21; 
			}
			else if(dataSize < 10)
			{
					length = dataSize + 20; 
			}

			// Print the adjusted length
			printf("length = %d\n", length);

    
    // Find "2B" which is '+'
    for (i = 0; i < length - 1; i++) 
    {
        if (data[i] == 0x2B) // Found '+'
        {
            // Check if the following string is "CIPRECEIVE:"
            if (strncmp((const char*)&data[i + 1], "CIPRECEIVE:", strlen("CIPRECEIVE:")) == 0) {
                foundCIPRECEIVE = 1;
                startIndex = i + strlen("CIPRECEIVE:") + 1; // Move startIndex after "+CIPRECEIVE:"
                printf("Found '+CIPRECEIVE:' at position %zu\n", i);
                break;
            }
        }
    }

    // If "+CIPRECEIVE:" is not found, print a message and return
    if (!foundCIPRECEIVE)
    {
        printf("+CIPRECEIVE: not found in the data.\n");
        return;
    }

    // Look for the next "0D 0A" after "+CIPRECEIVE:"
		for (i = startIndex; i < startIndex + length - 1; i++) 
    {
        if (data[i] == 0x0D && data[i+1] == 0x0A) 
        {
            startIndex = i + 2; // Update startIndex to the position right after "0D 0A"
            foundCR = 1; // Mark that "0D 0A" has been found
            break;
        }
    }
    // If "0D 0A" is not found after "+CIPRECEIVE:", print a message and return
    if (!foundCR)
    {
        printf("0D 0A sequence not found after +CIPRECEIVE:.\n");
        return;
    }

    // Check and process the buffer if "0D 0A" is found after "+CIPRECEIVE:"
    if (startIndex < length && data[startIndex] == 0x8E) 
    {
        printf("Found data starting with 0x8E at position %zu\n", startIndex-1);
        
        // Process the data starting with 0x8E
        for (j = startIndex, i = 0; j < length && i < dataSize; j++, i++) 
        {
            recvbuf[i] = data[j];
        }
        recvbuf[i] = '\0'; // Ensure the buffer is null-terminated
    } 
    else 
    {
        printf("Data starting with 0x8E not found after 0D 0A sequence.\n");
    }
}

*/

void findAndProcessData(const unsigned char* data, size_t dataSize, char *recvbuf)
{
    int foundCR = 0; // Flag to mark the occurrence of 0D 0A
    int foundCIPRECEIVE = 0;
    size_t i = 0;
    size_t j;
    size_t startIndex = 0; // Initialize startIndex to 0
    int length = 0;

    // Adjust length based on dataSize
    if(dataSize >= 1000 && dataSize <= 1500)
    {
        length = dataSize + 23;                
    }
    else if(dataSize >= 100 && dataSize <= 999)
    {
        length = dataSize + 22;
    }
    else if(dataSize >= 10 && dataSize <= 99)
    {
        length = dataSize + 21; 
    }
    else if(dataSize < 10)
    {
        length = dataSize + 20; 
    }

    // Print the adjusted length
    printf("length = %d\n", length);
    

    // Find "2B"
    for (i = 0; i < length - 1; i++) 
    {
        if (data[i] == 0x2B) 
        {
					if (strncmp((const char*)&data[i + 1], "CIPRECEIVE:", strlen("CIPRECEIVE:")) == 0)
					{
						foundCIPRECEIVE = 1;
						startIndex = i + 1; // Set startIndex to the next position after 2B
						printf("Found data starting with 0x2B at position %d\n", startIndex);
					
						break;
					}
        }
    }

    // If 2B is not found, print a message and return
    if (foundCIPRECEIVE == 0)
    {
        printf("2B not found in the data.\n");
        return;
    }

    // Look for the next "0D 0A" after "2B"
    for (i = startIndex; i < startIndex + length - 1; i++) 
    {
        if (data[i] == 0x0D && data[i+1] == 0x0A) 
        {
            startIndex = i + 2; // Update startIndex to the position right after "0D 0A"
            foundCR = 1; // Mark that "0D 0A" has been found
            break;
        }
    }

    // If "0D 0A" is not found after "2B", print a message and return
    if (!foundCR)
    {
        printf("0D 0A sequence not found after +CIPRECEIVE:.\n");
        return;
    }

    // Check and process the buffer if "0D 0A" is found after "2B"
    if (startIndex < length && data[startIndex] == 0x8E) 
    {
        printf("Found data starting with 0x8E at position %zu\n", startIndex-1);
        
        // Process the data starting with 0x8E
        for (j = startIndex, i = 0; j < (startIndex + dataSize); j++, i++) 
        {
            recvbuf[i] = data[j];
        }
        recvbuf[i] = '\0'; // Ensure the buffer is null-terminated
        printf("\n");
    } 
    else 
    {
        printf("Data starting with 0x8E not found after 0D 0A sequence.\n");
    }
}

// Function to convert ASCII hex string to actual hex values
void convertToHex(const char* asciiStr, unsigned char* hexArray, int* hexLen) {
    int asciiLen;
    int i;
    char temp[3];

    asciiLen = strlen(asciiStr);
    *hexLen = asciiLen / 2;

    for (i = 0; i < *hexLen; i++) {
        temp[0] = asciiStr[i * 2];
        temp[1] = asciiStr[i * 2 + 1];
        temp[2] = '\0';
        hexArray[i] = (unsigned char)strtol(temp, NULL, 16);
    }
}
// Function to remove prefix and colons, and remove leading zeros
//void processHexData(const unsigned char* data, int len, unsigned char* hexArray, int* hexLen) 
//{
//    int i, index = 0;
//    char temp[3];
//		unsigned char value;
//    for (i = 0; i < len; i++) {
//        if (data[i] != ':') {
//            temp[0] = data[i];
//            temp[1] = data[i + 1];
//            temp[2] = '\0';
//            value = (unsigned char)strtol(temp, NULL, 16);
//            if (value != 0 || index > 0) {
//                hexArray[index++] = value;
//            }
//            i++;
//        }
//    }

//    *hexLen = index;
//}
// Function to check if a character is a valid hexadecimal digit
int isHexDigit(char c) {
    return (isdigit(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'));
}
// Function to process hex data, starting from the 10th byte
void processHexData(const unsigned char* data, int len, unsigned char* hexArray, int* hexLen) {
    int i, index = 0;
    char temp[3];
    int nonZeroFound = 0;
    unsigned char value;

//    printf("len = %d\n", len);
//    for (i = 0; i < len; i++)
//        printf("%02X ", data[i]);
//    printf("\n");

    // Start from the 10th byte
    for (i = 9; i < len; i++) {
        if (data[i] == ':') {
            continue;
        }

        // Process hex pairs
        if (i + 1 < len) {
            temp[0] = data[i];
            temp[1] = data[i + 1];
            temp[2] = '\0';
            value = (unsigned char)strtol(temp, NULL, 16);

            if (value != 0 || nonZeroFound) {
                hexArray[index++] = value;
                nonZeroFound = 1;
            }
//            printf("Adding value: 0x%02X from %s\n", value, temp);
//            log_info("data[%d] = %02X", i, data[i]);
            i++;
        } else {
            // Handle last single hex digit if the length is odd
            temp[0] = '0'; // Assuming single digit is at the end, prepend '0' to make it a valid hex pair
            temp[1] = data[i];
            temp[2] = '\0';
            value = (unsigned char)strtol(temp, NULL, 16);

            if (value != 0 || nonZeroFound) {
                hexArray[index++] = value;
                nonZeroFound = 1;
            }
//            printf("Adding value: 0x%02X from %s\n", value, temp);
//            log_info("data[%d] = %02X", i, data[i]);
        }
    }

    *hexLen = index;
//    printf("Final Hex Length: %d\n", *hexLen);
}
unsigned long long combineHexValues(unsigned char* hexArray, int hexLen)
{
    unsigned long long result = 0;
    int i;
    for (i = 0; i < hexLen; i++) {
        result = (result << 8) | hexArray[i];
        //printf("Combining value: 0x%02X, Current Result: 0x%llX\n", hexArray[i], result);
    }
    return result;
}

void SourceDestinationCheck(unsigned char *data,uint8_t Source_TYPE) 
{
		unsigned long long combinedHex;
		unsigned long long decimalValue;
		int len = data[0],i;
		unsigned char hexArray[64];
		int hexLen;
		char decimalString[21];
		uint8_t ipv6check = 0;
		log_info("| LM Serial Number     : %s",&Serial_Number[0]);
  // Process the hex data to remove prefix, colons, and leading zeros
    processHexData(data + 1, len, hexArray, &hexLen);

    // Print the processed hex values
//    printf("Processed Hex Array: ");
//    for (i = 0; i < hexLen; i++) {
//        printf("0x%02X ", hexArray[i]);
//    }
//    printf("\n");

    // Combine hex values into a single large hex value
    combinedHex = combineHexValues(hexArray, hexLen);

    // Print the combined hex value
//    printf("Combined Hex Value: 0x%llX\n", combinedHex);
		decimalValue = combinedHex;
		// Print the decimal value with leading zeros to make it 10 digits
    snprintf(decimalString, sizeof(decimalString), "%010llu", decimalValue);
//    for(i = 0; i <= len; i++) 
//		{
//        printf("%02X ", data[i]);
//    }
//    printf("\n");

    
		if(Source_TYPE == Source_HES)
		{	
			for(i = 1; i < 1 + data[0]; i++)
			{
					if(data[i] == ipv6_output[i - 1]) 
					{
							ipv6check++;
					}
			}
			if(ipv6check == ipv6_length) 
			{
				log_info("| Destination Object   : LM Command                    ");	
				
			}
			else
			{
				log_info("| Destination Object   : RM Command                    ");	
			}
			log_info("| Destination Number   : AC%s                  ", decimalString);
		}
		else if(Source_TYPE == Source_RT581)
		{	
			for(i = 1; i < 1 + data[0]; i++)
			{
					if(data[i] == ipv6_output[i - 1]) 
					{
							ipv6check++;
					}
			}
			if(ipv6check == ipv6_length) 
			{
				log_info("| Source Object        : LM Command                    ");	
			}
			else
			{
				log_info("| Source Object        : RM Command                    ");	
			}
			log_info("| Source Number        : AC%s                  ", decimalString);
		}
		
}

void CommandCheck(unsigned char *data, uint8_t Source_TYPE)
{
	if(Source_TYPE == Source_HES)
	{
		switch(data[0])
		{
			case 0xA1:
			{
				 log_info("| Receive HES Command  : Registration Key              ");
			}
			break;
			case 0xAF: case 0xAE:
			{
				 log_info("| Receive HES Command  : Perform Broadcast Meter Reread");
			}
			break;
			case 0x03:
			{
				 log_info("| Receive HES Command  : Perform Broadcast Meter Reread");
			}
			break;
			case 0x17:
			{
				 log_info("| Receive HES Command  : Signal Strength               ");
			}
			break;
			case 0x27:
			{
				 log_info("| Receive HES Command  : Broadcast signal strength     ");
			}
			break;
			case 0xAC:
			{
				 log_info("| Receive HES Command  : Perform a meter reread        ");
			}
			break;
			case 0xA3:
			{
				 log_info("| Receive HES Command  : Real-time meter reading       ");
			}
			break;
			case 0xDD:
			{
				 log_info("| Receive HES Command  : Get Flash Information         ");
			}
			break;
			case 0x09:
			{
				 log_info("| Receive HES Command  : Demand Reset operation        ");
			}
			break;
			case 0x10:
			{
				 log_info("| Receive HES Command  : MAA flag value                ");
			}
			break;
			case 0x22:
			{
				 log_info("| Receive HES Command  : Broadcast MAA flag value      ");
			}
			break;
			case 0xBB:
			{
				 log_info("| Receive HES Command  : Version Number                ");
			}
			break;
			case 0xBC:
			{
				 log_info("| Receive HES Command  : Broadcast Version Number      ");
			}
			break;
			case 0xDF:
			{
				 log_info("| Receive HES Command  : Reset Moudle                  ");
			}
			break;
			case 0x21:
			{
				 log_info("| Receive HES Command  : Broadcast Reset Moudle        ");
			}
			break;
			case 0xC0:
			{
				 log_info("| Receive HES Command  : Time Setting                  ");
			}
			break;
			case 0x20:
			{
				 log_info("| Receive HES Command  : Broadcast Time Setting        ");
			}
			break;
			case 0xC1:
			{
				 log_info("| Receive HES Command  : General Settings              ");
			}
			break;
			case 0xC2:
			{
				 log_info("| Receive HES Command  : Tou Setting                   ");
			}
			break;
			case 0xC3:
			{
				 log_info("| Receive HES Command  : Resume Settings               ");
			}
			break;
			case 0xC4:
			{
				 log_info("| Receive HES Command  : Batch Settings                ");
			}
			break;
			case 0xAA:
			{
				 log_info("| Receive HES Command  : Change Meter Key              ");
			}
			break;
			case 0xDC:
			{
				 log_info("| Receive HES Command  : Flash Information Setting     ");
			}
			break;
			case 0xFF:
			{
				 log_info("| Receive HES Command  : OTA Packet Sending            ");
			}
			break;
			case 0xFE:
			{
				 log_info("| Receive HES Command  : OTA Alone(LM:AR8 RM:RT581)    ");
			}
			break;
			case 0xEF:
			{
				 log_info("| Receive HES Command  : Broadcast OTA RM              ");
			}
			break;
			case 0xFD:
			{
				 log_info("| Receive HES Command  : OTA LM RT581                  ");
			}
			break;
			case 0x30:
			{
				 log_info("| Receive HES Command  : OTA Timeout Settings          ");
			}
			break;
			case 0x31:
			{
				 log_info("| Receive HES Command  : Read OTA Timeout Settings     ");
			}
			break;
			default:
			{
				 log_info("| Receive HES Command  : No Related Command            ");
			}
			break;
			
		}
		
	}
	else if(Source_TYPE == Source_RT581)
	{
		switch(data[0])
		{
			case 0x02: case 0x01:
			{
				 log_info("| Send to HES Command  : Registration Key              ");
			}
			break;
			case 0xBF:
			{
				 log_info("| Send to HES Command  : Child / Router Ping Leader    ");
				 
			}
			break;
			case 0x13:
			{
				 log_info("| Send to HES Command  : Action Command Response       ");
				 
			}
			break;
			case 0x11:
			{
				 log_info("| Send to HES Command  : Registration Status           ");
			}
			break;
			case 0x03:
			{
				 log_info("| Send to HES Command  : Loadprofile Data              ");
			}
			break;
			case 0x04:
			{
				 log_info("| Send to HES Command  : Midnight Data                 ");
			}
			break;
			case 0x05:
			{
				 log_info("| Send to HES Command  : ALT Data                      ");
			}
			break;
			case 0x06:
			{
				 log_info("| Send to HES Command  : Event Data                    ");
			}
			break;
			case 0x07:
			{
				 log_info("| Send to HES Command  : Real-time Reading             ");
			}
			break;
			case 0x08:
			{
				 log_info("| Send to HES Command  : Event Notification            ");
			}
			break;
			case 0x0A:
			{
				 log_info("| Send to HES Command  : Demand Reset Data             ");
			}
			break;
			case 0x0B:
			{
				 log_info("| Send to HES Command  : Special Day Data              ");
			}
			break;
			case 0x0C:
			{
				 log_info("| Send to HES Command  : Activity calendar for you Data");
			}
			break;
			case 0xDD:
			{
				 log_info("| Send to HES Command  : Get Flash                     ");
			}
			break;
			case 0xDC:
			{
				 log_info("| Send to HES Command  : Set Flash                     ");
			}
			break;
			case 0xF2:
			{
				 log_info("| Send to HES Command  : Ack Reset                     ");
			}
			break;
			case 0x10:
			{
				 log_info("| Send to HES Command  : MAA flag Information          ");
			}
			break;
			case 0xBB:
			{
				 log_info("| Send to HES Command  : Response Version              ");
			}
			break;
			case 0xB0:
			{
				 log_info("| Send to HES Command  : Response Time Setting         ");
			}
			break;
			case 0xB1:
			{
				 log_info("| Send to HES Command  : Response General Settings     ");
			}
			break;
			case 0xB2:
			{
				 log_info("| Send to HES Command  : Response Tou Setting          ");
			}
			break;
			case 0xB3:
			{
				 log_info("| Send to HES Command  : Response Resume Settings      ");
			}
			break;
			case 0xB4:
			{
				 log_info("| Send to HES Command  : Response Batch Settings       ");
			}
			break;
			case 0x1A:
			{
				 log_info("| Send to HES Command  : Response Change Key           ");
			}
			break;
			case 0xFC:
			{
				 log_info("| Send to HES Command  : OTA and HES packet request    ");
			}
			break;
			case 0xFB:
			{
				 log_info("| Send to HES Command  : OTA Packet Accuracy           ");
			}
			break;
			case 0xFA:
			{
				 log_info("| Send to HES Command  : OTA Start                     ");
			}
			break;
			case 0xEE:
			{
				 log_info("| Send to HES Command  : OTA Send Fail to RT581        ");
			}
			break;
			case 0x31:
			{
				 log_info("| Send to HES Command  : Response OTA Timeout Settings ");
			}
			break;
			case 0x28:
			{
				log_info("| Send to HES Command  : Periodic Query For Server Command ");
			}
			break;
			case 0x1C:
			{
				 log_info("| Send to HES Command  : Last Gasp                     ");
				 
			}
			break;
			default:
			{
				 log_info("| Send to HES Command  : Error Command                 ");
			}
			break;
			
		}
		
	
	}
}
void udf_Check_UART7_IT(void)
{
	uint16_t chg;

	if (USART_GetFlagStatus(UART7, USART_INT_RDNE) == SET)
	{	
	  chg = USART_ReceiveData(UART7);
	  //USART_ClearFlag(USART1, USART_INT_RDNE);
		
	  uart_read_data7[uart_len7] = (char)chg &0xff;
	  uart_len7++;
	  if (uart_len7 >= 1500)
			uart_wait_cnt7=WAIT_MAX7;
		else
	    uart_wait_cnt7=0;
	}
}


void udf_Check_UART7_MAIN(void)
{
    uart_wait_cnt7++;

    if (uart_wait_cnt7 >= WAIT_MAX7 && state == LEN2)
    {
        uart_wait_cnt7=0;
        state = IDLE;
    }

    if (uart_len7 > 0 && state == IDLE)
    {
        uart_done_flag7 = 1; // send response (main)
    }
}
void OTA_C2_AckCheck(int rebuf)
{
	char erase_rt581[1]={0};
	RT581_UNRESPOND_COUNT = 0;
	if(rebuf == 0x00)
	{
		OTA_C0COMMAND = 1;
		ota_current_packet = 0;
		OTA_ERASE_Count = 0;
		Delay2(100);
		OTASTART = OTA_ERASE;
		OTA_SEND_RT581_Action();						
	}
	else if(rebuf == 0x01)
	{
		log_info("Erase error");	
		OTA_ERASE_Count++;
		if(OTA_ERASE_Count > 3)
		{
			log_info("Erase fails three times, OTA fails and a failure message is sent");
			OTA_ERASE_Count = 0;
			erase_rt581[0] = 0x03; 
			udf_Rafael_data(OTA_TASK_ID,0xFB,erase_rt581,3,1); 
			OTASTART = OTA_NOT_STARTED;
			OTA_Role = OTA_NO_ONE;
			OTAFAIL = 0;
		}	
		else
		{
			OTA_Erase_StartTime = (uint64_t)now_time + RTC_CNT;
			send_Rafael_command(erase_rt581, 0xC2, 0);
		}
						
	}
}
void OTA_C3_AckCheck(int rebuf)
{
	char OTAERROR[1]={0};
	unsigned char ReadOTAflashbuff[1030];
	int i = 0;
	RT581_UNRESPOND_COUNT = 0;
	if(rebuf == 0x00)
	{		
		ota_current_packet++;
		OTACRCERRORCOUNT = 0;
		OTA_SEND_RT581_Action();						
	}
	else if(rebuf == 0x01)
	{
		ReadFlashData_Word(wFlashAddr, ReadOTAflashbuff, 1024);	
		for(i=0; i<1024; i++)
			printf("%02X ",ReadOTAflashbuff[i]);
		printf("\n");		
		OTACRCERRORCOUNT ++;
		if(OTACRCERRORCOUNT > 10)
		{
			ota_current_packet = 0;
			OTACRCERRORCOUNT = 0;
			OTASTART = OTA_ERASE;
			OTAFAIL++;
			if(OTAFAIL >= 3)
			{
				udf_Rafael_data(OTA_TASK_ID,0xEE,(char *)&OTAERROR[0],3,0);
				OTASTART = OTA_NOT_STARTED;
				OTA_Role = OTA_NO_ONE;
				OTAFAIL = 0;
			}
		}
		else
			OTA_SEND_RT581_Action();
	}
	else if(rebuf == 0x03)
	{
		log_info("Check Error");
	}
}
void OTA_C4_AckCheck(int rebuf)
{
	char OTABroadcast[4] = {0x07, 0xD0,0x00, 0xFF};
	char OTAERROR[1]={0};
	if(rebuf == 0x00)
	{
		ota_current_packet = 0;
		OTASTART = OTA_COMPLETE;	
		if(OTA_Role == OTA_Broadcast_RM)
		{
			send_Rafael_command((char *)&OTABroadcast[0], 0xC5, 4);
			OTASTART = OTA_NOT_STARTED;
			OTA_Role = OTA_NO_ONE;
			OTAFAIL = 0;
		}
		else if(OTA_Role == OTA_Alone_RM)
		{
			log_info("OTA LEN = %d",OTA_IPv6_len);
			log_info("ipv6 : %s",OTA_IPv6);
			send_Rafael_command(OTA_IPv6, 0xC6, OTA_IPv6_len);
			OTASTART = OTA_NOT_STARTED;
			OTA_Role = OTA_NO_ONE;
			OTAFAIL = 0;
		}
		else if(OTA_Role == OTA_RT581_LM)
		{
			send_Rafael_command((char *)&OTABroadcast[0], 0xC7, 4);
			OTASTART = OTA_NOT_STARTED;
			OTA_Role = OTA_NO_ONE;
			OTAFAIL = 0;
		}
	}
	else if(rebuf == 0x01)
	{
		OTAFAIL++; 
		OTASTART = OTA_ERASE;
		ota_current_packet = 0;		
		if(OTAFAIL >= 3)
		{
			udf_Rafael_data(OTA_TASK_ID,0xEE,(char *)&OTAERROR[0],3,0);
			OTASTART = OTA_NOT_STARTED;
			OTA_Role = OTA_NO_ONE;
			OTAFAIL = 0;
		}
	}
}

void udf_UART7_Process(void)
{
	int i=0,j=0,virtual_len = 0;
	char recv_c;
	uint8_t evk_br[4]  = {0xff, 0xff, 0xff, 0xff};
	uint8_t close_buffer[4] = {0xfa,0xfb,0xfc,0xfd};
	uint8_t close_bufferack[5] = {0xfa,0xfb,0xfc,0xfd,0x01};
	unsigned char timeobis[9] ={8,0,0,1,0,0,255,2,0};
	uint8_t ipv6_len = 0;
	uint8_t Ackcheck = 1;
	
	//,temp_buf[1500];
	//u8 default_tag[12],default_pt[1500],check_sum=0;	
//	char hex_ipv6[33];
		if(uart_read_data7[0] == 0x93)
		{
			if(uart_read_data7[3]== 0x30)
			{
				Ackcheck = 0;
			}
			else if(uart_read_data7[2]== 0x04 && uart_read_data7[4]== 0x01 && uart_read_data7[6]== 0x98)
			{
				Ackcheck = 2;
			}
			else if(uart_read_data7[2]== 0x02 && uart_read_data7[3]== 0x04 && uart_read_data7[4]== 0x99)//send ok
			{
				Ackcheck = 2;
			}
			else if(uart_read_data7[1]== 0x00 && uart_read_data7[2]== 0x04 && uart_read_data7[6]== 0x9A)//The command is correct.
			{
				Ackcheck = 2;
			}
			else if(uart_read_data7[1]== 0x00 && (uart_read_data7[3]== 0xD2 || uart_read_data7[3]== 0xD3 || uart_read_data7[3]== 0xD0))//Evk addr
			{
				Ackcheck = 3;
			}
		}

		if(printf_off == OPEN)
		{
			if(Ackcheck == 2)
				log_info("==== Send to RM ack check =====");
			else if(Ackcheck == 1)
				log_info("========= Setting ack =========");
			else if(Ackcheck == 3)
				log_info("========= evk command =========");
			else
				log_info("===================================== RM Receive =====================================");
			for (i=0; i<uart_len7; i++)
			{
				recv_c=uart_read_data7[i];
				printf( "%02X ", recv_c);
					
			}
			printf("\n\r");
			if(Ackcheck == 2 || Ackcheck == 1 || Ackcheck == 3)
				log_info("===============================");				
			else
				log_info("======================================================================================");		
		}
		if(Ackcheck == 0 && (target_pos == 0 || target_pos == 1))
		{
			send_Rafael_command(0, 0x51, 0);
		}

		
		if(uart_read_data7[0] == 0x93)
		{
			if(uart_read_data7[uart_read_data7[1]*256 + uart_read_data7[2] + 2] == calculate_checksum((char *)&uart_read_data7[0],(uart_read_data7[1]*256 + uart_read_data7[2] + 2)))//CRC check
			{			
				if(uart_read_data7[3] == 0x40)
				{
					printf("\nboot up\n");
					bootupcount++;
					SETTING_FLAG = 0;
				}
				else if(uart_read_data7[3] == 0xD2)//evk address
				{
					memcpy(evk_addr,&uart_read_data7[4],8);
					udf_Rafael_Evkdata((char *)&evk_addr[0],0xD0,8);
				}
				else if(uart_read_data7[3] == 0xD3)//evk read
				{
					EVKREADSTART = (uint64_t)now_time + RTC_CNT;
					EVK_READ_FLAG = EVK_READ_START;
					if (memcmp(evk_br, &uart_read_data7[4], 4) == 0)// evk broadcast
					{
							log_info("Evk boardcast");
							EVK_Broadcast_delaysend_start  = (uint64_t)now_time + RTC_CNT;
							EVK_BOARDCAST_READ_FLAG = EVK_READ_BOARDCAST_START;
							for (i = 0; i < uart_read_data7[2] - 2 - 4; i++)
							{
								USART_SendData(USART1, uart_read_data7[i+8]);
								while (!(USART1->STS & USART_FLAG_TXE));
							}
					}
					else if(memcmp(close_buffer, &uart_read_data7[4], 4) == 0)//alone evk
					{
						log_info("EVK COMMAND CLOSE");
						EVK_READ_FLAG = EVK_NOT_READ;
						log_info("EVK_READ_FLAG = %d",EVK_READ_FLAG);
						close_bufferack[4] =  EVK_READ_FLAG;
						udf_Rafael_Evkdata((char *)&close_bufferack[0],0xD1,5);
					}
					else
					{
							for (i = 0; i < uart_read_data7[2] - 2; i++)
							{
								USART_SendData(USART1, uart_read_data7[i+4]);
								while (!(USART1->STS & USART_FLAG_TXE));
							}
					}
					
				}
				
				else if(uart_read_data7[1] == 0x00 && uart_read_data7[2] == 0x02 && uart_read_data7[3] == 0x90)//設定流水號
				{		
					send_Rafael_command((char *)&Configuration_Page[2], 0x91, 10);
				}
				else if(uart_read_data7[1] == 0x00 && uart_read_data7[2] == 0x04 && uart_read_data7[4] == 0x91)//設定流水號是否正確
				{		
					if(uart_read_data7[5] == 0x00)
					{
						Basic_setting_ok = 0;
						step_count = 0;
						SETTING_FLAG = 1;
					}
					else
					{
						send_Rafael_command((char *)&Configuration_Page[2], 0x91, 10);
					}
				}
				else if(uart_read_data7[1] == 0x00 && uart_read_data7[2] == 0x03 && (uart_read_data7[3] == 0x50 || uart_read_data7[3] == 0x52))
				{
					change_state(&uart_read_data7[4]);						
				}
				else if(uart_read_data7[1] == 0x00 && uart_read_data7[2] == 0x03 && uart_read_data7[3] == 0xC1)//check ota state
				{
					Check_OTA_state(uart_read_data7[4]);
					
				}
				else if(uart_read_data7[1] == 0x00 && uart_read_data7[2] == 0x04 && uart_read_data7[4] == 0xC2)//erase rt581 check
				{
					OTA_C2_AckCheck((int)uart_read_data7[5]);
				}
				else if(uart_read_data7[1]== 0x00 && uart_read_data7[2]== 0x04 && uart_read_data7[4]== 0xC3 )//OTA Check crc.
				{
					OTA_C3_AckCheck((int)uart_read_data7[5]);
				}
				else if(uart_read_data7[4]== 0xC4)
				{
					OTA_C4_AckCheck((int)uart_read_data7[5]);
				}
#if NETWORKKEY_USE == 1				
				else if(uart_read_data7[1] == 0x00 && uart_read_data7[2] == 0x04 && uart_read_data7[3] == 0x00)//ack
				{
					if(uart_read_data7[4] == 0xF1)
					{
						if(uart_read_data7[5] == 0x00)
						{
							if(SETTING_FLAG < 12)
							{							
								SETTING_FLAG++;								
							}
							else if(SETTING_FLAG == 12)
							{
								send_Rafael_command(0, 0x70, 0);
							}
							
						}
						else if(uart_read_data7[5] == 0x01)
						{
							RFSTART();
						}
					}
				}
#elif NETWORKKEY_USE == 0
				else if(uart_read_data7[1] == 0x00 && uart_read_data7[2] == 0x04 && uart_read_data7[3] == 0x00)//ack
				{
					if(uart_read_data7[4] == 0xF1)
					{
						if(uart_read_data7[5] == 0x00)
						{
							if(SETTING_FLAG < 11)
							{						
								SETTING_FLAG++;							
							}
							else if(SETTING_FLAG == 11)
							{
								send_Rafael_command(0, 0x70, 0);
							}
							
						}
						else if(uart_read_data7[5] == 0x01)
						{
							RFSTART();
							SETTING_FLAG = 0;
						}
					}
				}
#endif
				else if(uart_read_data7[3] == 0x71)// real ipv6
				{
					
					printf("real ipv6\n");
					ipv6_length = uart_read_data7[2] - 2;
					if (memcmp(ipv6_output, &uart_read_data7[4],ipv6_length) == 0) // IPv6 addresses are the same
					{
						printf("ipv6 address same\n");
						IPv6Flag = 0;
#if NETWORKKEY_USE == 1	
					if(SETTING_FLAG == 12)
#elif NETWORKKEY_USE == 0
					if(SETTING_FLAG == 11)
#endif
						SETTING_FLAG ++;
					}
					else
					{
						printf("ipv6 address not same\n");
						memcpy(ipv6_output,&uart_read_data7[4] , ipv6_length);
						if(target_pos == 4)//ipv6不同 又為leader 故為已經變Leader
						{
							IPv6Flag = 2;
					
							//若狀態改變queue清除
							memset(ELS61_Block_Queue, 0, sizeof(ELS61_Block_Queue));
							memset(RF_Block_Queue, 0, sizeof(RF_Block_Queue));
							receiveIndex = 0;
							sendIndex = 0;
						}
						else if(Last_target_pos == 4 && (target_pos == 2 || target_pos == 3))
						{
							IPv6Flag = 2;
							Last_target_pos = target_pos;
							Rafael_time = 0;
						

							//若狀態改變queue清除
							memset(ELS61_Block_Queue, 0, sizeof(ELS61_Block_Queue));
							memset(RF_Block_Queue, 0, sizeof(RF_Block_Queue));
							receiveIndex = 0;
							sendIndex = 0;
						}
						
				
						send_Rafael_command(0, 0x80, 0);
					}
				
				}
				else if(uart_read_data7[3] == 0x81)// Virtual_IPv6
				{
					virtual_len = uart_read_data7[2] - 2;
					memcpy(Virtual_IPv6,&uart_read_data7[4] , virtual_len);		
					IPv6Flag = 0; 
#if NETWORKKEY_USE == 1	
					if(SETTING_FLAG == 12)
#elif NETWORKKEY_USE == 0
					if(SETTING_FLAG == 11)
#endif
						SETTING_FLAG++;
				}
				else if(uart_read_data7[2]== 0x04 && uart_read_data7[4]== 0x01 && uart_read_data7[6]== 0x98)
				{
					if (printf_off == CLOSE)
					{
						printf("ip set ok!\n\r");
					}
//					if(target_pos == 4 && uart_read_data7[7]== 0x93 && uart_read_data7[8]== 0x00 && uart_read_data7[9]== 0x04 && uart_read_data7[13]== 0x9A)
//					{
//						sendrfbusyflag = 0;
//						sendrfbusyflagstart = 0;
//					}
				}
				/////////////////////////////////////////////////////////////////////////////////////////////
				else if(uart_read_data7[3]== 0xA1)//version
				{
					
					memset(RT581version,0,sizeof(RT581version));
					RT581version_length = uart_read_data7[2]-2;
					memcpy(RT581version,&uart_read_data7[4],uart_read_data7[2]-2);
					log_info("VERSION: %s",RT581version);
					
					if(target_pos == 2 || target_pos == 3 || target_pos == 4)
						SuccessRole = 1;
#if NETWORKKEY_USE == 1	
					if(SETTING_FLAG == 13)
						Basic_setting_ok = 1;
					if(MAA_flag == STATUS_NOT_OBTAINED_KEY && SETTING_FLAG == 13)
#elif NETWORKKEY_USE == 0
					if(SETTING_FLAG == 12)
						Basic_setting_ok = 1;
					if(MAA_flag == STATUS_NOT_OBTAINED_KEY && SETTING_FLAG == 12)
#endif
					{
						register_steps = 1;
					}
				}
				else if(uart_read_data7[2]== 0x02 && uart_read_data7[3]== 0x04 && uart_read_data7[4]== 0x99)//send ok
				{
	//					printf("\n=====================9a\n");
	//			////		RF_command_current_flag = 0;
	//			//	//	RF_command_retry_count = 0;
	//			//		sendrfbusyflag = 0;
	//			//		sendrfbusyflagstart = 0;
	//					printf("sendrfbusyflag = %d",sendrfbusyflag);
	//					
	//					memset(Send_RF_lastcommand, 0, sizeof(Send_RF_lastcommand));
	//					if (printf_off == CLOSE)
	//					{
	//						printf("send udp hex data ok!\n\r");
	//					}
				}
				else if(uart_read_data7[1]== 0x00 && uart_read_data7[2]== 0x04 && uart_read_data7[6]== 0x9A)//The command is correct.
				{
			//		RF_command_current_flag = 1;
					sendrfbusyflag = 0;
					sendrfbusyflagstart = 0;
					if (printf_off == CLOSE)
					{
						printf("command ok \n\r");
					}
//					if(uart_read_data7[7]== 0x93 && uart_read_data7[9]== 0x02 && uart_read_data7[10]== 0x04 && uart_read_data7[11]== 0x99)//send ok 
//					{
//						printf("\n=====================9a\n");
//						RF_command_retry_count = 0;
//						RF_command_current_flag = 0;
//						sendrfbusyflag = 0;
//						sendrfbusyflagstart = 0;
//						memset(Send_RF_lastcommand, 0, sizeof(Send_RF_lastcommand));
//					}
				}
			
		
			
				
				else if(CONTINUE_BUSY == 0)
				{
					if(target_pos == 4)//leader
					{
						if(uart_read_data7[3]== 0x30)
						{
							if((uart_read_data7[1]*256 + uart_read_data7[2]) <= (1420 - 14/*Header*/))//檢查長度是否有誤 nbiot long length 1420
							{
								log_info("|-------------------------------------------------------------------|");     
								if(SrtDst_flag == OPEN && printf_off == OPEN)
								{
									SourceDestinationCheck((unsigned char *)&uart_read_data7[4],Source_RT581);									
								}
								CommandCheck((unsigned char *)&uart_read_data7[uart_read_data7[4] + 5] ,Source_RT581);
								log_info("|-------------------------------------------------------------------|");     
								if(uart_read_data7[uart_read_data7[4] + 5] != 0x1C && uart_read_data7[uart_read_data7[4] + 5] != 0xBF)
								{
									//printf("========= 93 00 04 03 ==========\n\r");
									if (sendIndex >= QUEUE_SIZE) 
									{
											// 隊列已滿，進行錯誤處理
										log_info("Send Command buffer full , %d / %d",sendIndex,QUEUE_SIZE);
										
										return;
									}
									
									memcpy(RF_Block_Queue[sendIndex], uart_read_data7, (uart_read_data7[1]*256+uart_read_data7[2]+3));
									//memcpy(RF_Block_Queue[sendIndex], uart_read_data7, uart_len7);
									sendIndex++;
								}
								else if(uart_read_data7[uart_read_data7[4] + 5] == 0x1C)
								{
									printf("last gasp\n");
									if(flag_now_time == 1 || flag_Power_Off_fifteen == 1)
									{
										if((Power_Off_length + uart_len7) <= (1420 - 14/*Header*/))
										{
											for(i = Power_Off_length,j = 0; i <= Power_Off_length + uart_len7; i++,j++)
												Power_Off_buff[i] = uart_read_data7[j];
											Power_Off_length += uart_len7;
										}
									}
									else if(flag_now_time == 0)
									{
										if (sendIndex >= QUEUE_SIZE) 
										{
												// 隊列已滿，進行錯誤處理
											log_info("Send Command buffer full , %d / %d",sendIndex,QUEUE_SIZE);
											
											return;
										}
									
										memcpy(RF_Block_Queue[sendIndex], uart_read_data7, uart_len7);
										//memcpy(RF_Block_Queue[sendIndex], uart_read_data7, (uart_read_data7[1]*256+uart_read_data7[2]+3));
										sendIndex++;
									}
								}
								else if(uart_read_data7[uart_read_data7[4] + 5] == 0xBF)
								{
									Set_IP((char *)&uart_read_data7[5],uart_read_data7[4]);
									uart_read_data7[3] =0x03;
									uart_read_data7[uart_len7-1] = calculate_checksum((char *)&uart_read_data7[0],(uart_len7-1));
									printf("=========== Send Am1 Buff ============\n\r");
									for(i = 0;i< (uart_read_data7[1]*256 + uart_read_data7[2] + 3);i++)
									{
										printf("%02X ",uart_read_data7[i]);
																				
									}
									printf("\n\r=========================================\n\r");
									for(i = 0;i< (uart_read_data7[1]*256 + uart_read_data7[2] + 3);i++)
									{			
										recv_c = uart_read_data7[i];										
										USART_SendData(UART7, recv_c);
										while(!(UART7->STS & USART_FLAG_TXE));
									}
								}
							}
						}
					}
					else if(target_pos == 2 || target_pos == 3)//Router & child
					{
						ipv6_len = uart_read_data7[4];
						if(uart_read_data7[ipv6_len + 5] == 0xC0 && uart_read_data7[ipv6_len + 8] == 0x19)//set time without encrypt
						{
							if(uart_read_data7[ipv6_len + 6]*256 + uart_read_data7[ipv6_len + 7] < 65535)
								TASK_ID = uart_read_data7[ipv6_len + 6]*256 + uart_read_data7[ipv6_len + 7];
							printf("TASK_ID = %d ",TASK_ID);
							
							begin.tm_year  = uart_read_data7[ipv6_len + 9] * 256 + uart_read_data7[ipv6_len + 10] - 1900;
							begin.tm_mon   = uart_read_data7[ipv6_len + 11] - 1;
							begin.tm_mday  = uart_read_data7[ipv6_len + 12];
							begin.tm_hour  = uart_read_data7[ipv6_len + 14];
							begin.tm_min   = uart_read_data7[ipv6_len + 15];
							begin.tm_sec   = uart_read_data7[ipv6_len + 16];

							RTC_CNT =0;
							now_time = mktime64(&begin);//19 
							printf("\n\rSet Time_C0\n");
							//修改時間 + 時間差  = 現在時間
							SET_TIME_C0_INDEX = 1;//0714
							udf_Set_Transmit(timeobis,&uart_read_data7[ipv6_len + 8],13,0,0);		//0714			
						}
						
						if(uart_read_data7[3]== 0x30)//get ip
						{
							printf("command !\n");
							evaluate_commandAM1((char *)&uart_read_data7[0]);		
						}
						else if(uart_read_data7[2]== 0x04 && uart_read_data7[4]== 0x01 && uart_read_data7[6]== 0x98)
						{
							if (printf_off == CLOSE)
							{
								printf("ip set ok!\n\r");
							}
							if(target_pos == 4 && uart_read_data7[7]== 0x93 && uart_read_data7[8]== 0x00 && uart_read_data7[9]== 0x04 && uart_read_data7[13]== 0x9A)
							{
								//RF_command_current_flag = 1;
								sendrfbusyflag = 0;
								sendrfbusyflagstart = 0;
							}
						}
						/////////////////////////////////////////////////////////////////////////////////////////////
						else if(uart_read_data7[2]== 0x02 && uart_read_data7[3]== 0x04 && uart_read_data7[4]== 0x99)//send ok
						{
							printf("\n=====================9a\n");
					////		RF_command_current_flag = 0;
					//	//	RF_command_retry_count = 0;
					//		sendrfbusyflag = 0;
					//		sendrfbusyflagstart = 0;
							printf("sendrfbusyflag = %d",sendrfbusyflag);
							
							memset(Send_RF_lastcommand, 0, sizeof(Send_RF_lastcommand));
							if (printf_off == CLOSE)
							{
								printf("send udp hex data ok!\n\r");
							}
						}
						else if(uart_read_data7[1]== 0x00 && uart_read_data7[2]== 0x04 && uart_read_data7[6]== 0x9A)//command current 
						{
					//		RF_command_current_flag = 1;
							sendrfbusyflag = 0;
							sendrfbusyflagstart = 0;
							if (printf_off == CLOSE)
							{
								printf("command ok \n\r");
							}
							if(uart_read_data7[7]== 0x93 && uart_read_data7[9]== 0x02 && uart_read_data7[10]== 0x04 && uart_read_data7[11]== 0x99)//send ok 
							{
								printf("\n=====================9a\n");
								RF_command_retry_count = 0;
								RF_command_current_flag = 0;
								sendrfbusyflag = 0;
								sendrfbusyflagstart = 0;
								memset(Send_RF_lastcommand, 0, sizeof(Send_RF_lastcommand));
							}
						}
					
					}
					
				
					
					
				}
			}

		
		
	}
		uart_len7=0;
		uart_wait_cnt7=0;
		memset(uart_read_data7,0x00,1500);
		uart_done_flag7=0; // continue other action
	
}
void udf_Check_USART2_MAIN(void)
{
  uart_wait_cnt2++;

  if (uart_wait_cnt2 >= WAIT_MAX2)
  {
    uart_wait_cnt2=0;

    if (uart_len2 >0)
    {
			uart_done_flag2=1; // send response (main)
			//printf("get uart2 ");
	  }
  }
}

void udf_USART2_Process(void)
{
	uint16_t i =245,write_len;
	char recv_c;
	CustomTm p = {0};
	const char *keyword = "OTARMSTART ";
	char *start_ptr;
	char output[50];
	int str_length,num=0;
	unsigned char write_buf[82]={0};
	char csq_command[1]={0};
	char obis_data[20]={ 0x07, 0x01, 0x00, 0x63, 0x01, 0x00, 0xFF, 0x02,
											 0x02, 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x04
										 };
	uint8_t register_buffer[]={0x93, 0x00, 0x96, 0x30, 0x15, 0x66, 0x64, 0x30, 0x30, 0x3A, 0x64, 0x62, 0x38, 0x3A, 0x30, 0x3A, 0x30, 0x3A, 0x30, 0x3A, 0x30, 0x3A, 0x30, 0x3A, 0x36, 0x34, 0x02, 0x00, 0x01, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x37, 0x30, 0x30, 0x30, 0x30, 0x39, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x39, 0x30, 0x30, 0x30, 0x44, 0x31, 0x41, 0x43, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x31, 0x30, 0x30, 0x38, 0x54, 0x68, 0x72, 0x65, 0x61, 0x64, 0x5F, 0x53, 0x75, 0x62, 0x47, 0x5F, 0x44, 0x41, 0x53, 0x2F, 0x32, 0x30, 0x32, 0x34, 0x30, 0x36, 0x32, 0x35, 0x5F, 0x76, 0x31, 0x3B, 0x20, 0x52, 0x54, 0x35, 0x38, 0x31, 0x3B, 0x20, 0x4A, 0x75, 0x6E, 0x20, 0x32, 0x35, 0x20, 0x32, 0x30, 0x32, 0x34, 0x20, 0x31, 0x36, 0x3A, 0x30, 0x33, 0x3A, 0x34, 0x32, 0x1B, 0x4C, 0x4D, 0x20, 0x32, 0x30, 0x32, 0x34, 0x2F, 0x38, 0x2F, 0x31, 0x33, 0x20, 0x31, 0x34, 0x3A, 0x31, 0x34, 0x3A, 0x30, 0x35, 0x20, 0x4E, 0x42, 0x49, 0x4F, 0x54, 0xAC};

	char flash_YOKE[4]={0x59,0x4f,0x4b,0x45};
	char responeflashset[150];
//	char ota_test[4] = {0x07, 0xD0, 0x00, 0xff};
	unsigned char ota_test1[1024];
	char check_ota[1]={0};
  char tes[38]={0xAA, 0xAB, 0xD1, 0x03, 0x14, 0x00, 0xAC, 0x0F, 0x6A, 0x49, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46, 0xAB, 0xAA, 0xAA, 0xAB, 0xE1, 0x83, 0x00, 0x00, 0x62, 0xAB, 0xAA};
	int j;
	if(GPIO_30 == 1)
	{
		for (i = 0; i < uart_len2; i++) 
		{
			USART_SendData(UART7, uart_read_data2[i]);
			while(!(UART7->STS & USART_FLAG_TXE));
		}
	}
	if (strstr((const char *)uart_read_data2, "testNB") != NULL)
	{
		udf_Rafael_data(OTA_TASK_ID,0xFC,OTAPackets,3,2);
//		if(sendels61busyflag)
//			sendels61busyflag = 0;
//		else
//			sendels61busyflag = 1;
	}
	if (strstr((const char *)uart_read_data2, "QueueBuffer") != NULL)
	{
			for(i=0; i< sendIndex; i++)
			{
				IWDG_ReloadCounter();
				printf("%d.RF_Block_Queue[ %d ]: ",i,i);
				for(j=0; j< (RF_Block_Queue[i][2]+2);j++)
					printf("%02X " ,RF_Block_Queue[i][j]);
				printf("\n");
			}
	}
	
	if (strstr((const char *)uart_read_data2, "NBCommand --help") != NULL)
  {
		printAllCommands();
  }
	else if(strstr((const char *)uart_read_data2, "help") != NULL)
	{
		log_info("\nCommon commands :");
		log_info("====================================================================================");
		log_info("debug 1 / 0           --> debug open  / debug close");		
		log_info("flagstatus            --> flagstatus represents the status of all flags");
		log_info("FAN_SYS_RESTART       --> Restart module");
		log_info("flash_get             --> Flash configuration status");
		log_info("version               --> RT581 version");
		log_info("state                 --> RT581 Role");
		log_info("SrtDst 1 / 0          --> Enable / Disable source purpose debug information.");
		log_info("NBCommand             --> NBIOT Command Sending");
		log_info("NBCommand --help      --> NBIOT Command Help");
		log_info("otastatus             --> Check OTA status");
		log_info("OTARMSTART            --> Local OTA RM Start");	
		log_info("====================================================================================");
		log_info("\nUncommon commands:");
		log_info("====================================================================================");
		log_info("test1                 --> Broadcast loadprofile Command to RM");		
		log_info("NBIOT pin reset       --> NBIOT pin reset");
		log_info("RT581 pin reset       --> RT581 pin reset");
		log_info("ResetRF               --> RT581 command reset");
		log_info("Register test         --> Send register to HES");	
		log_info("log_level_1           --> disable encryption and decryption, leaving only plaintext");
		log_info("log_level_2           --> display all encrypted and decrypted content");
		log_info("loglevel?             --> Check the current log level");
		log_info("MAA_flag?             --> Definitions related to MAA_flag ");
		log_info("Uart7DEBUG 1 / 0      --> Enable / Disable debug during UART7 reception.");
		log_info("OTADEBUG 1 / 0        --> Turn on / Turn off on debugging for OTA transmission to RT581.");
		log_info("ReadFlash 1 / 0       --> Enable / Disable debug output for flash read operations.");
		log_info("CRCCHECK 1 / 0        --> Enable / Disable verification CRC debug");
		log_info("NBDEBUG 1 / 0         --> Enable / Disable  debug during NBIOT reception");
		log_info("NBDEBUG 2             --> Enable more detailed debugging during the NBIOT reception process.");
		log_info("QueueBuffer           --> Check what commands are in the queue.");
		log_info("====================================================================================");
	}


	else if (strstr((const char *)uart_read_data2, "NBCommand") != NULL)
  {
		NBIOT_Manual_Command((char *)uart_read_data2);
  }
	else if(strstr((const char *)uart_read_data2, "NBIOT pin reset") != NULL)
	{
		udf_NBIOT_Bootup();
	}
	
	else if(strstr((const char *)uart_read_data2, "testsent") != NULL)
	{
		NBIOTBootSteps = NBIOT_Preliminary_Work_Completed;
		NBIOTReady = STATUS_4G_Ready;
		flag_loadprofile_it =1;
//		memcpy(NBIOT_Queue[0],payload_data,121);
//		for(i = 0; i < uart_len3; i++)
//			printf("%02X ",payload_data[i]);
//		printf("\n");
//		uart_len3 = 121;
//		for(i = 0; i < uart_len3; i++)
//			printf("%02X ",NBIOT_Queue[0][i]);
//		NBIOT_Queue[0][118] = calculate_checksum(&NBIOT_Queue[0][2],116);
//		printf("\n");
//		NBINDEX = 1;
	}
	else if(strstr((const char *)uart_read_data2, "testuart") != NULL)
	{
		log_info("testuart");
		for (i = 0; i < 38; i++) 
		{
        buffer_write(&uart3_buffer, tes[i]);
    }
//		while (buffer_read(&uart3_buffer, &data) == 0) 
//		{
//        printf("%02X ", data);
//    }
		process_uart3_data();
	}
	if(strstr((const char *)uart_read_data2, "loglevel?") != NULL)
	{
		if(LOGLEVEL2 == LOGLEVEL2CLOSE)
			log_info("log level 1");
		else 
			log_info("log level 2");
	}	
	if(strstr((const char *)uart_read_data2, "version") != NULL)
	{
		log_info("version");
		send_Rafael_command(0, 0xA0, 0);
	}
	
	else if(strstr((const char *)uart_read_data2, "state") != NULL)
	{
		send_Rafael_command(0, 0x51, 0);
	}
	else if(strstr((const char *)uart_read_data2, "ResetRF") != NULL)
	{
		sendAscii("reset",0xF1);
	}
	else if(strstr((const char *)uart_read_data2, "MAA_flag?") != NULL)
	{
		log_info("MAA_flag 0  --->  STATUS_NOT_OBTAINED_KEY");
		log_info("Key not yet obtained\n");
		log_info("MAA_flag 1  --->  STATUS_OBTAINED_KEY");
		log_info("Key obtained but ACK not yet sent to the system\n");
		log_info("MAA_flag 2  --->  STATUS_SENT_ACK");
		log_info("ACK for key receipt sent to the system, retrieving power-on data status\n");
		log_info("MAA_flag 3  --->  STATUS_REGISTRATION_COMPLETE");
		log_info("Registration Complete\n");
		
	}
	else if(strstr((const char *)uart_read_data2, "log_level_1") != NULL)
	{
		LOGLEVEL2 = LOGLEVEL2CLOSE; 
		log_info("disable encryption and decryption, leaving only plaintext");
	}
	else if(strstr((const char *)uart_read_data2, "log_level_2") != NULL)
	{
		LOGLEVEL2 = LOGLEVEL2OPEN; 
		log_info("display all encrypted and decrypted content");
	
	}
	else if(strstr((const char *)uart_read_data2, "Uart7DEBUG 1") != NULL)
	{
		UART7Errordebug = OPEN;
		log_info("Enable debug during UART7 reception.");
	
	}
	else if(strstr((const char *)uart_read_data2, "Uart7DEBUG 0") != NULL)
	{
		UART7Errordebug = CLOSE;
		log_info("Disable debug during UART7 reception.");
	
	}
	else if(strstr((const char *)uart_read_data2, "NBDEBUG 2") != NULL)
	{
		NBdebug = 2;
		log_info("Enable more detailed debugging during the NBIOT reception process.");
	
	}
	else if(strstr((const char *)uart_read_data2, "NBDEBUG 1") != NULL)
	{
		NBdebug = OPEN;
		log_info("Enable debug during NBIOT reception.");
	
	}
	else if(strstr((const char *)uart_read_data2, "NBDEBUG 0") != NULL)
	{
		NBdebug = CLOSE;
		log_info("Disable debug during NBIOT reception.");
	
	}
	else if(strstr((const char *)uart_read_data2, "OTADEBUG 1") != NULL)
	{
		OTADEBUG = OPEN;
		log_info("Turn on debugging for OTA transmission to RT581.");
	
	}
	else if(strstr((const char *)uart_read_data2, "OTADEBUG 0") != NULL)
	{
		OTADEBUG = CLOSE;
		log_info("Turn off debugging for OTA transmission to RT581.");
	
	}
	else if(strstr((const char *)uart_read_data2, "ReadFlash 1") != NULL)
	{
		ReadFlash_DEBUG = OPEN;
		log_info("Enable debug output for flash read operations.");
	
	}
	else if(strstr((const char *)uart_read_data2, "ReadFlash 0") != NULL)
	{
		ReadFlash_DEBUG = CLOSE;
		log_info("Disable debug output for flash read operations.");
	
	}
	else if(strstr((const char *)uart_read_data2, "CRCCHECK 1") != NULL)
	{
		CRCCHECK = OPEN;
		log_info("Enable RT581 verification CRC debug");
		
	}
	else if(strstr((const char *)uart_read_data2, "CRCCHECK 0") != NULL)
	{
		CRCCHECK = CLOSE;
		log_info("Disable RT581 verification CRC debug");
	}
	else if (strstr((const char *)uart_read_data2, "SrtDst 1") != NULL)
	{
		SrtDst_flag = OPEN;
		printf("Enable source purpose debug information.\n");
	}
	else if (strstr((const char *)uart_read_data2, "SrtDst 0") != NULL)
	{
		if (printf_off == OPEN)
		{
			printf("Disable source purpose debug information.\n");
			SrtDst_flag = CLOSE;
		}
	}
	else if(strstr((const char *)uart_read_data2, "otastatus") != NULL)
	{	
		send_Rafael_command(check_ota, 0xC0, 0);
	}
	else if(strstr((const char *)uart_read_data2, "csqcommand") != NULL)
	{
		udf_Broadcast_Rafael_data(TASK_ID, 0x17,&csq_command[0],3,0);
	}
	else if(strstr((const char *)uart_read_data2, "OTARMSTART") != NULL)
	{
		start_ptr = strstr((const char *)uart_read_data2, keyword);
		if (start_ptr != NULL) 
		{

        start_ptr += strlen(keyword);
        
       
        OTA_totalPackets = atoi(start_ptr);

        while (*start_ptr != ' ' && *start_ptr != '\0') {
            start_ptr++;
        }

        while (*start_ptr == ' ') {
            start_ptr++;
        }

        finalOtaPacketLength = atoi(start_ptr);

        log_info("OTA_totalPackets: %d", OTA_totalPackets);
        log_info("finalOtaPacketLength: %d", finalOtaPacketLength);
				OTA_STARTTIME = (uint64_t)now_time + RTC_CNT;
				OTASTART = OTA_CHECK_RT581_IDLE;
				OTA_Role = OTA_Broadcast_RM;
    } 
		else 
		{
        log_info("OTARMSTART  <total packets>  <final packet length>");
    }
		
		
		
		
	
	}
	
	else if(strstr((const char *)uart_read_data2, "OTAAM2") != NULL)
	{
		OTA_STARTTIME = (uint32_t)now_time + RTC_CNT;
		OTASTART = OTA_DOWNLOAD;
		OTA_totalPackets = 256;
		OTA_Role = OTA_LM;
		printf("OTASTART");
		
	
	}
	if(strstr((const char *)uart_read_data2, "flagtest") != NULL)
	{
			receivebusyflag = 1;
			receivebusyflagstart = (u32)now_time + RTC_CNT;
			sendrfbusyflag = 1;
			sendrfbusyflagstart = (u32)now_time + RTC_CNT;
			sendels61busyflag = 1;
			sendels61busyflagstart = (u32)now_time + RTC_CNT;
			On_Demand_Reading_Type = 1;
			ondemandreadingstart = (u32)now_time + RTC_CNT;
			CONTINUE_BUSY = 1;
			continuebusyflagstart = (u32)now_time + RTC_CNT;
			Socket_CONNECT = 1;
			Socket_CONNECT_StartTime = (u32)now_time + RTC_CNT;
	}
	else if(strstr((const char *)uart_read_data2, "OTA_flash_1") != NULL)
	{
		wFlashAddr = FLASH_BKP_ADDR + 1024 * i;
			log_info("flash save to: %d",wFlashAddr);
			ReadFlashData_Word(wFlashAddr, ota_test1, 305);
			printf("\n");

	}
	
	
	if(strstr((const char *)uart_read_data2, "Register test") != NULL)
	{
		printf("Register !\n");
		register_command();

	}

	
	if(uart_read_data2[0] == 0x59 && uart_read_data2[1] == 0x4f && uart_read_data2[2] ==0x4b && uart_read_data2[3] == 0x45)//YOKE FLASH設定
	{
		for(i = 0; i < 143; i++)
			Configuration_Page[i] = uart_read_data2[4+i];
		WriteFlashData(ConfigurationPage, Configuration_Page ,180);
		ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 180);//0615
		for(i = 0; i < 4; i++)
		{
			responeflashset[i] = flash_YOKE[i];
		}
		for(i = 4; i < 143+4; i++)
		{
			responeflashset[i] = Configuration_Page[i-4];			
		}
		for(i = 0; i<147;i++)
		{
			USART_SendData(USART2, responeflashset[i]);
			while(!(USART2->STS & USART_FLAG_TXE));
		}
		log_info("flash set Reset");
		NVIC_SystemReset();
		
	}
	if(strstr((const char *)uart_read_data2, "get_real_ipv6") != NULL)
	{
		send_Rafael_command(0, 0x70, 0);
	}
	else if(strstr((const char *)uart_read_data2, "get_routing_ipv6") != NULL)
	{
		send_Rafael_command(0, 0x70, 0);
	}


	else if(strstr((const char *)uart_read_data2, "test1") != NULL)//0615
	{
		Set_IP(&Broadcast_ip[0],7);
		printf("broadcast\n\r");
		udf_Broadcast_Rafael_data(TASK_ID, 0x03,&obis_data[0],3,19);
		


		
		
	}
	

	//get flash setting
	else if(strstr((const char *)uart_read_data2, "flash_get") != NULL)//0615
	{
		flash_Information();
	}
	//測試設定
	else if(strstr((const char *)uart_read_data2, "flash_set_test") != NULL)//0615
	{
		printf("\n\rflash_set_test\n\r");
		WriteFlashData(ConfigurationPage, flash_test ,180);
		Delay2(200);
		NVIC_SystemReset();
	}
	else if(strstr((const char *)uart_read_data2, "Flash_group_initialization") != NULL)//0615
	{
		printf("Flash_group_initialization");
		Set_IP(&Broadcast_ip[0],7);
		Delay2(200);
		udf_Broadcast_Rafael_data(TASK_ID, 0x45,&obis_data[0],3,19);
		Delay2(200);
	}
	else if(strstr((const char *)uart_read_data2, "**flash_set*") != NULL)//0615
	{
		printf("\n\r**flash_set*\n\r");
		if(uart_read_data2[12]==0xff)
		{
			write_len = uart_read_data2[13];
			
			memcpy(write_buf,&uart_read_data2[14],write_len);
			
			WriteFlashData(ConfigurationPage, write_buf ,write_len);
			for (i=0; i<uart_len2; i++)
			{	
				recv_c=uart_read_data2[i];
				USART_SendData(USART2, recv_c);
				while(!(USART2->STS & USART_FLAG_TXE));
			}
			Delay2(100);
			log_info("flash set Reset");
			printf("NVIC_SystemReset:7\n\r");
			NVIC_SystemReset();
		}
	}
	else if(uart_read_data2[0] ==0x2a && uart_read_data2[1] == 0x2a && uart_read_data2[2] == 0x66 && 
					uart_read_data2[3] == 0x6C && uart_read_data2[4] == 0x61 && uart_read_data2[5] == 0x73 && 
					uart_read_data2[6] == 0x68 && uart_read_data2[7] == 0x5F && uart_read_data2[8] == 0x73 && 
					uart_read_data2[9] == 0x65 && uart_read_data2[10] == 0x74&& uart_read_data2[11] ==0x2A) //0615**flash_set* 
	{//2A 2A 0x66 0x6C 0x61 0x73 0x68 0x5F 0x73 0x65 0x74 0x2A 
		printf("\n\r**flash_set*\n\r");
		if(uart_read_data2[12]==0xff)
		{
			write_len = uart_read_data2[13];
			
			memcpy(write_buf,&uart_read_data2[14],write_len);
			
			WriteFlashData(ConfigurationPage, write_buf ,write_len);
			for (i=0; i<uart_len2; i++)
			{	
				recv_c=uart_read_data2[i];
				USART_SendData(USART2, recv_c);
				while(!(USART2->STS & USART_FLAG_TXE));
			}
			Delay2(100);
			printf("NVIC_SystemReset:7\n\r");
			NVIC_SystemReset();
		}
	}
	else if(strstr((const char *)uart_read_data2, "loadprofile") != NULL)
	{
		unsigned char obis_data[10]={	0x00, 0x07, 0x01, 0x00,  0x63, 0x01, 0x00, 0xFF, 0x02, 0x00};
		printf("\n\rGET: loadprofile\n\r");
		udf_GetData_Request(obis_data, ic_count,1);
	}
	else if(strstr((const char *)uart_read_data2, "AASTART") != NULL)
	{
		udf_Send_DISC(2);
	}

	
	else if(strstr((const char *)uart_read_data2, "key flag!") != NULL)
	{
		Key_Information();
	}

//	else if(strstr((const char *)uart_read_data2, "test") != NULL)
//	{
//		sendels61busyflag = 1;
//	}
	else if (strstr((const char *)uart_read_data2, "get") != NULL)
	{
		
		str_length = strlen((char *)uart_read_data2);

    for (i = 0; i < str_length; i++) 
		{
			if (isdigit(uart_read_data2[i]))
				num = num * 10 + (uart_read_data2[i] - '0');
		}
		sendbusytime = num;
		printf(output,"sendels61busytime =  %d\n\r",sendbusytime);
		printf(output);
	}
	
	else if(strstr((const char *)uart_read_data2, "flagstatus") != NULL)
	{
		flag_status();
	}
	else if(strstr((const char *)uart_read_data2, "queue") != NULL)
	{
		log_info("Command buffer , %d / %d\nSend Command buff, %d / %d",receiveIndex,QUEUE_SIZE,sendIndex,QUEUE_SIZE);
		
	}
	else if(strstr((const char *)uart_read_data2, "setgpio30 open") != NULL)
	{
		printf("\n\rGPIO30 = 1\n\r");
		GPIO_SetBits(GPIOB, GPIO_Pins_0);  //GPIO30 =1
		GPIO_30 = 1;
	}
	else if(strstr((const char *)uart_read_data2, "setgpio30 close") != NULL)
	{
		printf("\n\rGPIO30 = 0\n\r");	
		GPIO_ResetBits(GPIOB, GPIO_Pins_0);  //GPIO30 =0
		GPIO_30 = 0;
	}
	else if(strstr((const char *)uart_read_data2, "RT581 pin reset") != NULL)
	{
		RFSTART();
	}

	else if (strstr((const char *)uart_read_data2, "Current status") != NULL)
	{
		if(target_pos == 4)
			printf("leader\n\r");
		else if(target_pos == 2)
			printf("router\n\r");
		else if(target_pos == 3)
			printf("child\n\r");
		else
			printf("Please wait... \n\r ");
	}
//	else if(target_pos == 1 || target_pos == 2 || target_pos == 3)//router || child
//	{
//		if(uart_read_data2[0]== 0x93 && uart_read_data2[3] == 0x01)//set udp parameter IP
//		{
//			uart_read_data2[uart_len2] =calculate_checksum((char *)&uart_read_data2[0],uart_len2); 
////			for(i=0;i<=uart_len2;i++)
////			{
////				printf("%02X ",uart_read_data2[i]);
////				
////			}
////			printf("\n\r");
//			for (i=0; i<=uart_len2; i++)
//			{	
//				recv_c=uart_read_data2[i];
//				USART_SendData(UART7, recv_c);
//				while(!(UART7->STS & USART_FLAG_TXE));
//			}
//		}
//		if(uart_read_data2[0]== 0x93 && uart_read_data2[3] == 0x03)
//		{
//			printf("uart_len2 = %02X \n\r",uart_len2);
//			
//			uart_read_data2[uart_len2] =calculate_checksum((char *)&uart_read_data2[0],uart_len2); 
////			for(i=0;i<=uart_len2;i++)
////			{
////				printf("%02X ",uart_read_data2[i]);
////				
////			}
////			printf("\n\r");
//			for (i=0; i<=uart_len2; i++)
//			{	
//				recv_c=uart_read_data2[i];
//				USART_SendData(UART7, recv_c);
//				while(!(UART7->STS & USART_FLAG_TXE));
//			}
//		}
//	}
	if (uart_read_data2[0] == 0x7E && uart_read_data2[4] == 0x27)   //HAN PASS
	{
		if (uart_read_data2[5] == 0x53) // frank,han
		{
//			han_send_cnt++;
//			han_send_cnt %= 10;
			han_send_cnt=1;
		}
		
		if (printf_off == CLOSE) // frank,201810
		{
			{
				for (i=0; i<uart_len2; i++)
				{
					recv_c=uart_read_data2[i];
		
					USART_SendData(USART1, recv_c);
					while(!(USART1->STS & USART_FLAG_TXE));
				}
			}
		}
	}
	else if(uart_read_data2[0] == 0xBB && uart_read_data2[1] == 0xBB)
	{
		printf("to_RF:\n\r");
		for (i=0; i<uart_len2; i++)
		{
			recv_c=uart_read_data2[i];
		
			USART_SendData(UART7, recv_c);
			while(!(UART7->STS & USART_FLAG_TXE));
		}
		
	}
	else if(uart_read_data2[0] == 0xAB && uart_read_data2[1] == 0xBB && uart_len2 == 4)
	{
		begin.tm_hour = uart_read_data2[2];
		begin.tm_min = uart_read_data2[3];
		begin.tm_sec = 58;
		RTC_CNT = 0;
		now_time = mktime64(&begin);
		custom_localtime(now_time, &p);
		printf("%d : %d : %d\n", p.tm_hour, p.tm_min, p.tm_sec);
		
	}
	else if (strstr((const char *)uart_read_data2, "debug 1") != NULL)
	{
		printf_off = OPEN;
		printf("DEBUG OPEN\n");
	}
	else if (strstr((const char *)uart_read_data2, "debug 0") != NULL)
	{
		if (printf_off == OPEN)
		{
			printf("DEBUG CLOSE\n");
			printf_off = CLOSE;
			UART7Errordebug = CLOSE;
			OTADEBUG = CLOSE;
			ReadFlash_DEBUG = CLOSE;
			CRCCHECK = CLOSE;
			SrtDst_flag = CLOSE;
		}
	}

	else if (strstr((const char *)uart_read_data2, "FAN") != NULL)
	{
		if (strstr((const char *)uart_read_data2, "SYS_RESTART") != NULL)
			NVIC_SystemReset();
		else if(strstr((const char *)uart_read_data2, "SYS_VER") != NULL)
		{
			printf("AM2 Ver:%dA\n\n",VER);
			
		}
		/*
		else if(strstr((const char *)uart_read_data2, "SYS_QUEUE") != NULL)
		{
			printf("RFin:%d\n\n",RFinPointer);
			
			printf("RFout:%d\n\n",RFoutPointer);
			
			printf("RF_IO_Dif:%d\n\n",RF_IO_Difference);
			
			printf("ELS61in:%d\n\n",ELS61inPointer);
			
			printf("ELSout:%d\n\n",ELS61outPointer);
			
			printf("ELS_IO_Dif:%d\n\n",ELS61_IO_Difference);
			
		}*/
//		else if(strstr((const char *)uart_read_data2, "RF_INFO") != NULL)
//		{
//			printf("RF_NO. = [%d]\n\n",node_address);
//			
//		//	RF_INFO(Initial_Value[4]);
//		}
	}
	
//flash - 接線設定
	if(uart_read_data2[0] == 0x8E && uart_read_data2[uart_len2-1] == 0x8E)
	{
		if(uart_read_data2[11]==0xff)
		{
//			printf("write_start\n\r");
			write_len = uart_read_data2[9]*256+uart_read_data2[10]-1;
//			printf("len=%d\n\r",write_len);
//			
			
			memcpy(write_buf,&uart_read_data2[12],write_len);
			
			WriteFlashData(RegisterAddress, write_buf ,write_len);
			for (i=0; i<uart_len2; i++)
			{	
				recv_c=uart_read_data2[i];
				USART_SendData(USART2, recv_c);
				while(!(USART2->STS & USART_FLAG_TXE));
			}
			Delay2(100);
			printf("NVIC_SystemReset:7\n\r");
			NVIC_SystemReset();
		}
	}
				////////////////flash -read/write////////////////////////////

	

#if 1 // test only
//	for (i=0; i<uart_len2; i++)
//  {
//    recv_c=uart_read_data2[i];
//		USART_SendData(USART2, recv_c);
//		while(!(USART2->STS & USART_FLAG_TXE));
//  }
	
#else
	printf("\n\r=================================================\n\r");
	printf("Recv Command: "); 
	for (i=0; i<uart_len2; i++)
  {
    recv_c=uart_read_data2[i];
		printf( "%02X ", recv_c); // test only
			
  }
	printf("\n\r"); // test only
	
	if (uart_read_data2[0] == 0x00 && uart_read_data2[1] == 0x01 && 
		  uart_read_data2[2] == 0x00 && uart_read_data2[3] == 0x01 && 
			uart_read_data2[4] == 0x00 && uart_read_data2[5] == 0x01)
	{
		if (uart_read_data2[8] == 0x60)
		{
			printf("AARQ()\n\r");
			udf_Send_SNRM();
		}
		
		else if (uart_read_data2[12] == 0x08 && uart_read_data2[13] == 0x00 && uart_read_data2[14] == 0x00 
			    && uart_read_data2[15] == 0x01 && uart_read_data2[16] == 0x00 && uart_read_data2[17] == 0x00 
			    && uart_read_data2[18] == 0xFF )
		{
			if (uart_read_data2[19] == 0x03 && uart_read_data2[20] == 0x00)
			{
				printf("Clock::Time_Zone()\n\r");
				udf_SMIP_TIME_ZONE();
			}
			
			else if(uart_read_data2[19] == 0x08 && uart_read_data2[20] == 0x00)
			{
				printf("Clock::Daylight_Savings_Enabled()\n\r");
				udf_SMIP_daylights_savings_enabled();
			}
			ㄞ
			else if(uart_read_data2[19] == 0x02 && uart_read_data2[20] == 0x00)
			{
				if(uart_read_data2[8] == 0xC0)
				{
					printf("Clock::Time()\n\r");
					udf_SMIP_TIME();
				}
				else if(uart_read_data2[8] == 0xC1)
				{
					printf("Clock::Set Time()\n\r");
					riva_fix_cnt = uart_read_data2[10];
					udf_Set_Time();
				}
			}
		}
		
		else if (uart_read_data2[12] == 0x01 && uart_read_data2[13] == 0x00 && uart_read_data2[14] == 0x00 
			    && uart_read_data2[15] == 0x61 && uart_read_data2[16] == 0x62 && uart_read_data2[17] == 0x00 
			    && uart_read_data2[18] == 0xFF )
		{
			printf("Alarm Register 1()\n\r");
			udf_Alarm_Register1();
		}
		
		else if (uart_read_data2[12] == 0x07 && uart_read_data2[13] == 0x00 && uart_read_data2[14] == 0x00 
			    && uart_read_data2[15] == 0x63 && uart_read_data2[16] == 0x62 && uart_read_data2[17] == 0x02 
		    	&& uart_read_data2[18] == 0xFF )
		{
			printf("Disconnect_Control_Log()\n\r");
			udf_Disconnect_Control_Log();
		}
		
		else if(uart_read_data2[12] == 0x01 && uart_read_data2[13] == 0x00 && uart_read_data2[14] == 0x00 
			   && uart_read_data2[15] == 0x60 && uart_read_data2[16] == 0x01 && uart_read_data2[17] == 0x00 
			   && uart_read_data2[18] == 0xFF )
		{
			riva_fix_cnt = uart_read_data2[10];
			printf("Get_Meter_ID()\n\r");
		}
		
		else if(uart_read_data2[7] == 0x02 && uart_read_data2[8] == 0x62)
		{
			if (MC_done == 1)
				udf_Get_Time();
		}

		else if(uart_read_data2[12] == 0x07 && uart_read_data2[13] == 0x00 && uart_read_data2[14] == 0x00 
			   && uart_read_data2[15] == 0x63 && uart_read_data2[16] == 0x62 
				 && (uart_read_data2[17] == 0x00 || uart_read_data2[17] == 0x01)
			   && uart_read_data2[18] == 0xFF )
		{
			if (uart_len2 == 21)
			{
				if (uart_read_data2[19] == 0x03)
				{
					printf("GET EVENT capture objects\n\r");
					udf_capture_object();
				}
				else if (uart_read_data2[19] == 0x04)
				{
					printf("GET EVENT capture period\n\r");
					udf_capture_period();
				}
			}

			//////////////////////////////Event Notification///////////////////////////////////////////////////
			else if (uart_len2 == 70)
			{
				if (uart_read_data2[19] == 0x02 && uart_read_data2[20] == 0x01
				 && uart_read_data2[21] == 0x01 && uart_read_data2[22] == 0x02 && uart_read_data2[23] == 0x04
				 && uart_read_data2[24] == 0x02 && uart_read_data2[25] == 0x04 && uart_read_data2[26] == 0x12 
				 && uart_read_data2[27] == 0x00 && uart_read_data2[28] == 0x08 && uart_read_data2[29] == 0x09) 
				{
					printf("get Fraud Detection Log\n\r");
					Event_Notification_Buff[10]=uart_read_data2[10];
					
					for (i=0; i<32; i++)
					{
						ucMeterPacket[i]=Event_Notification_Buff[i];
						printf( "%02X ", ucMeterPacket[i]);
						
					}
					
					for (i=0; i<32; i++)
					{					
						USART_SendData(USART2, Event_Notification_Buff[i]);
						while (!(USART2->STS & USART_FLAG_TXE));
					}
					printf("\r\n");
				}
			}
			
			else if (uart_len2 == 72)
			{
				if (uart_read_data2[19] == 0x02 && uart_read_data2[20] == 0x01
				 && uart_read_data2[21] == 0x01 && uart_read_data2[22] == 0x02 && uart_read_data2[23] == 0x04
				 && uart_read_data2[24] == 0x02 && uart_read_data2[25] == 0x04 && uart_read_data2[26] == 0x12 
				 && uart_read_data2[27] == 0x00 && uart_read_data2[28] == 0x08 && uart_read_data2[29] == 0x09)
				{
					printf("get time event");
					udf_get_time_event();
				}				
				else if (uart_read_data2[19] == 0x03)
				{
					printf("GET EVENT capture objects\n\r");
					udf_capture_object();
				}
			}
		}
		
		Loadprofile_SMIP();
		David_riva_mark = uart_read_data2[10];

		printf("=================================================\n\r");
	}
#endif
	
	uart_len2=0;
	uart_wait_cnt2=0;
	memset(uart_read_data2,0x00,256);
	uart_done_flag2=0; // continue other action
}
uint8_t Get_Init_METER_ID(void)
{
	u8 init_step=1, i=0;
	char recv_c;
	unsigned char OBIS_Meter_ID[10]={0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x02, 0xff, 0x02, 0x00};
	unsigned char OBIS_Customer_ID[10]={0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x01, 0xff, 0x02, 0x00};
	unsigned char OBIS_District_ID[10]={0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x02, 0x00};
	unsigned char OBIS_Meter_Type[10]={0x00, 0x01, 0x00, 0x00, 0x60, 0x01, 0x00, 0xff, 0x02, 0x00};
	unsigned char OBIS_TIME[10]={0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0xff, 0x02, 0x00};
	udf_Send_DISC(1);

	while (init_step!=0)
	{
		//udf_Check_USART1_MAIN(); // frank,systick
		if (uart_done_flag1 == 1)
		{
				printf("Meter recv:\n");
				for (i=0; i<uart_len1; i++)
				{
					recv_c=uart_read_data1[i];
					printf( "%02X ", recv_c);
						
				}
				printf("\n\r");
			switch (init_step)//(Check_Meter_Res((char *)&uart_read_data1[0], uart_len1))
			{
				case 1:
					if((uart_read_data1[3]==0x21 && uart_read_data1[5]==0x1F) || (uart_read_data1[3]==0x21 && uart_read_data1[5]==0x73))
						udf_Send_SNRM(1);
					init_step++;
					break;
				case 2:
					printf("Meter_UA\n");
					if(uart_read_data1[3]==0x21)
						udf_Send_AARQ(1);
					init_step++;
					break;
					
				case 3://RES-UA
					printf("Meter_AARE_V\n");
					if(uart_read_data1[5]==0x13 && uart_read_data1[11]==0x61)
					{
						printf("District_ID\n");
						udf_get_noEn(&OBIS_District_ID[0]);
						
						init_step++;
						IWDG_ReloadCounter(); //reset wdg count
					}
					break;
				
				case 4:	//Read_RES
					if(uart_read_data1[9]==0xE7 && uart_read_data1[11]==0xC4)
					{
						for(i=0;i<8;i++)
							Meter_ALL_ID[i] = uart_read_data1[17+i];
						
						printf("Customer_ID\n");
						udf_get_noEn(&OBIS_Customer_ID[0]);
						init_step++;
					}
					break;
				case 5:	//Read_RES
					if(uart_read_data1[9]==0xE7 && uart_read_data1[11]==0xC4)
					{
						for(i=0;i<8;i++)
							Meter_ALL_ID[8+i] = uart_read_data1[17+i];
						
						printf("Meter_ID\n");
						udf_get_noEn(&OBIS_Meter_ID[0]);
						init_step++;
						IWDG_ReloadCounter();
					}
					break;
				case 6:	//Read_RES
					if(uart_read_data1[9]==0xE7 && uart_read_data1[11]==0xC4)
					{
						for(i=0;i<8;i++)
							Meter_ALL_ID[16+i] = uart_read_data1[17+i];
						printf("Service_Code\n");
						udf_get_noEn(&OBIS_Meter_Type[0]);
						init_step++;
					}
					break;
				case 7:
					if(uart_read_data1[9]==0xE7 && uart_read_data1[11]==0xC4)
					{
						for(i=0;i<6;i++)
							Meter_ALL_ID[24+i] = uart_read_data1[17+i];
						printf("get time\n");
						udf_get_noEn(&OBIS_TIME[0]);
						init_step++;
						//init_step=0;
					}
					break;
				case 8:
					if(uart_read_data1[9]==0xE7 && uart_read_data1[11]==0xC4)
					{
						begin.tm_year   = (uart_read_data1[16]*256 + uart_read_data1[16+1] -1900); /*= {recvbuf[19],recvbuf[18],recvbuf[17],recvbuf[14],recvbuf[14], recvbuf[12]};(recvbuf[12]*256 + recvbuf[13] -1900)};//12~19*/
						begin.tm_mon    = uart_read_data1[16+2]-1;
						begin.tm_mday   = uart_read_data1[16+3];
						begin.tm_hour   = uart_read_data1[16+5];
						begin.tm_min    = uart_read_data1[16+6];
						begin.tm_sec    = uart_read_data1[16+7];
						now_time = mktime64(&begin);
						RTC_CNT = 0;
						init_step=0;
					}
					break;
			}
			uart_len1=0;
			uart_wait_cnt1=0;
			uart_done_flag1=0; // continue other action
		}
	}
	for(i=0 ;i<30 ;i++)
	{
		printf( "%02X ", Meter_ALL_ID[i]);
		
		if((Meter_ALL_ID[i] > 0x2F && Meter_ALL_ID[i] < 0x3A) || Meter_ALL_ID[i] == 0x2D || (Meter_ALL_ID[i] > 0x40 && Meter_ALL_ID[i] < 0x5B) || (Meter_ALL_ID[i] > 0x60 && Meter_ALL_ID[i] < 0x7B))
			;
		else
		{
			log_info("Meter_ALL_ID Error Reset");
			NVIC_SystemReset(); 
		}
	}
	printf("\nInit_Over\n\r");
	return 1;
}
uint8_t Check_Meter_Res(char *recv_buff, uint16_t len)
{
	if(len<10)
	{
		if(*(recv_buff+5)==0x1f)	//Meter Disconnet
		{
			printf("Meter_Disconnet_ok\n\r");
			start_dis=1;

			return 88;
		}
		else if(*(recv_buff+5)==0x73) //Metet UA
		{
			if(DISC_FLAG == 0)
			{	
				return 73;
			}
			else
			{
				
				return 88;
			}
		}
	}
	else if(*(recv_buff+5)==0x13 && *(recv_buff+11)==0x61) //Meter AARE
	{
		return 61;
	}
	else if((uint8_t)*(recv_buff+9)==0xE7 && (uint8_t)*(recv_buff+11)==0xC4 && (uint8_t)*(recv_buff+13)== meter_fix_cnt)
	{
		return 1;
	}
	else if((uint8_t)*(recv_buff+9)==0xE7 && (uint8_t)*(recv_buff+11)==0xD4)	//Get Response
	{
		return 2;
	}
	else if((uint8_t)*(recv_buff+9)==0xE7 && (uint8_t)*(recv_buff+11)==0xD5)	//Set Response
	{
		return 21;
	}
	else if((uint8_t)*(recv_buff+9)==0xE7 && (uint8_t)*(recv_buff+11)==0xD7)	//Action Response
	{
		return 99;
	}
	else if((uint8_t)*(recv_buff+9)==0xE7 && (uint8_t)*(recv_buff+11)==0x2E)
	{
		printf("=====WTF======\n\r");
		KeyErrorflag = 1;
		ACK_function(1);
		return 33;
	}
	else if((uint8_t)*(recv_buff+11)==0xCF)
	{
		return 11;
	}
	else if((uint8_t)*(recv_buff+11)==0xCA)
	{
		return 12;
	}
	
	return 0;

}

uint8_t Check_OBIS(char *recv_buff, uint16_t len, uint8_t type_uart)
{
	if(len<10)
	{
  	if(*(recv_buff+5)==0x53 && type_uart==2) //Riva Disconnet
		{
			return 98;
		}
		else
		{
			printf("len enough\n\r");
		}
		return 0;
	}
	if(*(recv_buff+15)==0x03)					//class=3
	{
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x03 && *(recv_buff+19)==0x07 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
				printf("testtttttt\n\r");
			return 1;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x01&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");///rate1
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x02&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");///rate2
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x03&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");///rate3
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x04&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");///rate4
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x02 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x0f && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x10 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
				printf("BBBBBBBBBB\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x03 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x05 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x04 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x09 && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x0A && *(recv_buff+19)==0x08 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x20 && *(recv_buff+19)==0x07 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 3;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x34 && *(recv_buff+19)==0x07 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 3;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x48 && *(recv_buff+19)==0x07 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 3;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x1f && *(recv_buff+19)==0x07 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 3;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x60 && *(recv_buff+19)==0xA0 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("testtttttt\n\r");
			return 3;
		}
	}
	else if(*(recv_buff+5)==0x93)	//SNRM
	{
		if(*(recv_buff+8)==0x81 && *(recv_buff+9)==0x80)
		{
			//printf("SNRM\n\r");
			return 99;
		}
	}
	else if(*(recv_buff+5)==0x10 && *(recv_buff+11)==0x60) //AARQ
	{
		//printf("AARQ\n\r");
		riva_mark=0x30;
		return 100;
	}

	else if(*(recv_buff+15)==1)			//class=1
	{
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x00 && *(recv_buff+19)==0x09 && *(recv_buff+20)==0x02&& *(recv_buff+21)==0xff)
		{
			printf("local date\n\r");
			return 4;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x00 && *(recv_buff+19)==0x09 && *(recv_buff+20)==0x01&& *(recv_buff+21)==0xff)
		{
			printf("local time\n\r");
			return 4;
		}
		if(*(recv_buff+16)==0x00 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x60 && *(recv_buff+19)==0x01 && *(recv_buff+20)==0x00&& *(recv_buff+21)==0xff)
		{
			printf("Meter_ID\n\r");
			return 5;
		}
		if(*(recv_buff+16)==0x00 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x60 && *(recv_buff+19)==0x01 && *(recv_buff+20)==0x04&& *(recv_buff+21)==0xff)
		{
			printf("Customer_ID\n\r");
			return 5;
		}
		if(*(recv_buff+16)==0x00 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x60 && *(recv_buff+19)==0x01 && *(recv_buff+20)==0x01&& *(recv_buff+21)==0xff)
		{
			printf("Customer_ID\n\r");

			return 5;
		}
	}
	else if(*(recv_buff+15)==4)			//class=4
	{
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x06 && *(recv_buff+20)==0x01&& *(recv_buff+21)==0xff)//需量指示 RateA
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x06 && *(recv_buff+20)==0x02&& *(recv_buff+21)==0xff)//需量指示 RateB
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x06 && *(recv_buff+20)==0x03&& *(recv_buff+21)==0xff)//需量指示 RateC
		{
			printf("testtttttt\n\r");
			return 2;
		}
		if(*(recv_buff+16)==0x01 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x06 && *(recv_buff+20)==0x04&& *(recv_buff+21)==0xff)//需量指示 RateD
		{
			printf("testtttttt\n\r");
			return 2;
		}
	}
	else if(*(recv_buff+15)==8)
	{
		if(*(recv_buff+16)==0x00 && *(recv_buff+17)==0x00 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x00 && *(recv_buff+20)==0x00 && *(recv_buff+21)==0xff)
		{
			printf("\n\r");
			return 8;
		}
		if(*(recv_buff+16)==0x00 && *(recv_buff+17)==0x07 && *(recv_buff+18)==0x01 && *(recv_buff+19)==0x00 && *(recv_buff+20)==0x00 && *(recv_buff+21)==0xff)
		{
			printf("\n\r");
			return 81;
		}
	}
	else
	{
	}
	return 0;
}

void udf_Disconnect_Control_Log(void)
{
	unsigned char cmdbuf[]=
	{	0x00,0x01,0x00,0x01,0x00,0x01,
		0x00,0x27,
		0xC4,0x01,0x43,0x00,
		0x01,0x01,0x02,0x02,
		0x02,0x04,0x012,0x00,
		0x08,0x09,0x06,0x00,
		0x00,0x01,0x00,0x00,
		0xff,0x0f,0x02,0x12,
		0x00,0x00,0x19,0x07,
		0xe1,0x07,0x15,0x05,
		0x0b,0x2b,0x14,0x00,
		0x80,0x00,0x00
	};
	unsigned int write_len;
	int i;
	
	
	cmdbuf[10] = uart_read_data2[10];
	write_len=47;
	cmdbuf[10] = uart_read_data2[10];
	
	printf("Send Disconnect_Control_Log\n\r");
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
		
		printf( "%02X ", ucMeterPacket[i]);
		
	}
	printf("\n\r");
}

void udf_Alarm_Register1(void)
{
#if 0 // for arter	
	unsigned char cmdbuf[]=
	{0x00,0x01,0x00,0x01,0x00,0x01,
	 0x00,0x09,
	 0xC4,0x01,0x43,0x00,
	 0x06,
	 0x00,0x00,0x00,0x00
	};
	unsigned int write_len;
	int i;
	
	
	cmdbuf[10] = uart_read_data2[10];
	write_len=17;
	cmdbuf[10] = uart_read_data2[10];
	
	if(Event_Notification==1)
		cmdbuf[15]=0x20;
	else
		cmdbuf[15]=0x00;
		
	printf("Send Alarm Register1\n\r");
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
		
		printf( "%02X ", ucMeterPacket[i]);
		
	}
	
	Event_Notification=0;
	printf("\n\r");
#endif	
}

void udf_SMIP_Res(uint8_t *meter_data)
{
	char send_buff[128]=
  {0x00,0x01,0x00,0x01,0x00,0x01,
	 0x00,0x0D,0xC4,0x01,0x43,0x00,0x0A,0x08,0x31,0x36,0x36,0x39,0x33,0x37,0x35,0x31};
		
	
	uint16_t i=0;

	send_buff[10]= riva_fix_cnt; 
  
  for(i=0;i<8;i++)
		send_buff[i+14]=meter_data[i+17];

  
	printf("Send_buff= ");	
	
	for(i=0;i<22;i++)
	{
		printf( "%02X ", send_buff[i]); // test only
				
	}
	printf("\n\r");	
	
	for(i=0;i<22;i++)
	{
		ucMeterPacket[i]=send_buff[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
	}
}
void udf_SMIP_SetTime_Res(void)
{
	char send_buff[32]=
  {0x00,0x01,0x00,0x01,0x00,0x01,
	 0x00,0x04,0xC5,0x01,0x41,0x00};
		
	
	uint8_t i=0;
  send_buff[10] = riva_fix_cnt;  
	printf("SetTimeRes_buff= ");	
	
	for(i=0;i<12;i++)
	{
		printf( "%02X ", send_buff[i]); // test only
				
	}
	printf("\n\r");	
	
	for(i=0;i<12;i++)
	{
		ucMeterPacket[i]=send_buff[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
	}
	
}
void udf_SMIP_TIME(void)
{
	unsigned char cmdbuf[]=
{
	0x00,0x01,0x00,0x01,0x00,0x01,
	0x00,0x12,
	0xC4,0x01,0x43,0x00,
	0x09,0x0C,
	0x07,0xE0,0x0B,0x09,0x03,0x0E,0x34,0x2C,0x00,0x80,0x00,0x00
};
	unsigned int write_len=0;
	int i;
	
  uint8_t rtcbuf[8];
  udf_Read_RTC_Buff(&rtcbuf[0]);
  rtcbuf[6] = rtcbuf[6] + 0xD0;
  for(i=0;i<7;i++)
		cmdbuf[i+15]=rtcbuf[6-i];
  
	if(uart_read_data2[8] == 0xc0)
	{
		write_len=26;
		cmdbuf[10] = uart_read_data2[10];
		printf("Send TIME\n\r");
	}	
	if(uart_read_data2[8] == 0xc1)
	{
		write_len=12;
		cmdbuf[7] = 0x04;
		cmdbuf[8] = 0xc4;
		cmdbuf[10] = uart_read_data2[10];
		printf("Send Set TIME\n\r");
	}
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
		
		printf( "%02X ", ucMeterPacket[i]);
		
	}
	printf("\n\r");
}
void udf_SMIP_AARE(void)
{
	unsigned char cmdbuf[]={
	0x00,0x01,0x00,0x01,0x00,0x01,
	0x00,0x2B,
	0x61,0x29,0xA1,0x09,0x06,0x07,0x60,0x85,0x74,0x05,0x08,0x01,0x01,
	0xA2,0x03,0x02,0x01,0x00,0xA3,0x05,0xA1,0x03,0x02,0x01,0x00,
	0xBE,0x10,0x04,0x0E,
	0x08,0x00,0x06,0x5F,0x1F,0x04,0x00,0x00,0x50,0x1F,0x01,0xF4,0x00,0x07
	};
	unsigned int write_len;
	int i;
	
		write_len=51;
	printf("Send AARE:\n\r");
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
		
	printf( "%02x ", ucMeterPacket[i]);
	
	}
	printf("\n\r");
 	
}
void udf_SMIP_UA(void)
{
	unsigned char cmdbuf[]=
  {0x7E,
	0xA0,0x20,
	0x81,0x03,
	0x73,
	0xA4,0X97,
	0x81,0x80,
	0x14,
	0x05,0x02,0x03,0x00,
	0x06,0x02,0x03,0x00,
	0x07,0x04,0x00,0x00,0x00,0x01,
	0x08,0x04,0x00,0x00,0x00,0x01,
	0x62,0x69,
	0x7E};
	unsigned int write_len;
	int i;
	
		write_len=34;
	printf("Send_Riva_UA\n\r");
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		printf( "%02X ", ucMeterPacket[i]);
		
	}
	
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
	}
	printf("\n\r");
	
}

void udf_SMIP_TIME_ZONE(void)
{
	unsigned char cmdbuf[]=
	{
	0x00,0x01,0x00,0x01,0x00,0x01,
	0x00,0x07,
	0xC4,0x01,0x43,0x00,
	0x10,0x01,0xE0};
	unsigned int write_len;
	int i;
	
	cmdbuf[10] = uart_read_data2[10];
	write_len=15;
	printf("Send TIME_ZONE\n\r");
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
		
	printf( "%02X ", ucMeterPacket[i]);
	
	}
	printf("\n\r");
	
}
void udf_SMIP_daylights_savings_enabled(void)
{
	unsigned char cmdbuf[]=
	{
	0x00,0x01,0x00,0x01,0x00,0x01,
	0x00,0x06,
	0xC4,0x01,0x43,0x00,
	0x03,0x00};
	unsigned int write_len;
	int i;
	
	cmdbuf[10] = uart_read_data2[10];
		write_len=14;
	printf("Send daylights_savings_enabled\n\r");
	for(i=0;i<write_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
		
	printf( "%02x ", ucMeterPacket[i]);
	
	}
	printf("\n\r");
	

}
void udf_Get_NoEN_ID(uint8_t type)
{
	unsigned char cmdbuf[128]=
  {0x7E,0xA0,0x19,
	 0x03,0x21,
	 0x13,0xE4,0xE8,0xE6,0xE6,0x00,
	 0xC0,0x01,0x41,0x00,
	 0x01, 0x01, 0x00, 0x00, 0x00, 0x02, 0xFF, 0x02, 0x00,
//	 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x02, 0x00,
	 0x18,0xD0,0x7E,
	};
	uint16_t i=0;
	uint16_t crc16=0;
//	uint8_t data_len=0;
//	data_len = cmdbuf[2];
	uart_read_data3[5] = 0x13;
	cmdbuf[13] = meter_fix_cnt;
	
	if(type == 2)						//get Meter id
	{
		cmdbuf[20]=0x02;
	}
	else if(type == 1) 			//get Customer id
	{
		cmdbuf[20]=0x01;
	}
	else if(type == 0)			//get District id
	{	
		cmdbuf[20]=0x00;
	}
	else
	{
	}
	crc16 = CRC_COMPUTE((char *)&cmdbuf[1], 5);		
	cmdbuf[6] = crc16 & 0xff;
	cmdbuf[7] = (crc16 >> 8) & 0xff;
	crc16 = CRC_COMPUTE((char *)&cmdbuf[1], 23);
	cmdbuf[24] = crc16 & 0xff;
	cmdbuf[25] = (crc16 >> 8) & 0xff;
	if(type == 2)						//get Meter id
	{
		printf("Get_Meter_ID:\n\r");
	}
	else if(type == 1) 			//get Customer id
	{
		printf("Get_Customer_ID:\n\r");
	}
	else if(type == 0)			//get District id
	{	
		printf("Get_District_ID:\n\r");
	}
	
	log_info("Send to Meter:");
	for(i=0;i<27;i++)
	{
		printf( "%02X ", cmdbuf[i]); // test only	
	}
	printf("\n\r");	
	
	for(i=0;i<27;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART1, ucMeterPacket[i]); // stay for test
		while (!(USART1->STS & USART_FLAG_TXE));
	}
	
}
void udf_Meter_Dis(void)
{
 unsigned char start_buf[9]= 
	{0x7E,0xA0,0x07,0x03,0x21,0x53,0x03,0xC7,0x7E};	
	
	
	int i;
	log_info("Send to Meter:");
	for(i=0;i<9;i++)
	{
		printf( "%02X ", start_buf[i]); // test only
				
	}
	printf("\n\r");	
	
	for(i=0;i<9;i++)
	{
		ucMeterPacket[i]=start_buf[i];
		USART_SendData(USART1, ucMeterPacket[i]); // stay for test
		while (!(USART1->STS & USART_FLAG_TXE));
		
	}
}
void udf_Interrup(void)
{
	unsigned char cmdbuf[9]=
  {0x7E,
	0xA0,0x07,
	};
	uint8_t data_len=9;
	uint16_t crc16=0;
	int i;
	
			
	cmdbuf[4] = uart_read_data2[3];
	cmdbuf[3] = uart_read_data2[4];
	cmdbuf[5] = 0x1f;
	crc16 = CRC_COMPUTE((char *)&cmdbuf[1], 5);		
	cmdbuf[6] = crc16 & 0xff;
	cmdbuf[7] = (crc16 >> 8) & 0xff;
	cmdbuf[8] = 0x7e;
	printf("Send Interrup\n\r");
	for(i=0;i<data_len;i++)
	{
		ucMeterPacket[i]=cmdbuf[i];
		USART_SendData(USART2, ucMeterPacket[i]); // stay for test
		while (!(USART2->STS & USART_FLAG_TXE));
	
		printf( "%02X ", ucMeterPacket[i]);
		
	}
	
	printf("\n\r");
	
}



uint16_t CRC_COMPUTE(char *recv_buff, uint16_t len)
{
	int i;
	char crc;
	unsigned short crc16;
	unsigned char ch;
  unsigned char crcbuf[2];
	crc16=0xFFFF;
	/*
  printf("CRC_Buff=");
	for(i=0;i<len;i++)
	{
		ch=*(recv_buff+i);
		printf( "%02X ", ch); // test only
				
	}
	printf("\n");
	*/
	for (i=0; i<len; i++)
	{
		ch=*(recv_buff+i);
		crc16=UpdateCRC16(crc16, ch);
	}
	crc16=~crc16;
	crcbuf[0]=crc16 & 0xff;
	crcbuf[1]=(crc16 >> 8) & 0xff;
	if(LOGLEVEL2 == LOGLEVEL2OPEN)
	{
		printf("CRC=");	
		for(i=0;i<2;i++)
			{
				crc=crcbuf[i];
				printf( "%02X ", crc); // test only
						
			}
			printf("\n");
	}
	return crc16;
}

uint8_t CheckCRC(char *recv_buff)
{
	int i;
	char crc;
	unsigned short crc16;
	unsigned char ch;
  unsigned char crcbuf[2];
	crc16=0xFFFF;

	for (i=0; i<5; i++)
	{
		ch=*(recv_buff+i);
		crc16=UpdateCRC16(crc16, ch);
		res_data[res_cnt++]=ch;
	}
	crc16=~crc16;
	crcbuf[0]=crc16 & 0xff;
	crcbuf[1]=(crc16 >> 8) & 0xff;
	for(i=0;i<2;i++)
	{
		crc=crcbuf[i];
		printf( "%02X ", crc); // test only
				
	}
	printf("AAAAAAAAAAAAAAAAAA\n\r");
	
	if(*(recv_buff+5)==crcbuf[0])
	{
		if(*(recv_buff+6)==crcbuf[1])
		{
			;
		}
		else
		{
			printf("CRC2_fail\n\r");
			return 0;
		}
	}
	else
	{
		printf("CRC1_fail\n\r");
		return 0;
	}
	
	
	for(i=0;i<2;i++)
	{
		crc=crcbuf[i];
		printf( "%02X ", crc); // test only
				
	}
	printf("AAAAAAAAAAAAAAAAAA\n\r");
	return 0;
}

unsigned short UpdateCRC16(unsigned short crc, unsigned char value)
{
	unsigned short CRC16Table[]=
	{0x0000, 0x1081, 0x2102, 0x3183, 0x4204, 0x5285, 0x6306, 0x7387,
	 0x8408, 0x9489, 0xa50a, 0xb58b, 0xc60c, 0xd68d, 0xe70e, 0xf78f};
	
	crc = ( crc >> 4 ) ^ CRC16Table[(crc & 0xf) ^ (value & 0xf)];
	crc = ( crc >> 4 ) ^ CRC16Table[(crc & 0xf) ^ (value >> 4)];
	
	return crc;
}


#ifdef  USE_FULL_ASSERT

/**
  * @brief  Reports the name of the source file and the source line number
  *   where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t* file, uint64_t line)
{
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */

  /* Infinite loop */
  while (1)
  {}
}
#endif

void RCC_Configuration(void)
{
  RCC_APB1PeriphClockCmd(RCC_APB1PERIPH_PWR, ENABLE);
	
	// for arter
  //PWR_RTCAccessCmd(ENABLE);
	
  PWR_ClearFlag(PWR_FLAG_WUF);

  /* Check if the StandBy flag is set */
  if (PWR_GetFlagStatus(PWR_FLAG_SBF) != RESET)
  {
    PWR_ClearFlag(PWR_FLAG_SBF);

    RTC_WaitForSynchro();
    /* No need to configure the RTC as the RTC config(clock source, enable,
       prescaler,...) are kept after wake-up from STANDBY */
  }
  else
  {
		/* Enable HSI Clock */
		RCC_HSICmd(ENABLE);
		
		/* Wait till HSI is ready */
		while (RCC_GetFlagStatus(RCC_FLAG_HSISTBL) == RESET)
		{}

		RCC_SYSCLKConfig(RCC_SYSCLKSelction_HSI);
		
		// for arter
		//RCC_MSIRangeConfig(RCC_MSIRange_6);
		
		RCC_HSEConfig(RCC_HSE_DISABLE);
		
		if (RCC_GetFlagStatus(RCC_FLAG_HSESTBL) != RESET )
		{
			while(1);
		}

		RCC_APB1PeriphClockCmd(RCC_APB1PERIPH_PWR, ENABLE);
		
		// for arter
		//RCC_APB2PeriphClockCmd(RCC_APB2PERIPH_ADC1 | RCC_APB2PERIPH_SYSCFG, ENABLE);
		RCC_APB2PeriphClockCmd(RCC_APB2PERIPH_ADC1, ENABLE);
		
    RTC_WaitForSynchro();
#if 0 // for arter		
		// Disable RTC Wakeup
		RTC_ITConfig(RTC_IT_WUT, DISABLE);
		RTC_WakeUpCmd(DISABLE);
#endif		
	}
}
void NVIC_Configuration(void)
{
	NVIC_InitType NVIC_InitStructure;

	/* Configure one bit for preemption priority */
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);

	/* Enable the RTC Interrupt */
	NVIC_InitStructure.NVIC_IRQChannel = RTC_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	/* Enable the TMR5 Interrupt */
	NVIC_InitStructure.NVIC_IRQChannel = TMR5_GLOBAL_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}
void RCC_Configuration2(void)
{
  RCC_APB1PeriphClockCmd(RCC_APB1PERIPH_PWR, ENABLE);
	
	// for arter
  //PWR_RTCAccessCmd(ENABLE);
	
  PWR_ClearFlag(PWR_FLAG_WUF);

	RCC_LSICmd(DISABLE);
	RCC_LSEConfig(RCC_LSE_ENABLE);
  while (RCC_GetFlagStatus(RCC_FLAG_LSESTBL) == RESET){}

//	RCC_LSICmd(ENABLE);
//	RCC_LSEConfig(RCC_LSE_OFF);
//  while (RCC_GetFlagStatus(RCC_FLAG_LSIRDY) == RESET){}

//	RCC_HSICmd(ENABLE);
//	RCC_HSEConfig(RCC_HSE_OFF);
//	while (RCC_GetFlagStatus(RCC_FLAG_HSIRDY) == RESET){}

	RCC_APB1PeriphClockCmd(RCC_APB1PERIPH_PWR, ENABLE);
	
	// for arter 
	// RCC_APB2PeriphClockCmd(RCC_APB2PERIPH_ADC1 | RCC_APB2PERIPH_SYSCFG, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2PERIPH_ADC1, ENABLE);
	
	RTC_WaitForSynchro();

#if 0 // for arter
	// Disable RTC Wakeup
	RTC_ITConfig(RTC_IT_WUT, DISABLE);
	RTC_WakeUpCmd(DISABLE);
#endif
}

void SysTickConfig(void)
{
	// Setup SysTick Timer for 1 sec interrupts.
  if (SysTick_Config(SystemCoreClock /160))
  { 
    /* Capture error */ 
    while (1);
  }

  /* Select AHB clock(HCLK) as SysTick clock source */
  SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK);

  /* Set SysTick Preemption Priority to 4 */
  NVIC_SetPriority(SysTick_IRQn, 4);
}
//void TMR_Configuration(void)
//{  
//    TMR_TimerBaseInitType TMR_TimeBaseStructure;
//    NVIC_InitType NVIC_InitStructure;
//    
//    RCC_APB1PeriphClockCmd(RCC_APB1PERIPH_TMR2, ENABLE);

//    // Timer configuration for 1-second interrupts
//    TMR_TimeBaseStructure.TMR_Period = 999999;  // Auto-reload value for 1-second interval
//    TMR_TimeBaseStructure.TMR_DIV = 199;        // Prescaler for 1MHz count frequency
//    TMR_TimeBaseStructure.TMR_RepetitionCounter = 0;
//    TMR_TimeBaseStructure.TMR_CounterMode = TMR_CounterDIR_Up;
//    TMR_TimeBaseStructure.TMR_ClockDivision = 0;
//		//TMR_TimeBaseStructure.TMR_Plus = TMR_Plus_Enable;
//    TMR_TimeBaseInit(TMR2, &TMR_TimeBaseStructure);
//    
//    NVIC_InitStructure.NVIC_IRQChannel = TMR2_GLOBAL_IRQn;
//    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x07;
//    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x07;
//    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
//    NVIC_Init(&NVIC_InitStructure);
//    
//    TMR_ClearFlag(TMR2, TMR_INT_Overflow);
//    TMR_INTConfig(TMR2, TMR_INT_Overflow, ENABLE);
//    
//    TMR_SetCounter(TMR2, 0);
//    TMR_ARPreloadConfig(TMR2, ENABLE);
//    TMR_Cmd(TMR2, ENABLE);
//}

void RTC_Configuration(void)
{
	/* Enable PWR and BKP clocks */
	RCC_APB1PeriphClockCmd(RCC_APB1PERIPH_PWR | RCC_APB1PERIPH_BKP, ENABLE);

	/* Allow access to BKP Domain */
	PWR_BackupAccessCtrl(ENABLE);

	/* Reset Backup Domain */
	BKP_Reset();

	/* Enable the LSI OSC */
	RCC_LSICmd(ENABLE);
	/* Wait till LSI is ready */
	while (RCC_GetFlagStatus(RCC_FLAG_LSISTBL) == RESET)
	{}
	/* Select the RTC Clock Source */
	RCC_RTCCLKConfig(RCC_RTCCLKSelection_LSI);

	/* Enable RTC Clock */
	RCC_RTCCLKCmd(ENABLE);

	/* Wait for RTC registers synchronization */
	RTC_WaitForSynchro();

	/* Wait until last write operation on RTC registers has finished */
	RTC_WaitForLastTask();

	/* Enable the RTC Second */
	RTC_INTConfig(RTC_INT_PACE, ENABLE);

	/* Wait until last write operation on RTC registers has finished */
	RTC_WaitForLastTask();

	/* Set RTC prescaler: set RTC period to 1sec */
	RTC_SetDIV(40000);

	/* Wait until last write operation on RTC registers has finished */
	RTC_WaitForLastTask();

	/* To output second signal on Tamper pin, the tamper functionality
			 must be disabled (by default this functionality is disabled) */
	BKP_TamperPinCmd(DISABLE);

	/* Enable the RTC Second Output on Tamper Pin */
	BKP_RTCOutputConfig(BKP_RTCOutput_Second_Pulse);
}



void Delay2(uint32_t nTime)
{
  uint64_t i ,j;

  for (i=0; i<nTime; i++)
  {
    for (j=0; j<5000; j++)
			;
		
		if (i %100 == 0)
		  IWDG_ReloadCounter();
  }
}

void uart_set(void)
{
  UartInit(USART1); // FAN, 19200

  UartInit(USART2); // HAN, 19200
	
	UartInit(USART3); // ELS61, 19200
	
	UartInit(UART7); // ELS61, 19200
}



void udf_Send_DISC(u8 type)
{
	unsigned char cmdbuf[]={0x7E, 0xA0, 0x07, 0x03, 0x23, 0x53, 0xB3, 0xF4, 0x7E};
  int i;
	
  uint16_t CRC_check;
	
	  
	if(type == 1)
	{
		printf("\n\rVerification_DISC\n");
		cmdbuf[4] = 0x21;
	}	
	else if(type == 2)
	{
		DISC_FLAG = 1;
		printf("\n\rManagement_DISC\n");
		cmdbuf[4] = 0x23;
	}
		
	CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
	cmdbuf [6] = CRC_check & 0xff;
	cmdbuf [7] = (CRC_check >> 8) & 0xff;
  printf("\n\rDISC-DM\n");
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	printf("%02X ",cmdbuf[i]);
    
	}
	printf("\n\r");

	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	USART_SendData(USART1, cmdbuf[i]);
    while (!(USART1->STS & USART_FLAG_TXE));
	}
}
void udf_printf(char *msg)
{
	int len=strlen(msg);
	int i, c;
	
	for (i=0; i<len; i++)
	{
		c = msg[i];

		if (printf_off == OPEN)
		{
			USART_SendData(USART2, c);
			while(!(USART2->STS & USART_FLAG_TXE));
//			USART_SendData(UART7, c);
//			while(!(UART7->STS & USART_FLAG_TXE));
		}
	}
} 
void udf_Send_SNRM(uint8_t type)
{
	unsigned char cmdbuf[]={0x7E, 0xA0, 0x07, 0x03, 0x23, 0x93, 0xBF, 0x32, 0x7E};
	int i;
	
  uint16_t CRC_check;
	if(type == 1)
	{
		printf("\n\rVerification_SNRM\n");
		cmdbuf[4] = 0x21;
	}	
	else if(type == 2)
	{
		printf("\n\rManagement_SNRM\n");
		cmdbuf[4] = 0x23;
	}
	else if(type == 3)
	{
		printf("\n\rHAN_SNRM\n\r");
		cmdbuf[4] = 0x27;
	}
		
	CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
	cmdbuf [6] = CRC_check & 0xff;
	cmdbuf [7] = (CRC_check >> 8) & 0xff;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		printf( "%02X ", cmdbuf[i]);
		
	}
	printf("\n");

	for (i=0; i<sizeof(cmdbuf); i++)
	{
		USART_SendData(USART1, cmdbuf[i]);
		while (!(USART1->STS & USART_FLAG_TXE));
	}
	
}

void udf_Send_AARQ(uint8_t type)
{
	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x74, 0x03, 0x23, 0x13, 0x3F, 0xC9, 0xE6, 0xE6, 
	 0x00, 0x60, 0x66, 
	 0xA1, 0x09, 0x06, 0x07, 0x60, 0x85, 0x74, 0x05, 0x08, 0x01, 0x03, 
	 0xA6, 0x0A, 0x04, 0x08, 0x4D, 0x41,  0x4E, 0x01, 0x23, 0x45, 0x67, 0x89, 
	 0x8A, 0x02, 0x07, 0x80, 
	 0x8B, 0x07, 0x60, 0x85, 0x74, 0x05, 0x08, 0x02, 0x05, 0xAC,
	 
	 0x0A, 0x80, 0x08, 0xAE, 0x0E, 0x52, 0x87, 0x56, 0x52, 0x15, 
	 0xD2, 0xBE, 0x34, 0x04, 0x32, 0x21, 0x30, 0x30, 0x00, 0x00, 
	 0x00, 0x01, 0x01, 0x01, 0x10, 0xB5, 0x07, 0xE3, 0x86, 0xEB, 
	 0x00, 0x66, 0xF4, 0xFA, 0x0B, 0xDB, 0x14, 0x63, 0xB6, 0x69, 
	 0xFB, 0x00, 0x00, 0x06, 0x5F, 0x1F, 0x04, 0x00, 0x60, 0x1C,
	 
	 0x9F, 0x03, 0x00, 0x0F, 0xD9, 0xE6, 0x00, 0xBA, 0x44, 0x93, 
   0xC1, 0x5F, 0x17, 0xBE, 0x08, 0x50, 0xF3, 0x7E}; // 118B
	unsigned char no_en_aarq[]=
	{0x7E,0xA0,0x40,0x03,0x21,0x13,0x91,0xC4,0xE6,0xE6,0x00,0x60,0x32,
	 0xA1,0x09,0x06,0x07,0x60,0x85,0x74,0x05,0x08,0x01,0x01,
	 0xA6,0x0A,0x04,0x08,0x56,0x45,0x52,0x30,0x30,0x30,0x30,0x31,
	 0x8B,0x07,0x60,0x85,0x74,0x05,0x08,0x02,0x00,
	 0xBE,0x10,0x04,0x0E,0x01,0x00,0x00,0x00,0x06,0x5F,0x1F,0x04,0x00,0x00,0x10,0x14,0x03,0x00,
	 0x5D,0x67,0x7E
	};
  int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16,CRC_check;
	unsigned char ch;

  
	if(type==1/*get_id_done==0*/)							//verification_aarq
	{
		printf("\n\rSend_NO_EN_AARQ\n");
		
		crc16 = CRC_COMPUTE((char *)&no_en_aarq[1], 5);		
		no_en_aarq[6] = crc16 & 0xff;
		no_en_aarq[7] = (crc16 >> 8) & 0xff;
		crc16 = CRC_COMPUTE((char *)&no_en_aarq[1], 62);
		no_en_aarq[sizeof(no_en_aarq)-3] = crc16 & 0xff;
		no_en_aarq[sizeof(no_en_aarq)-2] = (crc16 >> 8) & 0xff;
		log_info("Send to Meter:");
		for (i=0; i<sizeof(no_en_aarq); i++)
		{	
			printf( "%02X ", no_en_aarq[i]);
			
		}
	
		printf("\n\r");

		for (i=0; i<sizeof(no_en_aarq); i++)
		{
			USART_SendData(USART1, no_en_aarq[i]);
			while (!(USART1->STS & USART_FLAG_TXE));
		}
	}
	else//if(type==2/*get_id_done==1*/)
	{
		if(type==2)
		{
			printf("\n\rEN_AARQ_M\n");
			cmdbuf[4] = 0x23;
		}
		else if(type==4)
		{
			printf("\n\rEN_AARQ_HAN\n\r");
			cmdbuf[4] = 0x27;
			cmdbuf[28] = 0x48;
			cmdbuf[29] = 0x41;
			cmdbuf[30] = 0x4E;
			cmdbuf[31] = 0x01;
			cmdbuf[32] = 0x21;
			cmdbuf[33] = 0xA8;
			cmdbuf[34] = 0x8C;
			cmdbuf[35] = 0x02;
			
			cmdbuf[53] = 0x8A;
			cmdbuf[54] = 0x34;
			cmdbuf[55] = 0x76;
			cmdbuf[56] = 0x22;
			cmdbuf[57] = 0x36;
			cmdbuf[58] = 0x5D;
			cmdbuf[59] = 0xB0;
			cmdbuf[60] = 0x91;
			/*cmdbuf[75]=0x91;
			cmdbuf[76]=0x2d;
			cmdbuf[77]=0x06;
			cmdbuf[78]=0x21;
			cmdbuf[79]=0xcc;
			cmdbuf[80]=0x0a;
			cmdbuf[81]=0x01;
			cmdbuf[82]=0xb2;
			cmdbuf[83]=0xcd;
			cmdbuf[84]=0x20;
			cmdbuf[85]=0xad;
			cmdbuf[86]=0x26;
			cmdbuf[87]=0x4a;
			cmdbuf[88]=0x63;
			cmdbuf[89]=0xfc;
			cmdbuf[90]=0x36;
			cmdbuf[91]=0x00;
			cmdbuf[92]=0x00;
			cmdbuf[93]=0x06;
			cmdbuf[94]=0x5f;
			cmdbuf[95]=0x1f;
			cmdbuf[96]=0x04;
			cmdbuf[97]=0x00;
			cmdbuf[98]=0x00;
			cmdbuf[99]=0x10;
			cmdbuf[100]=0x16;
			cmdbuf[101]=0x03;
			cmdbuf[102]=0x00;*/
			
			
		}
		CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
		cmdbuf [6] = CRC_check & 0xff;
		cmdbuf [7] = (CRC_check >> 8) & 0xff;
		// data encrypt
		if(type==2)
		{
		for (i=0; i<4; i++)
			tpc_c_iv[8+i] = cmdbuf[68+i];
		
		udf_AES_GCM_Encrypt(tpc_guk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[72], &cipher[0], &tag[0], 31, 17);
		}
		if(type==4)
		{
		for (i=0; i<4; i++)
			tpc_c_iv_h[8+i] = cmdbuf[68+i];
		
		udf_AES_GCM_Encrypt(tpc_guk, tpc_gcm_ak, tpc_c_iv_h, &cmdbuf[72], &cipher[0], &tag[0], 31, 17);
		}
		for (i=0; i<31; i++) // update cipher to buffer
			cmdbuf[72+i] = cipher[i];
	
		for (i=0; i<12; i++) // update tag to buffer
			cmdbuf[103+i] = tag[i];
	
		// CRC
		crc16=0xFFFF;
		for (i=1; i<sizeof(cmdbuf)-3; i++)
		{
			ch=cmdbuf[i];
			crc16=UpdateCRC16(crc16, ch);
		}
	
		crc16=~crc16;
		cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
		cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
		log_info("Send to Meter:");
		for (i=0; i<sizeof(cmdbuf); i++)
		{
			printf( "%02X ", cmdbuf[i]);
			
		}
		printf("\n\r");

		for (i=0; i<sizeof(cmdbuf); i++)
		{
			USART_SendData(USART1, cmdbuf[i]);
			while (!(USART1->STS & USART_FLAG_TXE));
		}
	}
}
int32_t udf_AES_KEK_Encrypt(void)
{
	//const uint8_t key_128[CRL_AES128_KEY]={0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xFF};  
//	const uint8_t key_128[CRL_AES128_KEY]={0xf5,0xc7,0xab,0xec,0x42,0x63,0xe0,0x6f,0xc6,0x5a,0x28,0x0d,0x0c,0xac,0x04,0x5a};  
	// Key to be wrapped (input)
	//const uint8_t kwrap_plaintext[CRL_AES128_KEY]={0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xFF};
//	const uint8_t kwrap_plaintext[CRL_AES128_KEY]={0xd0, 0xd1, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde, 0xdf};
	// IV ( NIST defined )
	const uint8_t kwrap_iv[CRL_AES_KWRAP_BLOCK]={0xA6,0xA6,0xA6,0xA6,0xA6,0xA6,0xA6,0xA6};
	//Output 
	uint8_t kwrap_output[CRL_AES128_KEY + 8]={0,};
	//uint8_t kek_chipher[24],kek_plaint[16];
	int32_t outSize, retval;  
	int32_t i;
	

	AESKWctx_stt KWctx_st; // The AES context    
	printf("KEK start\n\r"); 
	// Initialize Context Flag with default value  
	KWctx_st.mFlags = E_SK_DEFAULT;

	// Set key size to 16
	KWctx_st.mKeySize=CRL_AES128_KEY;
	printf("KEK_plaint: \n\r"); 
	for (i=0; i<16; i++)
	{
		
		printf( "%02X ", kek_plaint[i]);
		
	}
	printf("\n\r"); 
	
	// call init function
	retval = AES_KeyWrap_Encrypt_Init(&KWctx_st, tpc_mkey, kwrap_iv);
	if (retval != AES_SUCCESS)
	{  printf("1\n\r");  }

	// call append function, this will produce the output
	retval = AES_KeyWrap_Encrypt_Append(&KWctx_st, kek_plaint, CRL_AES128_KEY,  kwrap_output, &outSize);
	if (retval != AES_SUCCESS)
	{  printf("2\n\r"); }
	printf("KEK: \n\r"); 
	for (i=0; i<outSize; i++)
	{
		kek_chipher[i] = kwrap_output[i];
		printf( "%02X ", kwrap_output[i]);
		
	}


	printf("\n\r");
	printf("KEK_chipher: \n\r");
	for(i=0 ;i<24 ;i++)
	{
		printf( "%02X ", kek_chipher[i]);
		
	}
	printf("\n\r");
	// call final function
	retval += AES_KeyWrap_Encrypt_Finish(&KWctx_st, kwrap_output, &outSize);
	printf("KEK over\n\r"); 
	for (i=0; i<24; i++)
	{
		printf( "%02X ", kek_chipher[i]);
		
	}
	printf("\n\r");

	return 1;
}
int32_t udf_AES_KEK_Decrypt(void)
{
	//const uint8_t key_128[CRL_AES128_KEY]={0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xFF};  
//	const uint8_t key_128[CRL_AES128_KEY]={0xf5,0xc7,0xab,0xec,0x42,0x63,0xe0,0x6f,0xc6,0x5a,0x28,0x0d,0x0c,0xac,0x04,0x5a};  
	// Key to be wrapped (input)
	//const uint8_t kwrap_plaintext[CRL_AES128_KEY]={0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xFF};
//	const uint8_t kwrap_plaintext[CRL_AES128_KEY]={0xd0, 0xd1, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde, 0xdf};
	// IV ( NIST defined )
	const uint8_t kwrap_iv[CRL_AES_KWRAP_BLOCK]={0xA6,0xA6,0xA6,0xA6,0xA6,0xA6,0xA6,0xA6};
	//Output 
//	uint8_t kwrap_output[CRL_AES128_KEY + 8]={0,};
	//uint8_t kek_chipher[24],kek_plaint[16];
	int32_t outSize, retval;  
	int32_t i;
	

	AESKWctx_stt KWctx_st; // The AES context    
	printf("KEK start\n\r"); 
	// Initialize Context Flag with default value  
	KWctx_st.mFlags = E_SK_DEFAULT;

	// Set key size to 16
	KWctx_st.mKeySize=CRL_AES128_KEY;
  
	
	printf("KEK_chipher: \n\r");
	for(i=0 ;i<24 ;i++)
	{
		printf( "%02X ", kek_chipher[i]);
		
	}
	
	retval = AES_KeyWrap_Decrypt_Init(&KWctx_st, tpc_mkey, kwrap_iv);
	if (retval != AES_SUCCESS)
	{  printf("1\n\r");  }

	retval = AES_KeyWrap_Decrypt_Append(&KWctx_st, kek_chipher, 24,  kek_plaint, &outSize);
	if (retval != AES_SUCCESS)
	{  printf("2\n\r"); }

	printf("\n\rKEK_Dn: \n\r"); 
	for (i=0; i<outSize; i++)
	{
		printf( "%02X ", kek_plaint[i]);
		
	}
	printf("\n\r");
	// call final function
	retval += AES_KeyWrap_Decrypt_Finish(&KWctx_st, kek_chipher, &outSize);
	printf("KEK DN over\n\r"); 
	return 1;
}
int32_t udf_AES_GCM_Encrypt(uint8_t * gcm_ek, uint8_t * gcm_aad, uint8_t * gcm_iv, 
  uint8_t * gcm_pt, uint8_t * gcm_ct, uint8_t * gcm_tag, uint16_t gcm_ptlen, uint16_t gcm_aadlen)
{
  AESGCMctx_stt GCMctx_st;
  int32_t retval = AES_SUCCESS, outSize = 0;
	int32_t i;
	
  
  // Set default value for Flag
  GCMctx_st.mFlags = E_SK_DEFAULT;
  GCMctx_st.mTagSize = 12;
  GCMctx_st.mIvSize=12;
  GCMctx_st.mKeySize=CRL_AES128_KEY;
	printf("============= Encrypt =========================\r\n");
  // Initialize the context 
  retval = AES_GCM_Encrypt_Init(&GCMctx_st, gcm_ek, gcm_iv);
  if (retval != AES_SUCCESS)
  {
		printf("1 ");
		goto test_end;
	}
	if(LOGLEVEL2 == LOGLEVEL2OPEN) 
	{  
		printf("EK:\n");
		for (i=0; i<16; i++)
		{
			printf( "%02X ", gcm_ek[i]);
			
		}
		printf("\n");

		printf("IV:\n");
		for (i=0; i<12; i++)
		{
			printf( "%02X ", gcm_iv[i]);
			
		}
		printf("\n");

		printf("AAD:\n");
		for (i=0; i<gcm_aadlen; i++)
		{
			printf( "%02X ", gcm_aad[i]);
			
		}
		printf("\n");
	}

  // Process Header (data to be authenticated but NOT encrypted)
  retval = AES_GCM_Header_Append(&GCMctx_st, gcm_aad, gcm_aadlen);
  if (retval != AES_SUCCESS)
  {
		printf("2 ");
		goto test_end;
	}

	printf("Plain:\n");
	for (i=0; i<gcm_ptlen; i++)
	{
		printf( "%02X ", gcm_pt[i]);
		
	}
	printf("\n");
	
  // Process payload (data to be authenticated and encrypted)
  retval = AES_GCM_Encrypt_Append(&GCMctx_st, gcm_pt, gcm_ptlen, gcm_ct, &outSize);
  if (retval != AES_SUCCESS)
  {
		printf("3 ");
		goto test_end;
	}
	if(LOGLEVEL2 == LOGLEVEL2OPEN)
	{		
		printf("Cipher:\n");
		for (i=0; i<outSize; i++)
		{
			printf( "%02X ", gcm_ct[i]);
			
		}
		printf("\n");
	}
  // Generate the authentication TAG
  retval =  AES_GCM_Encrypt_Finish(&GCMctx_st, gcm_tag, &outSize);
  if (retval != AES_SUCCESS)
  {
		printf("4 ");
		goto test_end;
	}
	if(LOGLEVEL2 == LOGLEVEL2OPEN)
	{
		printf("Tag:\n");
		for (i=0; i<outSize; i++)
		{
			printf( "%02X ", gcm_tag[i]);
			
		}
		printf("\n");
	}
	printf("=============================================\r\n");

test_end:
	if (retval != AES_SUCCESS && retval != AUTHENTICATION_SUCCESSFUL)
	{
		if(LOGLEVEL2 == LOGLEVEL2OPEN)
			printf( "ERROR(%d)!\n\r", retval);
		
	}
	else
		printf("\n");
		
	return retval;
}

int32_t udf_AES_GCM_Decrypt(uint8_t * gcm_ek, uint8_t * gcm_aad, uint8_t * gcm_iv, 
  uint8_t * gcm_ct, uint8_t * gcm_tag, uint8_t * gcm_pt, uint16_t gcm_ctlen, uint16_t gcm_aadlen)
{
  AESGCMctx_stt GCMctx_st;
  int32_t retval = AES_SUCCESS, outSize = 0;
	int32_t i;
	
  
  // Set default value for Flag
  GCMctx_st.mFlags = E_SK_DEFAULT;
  GCMctx_st.mTagSize = 12;
  GCMctx_st.mIvSize=12;
  GCMctx_st.mKeySize=CRL_AES128_KEY;

  // Initialize the context 
  retval = AES_GCM_Encrypt_Init(&GCMctx_st, gcm_ek, gcm_iv);
  if (retval != AES_SUCCESS)
  {
		printf("1 ");
		goto test_end;
	}
	
	// (GCM has the same Key Schedule for encryption and decryption)
  GCMctx_st.mFlags = E_SK_DONT_PERFORM_KEY_SCHEDULE;
  GCMctx_st.pmTag = gcm_tag;
	
	printf("============= Decrypt =========================\r\n");
	// Init
  retval = AES_GCM_Decrypt_Init(&GCMctx_st, gcm_ek, gcm_iv);
  if (retval != AES_SUCCESS)
  {
		printf("5 ");
		goto test_end;
	}

	// Process Header
  retval |= AES_GCM_Header_Append(&GCMctx_st, gcm_aad, gcm_aadlen);
  if (retval != AES_SUCCESS)
  {
		printf("6 ");
		goto test_end;
	}
	if(LOGLEVEL2 == LOGLEVEL2OPEN)
	{
		printf("Cipher:\n");
		for (i=0; i<gcm_ctlen; i++)
		{
			printf( "%02X ", gcm_ct[i]);
			
		}
		printf("\n");
	}
  // Decrypt Payload
  retval |= AES_GCM_Decrypt_Append(&GCMctx_st, gcm_ct, gcm_ctlen, gcm_pt, &outSize);
  if (retval != AES_SUCCESS) // (AES_SUCCESS is defined to 0)
  {
		printf("7 ");
		goto test_end;
	}
	
	printf("Plain:\n");
	for (i=0; i<outSize; i++)
	{
		printf( "%02X ", gcm_pt[i]);
		
	}
	printf("\n");
	
  retval = AES_GCM_Decrypt_Finish(&GCMctx_st, NULL, &outSize);
  if (retval != AUTHENTICATION_SUCCESSFUL) // (AES_SUCCESS is defined to 0)
  {
		if(LOGLEVEL2 == LOGLEVEL2OPEN)
			printf("8 ");
		goto test_end;
	}

test_end:
	if (retval != AES_SUCCESS && retval != AUTHENTICATION_SUCCESSFUL)
	{
		if(LOGLEVEL2 == LOGLEVEL2OPEN)
			printf( "ERROR(%d)!\n", retval);		
	}
	else
	{
		
	}
	if(LOGLEVEL2 == LOGLEVEL2OPEN)
	{
		printf("EK:\n");
		for (i=0; i<16; i++)
		{
			printf( "%02X ", gcm_ek[i]);
			
		}
		printf("\n");
	
		printf("IV:\n");
		for (i=0; i<12; i++)
		{
			printf( "%02X ", gcm_iv[i]);
			
		}
		printf("\n");
	
		printf("AAD:\n");
		for (i=0; i<gcm_aadlen; i++)
		{
			printf( "%02X ", gcm_aad[i]);
			
		}
		printf("\n");
	
		printf("Tag:\n");
		for (i=0; i<12; i++)
		{
			printf( "%02X ", gcm_tag[i]);
			
		}
		printf("\n");
	}
	printf("=============================================\r\n");
	return retval;
}


void udf_Management_Client(uint8_t type)
{
unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x3F, 0x03, 0x23, 0x13, 0x9D, 0x1F, 0xE6, 0xE6, //0~9
	 0x00, 0xCB, 0x31, 0x30, 0x00, 0x00, 0x00, 0x03, //10~17
	 0xC3, 0x01, 0x41, //18~20
	 0x00, 0x0F, 0x00, 0x00, 0x28, 0x00, 0x02, 0xFF, 0x01, 0x01, //21~30
	 0x09, 0x11, 0x10, 0x00, 0x00, 0x00, 0x02, 0xF9, 0x20, 0x62, 0xB8, 0x99, 0xF5, 0xA4, 0x0A, 0x4E, 0xCF, 0xC2, 0x8A,//31~49
   0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, 0xE3, //tag
	 0x1E, 0x7E}; // 46B
	
  int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16,CRC_check;
	unsigned char ch;
	ic_count = 4;

	printf("\n\rManagement Client\n\r");
	CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
	cmdbuf [6] = CRC_check & 0xff;
	cmdbuf [7] = (CRC_check >> 8) & 0xff; 
	// get GMAC tag
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[34+i];
	
	udf_AES_GCM_Encrypt(tpc_guk, tpc_gmac_ak, tpc_c_iv, &cmdbuf[0], &cipher[0], &tag[0], 0, 25);
	
	for (i=0; i<12; i++) // update GMAC tag to buffer
		cmdbuf[38+i] = tag[i];	

	// data encrypt
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_guk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], 32, 17);
	
	for (i=0; i<32; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[50+i] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	printf( "%02X ", cmdbuf[i]);
    
	}
	printf("\n\r");

	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	USART_SendData(USART1, cmdbuf[i]);
    while (!(USART1->STS & USART_FLAG_TXE));
	}
}
void udf_Han_Client(void)
{
	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x3F, 0x03, 0x27, 0x13, 0x9D, 0x1F, 0xE6, 0xE6, //0~9
	 0x00, 0xCB, 0x31, 0x30, 0x00, 0x00, 0x00, 0x02, //10~17
	 0xC3, 0x01, 0x41, //18~20
	 0x00, 0x0F, 0x00, 0x00, 0x28, 0x00, 0x04, 0xFF, 0x01, 0x01, //21~30
	 0x09, 0x11, 0x10, 0x00, 0x00, 0x00, 0x01, 0xF9, 0x20, 0x62, 0xB8, 0x99, 0xF5, 0xA4, 0x0A, 0x4E, 0xCF, 0xC2, 0x8A,//31~49
   0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, 0xE3, //tag
	 0x1E, 0x7E}; // 46B

  int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16,CRC_check;
	unsigned char ch;
	ic_count = 2;

	printf("\nHAN_Clinet\n\r");
	CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
	cmdbuf [6] = CRC_check & 0xff;
	cmdbuf [7] = (CRC_check >> 8) & 0xff; 
	// get GMAC tag
	for (i=0; i<4; i++)
		tpc_c_iv_h[8+i] = cmdbuf[34+i];
	
	udf_AES_GCM_Encrypt(tpc_guk, tpc_gmac_ak, tpc_c_iv_h, &cmdbuf[0], &cipher[0], &tag[0], 0, 25);
	
	for (i=0; i<12; i++) // update GMAC tag to buffer
		cmdbuf[38+i] = tag[i];	

	// data encrypt
	for (i=0; i<4; i++)
		tpc_c_iv_h[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_guk, tpc_gcm_ak, tpc_c_iv_h, &cmdbuf[18], &cipher[0], &tag[0], 32, 17);
	
	for (i=0; i<32; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[50+i] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	printf("%02X " , cmdbuf[i]);
    
	}
	printf("\n\r");

	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	USART_SendData(USART1, cmdbuf[i]);
    while (!(USART1->STS & USART_FLAG_TXE));
	}
}
void udf_get(unsigned char *octet_data, uint16_t ic_index, uint16_t datalen)
{
	unsigned char cmdbuf[200]=
	{	0x7E, 0xA0, 0x2C, 0x03, 0x23, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, 
		0x00, 0xD0, 0x18, 0x30, 0x00, 0x00, 0x00, 0x05, 0xC0, 0x01, 
		0x42, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x02, 
		0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 
		0x66, 0xF2, 0x12, 0xE3, 0x1E, 0x7E}; // 69B
	
  int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;
	uint16_t CRC_check;
	 
	 for(i = 0; i< datalen; i++)
		cmdbuf[21+i] = octet_data[i];
	 
	 cmdbuf[2] = datalen+30+2;//A`ao=icc+20+tag12
	 cmdbuf[12] =datalen+20-2; 

	  CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
		cmdbuf [6] = CRC_check & 0xff;
		cmdbuf [7] = (CRC_check >> 8) & 0xff;
	// update buffer
	cmdbuf[16] = (ic_index>>8) &0xFF;
	cmdbuf[17] = ic_index &0xFF;
	
	cmdbuf[20] = ((ic_index -3) %0x40) +0x40;
	

	// data encrypt
	pt_len=cmdbuf[12]-17;
	
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
	
	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<cmdbuf[2]-1; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[cmdbuf[2]-1] = crc16 &0xFF;
	cmdbuf[cmdbuf[2]] = (crc16 >>8) &0xFF;
  cmdbuf[cmdbuf[2]+1] = 0x7E;  //end flag	
	log_info("Send to Meter:");	
	for (i=0; i<cmdbuf[2]+2; i++)
	{
  	printf( "%02X ", cmdbuf[i]);
    
	}
	printf("\n\r");

	for (i=0; i<cmdbuf[2]+2; i++)
	{
  	USART_SendData(USART1, cmdbuf[i]);
    while (!(USART1->STS & USART_FLAG_TXE));
	}	
}
void udf_Get_Resume(uint16_t index) //再度續傳之封包加密
{
	int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;
	
	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x26, 0x03, 0x23, 0x13, 0x5F, 0x25, 0xE6, 0xE6, //7E A0 26 03 23 13 5F 25 E6 E6 00 D0 18
	 0x00, 0xD0, 0x18, 0x30, 
	 0x00, 0x00, 0x00, 0x05,
	 0xC0, 0x02, 0x44, 
	 0x00, 0x00, 0x00, 0x01, 
	 0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, //tag 
	 0xE3, 0x1E, 0x7E}; // 46B
	
	cmdbuf[23] = index>>8 &0xFF;
	cmdbuf[24] = index &0xFF;
	
	// update buffer
	cmdbuf[16] = (ic_count>>8) &0xFF;
	cmdbuf[17] = ic_count &0xFF;
	
	cmdbuf[20] = ((ic_count -3) %0x40) +0x40;
	
//	for (i=0; i<10; i++)
//		cmdbuf[21+i] = obis_data[i];

	// data encrypt
	pt_len=cmdbuf[12]-17;
	
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
	
	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		printf( "%02X ", cmdbuf[i]);
		
	}
	printf("\n\r");
	
	
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		USART_SendData(USART1, cmdbuf[i]);
		while (!(USART1->STS & USART_FLAG_TXE));
	}
}
void udf_Action_Request(unsigned char *octet_data, uint16_t ic_index, uint16_t datalen)
{
	unsigned char cmdbuf[200]=
	{	0x7E, 0xA0, 0x2C, 0x03, 0x23, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, 
		0x00, 0xD3, 0x18, 0x30, 0x00, 0x00, 0x00, 0x05, 0xC3, 0x01, 
		0x42, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x02, 
		0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 
		0x66, 0xF2, 0x12, 0xE3, 0x1E, 0x7E}; // 69B
	
  int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;
	uint16_t CRC_check;
	 
	 for(i = 0; i< datalen; i++)
		cmdbuf[21+i] = octet_data[i];
	 
	 cmdbuf[2] = datalen+30+2;//A`ao=icc+20+tag12
	 cmdbuf[12] =datalen+20-2; 

	  CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
		cmdbuf [6] = CRC_check & 0xff;
		cmdbuf [7] = (CRC_check >> 8) & 0xff;
	// update buffer
	cmdbuf[16] = (ic_index>>8) &0xFF;
	cmdbuf[17] = ic_index &0xFF;
	
	cmdbuf[20] = ((ic_index -3) %0x40) +0x40;
	

	// data encrypt
	pt_len=cmdbuf[12]-17;
	
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
	
	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<cmdbuf[2]-1; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[cmdbuf[2]-1] = crc16 &0xFF;
	cmdbuf[cmdbuf[2]] = (crc16 >>8) &0xFF;
  cmdbuf[cmdbuf[2]+1] = 0x7E;  //end flag		
	log_info("Send to Meter:");	
	for (i=0; i<cmdbuf[2]+2; i++)
	{
  	printf( "%02X ", cmdbuf[i]);
    
	}
	printf("\n\r");

	for (i=0; i<cmdbuf[2]+2; i++)
	{
  	USART_SendData(USART1, cmdbuf[i]);
    while (!(USART1->STS & USART_FLAG_TXE));
	}	

}
void udf_get_test(unsigned char *obis_data, uint8_t source)
{
	int i=0;
	
	for (i=0; i<10; i++)
	{
		printf( "%02X ", *(obis_data+i));
		
	}
	printf("\n\r");
	udf_GetData_Request(obis_data, ic_count, source);
}
void udf_get_noEn(unsigned char *obis_data)
{
		uint16_t CRC_check;
		unsigned char cmdbuf[]=
		{0x7E, 0xA0, 0x19, 0x03, 0x21, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, //[0-9]
		 0x00, 0xC0, 0x01, 0x42, 
		 0x00, 0x07, 0x01, 0x00, 0x63, 0x01, 0x00, 0xFF, 0x02, 0x01, 
		 0x01, 0x02, 
		 0x7E, /*
		 0x02, 0x04, //[34-35]
		 0x12, 0x00, 0x08, //[36-38]
		 0x09, 0x06, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x0F, 0x02, 0x12, 0x00, 0x00, //[39-51]
		 0x09, 0x0C, 0x07, 0xE1, 0x07, 0x15, 0x05, 0x07, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, //[52-65]
		 0x09, 0x0C, 0x07, 0xE1, 0x07, 0x15, 0x05, 0x08, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, //[66-79]
		 0x01, 0x00, //[80-81]
		 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, 0x12,
		 0xE3, 0x1E, 0x7E*/};
		int i;
		

	
		for (i=0; i<10; i++)
		{
			printf( "%02X ", *(obis_data+i));
			
		}
		printf("\n");
		
		
		CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
		cmdbuf [6] = CRC_check & 0xff;
		cmdbuf [7] = (CRC_check >> 8) & 0xff;
		
		for(i=0; i<10; i++)
			cmdbuf[14+i] = *(obis_data+i);
		
		CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],23);
		cmdbuf [24] = CRC_check & 0xff;
		cmdbuf [25] = (CRC_check >> 8) & 0xff;
		log_info("Send to Meter:");
		for (i=0; i<27; i++)
		{
			printf( "%02X ", cmdbuf[i]);
			
		}
		printf("\n");
		
		
		for (i=0; i<27; i++)
		{
			USART_SendData(USART1, cmdbuf[i]);
			while (!(USART1->STS & USART_FLAG_TXE));
		}
}
void udf_Get_Time(void)
{
	unsigned char obis_data[]=
	{0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x02, 0x00};
	
	gettime_flag=1;
  printf("\n\rGET: Time\n\r");
	udf_GetData_Request(obis_data, ic_count,1);
}

void udf_ID_Info(uint8_t id_p)
{
	unsigned char obis_data[]=
		{0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x02, 0x00};

	obis_data[6] = id_p;
	
	if (id_p == 0)
		printf("\n\rGET: District ID\n\r");
	else if (id_p == 1)
		printf("\n\rGET: Customer ID\n\r");
	else
		printf("\n\rGET: Meter ID\n\r");
		
	udf_GetData_Request(obis_data, ic_count,1);
}

void udf_SetTime_Request(uint8_t * octet_data, uint16_t ic_index)
{
	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x39, 0x03, 0x23, 0x13, 0x07, 0x54, 0xE6, 0xE6, 
	 0x00, 0xD1, 0x2B, 0x30, 0x00, 0x00, 0x00, 0x7F, 0xC1, 0x01, 
	 0x7C, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x02, 
	 0x00, 0x19, 0x07, 0xE1, 0x06, 0x02, 0x05, 0x0E, 0x0E, 0x3A, 
   0x11, 0x00, 0x00, 0x00, 0xDB, 0x01, 0xDA, 0x69, 0x64, 0xB3, 
   0xCA, 0x33, 0xB1, 0x2D, 0x67, 0x7B, 0xAC, 0x7F, 0x7E}; // 59B
	
  int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;
	
	// update buffer
	cmdbuf[16] = (ic_index>>8) &0xFF;
	cmdbuf[17] = ic_index &0xFF;
	
	cmdbuf[20] = ((ic_index -3) %0x40) +0x40;
	
	for (i=0; i<12; i++)
		cmdbuf[32+i] = octet_data[i];

	// data encrypt
	pt_len=cmdbuf[12]-17;
	
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
	
	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	printf( "%02X ", cmdbuf[i]);
    
	}
	printf("\n\r");

	for (i=0; i<sizeof(cmdbuf); i++)
	{
  	USART_SendData(USART1, cmdbuf[i]);
    while (!(USART1->STS & USART_FLAG_TXE));
	}
}

void udf_Set_Time(void)
{
	unsigned char octet_data[]=
		{0x07, 0xE1, 0x06, 0x18, 0x06, 0x0E, 0x28, 0x00, 0xFF, 0x80, 0x00, 0x00};
	uint8_t i=0;
//	////////////////////////////////////////time轉換+13小時////////////////////////////////////////
//	struct tm *p;
//	uint64_t timep;

//	timep=SF2000;
//	p=localtime(&timep);
//	p->tm_year = (uart_read_data2[23] *256 +uart_read_data2[24]) -1900; // from 1900
//	p->tm_mon  = uart_read_data2[25] -1;	// 0 ~ 11
//	p->tm_mday = uart_read_data2[26];
//		
//	if (uart_read_data2[27] == 7)
//		p->tm_wday = 0;
//	else
//		p->tm_wday = uart_read_data2[27];
//			
//	p->tm_hour = uart_read_data2[28];
//	p->tm_min  = uart_read_data2[29];
//	p->tm_sec  = uart_read_data2[30];
//  timep=mktime(p);
//  timep=timep+46800;					//+13hour
//	
//	p=localtime(&timep);
//	uart_read_data2[23] = (p->tm_year+1900) >>8 &0xff;
//	uart_read_data2[24] = p->tm_year+1900;
//	uart_read_data2[25] = p->tm_mon+1;
//	uart_read_data2[26] = p->tm_mday;
//	
//	if (p->tm_wday == 0)
//		uart_read_data2[27] = 7;
//	else
//		uart_read_data2[27] = p->tm_wday ;
//	
//	uart_read_data2[28] = p->tm_hour; 
//	uart_read_data2[29] = p->tm_min;
//	uart_read_data2[30] = p->tm_sec;	
//	////////////////////////////////time轉換結束並update_RTC///////////////////////////////////////////////////////
//	udf_Refresh_RTC(p, 3);
//	/////////////////////////////////////////////////////////////////////////////////////////////////////
	for(i=0;i<12;i++)	
		octet_data[i] = uart_read_data2[i+23];
	
	octet_data[8]=0xFF;
	octet_data[9]=0x80;
  printf("\n\rSET: Time\n\r");
	udf_SetTime_Request(octet_data, ic_count);
}
uint8_t Check_Times(uint8_t *pt)
{
    uint8_t rtcbuf[8];
    uint64_t meterTime, rtcTime;
    CustomTm tblock = {0};
    uint64_t timep = 1000000000;

    custom_localtime(timep, &tblock);

    udf_Read_RTC_Buff(&rtcbuf[0]);

    tblock.tm_year = rtcbuf[6] + 100; 
    tblock.tm_mon = rtcbuf[5] - 1; // 0 ~ 11
    tblock.tm_mday = rtcbuf[4];
    tblock.tm_wday = rtcbuf[3];
    tblock.tm_hour = rtcbuf[2];
    tblock.tm_min = rtcbuf[1];
    tblock.tm_sec = rtcbuf[0];
    rtcTime = mktime64(&tblock);
    printf("rtcyear=%02d\n\r", rtcbuf[6] + 2000);

    printf("rtcyear=%02d\n\r", tblock.tm_year + 1900);

    printf("rtcmon=%02d\n\r", tblock.tm_mon + 1);

    printf("rtcday=%02d\n\r", tblock.tm_mday);

    printf("rtchour=%02d\n\r", tblock.tm_hour);

    printf("rtcmin=%02d\n\r", tblock.tm_min);

    printf("rtcsec=%02d\n\r", tblock.tm_sec);

    printf("rtcTime=%llu\n\r", rtcTime);

    //////////////// ???? meterTime ???? ////////////////
    tblock.tm_year = (pt[5] * 256 + pt[6]) - 1900; // from 1900
    tblock.tm_mon = pt[7] - 1; // 0 ~ 11
    tblock.tm_mday = pt[8];

    if (pt[9] == 7)
        tblock.tm_wday = 0;
    else
        tblock.tm_wday = pt[9];

    tblock.tm_hour = pt[10];
    tblock.tm_min = pt[11];
    tblock.tm_sec = pt[12];
    meterTime = mktime64(&tblock);

    printf("meteryear=%02d\n\r", tblock.tm_year + 1900);

    printf("metermon=%02d\n\r", tblock.tm_mon + 1);

    printf("metermday=%02d\n\r", tblock.tm_mday);

    printf("meterhour=%02d\n\r", tblock.tm_hour);

    printf("metermin=%02d\n\r", tblock.tm_min);

    printf("metersec=%02d\n\r", tblock.tm_sec);

    printf("meterTime=%llu\n\r", meterTime);

    printf("[rtcTime - meterTime]=%lld\n\r", rtcTime - meterTime);

    printf("[meterTime - rtcTime]=%lld\n\r", meterTime - rtcTime);

    if (abs(rtcTime - meterTime) > 60)
    {
        printf("ChangeTime\n\r");
        return 1;
    }
    else
    {
        printf("noChangeTime\n\r");
        return 0;
    }
}

void udf_Poll_Set_Time(void)
{
	unsigned char octet_data[]=
		{0x07, 0xE1, 0x06, 0x18, 0x06, 0x0E, 0x28, 0x00, 0xFF, 0x80, 0x00, 0x00};
	uint8_t i=0;
	uint8_t rtcbuf[8];
  udf_Read_RTC_Buff(&rtcbuf[0]);
  rtcbuf[6] = rtcbuf[6] + 0xD0;

	for(i=1;i<8;i++)	
		octet_data[i] = rtcbuf[7-i];
	
	
  printf("\n\rSET: Time\n\r");
	udf_SetTime_Request(octet_data, ic_count);
}








void udf_GetData_Request(uint8_t * obis_data, uint16_t ic_index, uint8_t source)
{
	if(obis_data[0] == 0x01 && obis_data[1] == 0x07 && obis_data[2] == 0x01 && 
     obis_data[3] == 0x00 && obis_data[4] == 0x63 && obis_data[5] == 0x01 && 
		 obis_data[6] == 0x00 && obis_data[7] == 0xFF && obis_data[8] == 0x02 && 
		 obis_data[9] == 0x00)  //第一位為了辨識原為0x00改為0x01
	{
		uint16_t CRC_check;
		unsigned char cmdbuf[]=
		{0x7E, 0xA0, 0x5F, 0x03, 0x23, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, //[0-9]
		 0x00, 0xD0, 0x51, 0x30, 0x00, 0x00, 0x00, 0x05, //[10-17]
		 0xC0, 0x01, 0x42, 0x00, //[18-21]
		 0x07, 0x01, 0x00, 0x63, 0x01, 0x00, 0xFF, 0x02, //[22-29]
		 0x01, 0x01, //[30-31]
		 0x02, 0x04, //[32-33]
		 0x02, 0x04, //[34-35]
		 0x12, 0x00, 0x08, //[36-38]
		 0x09, 0x06, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x0F, 0x02, 0x12, 0x00, 0x00, //[39-51]
		 0x09, 0x0C, 0x07, 0xE1, 0x07, 0x15, 0x05, 0x07, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, //[52-65]
		 0x09, 0x0C, 0x07, 0xE1, 0x07, 0x15, 0x05, 0x08, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, //[66-79]
		 0x01, 0x00, //[80-81]
		 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, 0x12,
		 0xE3, 0x1E, 0x7E};
		int i;
		
		unsigned char cipher[128], tag[16];
		unsigned short crc16;
		unsigned char ch;
		uint8_t pt_len;
		
		if(source == 1)
			cmdbuf[4] = 0x23;
		if(source == 2)
			cmdbuf[4] = 0x27;
		
		CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
		cmdbuf [6] = CRC_check & 0xff;
		cmdbuf [7] = (CRC_check >> 8) & 0xff;
		
		
		// update buffer
		cmdbuf[16] = (ic_index>>8) &0xFF;
		cmdbuf[17] = ic_index &0xFF;
		
		cmdbuf[20] = ((ic_index -3) %0x40) +0x40;
		
		//uart_read_data2[44]
		
		for(i = 0;i <= 7;i++) //修改日期配合FDM
		{
			cmdbuf[i + 54] = uart_read_data2[44+i];
			cmdbuf[i + 68] = uart_read_data2[58+i];
		}

		// data encrypt
		pt_len=cmdbuf[12]-17;
		if(source == 1)	//M_GET
		{	
			for (i=0; i<4; i++)
				tpc_c_iv[8+i] = cmdbuf[14+i];
			
			udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
		}
		if(source == 2)	//HAN_GET
		{	
			for (i=0; i<4; i++)
				tpc_c_iv_h[8+i] = cmdbuf[14+i];
			
			udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv_h, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
		}
		for (i=0; i<pt_len; i++) // update cipher to buffer
			cmdbuf[18+i] = cipher[i];
		
		for (i=0; i<12; i++) // update tag to buffer
			cmdbuf[18+pt_len+i] = tag[i];
		
		// CRC
		crc16=0xFFFF;
		for (i=1; i<sizeof(cmdbuf)-3; i++)
		{
			ch=cmdbuf[i];
			crc16=UpdateCRC16(crc16, ch);
		}
		
		crc16=~crc16;
		cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
		cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
		log_info("Send to Meter:");
		for (i=0; i<sizeof(cmdbuf); i++)
		{
			printf( "%02X ", cmdbuf[i]);
			
		}
		printf("\n\r");
		
		
		for (i=0; i<sizeof(cmdbuf); i++)
		{
			USART_SendData(USART1, cmdbuf[i]);
			while (!(USART1->STS & USART_FLAG_TXE));
		}
	}
	else
	{
		unsigned char cmdbuf[]=
		{0x7E, 0xA0, 0x2C, 0x03, 0x23, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, 
		 0x00, 0xD0, 0x1E, 0x30, 0x00, 0x00, 0x00, 0x05, 0xC0, 0x01, 
		 0x42, 0x00, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x02, 
		 0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 
		 0x66, 0xF2, 0x12, 0xE3, 0x1E, 0x7E}; // 46B
		
		int i;
		
		unsigned char cipher[128], tag[16];
		unsigned short crc16,CRC_check;
		unsigned char ch;
		uint8_t pt_len;
		if(source == 1)
			cmdbuf[4] = 0x23;
		else if(source == 2)
			cmdbuf[4] = 0x27;
		
		
		CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
		cmdbuf [6] = CRC_check & 0xff;
		cmdbuf [7] = (CRC_check >> 8) & 0xff;
		
		// update buffer
		cmdbuf[16] = (ic_index>>8) &0xFF;
		cmdbuf[17] = ic_index &0xFF;
		
		cmdbuf[20] = ((ic_index -3) %0x40) +0x40;
		
		for (i=0; i<10; i++)
			cmdbuf[21+i] = obis_data[i];

		// data encrypt
		pt_len=cmdbuf[12]-17;
		
		if(source == 1)	//M_GET
		{	
			for (i=0; i<4; i++)
				tpc_c_iv[8+i] = cmdbuf[14+i];
			
			udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
		}
		if(source == 2)	//HAN_GET
		{	
			for (i=0; i<4; i++)
				tpc_c_iv_h[8+i] = cmdbuf[14+i];
			
			udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv_h, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
		}
		
		for (i=0; i<pt_len; i++) // update cipher to buffer
			cmdbuf[18+i] = cipher[i];
		
		for (i=0; i<12; i++) // update tag to buffer
			cmdbuf[18+pt_len+i] = tag[i];
		
		// CRC
		crc16=0xFFFF;
		for (i=1; i<sizeof(cmdbuf)-3; i++)
		{
			ch=cmdbuf[i];
			crc16=UpdateCRC16(crc16, ch);
		}
		
		crc16=~crc16;
		cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
		cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
		log_info("Send to Meter:");
		for (i=0; i<sizeof(cmdbuf); i++)
		{
			printf( "%02X ", cmdbuf[i]);
			
		}
		printf("\n\r");
		
		
		for (i=0; i<sizeof(cmdbuf); i++)
		{
			USART_SendData(USART1, cmdbuf[i]);
			while (!(USART1->STS & USART_FLAG_TXE));
		}
	}
}

// index:
// 1 - Update Extern RTC
// 2 - Update LSE RTC
// 3 - Update Extern RTC + LSE RTC
void udf_Refresh_RTC(struct tm *p, int index)
{
#if 0 // for arter
//  RTC_InitTypeDef  RTC_InitStructure;
//	RTC_TimeTypeDef  RTC_TimeStructure;
//	RTC_DateTypeDef  RTC_DateStructure;
	uint8_t eepbuf[8];
//	RTC_TimeTypeDef rtc_time;

	printf("Refresh RTC\n\r");
	
	// Extern RTC
  if (index &0x01)
	{
		eepbuf[6]=udf_HEX_to_BCD((p->tm_year -100) &0xff);
		eepbuf[5]=udf_HEX_to_BCD((p->tm_mon +1) &0xff);
		eepbuf[4]=udf_HEX_to_BCD(p->tm_mday &0xff);

		if (p->tm_wday == 0)
			eepbuf[3]=udf_HEX_to_BCD(7);
		else
			eepbuf[3]=udf_HEX_to_BCD(p->tm_wday &0xff);

		eepbuf[2]=udf_HEX_to_BCD(p->tm_hour &0xff);
		eepbuf[1]=udf_HEX_to_BCD(p->tm_min &0xff);
		eepbuf[0]=udf_HEX_to_BCD(p->tm_sec &0xff);

		udf_EEP_BufferWrite(RTC_T00_SEL, 0, &eepbuf[0], 7);
	}
	
	// LSE RTC
//	if ((index >> 1) &0x01)
//	{
//		RTC_WriteProtectionCmd(DISABLE);
//		RTC_EnterInitMode();
//		
//		RTC_InitStructure.RTC_HourFormat = RTC_HourFormat_24;
//		RTC_InitStructure.RTC_AsynchPrediv = RTC_AP;
//		RTC_InitStructure.RTC_SynchPrediv  = RTC_SP;
//		RTC_Init(&RTC_InitStructure);

//		RTC_DateStructure.RTC_Year  = (p->tm_year -100) &0xff;
//		RTC_DateStructure.RTC_Month = (p->tm_mon +1) &0xff;
//		RTC_DateStructure.RTC_Date  = p->tm_mday &0xff;
//		
//		if (p->tm_wday == 0)
//			RTC_DateStructure.RTC_WeekDay = RTC_Weekday_Sunday;
//		else
//			RTC_DateStructure.RTC_WeekDay = p->tm_wday &0xff;
//			
//		RTC_SetDate(RTC_Format_BIN,&RTC_DateStructure);

//		RTC_TimeStructure.RTC_Hours   = p->tm_hour &0xff;
//		RTC_TimeStructure.RTC_Minutes = p->tm_min &0xff;
//		RTC_TimeStructure.RTC_Seconds = p->tm_sec &0xff;
//		RTC_TimeStructure.RTC_H12 = RTC_H12_AM;
//		RTC_SetTime(RTC_Format_BIN,&RTC_TimeStructure);
//		
//		RTC_ExitInitMode();
//		RTC_WriteProtectionCmd(ENABLE);
//	}
	
	// test data sync
//	testcnt=0;
//	
//	udf_EEP_BufferRead(RTC_T00_SEL, 0, &eepbuf[0], 7); // get extern rtc datetime
//	ext_rtc_new = ext_rtc_old = eepbuf[0];

//	RTC_GetTime(RTC_Format_BIN, &rtc_time); // get lse rtc datetime
//	lse_rtc_new = lse_rtc_old = rtc_time.RTC_Seconds;
#endif
}

void udf_Read_RTC_Buff(uint8_t *rtcbuf)
{
#if 0 // for artter	
	//RTC_DateTypeDef rtc_date;
  //RTC_TimeTypeDef rtc_time;
	uint8_t eepbuf[8];
	
	//if (ext_rtc_flag == 0)
//	if (meter_clock_sync == 1)
//	{
//		RTC_GetDate(RTC_Format_BIN,&rtc_date); 
//		RTC_GetTime(RTC_Format_BIN,&rtc_time);
//			
//		rtcbuf[6] = rtc_date.RTC_Year;
//		rtcbuf[5] = rtc_date.RTC_Month;
//		rtcbuf[4] = rtc_date.RTC_Date;
//		rtcbuf[3] = rtc_date.RTC_WeekDay;
//		rtcbuf[2] = rtc_time.RTC_Hours;
//		rtcbuf[1] = rtc_time.RTC_Minutes;
//		rtcbuf[0] = rtc_time.RTC_Seconds;
//	}
//	else
	{
		udf_EEP_BufferRead(RTC_T00_SEL, 0, &eepbuf[0], 8);
		rtcbuf[7] = udf_BCD_to_HEX(eepbuf[7]);
		rtcbuf[6] = udf_BCD_to_HEX(eepbuf[6]);
		rtcbuf[5] = udf_BCD_to_HEX(eepbuf[5] &0x1f);
		rtcbuf[4] = udf_BCD_to_HEX(eepbuf[4] &0x3f);
		rtcbuf[3] = eepbuf[3] &0xf;
		rtcbuf[2] = udf_BCD_to_HEX(eepbuf[2] &0x3f);
		rtcbuf[1] = udf_BCD_to_HEX(eepbuf[1] &0x7f);
		rtcbuf[0] = udf_BCD_to_HEX(eepbuf[0] &0x7f);
	}
#endif	
}

#if 0 // for arter
void write_stm32_eeprom(uint64_t address, uint16_t data)
{
  if(IS_FLASH_DATA_ADDRESS(address))
  {
    FLASH_Unlock();
    while(FLASH_GetStatus()!=FLASH_COMPLETE);
    DATA_EEPROM_ProgramHalfWord(address, data);
    FLASH_Lock();
  }
}
#endif
#if 0 // for arter
uint16_t read_stm32_eeprom(uint64_t address)
{
  uint16_t tmp=0;
	
  if(IS_FLASH_DATA_ADDRESS(address))
  {
    FLASH_Unlock();
    while(FLASH_GetStatus()==FLASH_BUSY);
    tmp=*(__IO uint8_t*)address;
    FLASH_Lock();
  }
	
  return tmp;
}
#endif

void RTC_NVIC_Config(void)
{
	NVIC_InitType NVIC_InitStruct;
	
	NVIC_InitStruct.NVIC_IRQChannel = RTC_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 7;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 7;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStruct);
}

void LSE_Enable(void)
{
	// Enable PWR and BKP clocks
	RCC_APB1PeriphClockCmd(RCC_APB1PERIPH_PWR | RCC_APB1PERIPH_BKP, ENABLE);
	// Allow access to BKP Domain
	PWR_BackupAccessCtrl(ENABLE);
	// Enable LSE
	RCC_LSEConfig(RCC_LSE_ENABLE);
	// Wait till LSE is ready
	while (RCC_GetFlagStatus(RCC_FLAG_LSESTBL) == RESET);
	// Select LSE as RTC Clock Source
	RCC_RTCCLKConfig(RCC_RTCCLKSelection_LSE);
	// Set RTC prescaler: set RTC period to 1sec
	// RTC period = RTCCLK/RTC_PR = (32.768 KHz)/(32767+1)
	RTC_SetDIV(32767);
	// Enable RTC Clock
	RCC_RTCCLKCmd(ENABLE);
	// Wait for RTC registers synchronization
	RTC_WaitForSynchro();
	// Wait until last write operation on RTC registers has finished
	RTC_WaitForLastTask();
	
	RTC_INTConfig(RTC_INT_PACE, ENABLE);
	RTC_NVIC_Config();

}
//void TMR_Configuration(void)
//{  
//	TMR_TimerBaseInitType TMR_TimeBaseStructure;
//	NVIC_InitType NVIC_InitStructure;
//	
//	RCC_APB1PeriphClockCmd(	RCC_APB1PERIPH_TMR2,ENABLE );
//	// Timer configuration in Clear on capture mode
//	TMR_TimeBaseStructure.TMR_Period = 10000-1;	//10000=1s
//	TMR_TimeBaseStructure.TMR_DIV = 800-1;			// 144M/14400=10KHz => 0.1ms
//	TMR_TimeBaseStructure.TMR_RepetitionCounter = 0;
//	TMR_TimeBaseStructure.TMR_CounterMode = TMR_CounterDIR_Up;
//	TMR_TimeBaseStructure.TMR_ClockDivision = 0;
//	//TMR_TimeBaseStructure.TMR_Plus = TMR_Plus_Enable;
//	TMR_TimeBaseInit(TMR2, &TMR_TimeBaseStructure);
//	
//	NVIC_InitStructure.NVIC_IRQChannel = TMR2_GLOBAL_IRQn;
//	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x07;
//	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x07;
//	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
//	NVIC_Init(&NVIC_InitStructure);
//	
//	TMR_ClearFlag(TMR2, TMR_INT_Overflow);
//	TMR_INTConfig(TMR2, TMR_INT_Overflow, ENABLE);
//	
//	TMR_SetCounter(TMR2, 0);
//	TMR_ARPreloadConfig(TMR2, ENABLE);
//	TMR_Cmd(TMR2, ENABLE);
//}
void GPIO_Configuration(void)
{
  GPIO_InitType GPIO_InitStruct;
	
	RCC_APB2PeriphClockCmd(RCC_APB2PERIPH_GPIOA | RCC_APB2PERIPH_AFIO, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2PERIPH_GPIOB, ENABLE);
	// output : PA4,PA5,PA6,PA7
  GPIO_InitStruct.GPIO_Pins = GPIO_Pins_4 |	GPIO_Pins_15| GPIO_Pins_5;// | GPIO_Pins_6 |	GPIO_Pins_7 |	GPIO_Pins_11 |	GPIO_Pins_15;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_OUT_PP;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStruct);
	
	GPIO_PinsRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); // Remap PA15\
	
	GPIO_InitStruct.GPIO_Pins = GPIO_Pins_7;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_OUT_PP;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStruct);
	
//	GPIO_SetBits(GPIOA, GPIO_Pins_4);
//	GPIO_ResetBits(GPIOA, GPIO_Pins_4);
	

//	 //last 1s
	udf_NBIOT_Bootup(); 
	GPIO_InitStruct.GPIO_Pins =  GPIO_Pins_5 | GPIO_Pins_6 |	GPIO_Pins_7 |	GPIO_Pins_11;// |	GPIO_Pins_15;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_OUT_PP;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStruct);
	
	Delay2(1000);
	// output : PB0,PB1,PB8,PB9,PB12,PB13,PB14
	GPIO_InitStruct.GPIO_Pins = 
	GPIO_Pins_0 | GPIO_Pins_1 | GPIO_Pins_8 | GPIO_Pins_9 |
	GPIO_Pins_12 | GPIO_Pins_13 | GPIO_Pins_14 | GPIO_Pins_3 | GPIO_Pins_4 | GPIO_Pins_5;
	
	
	
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_OUT_PP;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStruct);
	
	GPIO_PinsRemapConfig(AFIO_MAP7_SWJTAG_0010, ENABLE);  //0306
	GPIO_PinsRemapConfig(AFIO_MAP8_UART7_0001, ENABLE);  //0306
	
	GPIO_ResetBits(GPIOB, GPIO_Pins_13); //frank
	GPIO_ResetBits(GPIOB, GPIO_Pins_14);
	//GPIO_SetBits(GPIOB, GPIO_Pins_7);
	
	// INPUT : PA8
	GPIO_InitStruct.GPIO_Pins = GPIO_Pins_8;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStruct);
	
	// INPUT : PB15
	GPIO_InitStruct.GPIO_Pins = GPIO_Pins_15; // frank
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStruct);
	
	// output : PB6
	GPIO_InitStruct.GPIO_Pins = GPIO_Pins_6;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_OUT_PP;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStruct);
}



int udf_get_ip(unsigned char *data)
{
	char *tmpstr;
	char token[128];
  int	cnt=0, cnt2=0;
	int ret=0;
	
	tmpstr=strstr((char *)data, "2,\"Socket\",");
	
	//ip1=0; ip2=0; ip3=0; ip4=0;
	while (*tmpstr != 0)
	{
		if (*tmpstr != '\"' && *tmpstr != '.' && *tmpstr != ':')
		{
			token[cnt++]=*tmpstr;
		}
		else
		{
			token[cnt]='\0';
			printf(token);
			printf("\n\r");
			cnt=0;
			
			cnt2++;
			if (cnt2 == 4)
			{
				if (*tmpstr == '.')
				{
					AM2_IP[0]=atoi(token);
				}
				else // not normal
				{
					ret=1;
					goto end;
				}
			}
			else if (cnt2 == 5)
			{
				if (*tmpstr == '.')
				{
					AM2_IP[1]=atoi(token);
				}
				else // not normal
				{
					ret=1;
					goto end;
				}
			}
			else if (cnt2 == 6)
			{
				if (*tmpstr == '.')
				{
					AM2_IP[2]=atoi(token);
				}
				else // not normal
				{
					ret=1;
					goto end;
				}
			}
			else if (cnt2 == 7)
			{
				if (*tmpstr == ':')
				{
					AM2_IP[3]=atoi(token);
					break;
				}
				else // not normal
				{
					ret=1;
					goto end;
				}
			}
		}
		
		tmpstr++;
	}

	if (AM2_IP[0] == 0 && AM2_IP[1] == 0 &&AM2_IP[2] == 0 &&AM2_IP[3] == 0) // IP Error
		ret=1;

end:	
	return ret;
}
#if 0
void frameProcess( u8 *buf, u8 size )
{
	u8	cmd	= buf[0];
	u8	len	= buf[1];

	switch ( cmd )
	{
	case CMD_TEMP_HUM:
		if ( rfAck )
		{
			sendBuf[0]	= CMD_ACK;
			sendBuf[1]	= 0;
//			RFSendData( sendBuf, 2 );
		}
		/* 珆尨恲坁僅杅擂 */
		if ( len == 4 )
		{
			memcpy( &temp, buf + 2, 2 );
			memcpy( &hum, buf + 4, 2 );
		}
		break;

	case CMD_ACK:
		break;

	default:
		break;
	}
}
#endif
void SQBspecial( )
{
	unsigned char specialTOUobis[9] = { 0x0B ,00, 00, 0x0B ,00 ,00 ,0xFF ,0x02 ,00};
	int sendPoint=700,lastnum=0;
	lastnum = (SQBCTLEN-sendPoint*SETACTION >0)? 0:1;
	
	if(SETACTION==1)
		udf_Set_Transmit(specialTOUobis,&SQBbuf[0],sendPoint,SETACTION,lastnum);
	if(SETACTION==2)
		udf_Set_Transmit(specialTOUobis,&SQBbuf[700],SQBCTLEN-sendPoint,SETACTION,lastnum);
}

void set_Test()
{
	int sendPoint=700,i=0,lastnum=0;
	unsigned char TOUobisTXT[9] = {0};
	
	SETACTION = (setdataLen >700)? 1:0;
	lastnum = (setdataLen-sendPoint*SETACTION >0)? 0:1;
	for(i=0;i<9;i++)
		TOUobisTXT[i] = saveSETdata[i];
/*/	if(TOUobisTXT[0] == 8 && TOUobisTXT[1] == 0 && TOUobisTXT[2] == 0 &&
//		 TOUobisTXT[3] == 1 && TOUobisTXT[4] == 0 && TOUobisTXT[5] == 0 &&
//		 TOUobisTXT[6] == 255 && TOUobisTXT[7] == 2 && TOUobisTXT[8] == 0)
//		{
//			begin.tm_year = (saveSETdata[10] * 256 + saveSETdata[11] - 1900); 
//			begin.tm_mon  = saveSETdata[12] - 1;
//			begin.tm_mday = saveSETdata[13];
//			begin.tm_hour = saveSETdata[15];
//			begin.tm_min  = saveSETdata[16];
//			begin.tm_sec  = saveSETdata[17];
//			now_time = mktime(&begin);//19 
//			
//			//修改時間 + 時間差  = 現在時間
//			now_time  = mktime(&begin);
//		}*/	
	if(SETACTION == 0){//不需要續傳
		udf_Set_Transmit(TOUobisTXT,&saveSETdata[9],setdataLen-9,SETACTION,0);
		setdataLen = 0;			 
		memset( saveSETdata ,0,sizeof(saveSETdata));}
	else if(SETACTION == 1)
	{
		hitHANDguN=1;
		udf_Set_Transmit(TOUobisTXT,&saveSETdata[9],sendPoint,SETACTION,lastnum);
	}
	else 
	{
		udf_Set_Transmit(TOUobisTXT,&saveSETdata[9+sendPoint*SETACTION],setdataLen-sendPoint*SETACTION,SETACTION,lastnum);
		if(lastnum == 1){//reset parameter
			SETACTION  = 0;
			setdataLen = 0;
			hitHANDguN = 0;
		 memset( saveSETdata ,0,sizeof(saveSETdata));
		}
	}

 	}
void udf_Action_Transmit(unsigned char obisTXT[],unsigned char plainTXT[], uint16_t plainTXT_Len, uint32_t frameNum, uint8_t lastNum)
{
	unsigned char cmdTXT[779] =
  {0x7E, 0xA0, 0x2C, 0x03, 0x23, 0x13, 0x6C, 0x8D, 0xE6, 0xE6,
   0x00, 0xD3, 0x1E, 0x30, 0x00, 0x00, 0x00, 0x01, 0xC3, 0x01,
   0x49, 0x00, 0x0A, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
   0x08, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
   0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //50
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //100
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //150
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //200
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //250
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //300
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //350
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //400
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //450
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //500
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //550
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //600
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //650
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //700
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //750
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x7E}; //779B
	u8 key_update_obis[9] = {0x40,0x00,0x00,0x2B,0x00,0x01,0xFF,0x02,0x01};
	uint8_t shift = 0, shiftTrans = 0, shiftOBIS = 0, check_key_update_obis = 0;
	uint16_t i = 0, frameLen = 0, cipherLen = 0, plainLen = 0; 
  unsigned short crc16;
  unsigned char ch;
  unsigned char cipher[744], tag[16];
	//int riva_cnt = 0x40;
	printf("in Action Transmit\n\r");
	
	plainLen = plainTXT_Len;
	cipherLen = plainLen + 21; //5 + 4 + 12
	frameLen = cipherLen + 14; //12 + 2 
		
	
	//Total frame length modification
	if(frameLen >= 256){
		if(cipherLen >= 256) //encrypt plain text length modification
		{
			shift = 2;
			cmdTXT[12] = 0x82; //extra
			cmdTXT[15] = 0x30;
		}else if(cipherLen >= 128){
			shift = 1;
			cmdTXT[12] = 0x81; //extra
		}		
	}else if(frameLen >= 128){
		if(cipherLen >= 128){
			shift = 1;
			cmdTXT[12] = 0x81; //extra
		}else{
			shift = 0;
		}	
	}else{
		shift = 0;
	}
	
	cmdTXT[14 + shift] = 0x00;
	cmdTXT[15 + shift] = 0x00;	
	cmdTXT[16 + shift] = (ic_count >> 8) & 0xFF;
  cmdTXT[17 + shift] = ic_count & 0xFF;
	cmdTXT[18 + shift] = 0xC3;
  cmdTXT[19 + shift] = 01;
  cmdTXT[20 + shift] = ((ic_count -3) %0x40) +0x40;; //40開始
	cmdTXT[21 + shift] = (lastNum>0)?01:00;
	
	for(i = 0; i < 9; i++){
				cmdTXT[22 + shift + i] = obisTXT[i]; //OBIS insertion	
				if(key_update_obis[i] == obisTXT[i])
				{
					check_key_update_obis ++;
				}
	}
	shiftOBIS = 9;
	if(check_key_update_obis == 9)
		cmdTXT[11] = 0xCB;
	
	//Continuing transmit set up
	if(frameNum != 0){
		if(frameNum == 1){
			cmdTXT[19 + shift] = 0x02; //transmit command
			cmdTXT[31 + shift] = 0x00; //extra "1"
			shiftOBIS++;
		}else{
			cmdTXT[19 + shift] = 0x03; //transmit command
			shiftOBIS -= 9;
		}
		cmdTXT[22 + shift + shiftOBIS] = (frameNum >> 24) & 0xFF; //extra
		cmdTXT[23 + shift + shiftOBIS] = (frameNum >> 16) & 0xFF; //extra
		cmdTXT[24 + shift + shiftOBIS] = (frameNum >> 8) & 0xFF; //extra
		cmdTXT[25 + shift + shiftOBIS] = frameNum & 0xFF; //extra
		if(plainLen >= 256){
			cmdTXT[26 + shift + shiftOBIS] = 0x82; //extra
			cmdTXT[27 + shift + shiftOBIS] = (plainLen >> 8) & 0xFF; //extra
			cmdTXT[28 + shift + shiftOBIS] = plainLen & 0xFF; //extra
			shiftTrans = 7; //4 + 3
		}else if(plainLen >= 128){
			cmdTXT[26 + shift + shiftOBIS] = 0x81;  //extra
			cmdTXT[27 + shift + shiftOBIS] = plainLen & 0xFF; //extra
			shiftTrans = 6; //4 + 2
		}else{
			cmdTXT[26 + shift + shiftOBIS] = plainLen & 0xFF; //extra
			shiftTrans = 5; //4 + 1
		}
	}
	
	//Length adjustment
	frameLen += (shift + shiftTrans + shiftOBIS);
	cipherLen += (shiftTrans + shiftOBIS);
	cmdTXT[1] = ((frameLen >> 8) & 0xFF) + 0xA0;
	cmdTXT[2] = (frameLen) & 0xFF;
	switch (shift){
		case 0:
			cmdTXT[12] = cipherLen;
			cmdTXT[13] = 0x30;
		break;
		case 1:
			cmdTXT[13] = cipherLen;
			cmdTXT[14] = 0x30;
		break;
		case 2:
			cmdTXT[13] = ((cipherLen) >> 8) & 0xFF; //extra
			cmdTXT[14] = (cipherLen) & 0xFF;		
		break;
		default:
		break;
	}

	
	//Byte1~5 CRC
  crc16 = 0xFFFF;
  for (i = 1; i < 6; i++){
    ch = cmdTXT[i];
    crc16 = UpdateCRC16(crc16, ch);
  }
	
	//Byte1~5 CRC	insertion
  crc16 = ~crc16;
  cmdTXT[6] = crc16 & 0xFF;
  cmdTXT[7] = (crc16 >> 8) & 0xFF;
		
	//plainTXT insertion

	for(i = 0; i < plainLen; i++){
	 cmdTXT[22 + shift + shiftTrans + shiftOBIS + i] = plainTXT[i];
	}
	
	 //Data encrypt
	for (i = 0; i < 4; i++){
		tpc_c_iv[8 + i] = cmdTXT[14 + shift + i]; //用count帶入到iv內
	}
	if(check_key_update_obis == 9)
		udf_AES_GCM_Encrypt(tpc_guk, tpc_gcm_ak, tpc_c_iv, &cmdTXT[18 + shift], &cipher[0], &tag[0], plainLen + shiftTrans + shiftOBIS + 4, 17);
	else	
		udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdTXT[18 + shift], &cipher[0], &tag[0], plainLen + shiftTrans + shiftOBIS + 4, 17); //放入cmdbuf,產生完成後由cipher接收

	//Cipher insertion
	for (i = 0; i < 4 + shiftOBIS + shiftTrans + plainLen; i++){ 
		cmdTXT[18 + shift + i] = cipher[i];
	}
	
	//Tag insertion		
	for (i = 0; i < 12; i++){ 
		cmdTXT[22 + shift + shiftTrans + shiftOBIS + plainLen + i] = tag[i];
	}
	
	//Total CRC
	crc16 = 0xFFFF;
	for (i = 1; i <= frameLen - 2; i++){
		ch = cmdTXT[i];
		crc16 = UpdateCRC16(crc16, ch);
	}
	
	//Total CRC	insertion		
	crc16 = ~crc16;
	cmdTXT[frameLen - 1] = crc16 & 0xFF;
	cmdTXT[frameLen] = (crc16 >> 8) & 0xFF;
	cmdTXT[frameLen + 1] = 0x7E;  //end flag
		
  /*for (i = 0; i < frameLen + 2 ; i++)
  {
    printf( "%02X ", cmdTXT[i]);
    
  }
  printf("\n\r");*/
	log_info("Send to Meter:");
	for (i=0; i<frameLen + 2; i++)
	{
  	printf( "%02X ", cmdTXT[i]);
    
	}
	printf("\n\r");

	for (i = 0; i < frameLen + 2; i++){
			USART_SendData(USART1, cmdTXT[i]);
			while (!(USART1->STS & USART_FLAG_TXE));
	}
	
}
void udf_Set_Transmit(unsigned char obisTXT[],unsigned char plainTXT[], uint16_t plainTXT_Len, uint32_t frameNum, uint8_t lastNum)
{
	unsigned char cmdTXT[779] =
  {0x7E, 0xA0, 0x2C, 0x03, 0x23, 0x13, 0x6C, 0x8D, 0xE6, 0xE6,
   0x00, 0xD1, 0x1E, 0x30, 0x00, 0x00, 0x00, 0x01, 0xC1, 0x01,
   0x49, 0x00, 0x0A, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
   0x08, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
   0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //50
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //100
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //150
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //200
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //250
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //300
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //350
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //400
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //450
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //500
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //550
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //600
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //650
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //700
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, //750
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x7E}; //779B
	
	uint8_t shift = 0, shiftTrans = 0, shiftOBIS = 0;
	uint16_t i = 0, frameLen = 0, cipherLen = 0, plainLen = 0; 
  unsigned short crc16;
  unsigned char ch;
  unsigned char cipher[744], tag[16];
	//int riva_cnt = 0x40;
	printf("in Set Transmit\n\r");
	SET_BUSY_FLAG =1;
	plainLen = plainTXT_Len;
	cipherLen = plainLen + 21; //5 + 4 + 12
	frameLen = cipherLen + 14; //12 + 2 
		
	
	//Total frame length modification
	if(frameLen >= 256){
		if(cipherLen >= 256) //encrypt plain text length modification
		{
			shift = 2;
			cmdTXT[12] = 0x82; //extra
			cmdTXT[15] = 0x30;
		}else if(cipherLen >= 128){
			shift = 1;
			cmdTXT[12] = 0x81; //extra
		}		
	}else if(frameLen >= 128){
		if(cipherLen >= 128){
			shift = 1;
			cmdTXT[12] = 0x81; //extra
		}else{
			shift = 0;
		}	
	}else{
		shift = 0;
	}
	
	cmdTXT[14 + shift] = 0x00;
	cmdTXT[15 + shift] = 0x00;	
	cmdTXT[16 + shift] = (ic_count >> 8) & 0xFF;
  cmdTXT[17 + shift] = ic_count & 0xFF;
	cmdTXT[18 + shift] = 0xC1;
  cmdTXT[19 + shift] = 01;
  cmdTXT[20 + shift] = ((ic_count -3) %0x40) +0x40;; //40開始
	cmdTXT[21 + shift] = (lastNum>0)?01:00;
	
	for(i = 0; i < 9; i++){
				cmdTXT[22 + shift + i] = obisTXT[i]; //OBIS insertion	
	}
	shiftOBIS = 9;
	
	//Continuing transmit set up
	if(frameNum != 0){
		if(frameNum == 1){
			cmdTXT[19 + shift] = 0x02; //transmit command
			cmdTXT[31 + shift] = 0x00; //extra "1"
			shiftOBIS++;
		}else{
			cmdTXT[19 + shift] = 0x03; //transmit command
			shiftOBIS -= 9;
		}
		cmdTXT[22 + shift + shiftOBIS] = (frameNum >> 24) & 0xFF; //extra
		cmdTXT[23 + shift + shiftOBIS] = (frameNum >> 16) & 0xFF; //extra
		cmdTXT[24 + shift + shiftOBIS] = (frameNum >> 8) & 0xFF; //extra
		cmdTXT[25 + shift + shiftOBIS] = frameNum & 0xFF; //extra
		if(plainLen >= 256){
			cmdTXT[26 + shift + shiftOBIS] = 0x82; //extra
			cmdTXT[27 + shift + shiftOBIS] = (plainLen >> 8) & 0xFF; //extra
			cmdTXT[28 + shift + shiftOBIS] = plainLen & 0xFF; //extra
			shiftTrans = 7; //4 + 3
		}else if(plainLen >= 128){
			cmdTXT[26 + shift + shiftOBIS] = 0x81;  //extra
			cmdTXT[27 + shift + shiftOBIS] = plainLen & 0xFF; //extra
			shiftTrans = 6; //4 + 2
		}else{
			cmdTXT[26 + shift + shiftOBIS] = plainLen & 0xFF; //extra
			shiftTrans = 5; //4 + 1
		}
	}
	
	//Length adjustment
	frameLen += (shift + shiftTrans + shiftOBIS);
	cipherLen += (shiftTrans + shiftOBIS);
	cmdTXT[1] = ((frameLen >> 8) & 0xFF) + 0xA0;
	cmdTXT[2] = (frameLen) & 0xFF;
	switch (shift){
		case 0:
			cmdTXT[12] = cipherLen;
			cmdTXT[13] = 0x30;
		break;
		case 1:
			cmdTXT[13] = cipherLen;
			cmdTXT[14] = 0x30;
		break;
		case 2:
			cmdTXT[13] = ((cipherLen) >> 8) & 0xFF; //extra
			cmdTXT[14] = (cipherLen) & 0xFF;		
		break;
		default:
		break;
	}

	
	//Byte1~5 CRC
  crc16 = 0xFFFF;
  for (i = 1; i < 6; i++){
    ch = cmdTXT[i];
    crc16 = UpdateCRC16(crc16, ch);
  }
	
	//Byte1~5 CRC	insertion
  crc16 = ~crc16;
  cmdTXT[6] = crc16 & 0xFF;
  cmdTXT[7] = (crc16 >> 8) & 0xFF;
		
	//plainTXT insertion
	for(i = 0; i < plainLen; i++){
	 cmdTXT[22 + shift + shiftTrans + shiftOBIS + i] = plainTXT[i];
	}
	
	 //Data encrypt
	for (i = 0; i < 4; i++){
		tpc_c_iv[8 + i] = cmdTXT[14 + shift + i]; //用count帶入到iv內
	}
	
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdTXT[18 + shift], &cipher[0], &tag[0], plainLen + shiftTrans + shiftOBIS + 4, 17); //放入cmdbuf,產生完成後由cipher接收

	//Cipher insertion
	for (i = 0; i < 4 + shiftOBIS + shiftTrans + plainLen; i++){ 
		cmdTXT[18 + shift + i] = cipher[i];
	}
	
	//Tag insertion		
	for (i = 0; i < 12; i++){ 
		cmdTXT[22 + shift + shiftTrans + shiftOBIS + plainLen + i] = tag[i];
	}
	
	//Total CRC
	crc16 = 0xFFFF;
	for (i = 1; i <= frameLen - 2; i++){
		ch = cmdTXT[i];
		crc16 = UpdateCRC16(crc16, ch);
	}
	
	//Total CRC	insertion		
	crc16 = ~crc16;
	cmdTXT[frameLen - 1] = crc16 & 0xFF;
	cmdTXT[frameLen] = (crc16 >> 8) & 0xFF;
	cmdTXT[frameLen + 1] = 0x7E;  //end flag
		
  /*for (i = 0; i < frameLen + 2 ; i++)
  {
    printf( "%02X ", cmdTXT[i]);
    
  }
  printf("\n\r");*/
	log_info("Send to Meter:");
	for (i=0; i<frameLen + 2; i++)
	{
  	printf( "%02X ", cmdTXT[i]);
    
	}
	printf("\n\r");

	for (i = 0; i < frameLen + 2; i++){
			USART_SendData(USART1, cmdTXT[i]);
			while (!(USART1->STS & USART_FLAG_TXE));
	}
	
}
void udf_CT_Request(uint8_t * octet_data, uint16_t ic_index,uint16_t inputLen)
{
	unsigned char cmdbuf[779]=
	{0x7E, 0x11, 0x11, 0x03, 0x23, 0x13, 0x07, 0x54, 0xE6, 0xE6, 
	 0x00, 0xD1, 0x21, 0x30, 0x00, 0x00, 0x00, 0x01, 0xC1, 0x01, 
	 0x40, 0x00, 0x01, 0x01, 0x00, 0x00, 0x04, 0x02, 0xFF, 0x02, 
	 0x00, 0x12, 0x00, 0x00, 0xDB, 0x01, 0xDA, 0x69, 0x64, 0xB3, 
   0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 
	 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x7E}; // 70B
	
  int i,shift=0,cipherLen =0,shiftCon=0;
	unsigned int totallen;
	unsigned char cipher[777], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint16_t pt_len;
	uint16_t CRC_check;
	 
	 cipherLen = inputLen -2;//cc*2    
	 
	cmdbuf[16] = (ic_index>>8) &0xFF;
	cmdbuf[17] = ic_index &0xFF;
	 
		if(cipherLen>=700)
		{
			shift =2;
			cmdbuf[19] = 02;//first continue transfer
			cmdbuf[12] = 0x82;
			for(i=22;i>14;i--)
				cmdbuf[i] = cmdbuf[i-2]; 

			continueFlag = 1;
		 }
		else if(700>cipherLen >=256-20)//tag12 , 30~40(8)
		{
		 shift =2;
		 cmdbuf[12] =0x82;
		 for(i=22;i>14;i--)
			cmdbuf[i] = cmdbuf[i-2];
		cmdbuf[13] = ((cipherLen+12+8) >> 8) & 0xFF; //D4後len
		cmdbuf[14] = ( (cipherLen+12+8)) & 0xFF;		

		}
		else if(cipherLen >= 128-20)
		{
			shift =1;
			cmdbuf[12] =0x81;
		for(i=21;i>13;i--)
			cmdbuf[i] = cmdbuf[i-1];
		cmdbuf[12+shift] = cipherLen +12+8; 

		}
		else 
			cmdbuf[12]=cipherLen +12+8;
	 	for(i = 0; i< cipherLen; i++)
			cmdbuf[21 + i + shift ] = octet_data[i];
	 
		if(continueFlag == 1)
		{				
			if(continueFlag>1)
				cmdbuf[19] =0x03;
				
			for(i = 0; i< 10; i++)//first obis 
				cmdbuf[21 + i + shift ] = octet_data[i];
			cmdbuf[31] =0;
			cmdbuf[32] = (continueNum>>24) & 0xFF;
			cmdbuf[33] = (continueNum>>16) & 0xFF;
			cmdbuf[34] = (continueNum>>8) & 0xFF;
			cmdbuf[35] =  continueNum & 0xFF;

			if((cipherLen-10)> 256)
				{
					cmdbuf[36] = 0x82;
					cmdbuf[37] = ((cipherLen -10)>>8) & 0xFF;
					cmdbuf[38] =  (cipherLen -10) & 0xFF;
					shiftCon=8;
					for(i=10;i<cipherLen-10;i++)
						cmdbuf[29+i]= octet_data[i];
				}
				else if((cipherLen-10)> 128)
				{
					cmdbuf[36] = 0x81;
					cmdbuf[37] =  (cipherLen-10) & 0xFF;
					shiftCon=7;
					for(i=10;i<cipherLen-10;i++)
						cmdbuf[28+i]= octet_data[i];

				}
				else
				{
					cmdbuf[36] =  (cipherLen-10) & 0xFF;
					shiftCon=6;
					for(i=10;i<cipherLen-10;i++)
						cmdbuf[27+i]= octet_data[i];

				}
		cmdbuf[13] = ((cipherLen+12+8+shiftCon) >> 8) & 0xFF; //D4後len
		cmdbuf[14] = ((cipherLen+12+8+shiftCon)) & 0xFF;		
		
		}
		
	
	 totallen =cipherLen+ 12+ 20+ shift+2+ shiftCon;//tag(12)+前面(20)+allCRC(2)
		
	 	cmdbuf[1] = ((totallen >> 8) & 0xFF) + 0xA0;
		cmdbuf[2] = ( totallen) & 0xFF;
		
	 //1~5CRC
		CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
		cmdbuf [6] = CRC_check & 0xFF;
		cmdbuf [7] = (CRC_check >> 8) & 0xFF;
	

	// data encrypt
	pt_len=cipherLen+3;
	
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i + shift];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18 + shift], &cipher[0], &tag[0], pt_len, 17);
	
	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i + shift] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i + shift] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<totallen-1; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[totallen -1] = crc16 &0xFF;
	cmdbuf[totallen   ] = (crc16 >>8) &0xFF;
  cmdbuf[totallen +1] = 0x7E;  //end flag		
	log_info("Send to Meter:");
	for (i=0; i<totallen+2; i++)
	{
  	printf( "%02X ", cmdbuf[i]);
    
	}
	printf("\n\r");

	for (i=0; i<totallen+2; i++)
	{
  	USART_SendData(USART1, cmdbuf[i]);
    while (!(USART1->STS & USART_FLAG_TXE));
	}
}
void udf_Get_LoadProfile_Resume(void) //再度續傳之封包加密
{
	int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;

	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x26, 0x03, 0x23, 0x13, 0x5F, 0x25, 0xE6, 0xE6, //7E A0 26 03 23 13 5F 25 E6 E6 00 D0 18
	 0x00, 0xD0, 0x18, 0x30,
	 0x00, 0x00, 0x00, 0x05,
	 0xC0, 0x02, 0x44,
	 0x00, 0x00, 0x00, 0x01, //取得續傳封包的第一部分
	 0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, //tag
	 0xE3, 0x1E, 0x7E}; // 46B

	cmdbuf[23] = (Resume_index>>8) &0xFF;
	cmdbuf[24] = Resume_index &0xFF;

	// update buffer
	cmdbuf[16] = (ic_count>>8) &0xFF;
	cmdbuf[17] = ic_count &0xFF;

	cmdbuf[20] = ((ic_count -3) %0x40) +0x40;

//	for (i=0; i<10; i++)
//		cmdbuf[21+i] = obis_data[i];

	// data encrypt
	pt_len=cmdbuf[12]-17;

	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];

	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);

	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];

	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];

	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}

	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		printf( "%02X ", cmdbuf[i]);
		
	}
	printf("\n\r");


	for (i=0; i<sizeof(cmdbuf); i++)
	{
		USART_SendData(USART1, cmdbuf[i]);
		while (!(USART1->STS & USART_FLAG_TXE));
	}
	Resume_index++;
}




void udf_uart1_disable(void)
{
  GPIO_InitType GPIO_InitStruct;

	/* Configure USART1 Rx(PA10) & Tx(PA9) as alternate function */
	GPIO_InitStruct.GPIO_Pins = GPIO_Pins_9 | GPIO_Pins_10;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStruct.GPIO_MaxSpeed = GPIO_MaxSpeed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStruct);
}

void ReadFlashData_Normal(uint32_t ReadAddress, uint8_t *dest_Data, uint32_t num)
{
	int i = 0;
	
    while(i < num) 
    {
			*(dest_Data+i) = *(__IO uint16_t*) ReadAddress;
			ReadAddress += 2;//get even address
			
			printf("%02X ",dest_Data[i]);
			
      i++;
    }
}
void ReadFlashData_Word(uint32_t ReadAddress, uint8_t *dest_Data, uint32_t num)
{
		uint32_t word;
    int i = 0;
    uint32_t *flash_data_ptr = (uint32_t *)ReadAddress;

    while(i < num) 
    {
				word = flash_data_ptr[i/4]; 
        dest_Data[i] = (word >> (8 * (i % 4))) & 0xFF; 
				if(ReadFlash_DEBUG == OPEN)
					printf("%02X ", dest_Data[i]);
        i++;
    }
}

void WriteFlashData_Word(uint32_t flashAddress, unsigned char *data, uint16_t dataLength)
{
	#if DEBUG_SWITCH
	char strbuf[64];
#endif
	uint8_t j = 0;
	uint16_t i = 0;
	uint32_t flashWord = 0;
	
//	udf_printf("/////in WriteFlashData_Word()/////\n\r");
	
	FLASH_Unlock();
  //FLASH_ClearFlag(FLASH_FLAG_PRCDN | FLASH_FLAG_PRGMFLR | FLASH_FLAG_WRPRTFLR);	
	#if DEBUG_SWITCH 

	sprintf(strbuf, "flashAddress = 0x%08X\n\r", flashAddress);
	udf_printf(strbuf);	

	udf_printf("flashWord = \n\r");
	#endif
	//Data transfomration and flashWord stroage
	for(i = 0; i < dataLength; i++){
		
		flashWord += data[i] << (i % 4) * 8;
		
		if((i % 4) == 3){
#if 0 

			sprintf(strbuf, "[0x%08X]%08X | ", flashAddress + i - 3, flashWord);
			udf_printf(strbuf);		
#endif
			FLASH_ProgramWord(flashAddress + i - 3, flashWord);
			
			flashWord = 0;
		}
	}
//	udf_printf("\n\r");
	
	//End flashWord process
	if(dataLength % 4 != 0){
	#if DEBUG_SWITCH 
	sprintf(strbuf, "i = %04d\n\r", i);
		udf_printf(strbuf);
		sprintf(strbuf, "[Last]flashWord = %08X\n\r", flashWord);
		udf_printf(strbuf);
		#endif
		//Add 0xFF
		for(j = dataLength % 4; j < 4; j++){
			flashWord += 0xFF << (j * 8);
		}
		#if DEBUG_SWITCH 

		sprintf(strbuf, "[LAST]flashWord = [0x%08X]%08X\n\r", flashAddress + i - dataLength % 4, flashWord);
		udf_printf(strbuf);
		#endif
		FLASH_ProgramWord(flashAddress + i - dataLength % 4, flashWord);
	}	
	FLASH_Lock();
}

  void WriteFlashData(uint32_t WriteAddress, unsigned char data[], uint32_t num)
{
//////////////////////////////////////////////////////////////////////////////////
// Input:       WriteAddress: 
//              data[]:       first data address
//              num:          data number
//////////////////////////////////////////////////////////////////////////////////
    uint64_t i = 0;
  //  uint16_t temp = 0;
		
	
    FLASH_Unlock();    //unlock flash
//		FLASH_UnlockBank1();
//		FLASH_UnlockBank2();
//		FLASH_UnlockBank3();
	
    FLASH_ClearFlag(FLASH_FLAG_PRCDN | FLASH_FLAG_PRGMFLR | FLASH_FLAG_WRPRTFLR); 
//		FLASHStatus = 1;
		FLASH_ErasePage(WriteAddress);
	for(i=0; i<num; i++)
   {
    //temp = ( (uint16_t)data[i]*256) + data[i+1] ;
		FLASH_ProgramHalfWord(WriteAddress+(i*2), data[i]);
	//	FLASH_ProgramUserOptionByteData((WriteAddress+i), temp);
		
		printf("%02X ",data[i]);
		
	 }

	 printf("\n\r------------------------------\n\r");

    FLASH_Lock();  //Lock flash
//		FLASH_LockBank1();
	//	FLASH_LockBank2();
//		FLASH_LockBank3();
} 
void udf_Get_New_Number_of_pens(uint16_t ic_count,uint8_t *obis,u8 obis_number)//最新一筆資料
{
	uint16_t CRC_check;
	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x3F, 0x03, 0x23, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, //[0-9]
	 0x00, 0xD0, 0x31, 0x30, 0x00, 0x00, 0x00, 0x05, //[10-17]
	 0xC0, 0x01, 0x42, 0x00, //[18-21]
	 0x07, 0x00, 0x00, 0x63, 0x62, 0x00, 0xFF, 0x02,//[22-29]
	 0x01, 0x02, //[30-31]
	 0x02, 0x04, //[32-33]
	 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x05,
	 0x12, 0x00, 0x01, 
	 0x12, 0x00, 0x00,
	0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, 0x12,
	 0xE3, 0x1E, 0x7E};	
	int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;
	for(i = 0; i <= 7; i++)
		cmdbuf[i+22] = obis[i];
	if(obis_number == 1)
	{
		printf("Power ON\n\r");
	}
	else	
	{
		for(i = 34; i<= 43; i++)
			cmdbuf[i] = obis[i-25];
	}
	CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
	cmdbuf [6] = CRC_check & 0xff;
	cmdbuf [7] = (CRC_check >> 8) & 0xff;


	// update buffer
	cmdbuf[16] = (ic_count>>8) &0xFF;
	cmdbuf[17] = ic_count &0xFF;

	cmdbuf[20] = ((ic_count -3) %0x40) +0x40;

	//uart_read_data2[44]

	//		for(i = 0;i <= 7;i++) //修改日期配合FDM
	//		{
	//			cmdbuf[i + 54] = uart_read_data2[44+i];
	//			cmdbuf[i + 68] = uart_read_data2[58+i];
	//		}

	// data encrypt
	pt_len=cmdbuf[12]-17;

	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);

	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];

	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];

	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}

	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		printf( "%02X ", cmdbuf[i]);
		
	}
	printf("\n\r");


	for (i=0; i<sizeof(cmdbuf); i++)
	{
		USART_SendData(USART1, cmdbuf[i]);
		while (!(USART1->STS & USART_FLAG_TXE));
	}
}

void udf_Power_Off_action(void)
{
	
	int i;
	if(flag_now_time == 1 && now_timer == event_Power_Off_time + 14 )//GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_8) == 0 &
	{	
		printf("now_timer =");
		printf("%llu\n\t",now_timer);
		
		printf("now time + 14 \n\r");
		printf("Power Off buff = "); 
		udf_DAS_Transmit((char *)&Power_Off_buff[0],Power_Off_length);
		//udf_Cavli_Send(&Power_Off_buff[0]);	
		event_Power_Off_time = now_timer;//重載時間
		for(i = 0; i < Power_Off_length; i++)
		{
			printf("%02X ",Power_Off_buff[i]);
			
		}
		printf("\n");			
		Power_Off_length = 0;
		memset(Power_Off_buff, 0, sizeof(Power_Off_buff));
		flag_Power_Off_fifteen = 1;
		flag_now_time = 0;

	}
	if(flag_Power_Off_fifteen == 1 && now_timer == event_Power_Off_time + 10)
	{
		printf("now_timer =");
		printf("%llu\n\t",now_timer);
		
		printf("now time + 30 \n\r");
		printf("Power Off buff = "); 
		
		for(i = 0; i < Power_Off_length; i++)
		{
			printf("%02X ",Power_Off_buff[i]);
			
		}
		printf("\n");			

		
		if(Power_Off_length == 0)
			printf("No data\n\r");
		else
		{
			printf("send 2\n\r");
			udf_DAS_Transmit((char *)&Power_Off_buff[0],Power_Off_length);
		}
		flag_Power_Off_fifteen = 0;
		//flag_Power_Off = 0;

	}
}
void WatchDog1(void)
{
  /* IWDG timeout equal to 250 ms (the TMReout may varies due to LSI frequency dispersion) */
  /* Enable write access to IWDG_PSC and IWDG_RLD registers */
  IWDG_KeyRegWrite(IWDG_KeyRegWrite_Enable);

  /* IWDG counter clock: LSI/32 */
  IWDG_SetPrescaler(IWDG_Psc_256);

  /* Set counter reload value to obtain 250ms IWDG TMReOut.
     Counter Reload Value = 250ms/IWDG counter clock period
                          = 250ms / (LSI/32)
                          = 0.25s / (LsiFreq/32)
                          = LsiFreq/(32 * 4)
                          = LsiFreq/128
  */
  IWDG_SetReload(LsiFreq*8*5 / 16);
	
	
  /* Reload IWDG counter */
  IWDG_ReloadCounter();

  /* Enable IWDG (the LSI oscillator will be enabled by hardware) */
  IWDG_Enable();
}
void auto_read_data(void)
{
	int i=0;
	
		if(auto_read_loadprofile == 1)
	{
		printf("auto_read_loadprofile_data =");
		for (i=0; i<uart_len1; i++)
		{
			auto_read_loadprofile_data[i]=uart_read_data1[i];
			printf( "%02X ", auto_read_loadprofile_data[i]);
				
		}
		printf("\n");
		

//#elif AMType == 2
		udf_Rafael_data(TASK_ID,On_Demand_Type,(char *)&auto_read_loadprofile_data[0],3,uart_len1);
		//auto_send_type_buff(3,&auto_read_loadprofile_data[0]);
		auto_read_loadprofile = 0;
	}
	
	if(auto_read_Midnight == 1)
	{
		printf("auto_read_Midnight_data =");
		for (i=0; i<uart_len1; i++)
		{
			auto_read_Midnight_data[i]=uart_read_data1[i];
			printf( "%02X ", auto_read_Midnight_data[i]);
				
		}
		printf("\n");
		udf_Rafael_data(TASK_ID,4,(char *)&auto_read_Midnight_data[0],3,uart_len1);
		//auto_send_type_buff(4,&auto_read_Midnight_data[0]);
		auto_read_Midnight = 0;
	}	
	
	if(auto_read_ALT == 1)
	{
		printf("auto_read_ALT_data =");
		for (i=0; i<uart_len1; i++)
		{
			auto_read_ALT_data[i]=uart_read_data1[i];
			printf( "%02X ", auto_read_ALT_data[i]);
				
		}
		printf("\n");
	

//#elif AMType == 2
		udf_Rafael_data(TASK_ID,5,(char *)&auto_read_ALT_data[0],3,uart_len1);
		//auto_send_type_buff(5,&auto_read_ALT_data[0]);
		auto_read_ALT = 0;
	}
	
}
void udf_Get_continue(void)
{
	int i;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;
	
	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x26, 0x03, 0x23, 0x13, 0x5F, 0x25, 0xE6, 0xE6, //7E A0 26 03 23 13 5F 25 E6 E6 00 D0 18
	 0x00, 0xD0, 0x18, 0x30, 
	 0x00, 0x00, 0x00, 0x05,
	 0xC0, 0x02, 0x44, 
	 0x00, 0x00, 0x00, 0x01, 
	 0x00, 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, //tag 
	 0xE3, 0x1E, 0x7E}; // 46B
	
	cmdbuf[23] = (Resume_index>>8) &0xFF;
	cmdbuf[24] = Resume_index &0xFF;
	
	// update buffer
	cmdbuf[16] = (ic_count>>8) &0xFF;
	cmdbuf[17] = ic_count &0xFF;
	
	cmdbuf[20] = ((ic_count -3) %0x40) +0x40;
	
//	for (i=0; i<10; i++)
//		cmdbuf[21+i] = obis_data[i];

	// data encrypt
	pt_len=cmdbuf[12]-17;
	
	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);
	
	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];
	
	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];
	
	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}
	
	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		printf( "%02X ", cmdbuf[i]);
		
	}
	printf("\n\r");
	
	
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		USART_SendData(USART1, cmdbuf[i]);
		while (!(USART1->STS & USART_FLAG_TXE));
	}
	Resume_index++;
}
void Check_Demand_Type(unsigned char *obis)
{
    if (obis[0] == 0x07 && obis[1] == 0x01 && obis[2] == 0x00 &&
            obis[3] == 0x63 && obis[4] == 0x01 && obis[5] == 0x00 && obis[6] == 0xFF )//loadprofile
    {
        printf("loadprofile type\r\n");
        On_Demand_Type = 3;
    }
    else if (obis[0] == 0x07 && obis[1] == 0x00 && obis[2] == 0x00 &&
             obis[3] == 0x15 && obis[4] == 0x00 && obis[5] == 0x05 && obis[6] == 0xFF )//Midnight
    {
        printf("Midnight type\r\n");
        On_Demand_Type = 4;
    }
    else if (obis[0] == 0x07 && obis[1] == 0x00 && obis[2] == 0x00 &&
             obis[3] == 0x15 && obis[4] == 0x00 && obis[5] == 0x08 && obis[6] == 0xFF )//ALT
    {
        printf("Alt type\r\n");
        On_Demand_Type = 5;
    }
    else if (obis[0] == 0x07 && obis[1] == 0x00 && obis[2] == 0x00 &&
             obis[3] == 0x63 && obis[4] == 0x62 && obis[5] == 0x00 && obis[6] == 0xFF )//Event Log
    {
        printf("event type\r\n");
        On_Demand_Type = 6;
    }
    else if (obis[0] == 0x07 && obis[1] == 0x00 && obis[2] == 0x00 &&
             obis[3] == 0x15 && obis[4] == 0x00 && obis[5] == 0x07 && obis[6] == 0xFF)//需量復歸
    {
        printf("demand reset type\r\n");
        On_Demand_Type = 10;
    }
    else if (obis[0] == 0x0B && obis[1] == 0x00 && obis[2] == 0x00 &&
             obis[3] == 0x0B && obis[4] == 0x00 && obis[5] == 0x00 && obis[6] == 0xFF)//special day
    {
        printf("special day type\r\n");
        On_Demand_Type = 11;
    }
    else if (obis[0] == 0x14 && obis[1] == 0x00 && obis[2] == 0x00 &&
             obis[3] == 0x0d && obis[4] == 0x00 && obis[5] == 0x00 && obis[6] == 0xFF)//Activity calendar for tou
    {
        printf("Activity calendar for tou type\r\n");
        On_Demand_Type = 12;
    }
    else //other
    {
        printf("Other type\r\n");
        On_Demand_Type = 7;
    }
}
void On_Demand_date(uint16_t ic_count,unsigned char *obis_time_data) //時間限制buffer傳送
{
	uint16_t CRC_check;
	unsigned char cmdbuf[]=
	{0x7E, 0xA0, 0x5D, 0x03, 0x23, 0x13, 0xF1, 0xF9, 0xE6, 0xE6, //[0-9]
	 0x00, 0xD0, 0x4F, 0x30, 0x00, 0x00, 0x00, 0x05, //[10-17]
	 0xC0, 0x01, 0x42, 0x00, //[18-21]
	 0x07, 0x01, 0x00, 0x63, 0x01, 0x00, 0xFF, 0x02,//[22-29]
	 0x01, 0x01, //[30-31]
	 0x02, 0x04, //[32-33]
	 0x02, 0x04, //[34-35]
	 0x12, 0x00, 0x08, //[36-38]
	 0x09, 0x06, 0x00, 0x00, 0x01, 0x00, 0x00, 0xFF, 0x0F, 0x02, 0x12, 0x00, 0x00, //[39-51]
	 0x19, 0x07, 0xE2, 0x07, 0x01, 0xFF, 0x01, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, //[52-65]
	 0x19, 0x07, 0xE2, 0x07, 0x0a, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x80, 0x00, 0x00, //[65-79]
	 0x01, 0x00, //[80-81]
	 0xEA, 0xDB, 0x61, 0x8B, 0x34, 0x98, 0x1A, 0xBE, 0x16, 0x66, 0xF2, 0x12,
	 0xE3, 0x1E, 0x7E};
	int i/*,last_hours_time*/;
	
	unsigned char cipher[128], tag[16];
	unsigned short crc16;
	unsigned char ch;
	uint8_t pt_len;
	 printf("obis_time_data = ");
	for(i=0;i<27;i++)
	{
		printf("%02X ",obis_time_data[i]);
		
	}
	for(i = 0; i <= 8; i++)
		cmdbuf[i+22] = obis_time_data[i];
//	printf("p_last = %d s ",p_last_hours_time);
//	
	 for(i = 53;i <= 60; i++)
		cmdbuf[i] = obis_time_data[i-44];//9 10 11 12 13 14 15 16
	 for(i = 66;i <= 73; i++)
		cmdbuf[i] = obis_time_data[i-49];//17 18 19 20 21 22 23 24 25 

	 
//	printf("loadprofile %d hours %d min %d sec \n",p->tm_hour,p->tm_min,p->tm_sec);
//	

	CRC_check = CRC_COMPUTE((char *)&cmdbuf[1],5);
	cmdbuf [6] = CRC_check & 0xff;
	cmdbuf [7] = (CRC_check >> 8) & 0xff;


	// update buffer
	cmdbuf[16] = (ic_count>>8) &0xFF;
	cmdbuf[17] = ic_count &0xFF;

	cmdbuf[20] = ((ic_count -3) %0x40) +0x40;

	//uart_read_data2[44]

	//		for(i = 0;i <= 7;i++) //修改日期配合FDM
	//		{
	//			cmdbuf[i + 54] = uart_read_data2[44+i];
	//			cmdbuf[i + 68] = uart_read_data2[58+i];
	//		}

	// data encrypt
	pt_len=cmdbuf[12]-17;

	for (i=0; i<4; i++)
		tpc_c_iv[8+i] = cmdbuf[14+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_c_iv, &cmdbuf[18], &cipher[0], &tag[0], pt_len, 17);

	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+i] = cipher[i];

	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];

	// CRC
	crc16=0xFFFF;
	for (i=1; i<sizeof(cmdbuf)-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}

	crc16=~crc16;
	cmdbuf[sizeof(cmdbuf)-3] = crc16 &0xFF;
	cmdbuf[sizeof(cmdbuf)-2] = (crc16 >>8) &0xFF;
	log_info("Send to Meter:");
	for (i=0; i<sizeof(cmdbuf); i++)
	{
		printf( "%02X ", cmdbuf[i]);
		
	}
	printf("\n\r");


	for (i=0; i<sizeof(cmdbuf); i++)
	{
		USART_SendData(USART1, cmdbuf[i]);
		while (!(USART1->STS & USART_FLAG_TXE));
	}
	printf("COMMAND SENT METER!!\n\r");
}
void Power_On_Event_Log_Return(unsigned char *Notification_pt)//回傳復電訊息
{
	int i=0,j=0,k=0;
	unsigned short crc16;
	unsigned char cipher[128], tag[16];
	//uint8_t pt_len;
	
	unsigned char ch;
	u8 NEW_POWER_ON_FLAG = 0, FLAG_POWER_ON = 0;
	unsigned char obis_Power_On_Event_Code[] = {0x12, 0x00, 0x0f} , Power_On_data_Buff[15] = {0},
								Power_On_Event_Buff[] ={0x7E, 0xA0, 0x3A, 0x23, 0x03, 0x13, 0xC2, 0x51, 0xE6, 0xE6, 0x00, 0xCA, 0x2C, 0x30, 0x00, 0x00, 0x00, 0x01,
																				0xc2, 0x01, 0x0c, 0x07, 0xe2, 0x09, 0x0a, 0xff, 0x0e, 0x03, 0x04, 0xff, 0x80, 0x00, 0x00, 0x00, 0x01, 0x00,
																				0x00, 0x60, 0x0b, 0x00, 0xff, 0x02, 0x12, 0x00, 0x07, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09,
																				0x0a, 0x0b, 0x0c, 0x00, 0x00, 0x7e};
	printf("pt[i] = ");
	if(Notification_pt[7] == 4)//單向
	{
		for(i = 0 ;i <= 136 ; i++)
		{
			if(Notification_pt[i] == obis_Power_On_Event_Code[0])
			{
				if(Notification_pt[i+1] == obis_Power_On_Event_Code[1])
				{
					if(Notification_pt[i+2] == obis_Power_On_Event_Code[2])
					{
						if(Notification_pt[i-1] == 0x00 &&  Notification_pt[i-2] == 0x00 && Notification_pt[i-3] == 0x80 && Notification_pt[i-4] == 0xff)
						{
							for(j = i-12, k = 0; j <= i+2 & k <= 14; j++,k++)
							{
								if(NEW_POWER_ON_FLAG == 0)
								{
									Power_On_data_Buff[k] = Notification_pt[j];
									printf("%02X ",Power_On_data_Buff[k]);
									
									FLAG_POWER_ON = 1;
								}
							}
						}
						NEW_POWER_ON_FLAG = 1;						
					}
				}
			}
		}
	}
	else if(Notification_pt[7] == 5)//雙向
	{
		for(i = 0 ;i <= 161 ; i++)
		{
			if(Notification_pt[i] == obis_Power_On_Event_Code[0])
			{
				if(Notification_pt[i+1] == obis_Power_On_Event_Code[1])
				{
					if(Notification_pt[i+2] == obis_Power_On_Event_Code[2])
					{
						if(Notification_pt[i-1] == 0x00 &&  Notification_pt[i-2] == 0x00 && Notification_pt[i-3] == 0x80 && Notification_pt[i-4] == 0xff)
						{
							for(j = i-12, k = 0; j <= i+2 & k <= 14; j++,k++)
							{
								if(NEW_POWER_ON_FLAG == 0)
								{
									Power_On_data_Buff[k] = Notification_pt[j];
									printf("%02X ",Power_On_data_Buff[k]);
									
									FLAG_POWER_ON = 1;
								}
							}
						}
						NEW_POWER_ON_FLAG = 1;
					}
				}
			}
		}
	}
	IWDG_ReloadCounter();
	if( FLAG_POWER_ON == 1)
	{
		for(i= 21; i<= 32; i++)
			Power_On_Event_Buff[i] = Power_On_data_Buff[i-21];//time
		for(i = 42; i <= 44; i++)
			Power_On_Event_Buff[i] = Power_On_data_Buff[i-30];//event code
		
		printf("\nNotification = ");
			for(i = 0; i < sizeof(Power_On_Event_Buff); i++)
		{
			printf("%02X ",Power_On_Event_Buff[i]);
			
		}
		printf("\n");
		for (i=0; i<4; i++)
			tpc_s_iv[8+i] = Power_On_Event_Buff[14+i];
		
		udf_AES_GCM_Encrypt(tpc_guk, tpc_gcm_ak, tpc_s_iv, &Power_On_Event_Buff[18], &cipher[0], &tag[0], 27, 17);
		for (i=0; i<27; i++) // update cipher to buffer
			Power_On_Event_Buff[18+i] = cipher[i];
		printf("tag[i] = ");
		for (i=0; i<12; i++) // update tag to buffer
		{	
			Power_On_Event_Buff[45+i] = tag[i];
			printf("%02X ",tag[i]);
			
		}
		printf("\n");
		// CRC
		crc16=0xFFFF;
		for (i=1; i<sizeof(Power_On_Event_Buff)-3; i++)
		{
			ch=Power_On_Event_Buff[i];
			crc16=UpdateCRC16(crc16, ch);
		}
		
		crc16=~crc16;
		Power_On_Event_Buff[sizeof(Power_On_Event_Buff)-3] = crc16 &0xFF;
		Power_On_Event_Buff[sizeof(Power_On_Event_Buff)-2] = (crc16 >>8) &0xFF;
		
		printf("\n Encrypt Notification = ");
			for(i = 0; i < sizeof(Power_On_Event_Buff); i++)
		{
			printf("%02X ",Power_On_Event_Buff[i]);
			
		}
		printf("\n");
		udf_Rafael_data(TASK_ID,8,(char *)&Power_On_Event_Buff[0],3,(Power_On_Event_Buff[1]-0xA0)*256+Power_On_Event_Buff[2] + 2);
		//Notification_Buff(&Power_On_Event_Buff[0]);	
	}
	else
	{
		printf("NO Power ON NOTIFICATION\n");
	}
}
void Decide_Once(unsigned char *pt, unsigned char *meter_data)
{
	int i = 0;
	
	printf("Decide_Once\n");

	printf("pt[26] = %d\n",pt[26]);
	
	if( pt[26] == 0x01 )//電壓過低
	{
		if(NOTIFICATION_CODE[0] == 0)
		{
			printf("Event code = 1\n");
			for(i=0;i <60 ;i++)
				event_notification_data[i] = meter_data[i];	
			udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);	
			//Notification_Buff(&event_notification_data[0]);
			NOTIFICATION_CODE[0] = 1;
		}
	}
	else if( pt[26] == 0x02 )//沒電
	{
		if(NOTIFICATION_CODE[1] == 0)
		{
			printf("Event code = 2\n");
			for(i=0;i <60 ;i++)
				event_notification_data[i] = meter_data[i];	
			udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);
			//Notification_Buff(&event_notification_data[0]);			
			NOTIFICATION_CODE[1] = 1;
		}
	}
	else if( pt[26] == 0x03 )//記憶體錯誤
	{
		if(NOTIFICATION_CODE[2] == 0)
		{
			printf("Event code = 3\n");
			for(i=0;i <60 ;i++)
				event_notification_data[i] = meter_data[i];	
			udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);
			//Notification_Buff(&event_notification_data[0]);
			//auto_send_type_buff(8,&event_notification_data[0]);
			NOTIFICATION_CODE[2] = 1;
		}
	}
	else if( pt[26] == 0x04 )//非揮發記憶體資料錯誤
	{
			if(NOTIFICATION_CODE[3] == 0)
		{
			printf("Event code = 4\n");
			for(i=0;i <60 ;i++)
				event_notification_data[i] = meter_data[i];	
			udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);
			//Notification_Buff(&event_notification_data[0]);			
			NOTIFICATION_CODE[3] = 1;
		}
	}
	else if( pt[26] == 0x07 )//電壓低電位
	{
		if(NOTIFICATION_CODE[4] == 0)
		{
			printf("Event code = 7\n");
			for(i=0;i <60 ;i++)
				event_notification_data[i] = meter_data[i];	
			udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);
			//Notification_Buff(&event_notification_data[0]);			
			NOTIFICATION_CODE[4] = 1;
		}
	}
	else if( pt[26] == 0x64 )//電表未被程式化
	{
		if(NOTIFICATION_CODE[5] == 0)
		{
			printf("Event code = 100\n");
			for(i=0;i <60 ;i++)
				event_notification_data[i] = meter_data[i];	
			udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);
			//Notification_Buff(&event_notification_data[0]);
			NOTIFICATION_CODE[5] = 1;
		}
	}
	else//其他收到就直接丟
	{
		for(i=0;i <60 ;i++)
			event_notification_data[i] = meter_data[i];
		udf_Rafael_data(1,8,(char *)&event_notification_data[0],3,60);
		//Notification_Buff(&event_notification_data[0]);		
	}	
}
void Network_Traffic(void)
{
	unsigned char Network_Traffic_Buff[24]/*, res[4]*/;
	int i = 0,check_sum = 0;
	struct tm *p;
	u32 Time_Traffic = 0;	
	
	Time_Traffic = now_timer + 3600;
	p = localtime(&Time_Traffic);
	Network_Traffic_Buff[0] = 0x8E;
	for(i = 0;i <= 3;i++)
		Network_Traffic_Buff[i+1] =selfAddress[i];
	Network_Traffic_Buff[5] = 0xFF;
	Network_Traffic_Buff[6] = 0xFF;
	Network_Traffic_Buff[7] = 0xFF;
	Network_Traffic_Buff[8] = 0xFF;
	Network_Traffic_Buff[9] = 0x00;
	Network_Traffic_Buff[10] = 0x0B;
	Network_Traffic_Buff[11] = 0x17;
	Network_Traffic_Buff[12] = p->tm_hour;//時間 02:01~02點資料
	//TX流量

	Network_Traffic_Buff[13]= ELS61_TX_DATA >> 24;
	Network_Traffic_Buff[14]= ELS61_TX_DATA >> 16;
	Network_Traffic_Buff[15]= ELS61_TX_DATA >> 8;
	Network_Traffic_Buff[16]= ELS61_TX_DATA ;
	//RX流量

	Network_Traffic_Buff[17]= CAVLI_RX_DATA >> 24;
	Network_Traffic_Buff[18]= CAVLI_RX_DATA >> 16;
	Network_Traffic_Buff[19]= CAVLI_RX_DATA >> 8;
	Network_Traffic_Buff[20]= CAVLI_RX_DATA ;
	//訊號強度
	Network_Traffic_Buff[21]= Cavli_CSQ;
	
	for(i = 1;i <= 21; i++)
		check_sum+=Network_Traffic_Buff[i];	
	Network_Traffic_Buff[22] = check_sum;
	Network_Traffic_Buff[23] = 0x8E;	
//	RF_MessageQueue(Network_Traffic_Buff, 24, 1);
	
}
void false_data(unsigned char *cmdbuf,u16 len,u8 type)
{
	unsigned char false_data_all[350]={0};
	unsigned short crc16;
	unsigned char cipher[350], tag[16],ch;
	u8 j=0;
	int pt_len = 0 , i = 0, data_len =0,check_sum = 0;	
	
	if(type == 3)
		j = 1;
	else if(type == 4)
		j = 2;
	else
		j = 0;
	printf("false data\n");
	data_len = ((cmdbuf[1]-0xA0)*256+cmdbuf[2]+2);//資料長度
	// update buffer
	cmdbuf[16] = (ic_count>>8) &0xFF;
	cmdbuf[17] = ic_count &0xFF;

	cmdbuf[20+j] = ((ic_count -3) %0x40) +0x40;

	

	// data encrypt
		pt_len=len;
	
	for (i=0; i<4; i++)
		tpc_s_iv[8+i] = cmdbuf[14+j+i];
		
	udf_AES_GCM_Encrypt(tpc_dk, tpc_gcm_ak, tpc_s_iv, &cmdbuf[18+j], &cipher[0], &tag[0], pt_len, 17);

	for (i=0; i<pt_len; i++) // update cipher to buffer
		cmdbuf[18+j+i] = cipher[i];

	for (i=0; i<12; i++) // update tag to buffer
		cmdbuf[18+pt_len+i] = tag[i];

	// CRC
	crc16=0xFFFF;
	for (i=1; i<data_len-3; i++)
	{
		ch=cmdbuf[i];
		crc16=UpdateCRC16(crc16, ch);
	}

	crc16=~crc16;
	cmdbuf[data_len-3] = crc16 &0xFF;
	cmdbuf[data_len-2] = (crc16 >>8) &0xFF;
	printf("buff = ");
	for (i=0; i<data_len; i++)
	{
		printf( "%02X ", cmdbuf[i]);
		
	}
	printf("\n\r");
	
	////8E格式//////
		false_data_all[0] = 0x8E;
		for(i = 0;i <= 3;i++)
			false_data_all[i+1] =selfAddress[i];
		false_data_all[5] = 0xFF;
		false_data_all[6] = 0xFF;
		false_data_all[7] = 0xFF;
		false_data_all[8] = 0xFF;

		data_len = ((cmdbuf[1]-0xA0)*256+cmdbuf[2]+2);//資料長度
		false_data_all[9] = data_len/256;
		false_data_all[10] = (data_len%256)+1;
		false_data_all[11] = type;
		for(i = 0;i <= data_len; i++)
			false_data_all[i+12] = cmdbuf[i];
		for(i = 1;i <= data_len+11; i++)
			check_sum+=false_data_all[i];
		false_data_all[data_len+12] = check_sum;
		false_data_all[data_len+13] = 0x8E;		
//		RF_MessageQueue(false_data_all, data_len+14, 1);
		if(flag_Power_Off == 0)	
		{
				for(i = 0;i <= data_len+13; i++)
				{
					if(type == 3 && auto_read_loadprofile == 1)
						auto_read_loadprofile_data[i] = false_data_all[i];
					if(type == 4 && auto_read_Midnight == 1)
						auto_read_Midnight_data[i] = false_data_all[i];
					if(type == 5 && auto_read_ALT == 1)
						auto_read_ALT_data[i] = false_data_all[i];
//					if(type == 8 && auto_read_Notification == 1)
//						event_notification_data[i] = auto_send_data[i];
				}
		}

}
void SetTouQuanBu()
{
	unsigned char specialTOUobis[9] = {0x0B ,00, 00, 0x0B ,00 ,00 ,0xFF ,0x02 ,00};
	unsigned char ActivityTOUobis[9]= {0x14, 00, 00, 0x0D, 00, 00, 0xFF, 0x06, 00};//typr=[7]

	uint8_t setStart=0, settingNum=0;
	int typeLen=0,lastnum=0,sendPoint=700,i=0;
	//len=0,
	settingNum = saveSETdata[13];//要設定項數
	printf("---setTouQuanBu===================\n\r");
//	len = saveSETdata[9]*256 + saveSETdata[10];
	SETACTION = 0,SQBsetStart = 1;
//- - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - //
	if(SQBsettingNUM >= settingNum)
		SQBsettingNUM = 0xFF;
	if(SQBsettingNUM < settingNum)
	{
			typeLen  	 = saveSETdata[SQBsettingNUM*3 +15]*256 + saveSETdata[SQBsettingNUM*3 +16];
			setStart 	 = saveSETdata[SQBsettingNUM*3+14];
			SETACTION  = (typeLen > sendPoint ) ?  1: 0;
			SQBCT      = (SETACTION == 1)? 1:0;
			lastnum  	 = (typeLen-sendPoint*SETACTION >0)? 0: 1;

		if(SETACTION == 1 && SQBCT == 1)
		{
			printf("\n\rSet transmit/SpecialDay\n\r");
			SQBCTLEN = typeLen;
			for(i= 0; i<typeLen ;i++)
				SQBbuf[i] = saveSETdata[SETQBtmp+ settingNum*3 + 13+i];
			SQBspecial();
		}
		
		if(setStart == 1 && SQBCT == 0) 
		{
			printf("Set1/SpecialDay\n\r");
			udf_Set_Transmit(specialTOUobis,&saveSETdata[SETQBtmp+ settingNum*3 + 13],typeLen,SETACTION,lastnum);
			SETQBtmp += typeLen ;
		}
		else if(setStart == 2)
		{
			printf("Set2/NameID\n\r");
			ActivityTOUobis[7] = 0x06;
			udf_Set_Transmit(ActivityTOUobis,&saveSETdata[SETQBtmp+settingNum*3 + 13],typeLen,SETACTION,lastnum);
			SETQBtmp += typeLen ;
		}
		else if(setStart == 3)
		{
			printf("set3/season\n\r");
			ActivityTOUobis[7] = 0x07;		
			udf_Set_Transmit(ActivityTOUobis,&saveSETdata[SETQBtmp+settingNum*3 + 13],typeLen,SETACTION,lastnum);
			SETQBtmp += typeLen ;
		}
		else if(setStart == 4)
		{
			printf("Set4/week\n\r");
			ActivityTOUobis[7] = 0x08;
			udf_Set_Transmit(ActivityTOUobis,&saveSETdata[SETQBtmp+settingNum*3 + 13],typeLen,SETACTION,lastnum);
			SETQBtmp += typeLen ;
		}
		else if(setStart == 5)
		{	
			printf("Set5/DAY\n\r");
			ActivityTOUobis[7] = 0x09;
			udf_Set_Transmit(ActivityTOUobis,&saveSETdata[SETQBtmp+settingNum*3 + 13],typeLen,SETACTION,lastnum);
			SETQBtmp += typeLen ;
		}
		else if(setStart == 6)
		{	
			printf("Set6/ActionTime\n\r");
			ActivityTOUobis[7] = 0x0A;
			udf_Set_Transmit(ActivityTOUobis,&saveSETdata[SETQBtmp+settingNum*3 + 13],typeLen,SETACTION,lastnum);
			SETQBtmp += typeLen ;
		}
		
		SQBsettingNUM++;
		if(SQBsettingNUM == settingNum)
			HANDSQB =0xFF;
	}
		if(SQBsettingNUM == 0xFF)
		{
			SQBsetStart = 0;
			SQBsettingNUM = 0;
			SETQBtmp = 1;
			HANDSQB = 0;
			memset( saveSETdata ,0,sizeof(saveSETdata));
		}
}

void SQBrespone(uint8_t type,unsigned char *auto_data)
{
		unsigned char SQB_send_data[1000];
		int i,data_len,check_sum =0;

		printf("SQB!!!!!respone!!!!!!!!!111\n\r");
		SQB_send_data[0] = 0x8E;

		for(i = 0;i <= 3;i++)
			SQB_send_data[i+1] =Initial_Value[i];
		SQB_send_data[5] = 0xFF;
		SQB_send_data[6] = 0xFF;
		SQB_send_data[7] = 0xFF;
		SQB_send_data[8] = 0xFF;

		data_len = ((auto_data[1]-0xA0)*256+auto_data[2]+2);//資料長度
		SQB_send_data[9] = data_len/256;
		SQB_send_data[10] = (data_len%256)+1;
		SQB_send_data[11] = type;
		for(i = 0;i <= data_len; i++)
			SQB_send_data[i+12] = auto_data[i];
		for(i = 1;i <= data_len+11; i++)
			check_sum += SQB_send_data[i];
		SQB_send_data[data_len+12] = check_sum;
		SQB_send_data[data_len+13] = 0x8E;
		//4G傳送
//		if(ACTION_CHANGE_KEY == 1)
//			RF_MessageQueue(SQB_send_data, data_len+14, 1);
//		else
//			RF_MessageQueue(SQB_send_data, data_len+14, 1);

		SET_BUSY_FLAG = 0;//bob
		ondemand_idle=0; // frank,201811
}

void Firewall_Set_Check()
{
	int i = 0,check_sum = 0;
	unsigned char FirewallSetBuff[15];
	FirewallSetBuff[0] = 0x8E;
	for(i = 0;i <= 3;i++)
		FirewallSetBuff[i+1] =Initial_Value[i];
	FirewallSetBuff[5] = 0xFF;
	FirewallSetBuff[6] = 0xFF;
	FirewallSetBuff[7] = 0xFF;
	FirewallSetBuff[8] = 0xFF;
	
	//長度
	FirewallSetBuff[9] = 0x00;
	FirewallSetBuff[10] = 0x02;
	
	//type
	FirewallSetBuff[11] = 0x23;
	
	//Set check
	FirewallSetBuff[12] = CheckFirewall;
	
	//CheckSum
	for(i = 1;i <= 12; i++)
		check_sum+=FirewallSetBuff[i];		
	FirewallSetBuff[13] = check_sum;
	FirewallSetBuff[14] = 0x8E;
	
//	RF_MessageQueue(FirewallSetBuff, 15, 1);
}
void Ping_FAN()
{
	int i = 0,check_sum = 0;
	unsigned char PingFANBuff[14];
	PingFANBuff[0] = 0x8E;
	for(i = 0;i <= 3;i++)
		PingFANBuff[i+1] =Initial_Value[i];
	PingFANBuff[5] = 0xFF;
	PingFANBuff[6] = 0xFF;
	PingFANBuff[7] = 0xFF;
	PingFANBuff[8] = 0xFF;
	
	//長度
	PingFANBuff[9] = 0x00;
	PingFANBuff[10] = 0x01;
	
	//type
	PingFANBuff[11] = 0x24;
	
	//CheckSum
	for(i = 1;i <= 11; i++)
		check_sum+=PingFANBuff[i];		
	PingFANBuff[12] = check_sum;
	PingFANBuff[13] = 0x8E;
//	RF_MessageQueue(PingFANBuff, 14, 1);
}
void SET_FAN_TIME()
{
	int i = 0,check_sum = 0;
	unsigned char SETFANBuff[15];
	SETFANBuff[0] = 0x8E;
	for(i = 0;i <= 3;i++)
		SETFANBuff[i+1] =Initial_Value[i];
	SETFANBuff[5] = 0xFF;
	SETFANBuff[6] = 0xFF;
	SETFANBuff[7] = 0xFF;
	SETFANBuff[8] = 0xFF;
	
	//長度
	SETFANBuff[9] = 0x00;
	SETFANBuff[10] = 0x02;
	
	//type
	SETFANBuff[11] = 0x27;
	
	SETFANBuff[12] = 0x00;
	//CheckSum
	for(i = 1;i <= 12; i++)
		check_sum+=SETFANBuff[i];		
	SETFANBuff[13] = check_sum;
	SETFANBuff[14] = 0x8E;
//	RF_MessageQueue(SETFANBuff, 15, 1);
}
void Ping_Meter()
{
	int i = 0,check_sum = 0;
	unsigned char PingMeterBuff[15];
	PingMeterBuff[0] = 0x8E;
	for(i = 0;i <= 3;i++)
		PingMeterBuff[i+1] =Initial_Value[i];
	PingMeterBuff[5] = 0xFF;
	PingMeterBuff[6] = 0xFF;
	PingMeterBuff[7] = 0xFF;
	PingMeterBuff[8] = 0xFF;
	
	//長度
	PingMeterBuff[9] = 0x00;
	PingMeterBuff[10] = 0x02;
	
	//type
	PingMeterBuff[11] = 0x25;
	
	//Set check
	PingMeterBuff[12] = PingCheckMeter;
	
	//CheckSum
	for(i = 1;i <= 12; i++)
		check_sum+=PingMeterBuff[i];		
	PingMeterBuff[13] = check_sum;
	PingMeterBuff[14] = 0x8E;
	
//	RF_MessageQueue(PingMeterBuff, 15, 1);
}
void Power_Off_Function()
{
	int i = 0;
	char Rafael_data[1500],recv_c;
	int Rafael_datalen = 0,len = 0;
	uint64_t powertimeend,powertimestart;
		
	Rafael_datalen = 13 + ipv6_length ; 

		//header
	Rafael_data[0] = 0x93;
	
	//data len (Rafael_command~checksum)
	Rafael_data[1] = (Rafael_datalen-3)/256;
	Rafael_data[2] = (Rafael_datalen-3)%256;
	
	//Rafael type
	if(target_pos == 4)
		Rafael_data[3] = 0x30;
	else if(target_pos == 2 || target_pos == 3)
		Rafael_data[3] = 0x03;
	
	//ipv6長度
	Rafael_data[4] = ipv6_length;
	
	//ipv6地址
	for(i = 0; i < ipv6_length; i++)
		Rafael_data[i+5] = ipv6_output[i];
	
	len = 5 + ipv6_length;
	
	//type
	Rafael_data[len] = 0x1c;
	
	//task id
	Rafael_data[len+1] = 0x00;
	Rafael_data[len+2] = 0x01;
	
	Rafael_data[len + 3] = now_timer>>24;  
	Rafael_data[len + 4] = now_timer>>16;  
	Rafael_data[len + 5] = now_timer>>8;
	Rafael_data[len + 6] = now_timer;  	

	
	Rafael_data[len + 7] = calculate_checksum((char *)&Rafael_data[0],(Rafael_datalen-1));
	
	printf("Power_Off_buff = ");
	Power_Off_length = 0 + Rafael_datalen;
	
	for(i = 0;i < Power_Off_length;i++)
	{
		
		Power_Off_buff[i] = Rafael_data[i];
		printf("%02X ",Power_Off_buff[i]);
		
	}
	printf("\n");
	
	if(target_pos == 2 || target_pos == 3)//router || child
	{
		powertimestart = (uint64_t)now_time + RTC_CNT;
		powertimeend  = (uint64_t)now_time + RTC_CNT;
		IWDG_ReloadCounter();
		printf("send last gasp countdown\n");
		while(powertimeend <= powertimestart + (denominator%11))
		{
			powertimeend  = (uint64_t)now_time + RTC_CNT;
		}
		printf("send ~");
			for(i=0;i< Power_Off_length;i++)
		{
			recv_c=Rafael_data[i];
			USART_SendData(UART7, recv_c);
			while(!(UART7->STS & USART_FLAG_TXE));
		}
//		udf_Cavli_Send(Rafael_data);
		memset(Rafael_data, 0, sizeof(Rafael_data));
	}
	else if(target_pos == 4)//leader 
	{
		printf("send power off\n");
		//udf_DAS_Transmit((char *)&Rafael_data[0],Power_Off_length);
	}

}


void Notification_Buff(unsigned char *auto_data)
{
	unsigned char auto_send_data[1000];
//	
	int i,data_len,check_sum =0;

//#elif AMType == 2
	auto_send_data[0] = 0x8E;
	for(i = 0;i <= 3;i++)
		auto_send_data[i+1] =selfAddress[i];
	auto_send_data[5] = 0xFF;
	auto_send_data[6] = 0xFF;
	auto_send_data[7] = 0xFF;
	auto_send_data[8] = 0xFF;

	data_len = ((auto_data[1]-0xA0)*256+auto_data[2] + 2);//資料長度
	auto_send_data[9] = data_len/256;
	auto_send_data[10] = (data_len%256) + 1;
	auto_send_data[11] = 0x08;

	
	for(i = 0;i <= data_len; i++)
		auto_send_data[i+12] = auto_data[i];
	for(i = 1;i <= data_len+11; i++)
		check_sum+=auto_send_data[i];
	auto_send_data[data_len+12] = check_sum;
	auto_send_data[data_len+13] = 0x8E;
	
//	if((NOT_COMPLETELY_POWER_OFF == 1 && POWERONFLAG == 1) || POWER_ON_NOTIFICATION_FLAG == 1)
//	{
//		for(i = 0;i <= data_len+13; i++)
//		{
//			Not_Completely_Power_On_Buff[i] = auto_send_data[i];
//		}
//		POWERONFLAG = 0;
//		POWERONDATAREADY =1;
//		if(POWER_ON_NOTIFICATION_FLAG == 1) 
//		{
//			POWER_ON_NOTIFICATION_FLAG = 0;
//			POWERONDATAREADY =1;
//		}
//	}
//	else
//		RF_MessageQueue(auto_send_data, data_len+14, 1);
}
void on_Demand_Task_Assembly(unsigned char *auto_data,uint16_t ct_len,unsigned char *pt_confirm)
{
//	unsigned char auto_send_data[1000];
	
	int i = 0 ,data_len,j = 0;//,check_sum = 0
	unsigned char obis_data[10]={	0x00, 0x07, 0x01, 0x00,  0x63, 0x01, 0x00, 0xFF, 0x02, 0x00};
	data_len = ct_len;
//	for(i = 0;i < data_len; i++)
//		auto_send_data[i] = pt_confirm[i];
//	
	printf("pt[1] = %d , pt[3] = %d\n\r",pt_confirm[1],pt_confirm[3]);
	
	if((pt_confirm[1] == 0x02 && pt_confirm[3] == 0x01) || (pt_confirm[1] == 0x02 && pt_confirm[3] == 0x00) || (pt_confirm[1] == 0x01 && pt_confirm[3] == 0x00) || pt_confirm[1] == 0x01)
	{
		if(Task_count_all == Task_count)
		{	

			for(i=0,j=0;i<data_len;i++,j++)
			{
				On_Demand_Task_Buff[j] = pt_confirm[i];
				printf("%02X ",On_Demand_Task_Buff[j]);
				
			}
			On_Demand_length = On_Demand_length + data_len;
			printf("On_Demand_length = %d \n",On_Demand_length);
			
		}
		else
		{
			for(i=0,j=On_Demand_length;i<data_len;i++,j++)
			{
				On_Demand_Task_Buff[j] = pt_confirm[i];
				printf("%02X ",On_Demand_Task_Buff[j]);
				
			}
			On_Demand_length = On_Demand_length + data_len;
			printf("On_Demand_length = %d \n",On_Demand_length);
			
		}
		
		Task_count--;
		
		if(Task_count > 0)
		{
			printf("Task_count = %d FIRST = %02X  END = %02X \n" ,Task_count,(Task_count_all-Task_count)*9+1,(Task_count_all-Task_count)*9+9);
			
			
			for(i = (Task_count_all-Task_count)*9 ,j=1 ;i <(Task_count_all-Task_count)*9 + 9; i++,j++)
				obis_data[j] = On_Demand_Task_Command[i];
			udf_GetData_Request(obis_data, ic_count,1);
		}
		if(Task_count == 0)
		{	
			printf("On_Demand_Task_Buff = ");
			for(i= 0 ;i<On_Demand_length;i++)
			{
				printf("%02X ",On_Demand_Task_Buff[i]);
				
			}
			printf("\n");
			udf_Rafael_data(TASK_ID,7,(char *)&On_Demand_Task_Buff[0],3,On_Demand_length);
			memset(On_Demand_Task_Buff, 0, sizeof(On_Demand_Task_Buff));
			On_Demand_length = 0;
			On_Demand_Reading_Type = 0;
			ondemand_idle=0; // frank,201811
		}
	}
	else
	{
		On_Demand_Retry++;
		if(On_Demand_Retry < 2)
		{
			for(i = (Task_count_all-Task_count)*9 + 1,j=1 ;i <(Task_count_all-Task_count)*9 + 10; i++,j++)
					obis_data[j] = On_Demand_Task_Command[i];
			udf_GetData_Request(obis_data, ic_count,1);
		}
		else
		{
			
			memset(On_Demand_Task_Buff, 0, sizeof(On_Demand_Task_Buff));
			On_Demand_length = 0;
			On_Demand_Reading_Type = 0;
			ondemand_idle=0;
			On_Demand_Retry = 0;
		}
	}
}

int is_hex_digit(char c) {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}
// Function name: find_first_ipv6
// Input: input_str is the input string, ipv6_output is the output IPv6 address
// Output: Returns 0 if the first IPv6 address is found successfully, otherwise returns -1
// Purpose: Searches for the first IPv6 address in the input string and stores the result in ipv6_output.

int find_first_ipv6(char *input_str, char *ipv6_output) {
    int colon_count = 0, ipv6_count = 0;
    
    char *p = input_str;
    char *ipv6_start, *ipv6_end, *next_line, *result;
    char *leader_pos = strstr(input_str, "Change to leader");
    char *router_pos = strstr(input_str, "Change to router");
    char *child_pos = strstr(input_str, "Change to child");
		char *detached_pos = strstr(input_str, "Change to detached");
    size_t len;


    if (leader_pos != NULL && (router_pos == NULL || leader_pos < router_pos) && (child_pos == NULL || leader_pos < child_pos))
		{ 
        target_pos = 4; // leader
				read_targetpos = 1;
			//	GPIO_SetBits(GPIOB, GPIO_Pins_6);
		}
		else if (router_pos != NULL && (leader_pos == NULL || router_pos < leader_pos) && (child_pos == NULL || router_pos < child_pos))
		{ 
        target_pos = 2; // router
				read_targetpos = 1;
				//GPIO_SetBits(GPIOB, GPIO_Pins_6);
		}
    else if (child_pos != NULL && (leader_pos == NULL || child_pos < leader_pos) && (router_pos == NULL || child_pos < router_pos)) 
		{
        target_pos = 3; // child
				read_targetpos = 1;
				//GPIO_SetBits(GPIOB, GPIO_Pins_6);
		}
		else if (detached_pos != NULL && (leader_pos == NULL || detached_pos < leader_pos) && (router_pos == NULL || child_pos < router_pos)) 
		{	
			printf("detached !\n");
			GPIO_ResetBits(GPIOB, GPIO_Pins_6);
			read_targetpos = 0;
		}
		else
		{
			read_targetpos = 0;
		}

    if (read_targetpos == 1) {
        while (*p) {
            if (*p == ':') {
                ++colon_count;
            } else if (!is_hex_digit(*p)) {
                colon_count = 0;
            }

            if (colon_count == 7) {
                ipv6_end = p + 1;
                while (ipv6_end > input_str && is_hex_digit(*(ipv6_end - 1))) {
                    --ipv6_end;
                }
                ipv6_start = ipv6_end - 1;
                while (ipv6_start > input_str && (is_hex_digit(*ipv6_start) || *ipv6_start == ':')) {
                    --ipv6_start;
                }
                ++ipv6_start;

                next_line = strpbrk(ipv6_end, "\r\n");
                if (next_line != NULL) {
                    ipv6_end = next_line;
                } else {
                    ipv6_end = input_str + strlen(input_str);
                }

                len = ipv6_end - ipv6_start;
                result = (char *)malloc(len + 1);
                if (result == NULL) {
                    return -1;
                }
                memcpy(result, ipv6_start, len);
                result[len] = '\0';

                ipv6_count++;
								if(target_pos == 4)
								{
									if (ipv6_count == 1) {
											strcpy(Virtual_IPv6, result);  // 存入 Virtual_IPv6
											
									} else if (ipv6_count == 3) {
											strcpy(ipv6_output, result);  // 存入 ipv6_output
										
											free(result);
											return 0;
									}
								}
								else if(target_pos == 2 || target_pos == 3)
								{
									if (ipv6_count == 1) {
											strcpy(Virtual_IPv6, result);  // 存入 Virtual_IPv6
											
									} else if (ipv6_count == 2) {
											strcpy(ipv6_output, result);  // 存入 ipv6_output
										
											free(result);
											return 0;
									}
								}

                free(result);
                p = ipv6_end;  //重新初始化P指針
            }

            ++p;
        }
    }

    return -1;  // 未找到ipv6地址
}
unsigned short calculate_checksum(char *data, int len) {
		unsigned long sum = 0;
		int i = 0, checksum1 = 0;
    
	if(CRCCHECK == OPEN)
		printf( "len = %d uart_len2 = %d checksum buff:\n\r",len,uart_len2);

	if(CRCCHECK == OPEN)
	{
		log_info("\n========= Verify CRC DATA =========");
    for(i=0;i<len;i++)
		{
			printf( "%02X ",data[i]);
			
		}
		printf("\n\r");
		log_info("===================================");
	}

    for(i=0;i<len;i++)
			sum = sum + data[i];
		checksum1 = sum%256;
	if(CRCCHECK == OPEN)
		printf( "checksum = %02X\n\r",checksum1);
//		
		return checksum1;
}
void Set_IP(char *data,u8 len)
{
	int i = 0;
	char ipv6[258]={0x93, 0x00, 0x1D, 0x01, 0x66, 0x64, 0x30, 0x30, 0x3A, 0x64, 0x62, 0x38, 0x3A, 0x30, 0x3A, 0x30, 0x3A, 
									0x30, 0x3A, 0x66, 0x66, 0x3A, 0x66, 0x65, 0x30, 0x30, 0x3A, 0x66, 0x63, 0x30, 0x30};
	char recv_c;
	ipv6[2] = len + 2;
	for(i=4;i<(len+4);i++)
	{
		ipv6[i] = data[i-4];
	}
	ipv6[len+4] =calculate_checksum((char *)&ipv6[0],(len+4));
	printf("======================set ip=================\n\r");
	for(i=0;i<=(len+4);i++)
	{
		printf("%02X ",ipv6[i]);
		
	}
	printf("\n\r==============================================\n\r"); 

	for(i=0;i<=(len+4);i++)
	{
		recv_c=ipv6[i];
		USART_SendData(UART7, recv_c);
		while(!(UART7->STS & USART_FLAG_TXE));
	}
}
void udf_DAS_Transmit(char *meter_data, u16 RF_len)
{
	char Rafael_data[1500]={0};
	int i = 0,DAS_len = 0,j;
	
	DAS_len =  RF_len + 10 + 1;
	if((DAS_len + 4) > 1420)
	{
		log_info("DAS Transmit Length too long");
		return;
	}
	Rafael_data[0] = 0x8E;
	Rafael_data[1] = DAS_len/256;
	Rafael_data[2] = DAS_len%256;
	//4g
	memcpy(&Rafael_data[3],&Serial_Number[2],10);

	for(i = 13,j=0; i < (13 + RF_len); i++,j++)
		Rafael_data[i] = meter_data[j];
	Rafael_data[DAS_len + 2] = calculate_checksum((char *)&Rafael_data[1],(DAS_len+1));
	Rafael_data[DAS_len + 3] = 0x8E;
	

	IWDG_ReloadCounter();
	if(POLLING_FLAG)
	{
	  for(i=0; i<sendIndex; i++)
		{
			if(memcmp(RF_Block_Queue[i],Rafael_data,(DAS_len + 4)) == 0)
			{
				log_info("Confirming that there is already a polling command packet in the queue, do not add a new command.");
				return;
			}				
		}
	}
	if(OTASTART == OTA_DOWNLOAD)
	{
		if((uint8_t)Rafael_data[17+Rafael_data[17]+1] == 0xFC)
		{
			for(i=0; i<sendIndex; i++)
			{
				if(memcmp(RF_Block_Queue[i],Rafael_data,(DAS_len + 4)) == 0)
				{
					log_info("Confirming that there is already a 0xFC OTA command packet in the queue, do not add a new command.");
					return;
				}				
			}
		}
	}
	if(MAA_flag != STATUS_REGISTRATION_COMPLETE)
	{
		if((uint8_t)Rafael_data[17+Rafael_data[17]+1] == 0x02)
		{
			for(i=0; i<sendIndex; i++)
			{
				if(memcmp(RF_Block_Queue[i],Rafael_data,(DAS_len + 4)) == 0)
				{
					log_info("Confirming that there is already a 0x02 Register command packet in the queue, do not add a new command.");
					return;
				}				
			}
		}
	}
	if(Assemble_RF_flag == 0 && target_pos == 4)
	{
		if(flag_Power_Off == 0)	
		{
			if(On_Demand_ID == 1)
			{
				if(CONTINUE_BUSY == 0 && POWERONFLAG == 0)
				{
					if (sendIndex >= QUEUE_SIZE) 
					{
							// 隊列已滿，進行錯誤處理
						log_info("Send Command buffer full , %d / %d",sendIndex,QUEUE_SIZE);
						
						return;
					}
					memcpy(RF_Block_Queue[sendIndex], Rafael_data, COMMAND_LENGTH);
					sendIndex++;
					log_info("Save Command to NBIOTQueue %d / %d ",sendIndex,QUEUE_SIZE);
					memset(Rafael_data, 0, sizeof(Rafael_data));
					On_Demand_ID = 0;
				}
				else
				{				
					NBIOT_SendFunction(Rafael_data,0x20,0x00,DAS_len+4);
					memset(Rafael_data, 0, sizeof(Rafael_data));
					On_Demand_ID = 1;
				}
			}
			else
			{
				if(CONTINUE_BUSY == 0 && POWERONFLAG == 0)
				{
					if (sendIndex >= QUEUE_SIZE) 
					{
							// 隊列已滿，進行錯誤處理
						log_info("Send Command buffer full , %d / %d",sendIndex,QUEUE_SIZE);
						
						return;
					}
					memcpy(RF_Block_Queue[sendIndex], Rafael_data, COMMAND_LENGTH);
					sendIndex++;
					log_info("Save Command to NBIOTQueue %d / %d ",sendIndex,QUEUE_SIZE);
					memset(Rafael_data, 0, sizeof(Rafael_data));
				}
				else
				{
					NBIOT_SendFunction(Rafael_data,0x20,0x00,DAS_len+4);
					memset(Rafael_data, 0, sizeof(Rafael_data));
				}
			}
		
		}
		else
		{
			NBIOT_SendFunction(Rafael_data,0x20,0x00,DAS_len+4);
			memset(Rafael_data, 0, sizeof(Rafael_data));
		}
	}
	else if(Assemble_RF_flag == 1 )
	{
		Assemble_RF_flag = 0;	
		NBIOT_SendFunction(Rafael_data,0x20,0x00,DAS_len+4);
	}
}
void udf_Broadcast_Rafael_data(u16 task_id,u8 type,char *meter_data,u8 Rafael_command,u16 meter_len)
{
	char Rafael_data[1500],recv_c;
	int i = 0,Rafael_datalen = 0,len = 0;
	u8 Broadcast_length = 7;
	
	//total len
	Rafael_datalen = 9 + Broadcast_length + meter_len; 
	
	//header
	Rafael_data[0] = 0x93;
	
	//data len (Rafael_command~checksum)
	Rafael_data[1] = (Rafael_datalen-3)/256;
	Rafael_data[2] = (Rafael_datalen-3)%256;
	
	//Rafael type

	Rafael_data[3] = 0x03;
	
	//ipv6長度
	Rafael_data[4] = 7;
	
	//ipv6地址
	for(i = 0; i < Broadcast_length; i++)
		Rafael_data[i+5] = Broadcast_ip[i];
	
	len = 5 + Broadcast_length;
	
	//type
	Rafael_data[len] = type;

	
	//task id
	Rafael_data[len+1] = task_id/256;
	Rafael_data[len+2] = task_id%256;
		
		
	for(i = 0; i < meter_len; i++)
		Rafael_data[len+i+3] = meter_data[i];
	
	Rafael_data[len + meter_len + 3] = calculate_checksum((char *)&Rafael_data[0],(Rafael_datalen-1));
	IWDG_ReloadCounter();
	printf("buffer: \n");
	for(i = 0;i< Rafael_datalen;i++)
	{
		printf( "%02X ",Rafael_data[i]);
		
	}
	printf("\n");
	for(i = 0;i< Rafael_datalen;i++)
	{
		recv_c=Rafael_data[i];
		USART_SendData(UART7, recv_c);
		while(!(UART7->STS & USART_FLAG_TXE));
	}

	
}
void send_Rafael_command(char *command_data,u8 Rafael_command,u16 command_len)
{
	char Rafael_data[1500],recv_c;
	int i = 0,Rafael_datalen = 0,len = 0;
	
	//total len
	Rafael_datalen = 5 + command_len; 
	
	//header
	Rafael_data[0] = 0x93;
	
	//data len (Rafael_command~checksum)
	Rafael_data[1] = (Rafael_datalen-3)/256;
	Rafael_data[2] = (Rafael_datalen-3)%256;
	
	//Rafael type
	Rafael_data[3] = Rafael_command;

					
	for(i = 0; i < command_len; i++)
		Rafael_data[i+4] = command_data[i];
	len = 4 + command_len;
	
	Rafael_data[len] = calculate_checksum((char *)&Rafael_data[0],(Rafael_datalen-1));
	IWDG_ReloadCounter();
	
	printf("send command \n");
	for(i=0;i<Rafael_datalen;i++)
	{
		printf("%02X ",Rafael_data[i]);
		
	}
	printf("\n");
	for(i=0;i<Rafael_datalen;i++)
	{
		recv_c=Rafael_data[i];
		USART_SendData(UART7, recv_c);
		while(!(UART7->STS & USART_FLAG_TXE));
	}
	memset(Rafael_data, 0, sizeof(Rafael_data));
	
}

void udf_Rafael_Evkdata(char *meter_data,u8 Rafael_command,u16 meter_len)
{
	char Rafael_data[1000],recv_c;
	int i = 0,Rafael_datalen = 0;
	
	//total len
	Rafael_datalen = 2 + meter_len;  
	//header
	Rafael_data[0] = 0x93;
	
	//data len (Rafael_command~checksum)
	Rafael_data[1] = Rafael_datalen/256;
	Rafael_data[2] = Rafael_datalen%256;
	
	//Rafael type
	Rafael_data[3] = Rafael_command;
		
	for(i = 0; i < meter_len; i++)
		Rafael_data[i+4] = meter_data[i];
	
	Rafael_data[meter_len + 4] = calculate_checksum((char *)&Rafael_data[0],(Rafael_datalen+2));
	IWDG_ReloadCounter();

	log_info("========= send evk =========");
	for(i=0;i<meter_len + 5;i++)
	{
		printf("%02X ",Rafael_data[i]);	
	}
	log_info("\n\r============================");
	for(i=0;i<meter_len + 5;i++)
	{
		recv_c=Rafael_data[i];
		USART_SendData(UART7, recv_c);
		while(!(UART7->STS & USART_FLAG_TXE));
	}
}


void udf_Rafael_data(u16 task_id,u8 type,char *meter_data,u8 Rafael_command,u16 meter_len)
{
	char Rafael_data[1500],recv_c;
	int i = 0,Rafael_datalen = 0,len = 0;
	//total len
	Rafael_datalen = 9 + ipv6_length + meter_len; 
	
	//header
	Rafael_data[0] = 0x93;
	
	//data len (Rafael_command~checksum)
	Rafael_data[1] = (Rafael_datalen-3)/256;
	Rafael_data[2] = (Rafael_datalen-3)%256;
	
	//Rafael type
	if(target_pos == 4)
		Rafael_data[3] = 0x30;
	else if(target_pos == 2 || target_pos == 3)
		Rafael_data[3] = 0x03;
	
	//ipv6長度
	Rafael_data[4] = ipv6_length;
	
	//ipv6地址
	for(i = 0; i < ipv6_length; i++)
		Rafael_data[i+5] = ipv6_output[i];
	
	len = 5 + ipv6_length;
	
	//type
	Rafael_data[len] = type;

	// Check if it is a polling command
	if(type == 0x28)
		POLLING_FLAG = 1;
	else 
		POLLING_FLAG = 0;
	
	
	//task id
	Rafael_data[len+1] = task_id/256;
	Rafael_data[len+2] = task_id%256;
		
		
	for(i = 0; i < meter_len; i++)
		Rafael_data[len+i+3] = meter_data[i];
		
	Rafael_data[len + meter_len + 3] = calculate_checksum((char *)&Rafael_data[0],(Rafael_datalen-1));
	IWDG_ReloadCounter();
	
	if(target_pos == 2 || target_pos == 3)//router || child
	{
//		printf("Rafael_data:\n\r");
//		for(i=0;i<Rafael_datalen;i++)
//		{		
//		printf( "%02X ", Rafael_data[i]);
//		
//		}
//		printf("\n\r");
		//
		if(flag_Power_Off == 0)	
		{
			if(On_Demand_ID == 1)
			{
				if(CONTINUE_BUSY == 0 && POWERONFLAG == 0)
				{	
					if(Broadcast_savebuff_flag == 0)
					{
						if (sendIndex >= QUEUE_SIZE) 
						{
								// 隊列已滿，進行錯誤處理
							log_info("Send Command buffer full , %d / %d",sendIndex,QUEUE_SIZE);
							
							return;
						}
						memcpy(RF_Block_Queue[sendIndex], Rafael_data, COMMAND_LENGTH);
						sendIndex++;
						log_info("Save Command to CavliQueue %d / %d ",sendIndex,QUEUE_SIZE);
						memset(Rafael_data, 0, sizeof(Rafael_data));
						On_Demand_ID = 0;
					}
					else
					{						
						memcpy(Broadcast_buffer, Rafael_data, Rafael_datalen);
						Broadcast_savebuff_flag = 0;
						Broadcast_flag = 1;
						Broadcast_delaysend_start = (uint64_t)now_time + RTC_CNT;
						On_Demand_ID = 0;
					}
				}
				else
				{
					Change_the_Virtual_Leader_IPv6();
					Set_IP(&Virtual_leader_ipv6[0],virtual_ipv6_length);//
					
					Rafael_datalen = Rafael_data[1]*256 + Rafael_data[2] + 3;
					for(i=0;i<Rafael_datalen;i++)
					{
						recv_c=Rafael_data[i];
						USART_SendData(UART7, recv_c);
						while(!(UART7->STS & USART_FLAG_TXE));
					}
					memset(Rafael_data, 0, sizeof(Rafael_data));
					On_Demand_ID = 1;
				}
			}
			else
			{
				if(CONTINUE_BUSY == 0 && POWERONFLAG == 0)
				{
					printf("\n\r into queue\n\r");
					if (sendIndex >= QUEUE_SIZE) 
					{
							// 隊列已滿，進行錯誤處理
						log_info("Send Command buffer full , %d / %d",sendIndex,QUEUE_SIZE);
						
						return;
					}
					memcpy(RF_Block_Queue[sendIndex], Rafael_data, COMMAND_LENGTH);
					sendIndex++;
					log_info("Save Command to CavliQueue:     %d / %d ",sendIndex,QUEUE_SIZE);
		//				udf_Cavli_Send((unsigned char *)Rafael_data);
					memset(Rafael_data, 0, sizeof(Rafael_data));
						//RF_MessageQueue(auto_send_data, data_len+14, 1);
				}
				else
				{
					printf("\n\r send \n\r");
					Rafael_datalen = Rafael_data[1]*256 + Rafael_data[2] + 3;
					for(i=0;i<Rafael_datalen;i++)
					{
						recv_c=Rafael_data[i];
						USART_SendData(UART7, recv_c);
						while(!(UART7->STS & USART_FLAG_TXE));
					}
					memset(Rafael_data, 0, sizeof(Rafael_data));
				}
			}
	
	}
		else
		{
			Change_the_Virtual_Leader_IPv6();
			Set_IP(&Virtual_leader_ipv6[0],virtual_ipv6_length);//
			
			Rafael_datalen = Rafael_data[1]*256 + Rafael_data[2] + 3;
			for(i=0;i<Rafael_datalen;i++)
			{
				recv_c=Rafael_data[i];
				USART_SendData(UART7, recv_c);
				while(!(UART7->STS & USART_FLAG_TXE));
			}
			memset(Rafael_data, 0, sizeof(Rafael_data));
		}
			
			////////
		
		
		
	/*	
		for(i=0;i<Rafael_datalen;i++)
		{
			recv_c=Rafael_data[i];
			USART_SendData(UART7, recv_c);
			while(!(UART7->STS & USART_FLAG_TXE));
		}

		memset(Rafael_data, 0, sizeof(Rafael_data));
	*/
	}
	else if(target_pos == 4)//leader 
	{
		log_info("Rafael_data:");
		for(i=0;i<Rafael_datalen;i++)
		{		
			printf( "%02X ", Rafael_data[i]);

		}
		printf("\n\r");
		udf_DAS_Transmit((char *)&Rafael_data[0],Rafael_datalen);
	}
}
void RFSTART()
{
	GPIO_ResetBits(GPIOB, GPIO_Pins_8);
	Delay2(300);
	printf("Reset_RF\n\r");
	GPIO_SetBits(GPIOB, GPIO_Pins_8);
	GPIO_ResetBits(GPIOB, GPIO_Pins_0);  //GPIO30 =1

	printf("Reset_OK\n\r");
	
}
void Queue_processing(void)
{
	char receivecommand[COMMAND_LENGTH],sendcommand[COMMAND_LENGTH],recv_c;
	int i=0,Rafael_datalen = 0,childdata_len = 0;
	

	 //如果接收隊列不為空且不忙碌時，取出命令進行處裡
		if (receiveIndex > 0 && receivebusyflag == 0 && CONTINUE_BUSY == 0 && On_Demand_Reading_Type == 0 && Batch_reading_of_delay == 0) 
		{
				
				memcpy(receivecommand, ELS61_Block_Queue[0], COMMAND_LENGTH);
				for (i = 0; i < receiveIndex - 1; i++) 
				{
						memcpy(ELS61_Block_Queue[i], ELS61_Block_Queue[i + 1], COMMAND_LENGTH);
				} 
				log_info("Command buffer , %d / %d",receiveIndex,ELS61QUEUE_SIZE);
				
				
				receiveIndex--;
			
				// 處理命令
				processCommand((unsigned char *)receivecommand);
				
		}
	
		// 如果發送隊列不為空，取出命令並發送
		if (sendIndex > 0 && sendrfbusyflag == 0 && sendels61busyflag == 0 && CONTINUE_BUSY == 0 && On_Demand_Reading_Type == 0 && NB_Transmit_Fail_Flag == 0) 
		{
				els61closeflag = 0;
				memcpy(sendcommand, RF_Block_Queue[0], COMMAND_LENGTH);
				for (i = 0; i < sendIndex - 1; i++) {
					 memcpy(RF_Block_Queue[i], RF_Block_Queue[i + 1], COMMAND_LENGTH);
				}
							
				if(target_pos == 2 || target_pos == 3)
					sendIndex--;
				else if(target_pos == 4 && NBIOTReady == STATUS_4G_Ready)
					sendIndex--;
				//發送命令
				if(target_pos == 4 && NBIOTReady == STATUS_4G_Ready)
				{
					
					if((unsigned char )sendcommand[0] == 0x93)
					{
						IWDG_ReloadCounter();
						childdata_len = sendcommand[1]*256 + sendcommand[2] + 3;
						log_info("Send Command buffer  %d / %d",sendIndex+1,QUEUE_SIZE);	
						sendels61busyflag = 1;
						sendels61busyflagstart = (u32)now_time + RTC_CNT;
						Assemble_RF_flag = 1;
						udf_DAS_Transmit((char *)&sendcommand[0],childdata_len);
					}
					else
					{
						log_info("Send Command buffer  %d / %d",sendIndex+1,QUEUE_SIZE);
						sendels61busyflag = 1;
						sendels61busyflagstart = (u32)now_time + RTC_CNT;
						lastCommand.Command_length =sendcommand[1]*256 + sendcommand[2] + 4;
						lastCommand.Retry_count = 0;
						memcpy(lastCommand.Commandbuffer, sendcommand, COMMAND_LENGTH);
						NBIOT_SendFunction(sendcommand,0x20,0x00,lastCommand.Command_length);
					}
				}
				else if(target_pos == 2 || target_pos == 3)
				{	
					log_info("Send Command buffer  , %d / %d",sendIndex+1,QUEUE_SIZE);
					
					Change_the_Virtual_Leader_IPv6();
					Set_IP(&Virtual_leader_ipv6[0],virtual_ipv6_length);
					sendrfbusyflag = 1;
					sendrfbusyflagstart = (u32)now_time + RTC_CNT;
					Rafael_datalen = sendcommand[1]*256 + sendcommand[2] + 3;
					memcpy(Send_RF_lastcommand, (char *)sendcommand, Rafael_datalen);
					
					
					for(i=0;i<Rafael_datalen;i++)
					{
						recv_c=sendcommand[i];
						USART_SendData(UART7, recv_c);
						while(!(UART7->STS & USART_FLAG_TXE));
					}
					sendrfbusyflag = 0;
					sendrfbusyflagstart = 0;
				}
		}
		


		
}
void processCommand(unsigned char* recvbuf) 
{
	
	uint8_t actionkey_resend_FLAG = 0,ipv6check = 0,plaintext_location = 0;
	uint16_t i = 0, dataLen = 0, j = 0;//, k = 0
	uint16_t ipv6_len = 0;
	char recv_c;
	unsigned char obis[8]={0};
	char obis_code[50]={0};
	if(recvbuf[1]*256 + recvbuf[2] + 4 <= 1500)
	{
			dataLen = 256 * recvbuf[1] + recvbuf[2] + 4;
		if(target_pos == 2 || target_pos == 3)
			dataLen = 256 * recvbuf[8] + recvbuf[9] + 4 + 8;
		dataLen = (dataLen >0x8000)? dataLen-0x8000:dataLen ;//bob
	}
	
	log_info("dataLen = %d / 1500",dataLen);
	
	ipv6_len = recvbuf[11];//0615
	log_info("================================ Receive Queue Command ================================");
	for(i = ipv6_len + 12; i < dataLen; i++)
	{
		printf("%02X ",recvbuf[i]);
		
	}
	printf("\n");
	log_info("=======================================================================================");
	for(i = 12; i < 12 + recvbuf[11]; i++)
	{
		if(recvbuf[i] == ipv6_output[i-12])
		{
			ipv6check++;
		}
	}
	if(ipv6check == ipv6_length)//判斷ipv6是否正確
	{
		if(recvbuf[ipv6_len + 13]*256 + recvbuf[ipv6_len + 14] < 65535)
			TASK_ID = recvbuf[recvbuf[11] + 13]*256 + recvbuf[recvbuf[11] + 14];
		ipv6check = 0;
		if(recvbuf[ipv6_len + 12] == 0xA1)
		{
			Socket_CONNECT_StartTime = (uint64_t)now_time + RTC_CNT;
			HESKEY = 1;
			if(A2_TIMESynchronize == 0 && MAA_flag == STATUS_NOT_OBTAINED_KEY)
			{
				plaintext_location = recvbuf[11] + 15;
				sst_flag = 1;//start sst
				begin.tm_year = (recvbuf[plaintext_location]*256 + recvbuf[plaintext_location+1] -1900); /*= {recvbuf[19],recvbuf[18],recvbuf[17],recvbuf[14],recvbuf[14], recvbuf[12]};(recvbuf[12]*256 + recvbuf[13] -1900)};//12~19*/
				begin.tm_mon = recvbuf[plaintext_location+2]-1;
				begin.tm_mday = recvbuf[plaintext_location+3];
				begin.tm_hour = recvbuf[plaintext_location+5];
				begin.tm_min = recvbuf[plaintext_location+6];
				begin.tm_sec = recvbuf[plaintext_location+7];
				for(i=0 ;i<16 ;i++)//update key 
				{
					tpc_guk[i] = recvbuf[plaintext_location+8+i];
					tpc_gcm_ak[i+1] = recvbuf[plaintext_location+24+i];
					tpc_gmac_ak[i+1] = recvbuf[plaintext_location+24+i];
					tpc_mkey[i] = recvbuf[plaintext_location+40+i];
				}
				now_time = mktime64(&begin);
				RTC_CNT = 0;
				AAcheck = 1;//start AA
				flag_MAA=0;
				MAAFIRST = 1;
			}
			else if(KeyErrorflag == 1 && A2_TIMESynchronize == 1 && MAA_flag == STATUS_NOT_OBTAINED_KEY)//若是key錯誤 則能再拿key
			{
				plaintext_location = recvbuf[11] + 15;
				sst_flag = 1;//start sst
				begin.tm_year = (recvbuf[plaintext_location]*256 + recvbuf[plaintext_location+1] -1900); /*= {recvbuf[19],recvbuf[18],recvbuf[17],recvbuf[14],recvbuf[14], recvbuf[12]};(recvbuf[12]*256 + recvbuf[13] -1900)};//12~19*/
				begin.tm_mon = recvbuf[plaintext_location+2]-1;
				begin.tm_mday = recvbuf[plaintext_location+3];
				begin.tm_hour = recvbuf[plaintext_location+5];
				begin.tm_min = recvbuf[plaintext_location+6];
				begin.tm_sec = recvbuf[plaintext_location+7];
				for(i=0 ;i<16 ;i++)//update key 
				{
					tpc_guk[i] = recvbuf[plaintext_location+8+i];
					tpc_gcm_ak[i+1] = recvbuf[plaintext_location+24+i];
					tpc_gmac_ak[i+1] = recvbuf[plaintext_location+24+i];
					tpc_mkey[i] = recvbuf[plaintext_location+40+i];
				}
				now_time = mktime64(&begin);
				RTC_CNT = 0;
				AAcheck = 1;//start AA
				flag_MAA=0;
				MAAFIRST = 1;
				registerRetrytime = 60;//若是key是錯誤的則將重新註冊改為1小時一次
			}
			else
			{
				if(MAA_flag >= 1)
					MAA_flag = STATUS_REGISTRATION_COMPLETE;
				if(RegisterFlag == 1)
					RegisterFlag = 0;
			}
			A2_TIMESynchronize = 1;

		}
		else if(recvbuf[ipv6_len + 12]  == 0xAF || recvbuf[ipv6_len + 12]  == 0xAE)//批次讀取
		{
			if(allbatchreadingcount > 0)//若是上波批次讀取還未消化完命令再來將其重新丟回queue處理
			{
				receive_queue((unsigned char *)&recvbuf[0],dataLen);
			}
			else if(allbatchreadingcount == 0)
			{
				if((unsigned char)recvbuf[ipv6_len + 12]  == 0xAF)//批次定時讀取count
				{
					printf("broadcast\n\r");
					Set_IP(&Broadcast_ip[0],7);
					if(recvbuf[ipv6_len + 15 + 8] == 0x00)
					{
						for(i = ipv6_len + 15,j = 0; i <= ipv6_len + 15 + 8; i++,j++)
							obis_code[j] = recvbuf[i];	
					}
					else if(recvbuf[ipv6_len + 15 + 8] == 0x01)
					{
						for(i = ipv6_len + 15,j = 0; i <= ipv6_len + 15 + 24; i++,j++)
							obis_code[j] = recvbuf[i];
					}
					else if(recvbuf[ipv6_len + 15 + 8] == 0x02)
					{						
						for(i = ipv6_len + 15,j = 0; i <= ipv6_len + 15 + 18; i++,j++)
							obis_code[j] = recvbuf[i];	
					}
					log_info("len = %d",(recvbuf[8]*256+recvbuf[9] - 2 - ipv6_len - 3 - 14));
					printf("obis_code :");
					for(i=0;i<sizeof(obis_code);i++)
						printf("%02X ",obis_code[i]);
					log_info("");
					udf_Broadcast_Rafael_data(TASK_ID, 0x03,&obis_code[0],3,(recvbuf[8]*256+recvbuf[9] - 2 - ipv6_len - 3 - 14 ) );
					AC_Command(&obis_code[0]);

				}
				else if(recvbuf[ipv6_len + 12]  == 0xAE)//批次定時讀取time
				{
//					if(recvbuf[ipv6_len + 15] <= 50)
//						Scheduled_batch_reading(2,&recvbuf[recvbuf[11] + 12]);
				}
			}
		}
		else if(recvbuf[ipv6_len + 12] == 0x03 && MAA_flag==3)//補讀
		{				
			AC_Command((char *)&recvbuf[recvbuf[11] + 15]);							
		}
		else if(recvbuf[ipv6_length + 12] == 0xC1 && MAA_flag == 3)//0614
		{		
			Set_Command_Select(recvbuf[ipv6_length + 12],(char *)&recvbuf[8]/*RF_len in*/);
		}
		else if(recvbuf[ipv6_length + 12] == 0xC2)//0615
		{
			printf("set\n");
			Set_Command_Select(recvbuf[ipv6_length + 12],(char *)&recvbuf[8]/*RF_len in*/);
		}
		else if(recvbuf[ipv6_length + 12] == 0xC3)//0626
		{
			Set_Command_Select(recvbuf[ipv6_length + 12],(char *)&recvbuf[8]);
		}
		else if(recvbuf[ipv6_length + 12] == 0xC4)//0626
		{
			Set_Command_Select(recvbuf[ipv6_length + 12],(char *)&recvbuf[8]);
		}
		else if(recvbuf[ipv6_len + 12] == 0x96)//Reset 
		{
			printf("reset ok!\n\r");

		}
		else if(recvbuf[recvbuf[11] + 12] == 0xA4)
		{
			//setContinue = ((ELSData[9]>>7) ==1) ? 1:0;
			//setLast = (setContinue == 1) ? 1 :0;
			dataLen = (recvbuf[9]<<1)*128 + recvbuf[10];
			for(i=0; i<9; i++)
				obis[i] = recvbuf[i+13];

			udf_Set_Transmit(obis,(unsigned char *)&recvbuf[22],dataLen-11,	0, 0);
		}					
		else if(recvbuf[ipv6_len + 12] == 0xA3)//On Demand Reading
		{
			//On_Demand_Reading_Type = 1;
			//Tesk_ID = ELSData[12];
			//On_Demand_ID = 1;
			Task_count = recvbuf[ipv6_len + 15];
			Task_count_all = Task_count;
			ON_DEMAND_AA_FLAG = 1;
			printf("recvbuf[] = %02X \n\r" , recvbuf[ipv6_len + 16]);
			
			printf("On_Demand_Task_Command = ");
			for(i=ipv6_len + 16;i<ipv6_len + 16+Task_count*9;i++)
			{
				On_Demand_Task_Command[i- ipv6_len - 16] = recvbuf[i];
			}
			for(i = 0; i < Task_count*9; i++)
			{
				printf("%02X " , On_Demand_Task_Command[i]);
				
			}
			printf("\n");
			udf_Send_DISC(2);
		}
		else if(recvbuf[ipv6_len + 12] == 0x09)//ACTION,20191104
		{
			printf("ACTION\n\r");
			udf_Action_Transmit((unsigned char *)&recvbuf[recvbuf[11] + 15] ,(unsigned char *)&recvbuf[recvbuf[11] + 24] , dataLen-12-recvbuf[11]-14-4-9, 0, 0);
		}
		else if(recvbuf[ipv6_len + 12] == 0xAC && MAA_flag==3)//補讀
		{	
			
			AC_Command((char *)&recvbuf[recvbuf[11] + 15]);					
			
		}
		else if(recvbuf[ipv6_len + 12] == 0x93)//設定Firewall功能 && 流量限制
		{
			//firewall設定值
			FirewallSetData[0] = recvbuf[12];
			FirewallSetData[1] = recvbuf[13];

			
			if(recvbuf[12] == FirewallSetData[0] && recvbuf[13] ==  FirewallSetData[1])
				CheckFirewall = 0;
			
			//流量限制設定值
			FlowSetData[0] = recvbuf[14];
			FlowSetData[1] = recvbuf[15];
			
			//Change A,B type
			Initial_Value[6] = recvbuf[16];
			LoadprofileAB = Initial_Value[6];
			
			//write flash
			WriteFlashData(RegisterAddress, Initial_Value ,256);
			
			Firewall_Set_Check();
		}
		else if(recvbuf[ipv6_len + 12] == 0x92)//FAN LOG
		{												
//						RF_CommandLog(0xff);
		}
		else if(recvbuf[ipv6_len + 12] == 0x91)//FAN自我檢測
		{												
			//FAN_Check();
		}
		else if(recvbuf[ipv6_len + 12] == 0x94)//Ping FAN
		{
			udf_Rafael_data(1,0x24,0x00,3,1);
		}
		else if(recvbuf[ipv6_len + 12] == 0x95)//Ping meter
		{
			FLAG_PING_METER = 1;
			PingMeterSec = RTC_CNT;
			udf_Send_SNRM(1);
			
		}
		else if(recvbuf[ipv6_len + 12] == 0xAA)
		{
			ACTION_CHANGE_KEY = 1;
			for(i=0; i<recvbuf[ipv6_len + 12 + 13]; i++) // total no. key
			{
				if(recvbuf[ipv6_len + 12 + 17 + i*30] == 0x00 || recvbuf[ipv6_len + 12 + 17 + i*30] == 0x02 || recvbuf[ipv6_len + 12 + 17 + i*30] == 0x62 || recvbuf[ipv6_len + 12 + 17 + i*30] == 0x63 || recvbuf[ipv6_len + 12 + 17 + i*30] == 0x64)
				{
					for(j=0 ;j<24 ;j++)
						kek_chipher[j] = recvbuf[ipv6_len + 12 + 17 + 3 + j + i*30];
//								udf_AES_KEK_Decrypt();
					
					if(recvbuf[ipv6_len + 12 + 17 + i*30] == 0x00)	//FAN_guk
					{
						printf("tpc_guk_update\n\r");
//									for(k=0 ;k<16 ;k++)
//										new_tpc_guk[k] = kek_plaint[k];
						if(TPC_GUK_FLAG == 0)
							TPC_GUK_FLAG = 1;
						else
						{
							actionkey_resend_FLAG = 1;
						}
					}
					else if(recvbuf[ipv6_len + 12 + 17 + i*30] == 0x02)	//FAN_ak
					{
						printf("tpc_ak_update\n\r");
//									for(k=0 ;k<16 ;k++)
//									{
//										new_tpc_gcm_ak[k+1] = kek_plaint[k];
//										new_tpc_gmac_ak[k+1] = kek_plaint[k];
//									}
						if(TPC_AK_FLAG == 0)
							TPC_AK_FLAG = 1;
						else
						{
							actionkey_resend_FLAG = 1;
						}
					}
					else if(recvbuf[ipv6_len + 12 + 17 + i*30] == 0x062)	//HAN_guk
					{
						printf("HAN_guk_update\n\r");

					}
					else if(recvbuf[ipv6_len + 12 + 17 + i*30] == 0x063)	//HAN_ak
					{
						printf("HAN_ak_update\n\r");

					}
					else if(recvbuf[ipv6_len + 12 + 17 + i*30] == 0x064)	//MK
					{
						printf("tpc_MK_update\n\r");
//									for(k=0 ;k<16 ;k++)
//										new_tpc_mkey[k] = kek_plaint[k];
						if(TPC_MK_FLAG ==0)
							TPC_MK_FLAG = 1;
						else
						{
							actionkey_resend_FLAG = 1;
						}
					}
					
				}
			}
			if(actionkey_resend_FLAG ==1)
			{
				printf("Resend_actionkey_response\n\r");
				//Key_Restart = 1;
				KeyResCount = 0;
				udf_Rafael_data(TASK_ID,0x1A,(char *)&actionkey_response[0],3,KEYresponse_len);
				//SQBrespone(0x1A, &actionkey_response[0]);
			}
			else
			{
				Key_Restart = 1;
				KeyResCount = 0;
				printf("len = %d \n",(recvbuf[8] * 256) + recvbuf[9] - 18 - ipv6_len);
				
				udf_Action_Transmit((unsigned char *)&recvbuf[ipv6_len + 15] ,(unsigned char *)&recvbuf[ipv6_len + 24] , (recvbuf[8] * 256) + recvbuf[9] - 27 - ipv6_len, 0, 0);
			}
		}
	}
	
	else
	{
		printf("AM1 command\n\r");
//							ELS61_Message_Queue(recvbuf,cavli_commandLength+13, 1);
		if(recvbuf[ipv6_len + 12]  == 0x03)
		{
			Batch_reading_of_delay = 1;
			Batch_reading_of_delay_start = (uint64_t)now_time + RTC_CNT;
			Set_IP((char *)&recvbuf[12],recvbuf[11]);			
			printf("=========== 03 Send Am1 Buff ============\n\r");

			for(i = 7;i<= (recvbuf[8]*256 + recvbuf[9] + 9);i++)
			{
				recv_c=recvbuf[i];
				USART_SendData(UART7, recv_c);
				while(!(UART7->STS & USART_FLAG_TXE));
			}
			memset(recvbuf,0x00,1500);
		}
		else
		{
			Set_IP((char *)&recvbuf[12],recvbuf[11]);
			
			printf("=========== Send Am1 Buff ============\n\r");

			for(i = 7;i<= (recvbuf[8]*256 + recvbuf[9] + 9);i++)
			{
				recv_c=recvbuf[i];
				USART_SendData(UART7, recv_c);
				while(!(UART7->STS & USART_FLAG_TXE));
			}
			memset(recvbuf,0x00,1500);
		}
	}
				
				
				

}
void evaluate_commandAM1(char* recvbuf) 
{
	unsigned char timeobis[9] ={8,0,0,1,0,0,255,2,0},ack_buff[1] ={0x00};
	size_t cavli_commandLength=0;
	int i=0,Main_Data_Location = 0,j;
	
	u8 default_tag[12],default_pt[1500],ipv6check = 0;
	unsigned char am1buffer[1500]={0};
	char flashbuffer[150]={0};
	cavli_commandLength =  recvbuf[1]*256 + recvbuf[2]; // 獲取命令長度
	
	CAVLI_RX_DATA = CAVLI_RX_DATA + cavli_commandLength + 4;													
	log_info("processCommand buffer:");														
	for(i = 0; i<cavli_commandLength + 4; i++)
	{
		printf("%02X ",recvbuf[i]);
		
	}
	printf("\n\r");
	IWDG_ReloadCounter();
	if((unsigned char)recvbuf[0]== 0x93 && recvbuf[3]== 0x30)//get ip
	{
		printf("send ipv6 0x30: \n");
		for(i = 0,j=0 ; i <= recvbuf[1]*256+recvbuf[2]+3; i++,j++)
		{
				printf("%02X ",recvbuf[i]);
				
		}
		for(i = 5,j=0 ; i < 5 + recvbuf[4]; i++,j++)
		{
				if(recvbuf[i] == ipv6_output[j])
				{
					ipv6check++;
				}
		}
		//自己的命令
		if(ipv6check == ipv6_length)
		{
			if(recvbuf[3] == 0x30)//get data
			{
				if((recvbuf[1]*256 + recvbuf[2]) <= 1500)//檢查長度是否有誤
				{
					Main_Data_Location = 5 + recvbuf[4];//從command type 開始
					printf( "command = uart_read_data7[%d] \n\r",Main_Data_Location);
					
									
					printf("AM1 buffer:\n\r");
					
					for(i = 7; i < cavli_commandLength + 4 + 6; i++)
					{
						am1buffer[i] = recvbuf[i-7];
						printf("%02X ",am1buffer[i]);
						
					}
					printf("\n\r");
					if(recvbuf[am1buffer[11] + 13]*256 + am1buffer[am1buffer[11] + 14] < 65535)
						TASK_ID = am1buffer[am1buffer[11] + 13]*256 + am1buffer[am1buffer[11] + 14];
					printf("TASK_ID = %d ",TASK_ID);
					
					
					if(am1buffer[am1buffer[11] + 12] == 0x91 || am1buffer[am1buffer[11] + 12] == 0x92 || am1buffer[am1buffer[11] + 12] == 0x94 || am1buffer[am1buffer[11] + 12] == 0x95 || am1buffer[am1buffer[11] + 12] == 0x96) // not Decrypt command
					{
						receive_queue((unsigned char *)&am1buffer[0],cavli_commandLength + 4);
					}
					else if(am1buffer[am1buffer[11] + 12]== 0x03 && MAA_flag==3)//補讀
					{	
						
						AC_Command((char *)&am1buffer[am1buffer[11] + 15]);					
						
					}
					else if((unsigned char)am1buffer[am1buffer[11] + 12]  == 0xDC )//set flash
					{
						flashsetfuntion((unsigned char *)&am1buffer[am1buffer[11] + 15]);									
					}
					else if(am1buffer[am1buffer[11] + 12]  == 0xDD )//get flash
					{	
						ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 150);//0615
						flashbuffer[0]=0x00;
						for(i=0;i<150;i++)
							flashbuffer[i+1] = Configuration_Page[i];
						udf_Rafael_data(TASK_ID,0xDD,&flashbuffer[0],3,143);
						
					}
					else if(am1buffer[am1buffer[11] + 12]  == 0xDF )//Reset 
					{	
						CONTINUE_BUSY	=	1;
						continuebusyflagstart = (uint64_t)now_time + RTC_CNT;
						udf_Rafael_data(TASK_ID,0xF2,(char *)&ack_buff[0],3,1);
						ResetRF_Flag = 1;
						ResetRFstart = (uint64_t)now_time + RTC_CNT;
					}
					else if(am1buffer[am1buffer[11] + 12] == 0x97 )//set time without encrypt
					{
						begin.tm_year = (am1buffer[42] * 256 + am1buffer[43] - 1900); 
						begin.tm_mon  = am1buffer[44] - 1;
						begin.tm_mday = am1buffer[45];
						begin.tm_hour = am1buffer[47];
						begin.tm_min  = am1buffer[48];
						begin.tm_sec  = am1buffer[49];
						RTC_CNT =0;
						now_time = mktime64(&begin);//19 
						SET_FAN_TIME();
					}
					else if(am1buffer[am1buffer[11] + 12] == 0xA8 )//set time without encrypt
					{
							begin.tm_year = (am1buffer[43] * 256 + am1buffer[44] - 1900); 
							begin.tm_mon  = am1buffer[45] - 1;
							begin.tm_mday = am1buffer[46];
							begin.tm_hour = am1buffer[48];
							begin.tm_min  = am1buffer[49];
							begin.tm_sec  = am1buffer[50];
							RTC_CNT =0;
							now_time = mktime64(&begin);//19 
							
							//修改時間 + 時間差  = 現在時間
							udf_Set_Transmit(timeobis,(unsigned char *)&recvbuf[42],13,0,0);
						}
					else
					{
							///update command///////////////////////////////////
							for(i=0; i<12; i++)																//
								default_tag[i] = am1buffer[i+cavli_commandLength-1];					//
							printf("\nrecvbuf[%02x] len = %d \n\r",am1buffer[11]+ 15, cavli_commandLength-5-am1buffer[11]-13);
							
							udf_AES_GCM_Decrypt(system_ekey, system_add, system_ic, (uint8_t *)&am1buffer[am1buffer[11]+ 15], default_tag, &default_pt[0], cavli_commandLength-5-am1buffer[11]-13, 17);												//									

							for(i=0; i<cavli_commandLength-14-am1buffer[11]; i++)													// decrypt 
								am1buffer[am1buffer[11]+15+i]=default_pt[i];										// 
																// 
							///update over//////////////////////////////////////																
							if(MAA_flag!=3 && (am1buffer[am1buffer[11]+ 12] == 0xAC || am1buffer[am1buffer[11]+ 12] == 0xA3))
							{
								printf("***Initialization*** ,%02X\n ",recvbuf[11]);
								
							}
							else
								receive_queue((unsigned char *)&am1buffer[0],cavli_commandLength + 4);
						}

			
		}

	}


		}
		else
		{
			ipv6check = 0;
			printf("check Broadcast ipv6: \n");
			for(i = 5,j=0 ; i < 5 + recvbuf[4]; i++,j++)
			{
					printf("%02X ",recvbuf[i]);
					
			}
				for(i = 5,j=0 ; i < 5 + recvbuf[4]; i++,j++)
			{
					if(recvbuf[i] == Broadcast_ip[j])
					{
						ipv6check++;
					}
			}
			//廣播命令
			if(ipv6check == 7)
			{
				
				printf("Broadcast_ip\n");
				Main_Data_Location = 5 + recvbuf[4];//從command type 開始
				printf( "command = uart_read_data7[%d] \n\r",Main_Data_Location);
				
				cavli_commandLength = recvbuf[1]*256 + recvbuf[2];
			
				
				printf("AM1 buffer:\n\r");
				
				for(i = 7; i < cavli_commandLength + 4 + 6; i++)
				{
					am1buffer[i] = recvbuf[i-7];
					printf("%02X ",am1buffer[i]);
					
				}
				printf("\n\r");
				printf("AM1 buffer:");
				for(i = 0; i < cavli_commandLength + 4 + 6; i++)
				{
					printf( "%02X ",am1buffer[i]);
					
				}
				printf("\n\r");
				if(recvbuf[am1buffer[11] + 13]*256 + am1buffer[am1buffer[11] + 14] < 65535)
					TASK_ID = am1buffer[am1buffer[11] + 13]*256 + am1buffer[am1buffer[11] + 14];
				printf("TASK_ID = %d ",TASK_ID);
				
				if(am1buffer[am1buffer[11] + 12]== 0x03 && MAA_flag==3)//補讀
				{	
					Broadcast_savebuff_flag = 1;
					AC_Command((char *)&am1buffer[am1buffer[11] + 15]);					
					
				}
				else if(am1buffer[am1buffer[11] + 12]== 0x45 )//Flash initialization. 
				{
					printf("\n\rflash_set_test\n\r");
					WriteFlashData(ConfigurationPage, flash_test ,200);
					log_info("flash_set_test Reset");
					NVIC_SystemReset();
				}
			}
			//IPV6錯誤
			else
			{
				printf("send ipv6 error\n");
			}
		}
	
	
	}
	
}


void Setchannel(void)
{
	char *threadstart = "thread start\n\r";
	char *threadstop = "thread stop\n\r";
	char output[50];
	int str_length;
	int i = 0;
	////Set channel 9/////////////
		GPIO_SetBits(GPIOB, GPIO_Pins_0);  //GPIO30 =1
		Delay2(300);
		
		str_length = strlen(threadstop);
		for (i = 0; i < str_length; i++) 
		{
			USART_SendData(UART7, threadstop[i]);
			while(!(UART7->STS & USART_FLAG_TXE));
		}
		Delay2(300);
		
		str_length = strlen(output);
		for (i = 0; i < str_length; i++) 
		{
			USART_SendData(UART7, output[i]);
			while(!(UART7->STS & USART_FLAG_TXE));
		}
		Delay2(300);
		
		str_length = strlen(threadstart);
		for (i = 0; i < str_length; i++) 
		{
			USART_SendData(UART7, threadstart[i]);
			while(!(UART7->STS & USART_FLAG_TXE));
		}
		Delay2(300);
		
		GPIO_ResetBits(GPIOB, GPIO_Pins_0);  //GPIO30 =0
		/////////////////////////////
}
void flag_based_time_counting_funtion(void)
{
	double hoursElapsed;
	uint64_t receivebusyflagend,sendbusyflagend,continuebusyflagend,registertimeend,ondemandreadingtimeout,Registrationprocesstimeout,Configuration_processtimeend,Rafael_time_end,ObtainIPv6endTime;
	uint64_t uart7Initializationend,ChangeLeaderEnd,ResetRFEnd;
	uint64_t RegisterTIMEOUT;
	uint64_t RT581_state_checkEND,CSQ_Endtime;
	uint64_t  EVKREADEND;
	if(RegisterFlag && First_Count)
	{
		RegisterTIMEOUT = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(RegisterTIMEOUT, Register_StartTime) / (60 * 60.0);//1min 
		if(hoursElapsed >= 1.0)
		{
			Register_StartTime = (u32)now_time + RTC_CNT;
			register_command();
		}
	}
	//檢查uart7 的狀態並逕行相應處理
	if (state != IDLE || uart_done_flag7_pending != 0) 
	{
		if(UART7Initializationflag == 0)
		{
			UART7InitializationSTART = (u32)now_time + RTC_CNT;
			UART7Initializationflag = 1;
		}
		else
		{
			uart7Initializationend  = (u32)now_time + RTC_CNT;
		}
		hoursElapsed = difftime(uart7Initializationend, UART7InitializationSTART) / 3.0;//3sec 
		if(hoursElapsed >= 1.0)
		{
			if(UART7Errordebug == OPEN)
			  printf("\n");
			printf("UART7 IRQ handler state or uart_done_flag7_pending error!\n");
			uart7flagclearcount++;
			state = IDLE;
			UART7Initializationflag = 0;
			uart_done_flag7_pending = 0;
			UART7InitializationSTART = 0;
			USART_ClearITPendingBit(UART7, USART_INT_RDNE); 
			
		}
	}
	else if(state == IDLE && uart_done_flag7_pending == 0)
	{
			UART7Initializationflag = 0;
			UART7InitializationSTART = 0;
	}
	if((MAA_flag == STATUS_NOT_OBTAINED_KEY && register_steps >= 1) || (MAA_flag == STATUS_NOT_OBTAINED_KEY && NBIOTReady == STATUS_4G_Ready && firstRegistrationPacketSent == 1))
	{
		registertimeend = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(registertimeend, registartimestart) / (registerRetrytime * 100.0);//1min 
		if(hoursElapsed >= 1.0)
		{
			if(target_pos == 2 || target_pos == 3)
			{
				printf("register timeout\n");
				Change_the_Virtual_Leader_IPv6();
				Set_IP(&Virtual_leader_ipv6[0],virtual_ipv6_length);
				register_command();
				registartimestart = (u32)now_time + RTC_CNT;
			}
			else if(target_pos == 4 && NBIOTReady == STATUS_4G_Ready && firstRegistrationPacketSent == 1)
			{
				printf("register timeout\n");
				register_command();
				registartimestart = (u32)now_time + RTC_CNT;
			}
		}
		else if(hoursElapsed < 0)
			registartimestart = (u32)now_time + RTC_CNT;
	}
	
	if (receivebusyflag == 1) 
	{
		receivebusyflagend = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(receivebusyflagend, receivebusyflagstart) / (receivebusytime * 10.0);//3min 
		if(hoursElapsed >= 1.0)
		{
			printf("receive queue error\n\r");
			receivebusyflagstart = 0;
			receivebusyflag = 0;
			receivebusyflagstart = 0;
		}
	}
	if(Batch_reading_of_delay == 1)
	{
		Batch_reading_of_delay_end = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(Batch_reading_of_delay_end, Batch_reading_of_delay_start) / 2;//0,5sec
		if(hoursElapsed >= 1.0)
		{
			printf("batch reading delay 1 sec\n\r");
			Batch_reading_of_delay = 0;
			Batch_reading_of_delay_start = 0;
		}
	}
	if(On_Demand_Reading_Type == 1)
	{
		ondemandreadingtimeout = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(ondemandreadingtimeout, ondemandreadingstart) / (ondemandreadingtime * 10.0);//3min 
		if(hoursElapsed >= 1.0)
		{
			printf("ondemandreading error\n\r");
			On_Demand_Reading_Type = 0;
			ondemandreadingstart = 0;
		}
	}
	if (sendrfbusyflag == 1) 
	{
		sendbusyflagend = (u32)now_time + RTC_CNT;
		sendbusyflagend = (u32)now_time + RTC_CNT;
		hoursElapsed =  difftime(sendbusyflagend, sendrfbusyflagstart) / (RFretrytime * 10.0);//10 sec
		if(hoursElapsed >= 1.0)
		{			
			printf("RF send busy queue error\n\r");
			sendrfbusyflag = 0;
			sendrfbusyflagstart = 0;
		}
	}
	if (CONTINUE_BUSY == 1) 
	{
		continuebusyflagend = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(continuebusyflagend, continuebusyflagstart) / (continuebusytime * 10.0);//2hr 
		if(hoursElapsed >= 1.0)
		{			
			printf("continue busy error\n\r");
			CONTINUE_BUSY = 0;
			continuebusyflagstart = 0;
			Resume_index = 1;
		}
	}
	if(STEP_CONTINUE_FLAG)
	{
		continuebusyflagend = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(continuebusyflagend, Continueflagstarttime) / 10.0;//2hr 
		if(hoursElapsed >= 1.0)
		{	
			log_info("Send to Meter Continue buffer no respond.");
			STEP_CONTINUE_FLAG = 0;
			Resume_index --;
		}
	}
	if(MAA_flag == STATUS_OBTAINED_KEY || MAA_flag == STATUS_SENT_ACK)
	{
		Registrationprocesstimeout = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(Registrationprocesstimeout, RegistrationprocessStart) / (keyObtainedStatusIncorrecttimeout * 60.0);//5min 
		if(hoursElapsed >= 1.0)
		{			
			printf("MAA_flag 1 error\n\r");
			sst_flag = 0;
			MAA_flag = STATUS_REGISTRATION_COMPLETE;
			RegistrationprocessStart = 0;
		}
	}
	if(SETTING_FLAG >= 1 && Basic_setting_ok == 0)
	{
		Configuration_processtimeend = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(Configuration_processtimeend, Configuration_processtimestart) / 30;//3sec 
		if(hoursElapsed >= 1.0)
		{			
			
			if(last_step_cout == step_count)
				setp_retry_count++;	
			
			last_step_cout = step_count;
			
			if(step_count > 0)
			{
				step_count--;
				if(SETTING_FLAG > 2)
					SETTING_FLAG --;
			}
			else
			{
				step_count=0;
			}
			
			if(setp_retry_count > 1)
			{
				RFSTART();
				SETTING_FLAG = 0;
				step_count = 0;
				setp_retry_count = 0;
				last_step_cout = 0;
				Configuration_processtimestart = (u32)now_time + RTC_CNT;
			}
			
			
		}
	}
	if(IPv6Flag >= 1)//抓到狀態後 去詢問real ipv6 和 Virtual ipv6
	{
		ObtainIPv6endTime = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(ObtainIPv6endTime, ObtainIPv6StartTime) / (3 * 10.0);//30sec 
		if(hoursElapsed >= 1.0)
		{
			printf("catch Role, but ipv6 not check!\n");
			IPv6Flag = 0;
			send_Rafael_command(0, 0x70, 0);
		}
	}

	//若一定時間未變為leader router child 重啟模組
	if(target_pos != 4 && target_pos != 2 && target_pos != 3 && Basic_setting_ok == 0)
	{	
		if(Rafael_flag == 0)
		{ 
			Rafael_time = (u32)now_time + RTC_CNT;
			Rafael_flag = 1;
		}
		Rafael_time_end = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(Rafael_time_end, Rafael_time) / (Rafael_reset * 60.0);//1min
		if(hoursElapsed >= 1.0)
		{	
			
			NVIC_SystemReset();			
		}
	}
	if(Basic_setting_ok)
	{
		Rafael_flag = 0;
	}
	if((target_pos == 0 || target_pos == 1) && Basic_setting_ok == 1)
	{
		RT581_state_checkEND = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(RT581_state_checkEND, RT581_state_check) / 3600;
		if(hoursElapsed >= 1.0)
		{	
			NVIC_SystemReset();			
		}
	}
	else if((target_pos == 4 || target_pos == 2 || target_pos == 3) && (ipv6_output[0] != '\0'))
	{
		Rafael_time = (u32)now_time + RTC_CNT;
	}
	else if (ipv6_output[0] == '\0')
	{
		if(Rafael_flag == 0)
		{ 
			Rafael_time = (u32)now_time + RTC_CNT;
			Rafael_flag = 1;
		}
		Rafael_time_end = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(Rafael_time_end, Rafael_time) / (Rafael_reset * 60.0);//1min
		if(hoursElapsed >= 1.0)
		{	
			NVIC_SystemReset();
			
		}
	}
	
	if(ChangeLeaderFlag == 1)
	{
		ChangeLeaderEnd  = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(ChangeLeaderEnd, ChangeLeaderstart) / (5 * 60.0);//10min
		if(hoursElapsed >= 1.0)
		{
			ACK_function(3);
			ChangeLeaderstart = (u32)now_time + RTC_CNT;
		}
	}
	if(ResetRF_Flag == 1)
	{
		ResetRFEnd = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(ResetRFEnd, ResetRFstart) / 40;//10sec
		if(hoursElapsed >= 1.0)
		{
			log_info("ResetRF_Flag Reset");
			NVIC_SystemReset();
		}
	}
	if(Flag_CSQ)
	{
		CSQ_Endtime = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(CSQ_Endtime, CSQ_Starttime) / 30;
		if(hoursElapsed >= 1.0)
		{
			log_info("CSQ Timeout");
			Flag_CSQ = 0;
		}
	}
	
	if(EVK_READ_FLAG)
	{
		EVKREADEND = (uint64_t )now_time + RTC_CNT;
		hoursElapsed = difftime(EVKREADEND, EVKREADSTART) / 200;
		if(hoursElapsed >= 1.0)
		{
			log_info("EVK read mode off");
			EVK_READ_FLAG = EVK_NOT_READ;
		}
	}	
}
/*
void basic_settings(void)
{
	

	//首次強制變為leader || router
		if(First_setting_flag == 1)
		{
			First_setting_flag = 3;
			setting_state2(2);
		}
			
}*/
void Rafael_Register(void)
{
	
	int i = 0;
	unsigned char obis_notification_data[]={ 0x07, 0x00, 0x00, 0x63, 0x62, 0x00, 0xFF, 0x02};
	

	if(MAA_flag == STATUS_NOT_OBTAINED_KEY && Bootup_AA == 0 )
	{
		for(i = 0; i< 16;i++)
		{
			tpc_guk[i] = Configuration_Page[i+48];
			tpc_gcm_ak[i+1] = Configuration_Page[i+64];
			tpc_gmac_ak[i+1] = Configuration_Page[i+64];
			tpc_mkey[i] = Configuration_Page[i+80];
		}
		MAAFIRST = 1;
		Bootup_AA++;
		Auto_MAA();
		
	}
	else
	{		
		Bootup_AA = 1;
		//AM1
		if(read_targetpos == 1 && (target_pos == 2 || target_pos == 3) && MAA_flag == STATUS_NOT_OBTAINED_KEY && SuccessRole == 1 && NBIOTReady == STATUS_4G_Ready)//若是Router & child 設定ip  註冊只丟一次
		{
			
			registartimestart =(u32)now_time + RTC_CNT;
			Change_the_Virtual_Leader_IPv6();
			
			Set_IP(&Virtual_leader_ipv6[0],virtual_ipv6_length);
			printf("AM1 REGISTER\n");
			register_command();

		}	
		
		if(NBIOTReady == STATUS_4G_Ready && SuccessRole == 1 && firstRegistrationPacketSent == 0)
		{
			if(target_pos == 4)
			{
				if(MAA_flag == STATUS_NOT_OBTAINED_KEY)
				{
					firstRegistrationPacketSent = 1;
					registartimestart =(u32)now_time + RTC_CNT;
					printf("AM2 REGISTER\n");
					register_command();
				}
			}
		}
		if(sst_flag == 1 && MAA_flag == STATUS_OBTAINED_KEY)
		{
			if(target_pos == 4 && SuccessRole == 1)
			{
				printf("ack ok\n\r");//拿到key後send ack
				ACK_function(0);
				sst_flag = 0;
				MAA_flag = STATUS_SENT_ACK;
				MAAFlagNot3 = now_timer;//ken,20191022
			}
			else if((target_pos == 2 || target_pos == 3) && register_steps == 2 && SuccessRole == 1)
			{
				Set_IP(&Virtual_leader_ipv6[0],virtual_ipv6_length);
				printf("ack ok\n\r");//拿到key後send ack
				ACK_function(0);
				sst_flag = 0;
				MAA_flag = STATUS_SENT_ACK;
				MAAFlagNot3 = now_timer;//ken,20191022
				ack_flag = 1; // green light on flag
			}
		}
		if(MAA_flag >= STATUS_SENT_ACK && (target_pos == 2 || target_pos == 3) && ack_flag == 0 && SuccessRole == 1)
		{
			Change_the_Virtual_Leader_IPv6();			
			Set_IP(&Virtual_leader_ipv6[0],virtual_ipv6_length);
			ack_flag = 1; // green light on flag
		}
		
		///////////////////////////////////////////////////////////////
		if((MAA_flag == STATUS_SENT_ACK && FIRST_POWER_ON_FLAG == 1 ) || (EVENT_LOG_POWER_ON == 1 && NOT_COMPLETELY_POWER_OFF == 1 ))
		{
			
			if(target_pos == 4 && sendels61busyflag == 0)
			{
				printf("MAA_flag = STATUS_OBTAINED_KEY\n");
				FIRST_POWER_ON_FLAG = 0;
				EVENT_LOG_POWER_ON = 0;
				printf("NOT_COMPLETELY_POWER_OFF = %d , FIRST_NOT_COMPLETELY_POWER_ON_FLAG = %d\n",NOT_COMPLETELY_POWER_OFF,FIRST_NOT_COMPLETELY_POWER_ON_FLAG);
				
				if(NOT_COMPLETELY_POWER_OFF == 1 && FIRST_NOT_COMPLETELY_POWER_ON_FLAG == 1)
				{
					printf("NVIC_SystemReset:1\n\r");
					log_info("NOT_COMPLETELY_POWER_OFF & FIRST_NOT_COMPLETELY_POWER_ON_FLAG Reset");
					NVIC_SystemReset();
				}
				else
				{
					udf_Get_New_Number_of_pens(ic_count,&obis_notification_data[0],1);
				}
			}
			else if(target_pos == 2 || target_pos == 3 )
			{
				printf("MAA_flag = STATUS_OBTAINED_KEY\n");
				FIRST_POWER_ON_FLAG = 0;
				EVENT_LOG_POWER_ON = 0;
				printf("NOT_COMPLETELY_POWER_OFF = %d , FIRST_NOT_COMPLETELY_POWER_ON_FLAG = %d\n",NOT_COMPLETELY_POWER_OFF,FIRST_NOT_COMPLETELY_POWER_ON_FLAG);
				
				if(NOT_COMPLETELY_POWER_OFF == 1 && FIRST_NOT_COMPLETELY_POWER_ON_FLAG == 1)
				{
					printf("NVIC_SystemReset:1\n\r");
					log_info("NOT_COMPLETELY_POWER_OFF & FIRST_NOT_COMPLETELY_POWER_ON_FLAG Reset");
					NVIC_SystemReset();
	//				POWER_ON_NOTIFICATION_FLAG = 1; 20200206,KEN
	//				POWERONFLAG = 1;
	//				POWERON_Restart = 1;
	//				Auto_MAA();
	//				udf_ELS61_Restart();
	//				FIRST_NOT_COMPLETELY_POWER_ON_FLAG = 0;
				}
				else
				{
					udf_Get_New_Number_of_pens(ic_count,&obis_notification_data[0],1);
				}
			}
		}
		if(AAcheck == 1 && flag_MAA == 0)
		{
			Auto_MAA();
		}
		
		if(MAA_flag == STATUS_REGISTRATION_COMPLETE && RegisterFlag == 1 && First_Count == 0 && NBIOTBootSteps == NBIOT_Preliminary_Work_Completed)
		{
			First_Count = 1;
			Register_StartTime = (u32)now_time + RTC_CNT;
			register_command();
		}
		
	}
}
void Scheduled_batch_reading(u8 type,char *data)
{
	char test[50][100]; //二維數組，最多存儲50
	uint8_t totalBlocks;  
	int buffIndex = 23; 
	int i = 0,length = 0, j = 0;
	char obis_code[50]={0};
	u8 headerSize = 0;
	int testLength[50] = {0};
	if(type == 1)
	{
		allbatchreadingcount = data[22];//總顆數
		totalBlocks = data[22];
		for(i = 3; i <= 21; i++)
			obis_code[i-3] = data[i];				
		headerSize = 19;
	}
	else if(type == 2)
	{
		//allbatchreadingcount = data[28];//總顆數		
		totalBlocks = data[28];
		for(i = 3; i <= 27; i++)
			obis_code[i-3] = data[i];				
		headerSize = 25;
	}
	

	for(i = 0; i < totalBlocks; i++) 
	{
		length = data[buffIndex]; //當前數據長度
		buffIndex++;
		//插入長度
		test[i][0] = length;
		//複製ipv6地址
		for(j = 0; j < length; j++) 
		{
				test[i][j+1] = data[buffIndex + j];
		}
		buffIndex += length; // 更新buffIndex，準備下一個數據
		testLength[i] =  1 + length; 
	}
	for(i = 0; i < totalBlocks; i++) 
	{
		printf("test[%d][] = {", i+1);
		
		for(j = 0; j < testLength[i]; j++) 
		{
				printf("%02x ", test[i][j]);
				
		}
		printf("}\n");
	}
	
	if(type == 1)
	{
		printf("broadcast\n\r");
//		Set_IP(&Broadcast_ip[0],7);
//		udf_Broadcast_Rafael_data(TASK_ID, 0x03,&obis_code[0],3,19);
//		AC_Command(&obis_code[0]);
		for(i = 0; i < totalBlocks; i++) 
		{
			batch_reading_Rafael_data(TASK_ID,0x03,&test[i][0],&obis_code[0],3,headerSize,i,testLength[i]);
		}
	}
	else if(type == 2)
	{
		for(i = 0; i < totalBlocks; i++) 
		{
			batch_reading_Rafael_data(TASK_ID,0x04,&test[i][0],&obis_code[0],3,headerSize,i,testLength[i]);
		}
	}
	
}
void batch_reading_Rafael_data(u16 task_id,u8 type,char *batch_ipv6,char *meter_data,u8 Rafael_command,u16 meter_len, u8 batch_index,u8 testLength)
{
	char Rafael_data[1500];
	int i = 0,Rafael_datalen = 0,len = 0,k = 7,DAS_len = 0;
	/*	DAS_len =  RF_len + 5;
	Rafael_data[0] = 0x8E;
	Rafael_data[1] = DAS_len/256;
	Rafael_data[2] = DAS_len%256;
	//4g
	for(i = 0; i < 4; i++)
		Rafael_data[i+3] = AM2_IP[i];
	
	for(i = 0; i < RF_len; i++)
		Rafael_data[i+7] = meter_data[i];
	Rafael_data[RF_len + 7] = calculate_checksum((char *)&Rafael_data[1],(DAS_len+1));
	Rafael_data[RF_len + 8] = 0x8E;*/
	//total len
	Rafael_datalen = 9 + batch_ipv6[0]/*ipv6長度*/ + meter_len; 	
	DAS_len =  Rafael_datalen + 5;
	printf("meter_len = %d DAS_len = %d Rafael_datalen = %d\n",meter_len,Rafael_datalen,DAS_len);
	
	//header
	Rafael_data[0] = 0x8E;
	Rafael_data[1] = DAS_len/256;
	Rafael_data[2] = DAS_len%256;
	//4g
	for(i = 0; i < 4; i++)
		Rafael_data[i+3] = AM2_IP[i];
	
	Rafael_data[k] = 0x93;
	
	//data len (Rafael_command~checksum)
	Rafael_data[k+1] = (Rafael_datalen-3)/256;
	Rafael_data[k+2] = (Rafael_datalen-3)%256;
	
	//Rafael type
	Rafael_data[k+3] = 0x03;
	
	//ipv6長度
	Rafael_data[k+4] = batch_ipv6[0];
	
	//ipv6地址
	for(i = 0; i < batch_ipv6[0]; i++)
		Rafael_data[k+5+i] = batch_ipv6[i + 1];
	
	len = 5 + batch_ipv6[0] + k;
	
	//type
	printf("type = %d", type);
	
	Rafael_data[len] = type;
	
	//task id
	Rafael_data[len+1] = task_id/256;
	Rafael_data[len+2] = task_id%256;
		
		
	for(i = 0; i < meter_len; i++)
		Rafael_data[len+i+3] = meter_data[i];
	
	Rafael_data[len + meter_len + 3] = calculate_checksum((char *)&Rafael_data[7],(Rafael_datalen-1));
	
	Rafael_data[Rafael_datalen + 7] = calculate_checksum((char *)&Rafael_data[1],(DAS_len+1));
	Rafael_data[Rafael_datalen + 8] = 0x8E;
	
	IWDG_ReloadCounter();
	for(i=0;i<(Rafael_datalen + 9);i++)
		{		
			Reading_command_buffer[batch_index][i] = Rafael_data[i];
		}
		printf("\nReading_command_buffer[%d][]={\n",batch_index);
		
		for(i=0;i<(Rafael_datalen + 9);i++)
		{		
			printf( "%02X ", Reading_command_buffer[batch_index][i]);
			
		}
		printf("\n\r");
	}
void batch_command_processing(void)
{
	// Assume we have a variable currentBatchReading initialized as 0.

	if(allbatchreadingcount > currentBatchReading)
	{
		
		receivebusyflag = 1;
		receivebusyflagstart = (uint64_t)now_time + RTC_CNT;
		// Start storing the buffers into the queue.
		while(receiveIndex < QUEUE_SIZE && currentBatchReading < allbatchreadingcount)
		{
				memcpy(ELS61_Block_Queue[receiveIndex], (char *)Reading_command_buffer[currentBatchReading], Reading_command_buffer[currentBatchReading][1]*256+Reading_command_buffer[currentBatchReading][2]+4);
				receiveIndex++;
				currentBatchReading++;
		}
		
		if (receiveIndex >= QUEUE_SIZE)
		{
				// Queue is full, print a message and record the current position.
				log_info("Command buffer full , %d / %d",receiveIndex,QUEUE_SIZE);
				
				// Here we don't return, because we want to keep currentBatchReading value for next iteration.
		}
		receivebusyflag = 0;
		receivebusyflagstart = 0;	
	}
	if (currentBatchReading >= allbatchreadingcount) 
	{
			// All data has been put into the queue.
			// Reset allbatchreadingcount and currentBatchReading for next batch reading.
			allbatchreadingcount = 0;
			currentBatchReading = 0;
			memset(Reading_command_buffer, 0, sizeof(Reading_command_buffer));
	}	
}
void AC_Command(char *recvbuf)
{
	unsigned char obis_number_of_pens_data[18] ={0};
	unsigned char obis_time_data[25] = {0};
	unsigned char obis_data[10]={	0x00, 0x07, 0x01, 0x00,  0x63, 0x01, 0x00, 0xFF, 0x02, 0x00};
	int i = 0;
	
	On_Demand_ID = 1;
	
	Check_Demand_Type((unsigned char *)&recvbuf[0]);


	if(recvbuf[8] == 0x00)
	{
		for(i = 0 ;i <= 8; i++)
			obis_data[i+1] = recvbuf[i];
		udf_GetData_Request(obis_data, ic_count,1);
	}
	else if(recvbuf[8] == 0x01)
	{
		for(i = 0 ;i <= 24; i++)
			obis_time_data[i] = recvbuf[i];
		On_Demand_date(ic_count,&obis_time_data[0]);
	}
	else if(recvbuf[8] == 0x02)
	{
		for(i = 0;i <= 18; i++)
			obis_number_of_pens_data[i] = recvbuf[i];
		udf_Get_New_Number_of_pens(ic_count,&obis_number_of_pens_data[0],0);	
	}
	else
	{
		printf("OBIS CODE ERROR!\n\r");
	}
}	
void receive_queue(unsigned char *recvbuf, int receive_length)
{
	
	receivebusyflag = 1;
	receivebusyflagstart = (uint64_t)now_time + RTC_CNT;
	// 將命令添加到接收對列
	if (receiveIndex >= ELS61QUEUE_SIZE) 
	{
			// 隊列已滿，錯誤訊息顯示
			log_info("Command buffer full , %d / %d",receiveIndex,QUEUE_SIZE);
			
			return;
	}
	memcpy(ELS61_Block_Queue[receiveIndex], (char *)recvbuf, receive_length);
	receiveIndex++;
	receivebusyflag = 0;
	receivebusyflagstart = 0;
				
}
void evaluate_commandAM2(unsigned char *recvbuf)
{
	unsigned char default_pt[1500],ack_buff[1] ={0x00};
	u8 ipv6check=0;
	int cavli_commandLength=0,i=0;
	char recv_c;
	char version_buffer[300];
	u8 default_tag[12],check_sum=0;
	u16 ipv6_len = 0;
	char flashbuffer[150]={0};
	char maabuffer[1]={0};
	char csq_command[1]={0};
	cavli_commandLength =  recvbuf[1]*256 + recvbuf[2]; // 獲取命令長度
	
	if(cavli_commandLength <= 1496)
	{	
		if(target_pos == 2 || target_pos == 3)
		{
			cavli_commandLength = recvbuf[1]*256 + recvbuf[2] + recvbuf[recvbuf[1]*256 + recvbuf[2] + 4]*256 +  recvbuf[recvbuf[1]*256 + recvbuf[2] + 5] + 2; 
			printf("router / child cavli_commandLength = %d\n ",cavli_commandLength);
			
		}		
	}
	else
	{
		log_info("evaluate_commandAM2 length error");
		return;
	}

	CAVLI_RX_DATA = CAVLI_RX_DATA + cavli_commandLength + 4;		
	if(cavli_commandLength <= 1500)
	{
		if(LOGLEVEL2 == LOGLEVEL2OPEN)
		{
			printf("\n\revaluate buffer:\n");														
			for(i = 0; i<cavli_commandLength + 4; i++)
			{
				printf("%02X ",recvbuf[i]);
				
			}
			printf("\n\r");
		}
	}
	else
	{
		printf("Error: Command length exceeds limit.\n");
		return;
	}
	if(target_pos == 4)
	{
		if(recvbuf[(recvbuf[1]*256 + recvbuf[2] + 2 )] == calculate_checksum((char *)&recvbuf[1],(recvbuf[1]*256 + recvbuf[2] + 1)))//checksum
		{
			if(recvbuf[0] == 0x8E && recvbuf[7] == 0x93 && recvbuf[10] == 0x03)
			{
				if(target_pos == 4) // AM2
				{									
					for(i = 12; i < 12 + recvbuf[11]; i++)
					{
						if(recvbuf[i] == ipv6_output[i-12])
						{
							ipv6check++;
						}
					}
					if(ipv6check == ipv6_length && EVK_READ_FLAG != EVK_READ_START)//判斷ipv6是否正確
					{
						ipv6_len = recvbuf[11];//0617
							ipv6check = 0;
							if(recvbuf[ipv6_len + 13]*256 + recvbuf[ipv6_len + 14] < 65535)
								TASK_ID = recvbuf[ipv6_len + 13]*256 + recvbuf[ipv6_len + 14];
							
							
							if(recvbuf[ipv6_len + 12] == 0x91 ||	recvbuf[ipv6_len + 12] == 0x92 || recvbuf[ipv6_len + 12]  == 0x94 || recvbuf[ipv6_len + 12]  == 0x95 ||recvbuf[ipv6_len + 12]  == 0x96) // not Decrypt command
							{
								receive_queue(&recvbuf[0],cavli_commandLength + 4);
							}
							else if(recvbuf[ipv6_len + 12]  == 0x21 )//broadcast reset
							{
								Set_IP(&Broadcast_ip[0],7);
								udf_Broadcast_Rafael_data(TASK_ID, 0xDF,(char *)&recvbuf[ipv6_len + 15],3,(recvbuf[8]*256+recvbuf[9] - 2 - ipv6_len - 1 )  );
							}
							else if(recvbuf[ipv6_len + 12]  == 0x22 || recvbuf[ipv6_len + 12]  == 0x10)//MAAFLAG
							{
								maabuffer[0] = MAA_flag;
								if(recvbuf[ipv6_len + 12]  == 0x22)
								{
									Set_IP(&Broadcast_ip[0],7);
									udf_Broadcast_Rafael_data(TASK_ID, 0x10,(char *)&recvbuf[ipv6_len + 15],3,(recvbuf[8]*256+recvbuf[9] - 2 - ipv6_len - 1 ) );
								}
								udf_Rafael_data(TASK_ID,0x10,&maabuffer[0],3,1);
							}
							else if(recvbuf[ipv6_len + 12]  == 0x17 || recvbuf[ipv6_len + 12]  == 0x27)//csq
							{
								if(recvbuf[ipv6_len + 12]  == 0x27)
								{
									Set_IP(&Broadcast_ip[0],7);
									udf_Broadcast_Rafael_data(TASK_ID, 0x17,&csq_command[0],3,0);
								}
								Flag_CSQ = 1;
								CSQ_Starttime = (uint64_t)now_time + RTC_CNT;
								//udf_Cavli_atcmd("AT+CSQ\r\n");
								
								
							}
							else if(recvbuf[ipv6_len + 12]  == 0x97 )//set time without encrypt
							{
								begin.tm_year = (recvbuf[42] * 256 + recvbuf[43] - 1900); 
								begin.tm_mon  = recvbuf[44] - 1;
								begin.tm_mday = recvbuf[45];
								begin.tm_hour = recvbuf[47];
								begin.tm_min  = recvbuf[48];
								begin.tm_sec  = recvbuf[49];
								RTC_CNT =0;
								now_time = mktime64(&begin);//19 
								SET_FAN_TIME();
							}
							else if(recvbuf[ipv6_len + 12]  == 0xDC )//set flash
							{
								flashsetfuntion((unsigned char *)&recvbuf[ipv6_len + 15]);								
							}
							else if(recvbuf[ipv6_len + 12]  == 0xDD )//get flash
							{	
								ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 150);//0615
								flashbuffer[0]=0x00;
								for(i=0;i<150;i++)
									flashbuffer[i+1] = Configuration_Page[i];
								udf_Rafael_data(TASK_ID,0xDD,&flashbuffer[0],3,143);
								
							}
							else if(recvbuf[ipv6_len + 12]  == 0xDF )//Reset 
							{	
								CONTINUE_BUSY	=	1;
								continuebusyflagstart = (uint64_t)now_time + RTC_CNT;
								udf_Rafael_data(TASK_ID,0xF2,(char *)&ack_buff[0],3,1);
								ResetRF_Flag = 1;
								ResetRFstart = (uint64_t)now_time + RTC_CNT;
							}
							else if(recvbuf[ipv6_len + 12]  == 0x11 )//ACK
							{
								ChangeLeaderFlag = 0;
								ChangeLeaderstart = 0;
							}	
							else if(recvbuf[ipv6_len + 12]  == 0xBB || recvbuf[ipv6_len + 12]  == 0xBC)//version
							{
								//RT581 Length
								version_buffer[0] = RT581version_length;
								log_info("RT581_length = %d",version_buffer[0]);
								
								strcpy(&version_buffer[1], (char *)RT581version);
								
								log_info("VERSION length = %d",strlen(VERSION));
								version_buffer[1 + RT581version_length] = strlen(VERSION);
								
								strcpy(&version_buffer[2 + RT581version_length], VERSION);
								udf_Rafael_data(1,0xbb,&version_buffer[0],3,2 + RT581version_length + strlen(VERSION));
								if(recvbuf[ipv6_len + 12]  == 0xBC)
								{
									udf_Broadcast_Rafael_data(TASK_ID, 0xBB,version_buffer,3,0);
								}
							}

							else
							{
								///update command///////////////////////////////////
								for(i=0; i<12; i++)																//
									default_tag[i] = recvbuf[i+cavli_commandLength-1];					//
							//	printf("\n\rencryption recvbuf[%02x] len = %d \n\r",ipv6_len+ 15, cavli_commandLength-14-ipv6_len);
								
								udf_AES_GCM_Decrypt(system_ekey, system_add, system_ic, (uint8_t *)&recvbuf[ipv6_len+ 15], default_tag, &default_pt[0], cavli_commandLength-12-ipv6_len-14, 17);												//									
								/*
								if(recvbuf[9] >= 0x80)														//
									;																								//
								else																							//
									recvbuf[9] = cavli_commandLength >> 8;											// 
								recvbuf[10] = (unsigned char)(cavli_commandLength & 0xFF);		// first
								*/
								for(i=0; i<cavli_commandLength-14-ipv6_len; i++)													// decrypt 
									recvbuf[ipv6_len+15+i]=default_pt[i];										// 
								check_sum	= calculate_checksum((char *)&recvbuf[1],(recvbuf[1]*256 + recvbuf[2] + 1));									// 
								recvbuf[cavli_commandLength+2] = check_sum;									// 
								recvbuf[cavli_commandLength+3] = 0x8E;											// 
								///update over//////////////////////////////////////
								if(MAA_flag!=3 && (recvbuf[ipv6_len+ 12] == 0xAC || recvbuf[ipv6_len + 12] == 0xA3))
								{
									printf("***Initialization*** ,%02X\n ",recvbuf[11]);
									
								}
							
								else
									receive_queue(&recvbuf[0],cavli_commandLength + 4);
									//decryption_command_processing(recvbuf,cavli_commandLength+4);
									
									
								
							}
			
								if(recvbuf[ipv6_len + 12]  == 0x01)//註冊
							{
								
							}
							else if(recvbuf[ipv6_len + 12]  == 0xAC)//補讀
							{
							}
						}
						
					else if(ipv6check != ipv6_length)
					{
//							ELS61_Message_Queue(recvbuf,cavli_commandLength+13, 1);
						Set_IP((char *)&recvbuf[12],recvbuf[11]);
						
						//recvbuf[recvbuf[8]*256 + recvbuf[9] + 9] = calculate_checksum((char *)&recvbuf[7],(recvbuf[8]*256 + recvbuf[9] + 2));
//						printf("\n\rchecksum = %02X \n\r", strbuf);
						printf("=========== Send Am1 Buff ============\n\r");
						for(i = 7;i<= (recvbuf[8]*256 + recvbuf[9] + 9);i++)
						{
							printf("%02X ",recvbuf[i]);
							
							
						}
						printf("\n\r=========================================\n\r");
						for(i = 7;i<= (recvbuf[8]*256 + recvbuf[9] + 9);i++)
						{
							recv_c=recvbuf[i];
							USART_SendData(UART7, recv_c);
							while(!(UART7->STS & USART_FLAG_TXE));
						}
						memset(recvbuf,0x00,1500);
					}
					else
					{
						if( EVK_READ_FLAG == EVK_READ_START && ipv6check == ipv6_length)
						{
							log_info("EVK MODE");
						}
					}
				}
			}
		}
		else
		{
			printf("checksum error!\n\r");
		}
	}
	
}
void calculate_Virtual_Num()
{
	char hex[5],strbuf[30];	
	int str_length;
	int i = 0,num;
	int size = sizeof(hex) / sizeof(hex[0]);
	char str[30];
	
	for(i = 0; i < 5; i++)
		hex[i] = FACTORY_ID[i+7];
	

    //將字節數組轉換為一個字符串
    
    for(i = 0; i < size; i++) {
        str[i] = hex[i];
    }
    str[size] = '\0'; //添加結束字符

    //將字符串轉換為一個整數
    sscanf(str, "%d", &num);

    printf("The decimal number is: %d\n", num);
		
		Virtual_Num = num;
		printf("dataset meshlocalprefix fd00:%d::\n\r",Virtual_Num);
		str_length = strlen(strbuf);
		for (i = 0; i < str_length; i++) 
		{
			USART_SendData(UART7, strbuf[i]);
			while(!(UART7->STS & USART_FLAG_TXE));
		}
		Delay2(500);
}
void register_command(void)
{
	int i = 0;
	char register_buff[300];

	for(i = 0; i < 26;i++)
		register_buff[i] = Meter_ALL_ID[i];
				
	//出廠id
	for(i = 0; i < 12;i++)
		register_buff[26+i] = Serial_Number[i];
	
	//RT581 Length
	register_buff[38] = RT581version_length;
	log_info("RT581_length = %d",register_buff[38]);
	
	strcpy(&register_buff[39], (char *)RT581version);
	
	log_info("VERSION length = %d",strlen(VERSION));
	register_buff[39 + RT581version_length] = strlen(VERSION);
	
	strcpy(&register_buff[40 + RT581version_length], VERSION);
	if(target_pos == 4)
	{
		udf_Rafael_data(1,2,&register_buff[0],3,40 + RT581version_length + strlen(VERSION));
	}
	else if(target_pos == 2 || target_pos == 3)
	{
		udf_Rafael_data(1,2,&register_buff[0],3,40 + RT581version_length + strlen(VERSION));
		read_targetpos = 0;
		register_steps=1;
	}
}
void Change_the_Virtual_Leader_IPv6(void)
{
	char* last_colon;
	//複製原始ipv6地址
	strcpy(Virtual_leader_ipv6, Virtual_IPv6);
	//查找最後一個冒號的位置
	last_colon = strrchr(Virtual_leader_ipv6, ':');

	// 修改最後的部分
	if (last_colon != NULL) 
	{
		strcpy(last_colon + 1, "fc00");
	}
	virtual_ipv6_length = strlen(Virtual_leader_ipv6);
  printf("\n\rModified IPv6 address: %s length = %d\n", Virtual_leader_ipv6,virtual_ipv6_length);
	
}

void Set_Command_Select(uint8_t type_Cx,char* command_pk)
{
	uint16_t rf_Len = 0,ip_len=0;
	uint16_t dataLen = 0;
	uint16_t i = 0;
	unsigned char obis[9];
//	14 00 00 0D 00 00 FF 09 00
	printf("\n\rIn Set_Command_Select\n\r");
	rf_Len = (command_pk[0]<<8) + command_pk[1];
	ip_len = command_pk[3];
	
	if(type_Cx == 0xC1)//general set
	{
		dataLen = (rf_Len-15-12-ip_len);//6-12-9( header/ tag/ obis)
		SET_TOU_C1_INDEX = 1;
		for(i=0; i<9; i++)
			obis[i] = command_pk[i+7+ip_len];
		udf_Set_Transmit(obis,(unsigned char *)&command_pk[16+ip_len],dataLen,	0, 0);
	}
	else if(type_Cx == 0xC2)//combine tou set
	{
		if(command_pk[ip_len+7] == 0)//1 pk set
		{//[9],設定幾筆 [10][11,12]
			
			dataLen = rf_Len-8-12-ip_len;
			memcpy( saveSETdata ,(void *)&command_pk[ip_len+9], dataLen);
			SETdata_index =0;
			Set_TOU_C2(SET_TOU_C2_Start=1);//start=1
		}
		else if(command_pk[ip_len+7] == 1)//transmit 
		{
			if(command_pk[ip_len+8] == 1)//續傳第一包
			{// 
				SETdata_RECEIVE_Tatol_LEN = 0;
				memset(saveSETdata, 0 , sizeof(saveSETdata));
			}
			
			dataLen = rf_Len-8-12-ip_len;
			memcpy( &saveSETdata[SETdata_RECEIVE_Tatol_LEN] ,(void *)&command_pk[ip_len+9], dataLen);
			
			SETdata_RECEIVE_Tatol_LEN += dataLen;
		printf("\n\rC2 Transmit ACK!!\n\r");

		udf_Rafael_data(TASK_ID,0xB2,&command_pk[ip_len+8],3,1);//B2回應
		}
		else if(command_pk[ip_len+7] == 2)//transmit last 1
		{
			dataLen = rf_Len-8-12-ip_len;
			memcpy( &saveSETdata[SETdata_RECEIVE_Tatol_LEN] ,(void *)&command_pk[ip_len+9], dataLen);
	
			SETdata_RECEIVE_Tatol_LEN += dataLen;
			//send 2 meter set data
			printf("\n\rC2 Transmit Set!!\n\r");
			SETdata_index =0;
			Set_TOU_C2(SET_TOU_C2_Start = 1);
		}
		
	}
	else if(type_Cx == 0xC3)//0626
	{
		if(command_pk[ip_len+7] == 1)//transmit 
		{
			if(command_pk[ip_len+8] == 1)
			{// 
				SETdata_RECEIVE_Tatol_LEN = 0;
				memset(saveSETdata, 0 , sizeof(saveSETdata));
			}
			
			dataLen = rf_Len-8-12-ip_len;
			memcpy( &saveSETdata[SETdata_RECEIVE_Tatol_LEN] ,(void *)&command_pk[ip_len+9], dataLen);
			
			SETdata_RECEIVE_Tatol_LEN += dataLen;
			printf("\n\rC3 Transmit ACK!!\n\r");
		udf_Rafael_data(TASK_ID,0xB3,&command_pk[ip_len+8],3,1);//B2回應
		}
		else	if(command_pk[ip_len+7] == 2)//last transmit 
		{
			dataLen = rf_Len-8-12-ip_len;
			memcpy( &saveSETdata[SETdata_RECEIVE_Tatol_LEN] ,(void *)&command_pk[ip_len+9], dataLen);
			SETdata_RECEIVE_Tatol_LEN += dataLen;
			printf("\n\rC3 Transmit Set in flash!!!\n\r");
			
			WriteFlashData(SETDATA_C3_PAGE, saveSETdata ,SETdata_RECEIVE_Tatol_LEN);

		}
		
	}
}

void Set_TOU_C2(u8 start)
{
	unsigned char obis_tou[9] = {20,0,0,13,0,0,255,0,0};
	uint16_t dataLen = 0;//,ip_len=0;
	uint8_t error = 0;
	//uint16_t i = 0;//rf_Len = 0,
/*05										saveSETdata[0]    
6(Calendar name)	00 08 saveSETdata[1~3]
7(Season profile)	01 23 saveSETdata[4~6]
8(Week profile)		01 23 saveSETdata[7~9]
9(Day profile)		01 23 saveSETdata[10~12]
10(Active time)		01 23 saveSETdata[13~15]  */
	printf("\n\r---Set_TOU_C2---\n\r");
 
	dataLen = (saveSETdata[2+(start-1)*3]<<8) + saveSETdata[3+(start-1)*3];
	if(dataLen == 0 || dataLen >779)
		error = 1;
	if(error == 0 )
	{
		SET_TOU_C2_Start++;
		//SET_TOU_C2_Start = (SET_TOU_C2_Start == 5) ? 0:SET_TOU_C2_Start;//5歸零
		
		obis_tou[7] = saveSETdata[1+(start-1)*3];	//attribute_id
		udf_Set_Transmit(obis_tou,&saveSETdata[16+SETdata_index],dataLen,0,0);
		
		SETdata_index += dataLen;
	}
	else
	{
		printf("\nC2 command error!\n");
		udf_Rafael_data(TASK_ID,0xB2,0/*error*/,3,1);//command error 0226
	}
}
void SaveKey(void)
{
	int i = 0;
	printf("\nsave key\n");
	for(i = 0; i < 16; i++)
		Configuration_Page[i+48] = tpc_guk[i];
	for(i = 0; i < 16; i++)
		Configuration_Page[i+64] = tpc_gcm_ak[i+1];
	for(i = 0; i < 16; i++)
		Configuration_Page[i+80] = tpc_mkey[i];
	WriteFlashData(ConfigurationPage, Configuration_Page ,180);

}
void Key_Information(void)
{
	int i;
	
	
	printf("tpc_guk[]={ ");
	for(i = 0; i< 16; i++)
	{
		printf("%02X ",tpc_guk[i]);
		
	}
	printf("}\n\r");
	
	printf("tpc_gcm_ak[]={ ");
	for(i = 0; i< 17; i++)
	{
		printf("%02X ",tpc_gcm_ak[i]);
		
	}
	printf("}\n\r");
	
	printf("tpc_gmac_ak[]={ ");
	for(i = 0; i< 17; i++)
	{
		printf("%02X ",tpc_gmac_ak[i]);
		
	}
	printf("}\n\r");
	printf("tpc_mkey[]={ ");
	for(i = 0; i< 16; i++)
	{
		printf("%02X ",tpc_mkey[i]);
		
	}
	printf("}\n\r");
}

void Broadcast_delay(void)
{
	char hex[5];	
	int i = 0,num;
	int size = sizeof(hex) / sizeof(hex[0]);
	char str[30];
	
	for(i = 19; i < 24; i++)
		hex[i-19] = Meter_ALL_ID[i];
	

    //將字節數組轉換為一個字符串
    
    for(i = 0; i < size; i++) {
        str[i] = hex[i];
    }
    str[size] = '\0'; //添加結束字符

    //將字符串轉換為一個整數
    sscanf(str, "%d", &num);

    printf("The decimal number is: %d\n", num);
		
		denominator = num;

}

void ACK_function(u8 num)
{
	char ack_buff[1] ={0x00};
	ack_buff[0] = num;
	udf_Rafael_data(TASK_ID,0x11,&ack_buff[0],3,1);
}
void flash_Information(void)
{
	
	int i = 0;
	char apn[17];
	
	log_info("\n\rflash_get_Configuration_Page(200) = ");
	ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 200);//0615
	if(Configuration_Page[33] <= 16)
		apn[Configuration_Page[33]] = '\0'; 
	else
	{
		log_info("Flash Set Error");
		return;
	}
	log_info("\n|---------------------------------- Flash Information ---------------------------------|");
	printf("| Fan ID                            : ");
	for(i=0; i <= 11; i++)
	{
		printf("%c ",Configuration_Page[i]);
		
	}
	printf("                         |\n");

	log_info("| Leader Weight                     : %-10d                                       |",Configuration_Page[12]);
	
//	printf("| Networkid                         : ");
//	for(i=13; i <= 14; i++)
//	{
//		printf("%02X ",Configuration_Page[i]);
//		
//	}
//	printf("\n");
	
  log_info("| Panid                             : %-10d                                       |",(Configuration_Page[15]*256+Configuration_Page[16]));	
	log_info("| Channel                           : %-4d                                             |",Configuration_Page[17]);
	log_info("| Send 4G Timeout                   : %-4d         (sec)                               |",(Configuration_Page[18]*256+Configuration_Page[19])*10);
	log_info("| Send Rf Timeout                   : %-4d         (sec)                               |",(Configuration_Page[20]*256+Configuration_Page[21])*10);
  log_info("| Receive Timeout                   : %-4d         (sec)                               |",(Configuration_Page[22]*256+Configuration_Page[23])*10);
	log_info("| Continue Timeout                  : %-4d         (sec)                               |",(Configuration_Page[24]*256+Configuration_Page[25])*10);
	log_info("| Auto Read Time                    : %-3d          (min)                               |",Configuration_Page[26]);
//	printf("| Server IP                         : ");
//	for(i=27; i <= 30; i++)                       
//	{
//		printf("%02X ",Configuration_Page[i]);
//		
//	}
//	printf("\n");
  
	log_info("| Socket port                       : %-4d                                             |",Configuration_Page[31]*256+Configuration_Page[32]);
	for (i = 34; i < Configuration_Page[33] + 34; i++) 
	{
					apn[i-34] = (char)Configuration_Page[i];
	}
//	if(Configuration_Page[33] <= 16)
//		apn[Configuration_Page[33]] = '\0'; 
//	else
//	{
//		log_info("Flash Set Error");
//		return;
//	}
	log_info("| Apn                               : %-10s                                       |", apn);
	printf("| TPC GUK                           : ");
	for(i=48; i <= 63; i++)
	{
		printf("%02X ",Configuration_Page[i]);
		
	}
	printf(" |\n");
	
	printf("| TPC GCM AK                        : ");
	for(i=64; i <= 79; i++)
	{
		printf("%02X ",Configuration_Page[i]);
		
	}
	printf(" |\n");
	
	printf("| TPC MKEY                          : ");
	for(i=80; i <= 95; i++)
	{
		printf("%02X ",Configuration_Page[i]);
		
	}
	printf(" |\n");

	log_info("| on demandreading timeout          : %-3d          (sec)                               |",(Configuration_Page[96]*256 + Configuration_Page[97])*10);
	
  printf("| keyObtainedStatusIncorrecttimeout : %-3d          (min)                               |\n",Configuration_Page[138]);
	printf("| registerRetrytime                 : %-3d          (sec)                               |\n",Configuration_Page[139]*100);
	printf("| Rafael_reset                      : %-3d          (min)                               |\n",Configuration_Page[140]);
	printf("| Broadcastmeterdelay               : %-3d          (MOD)                               |\n", Configuration_Page[141]);
	log_info("|--------------------------------------------------------------------------------------|\n");
	
}


void BroadcastsendFuntion(void)
{
	double hoursElapsed;
	uint64_t Broadcast_delaysend_end;
	uint64_t EVK_Broadcast_delaysend_end;
	uint16_t evk_buffer_length;
	int denominator1 = 0;

	if(Broadcast_flag == 1)
	{
		if((denominator%Broadcastmeterdelay) == 0 )
			denominator1 = (denominator%Broadcastmeterdelay)+1;
		else 
			denominator1 = (denominator%Broadcastmeterdelay);
		Broadcast_delaysend_end  = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(Broadcast_delaysend_end, Broadcast_delaysend_start) / denominator1;
		if(hoursElapsed >= 1.0)
		{
			log_info("Preparing to send:");
			
			
			
			if (sendIndex >= QUEUE_SIZE) 
			{
					// 隊列已滿，進行錯誤處理
				log_info("Send Command buffer full , %d / %d",sendIndex,QUEUE_SIZE);
				
				return;
			}
			memcpy(RF_Block_Queue[sendIndex], Broadcast_buffer, COMMAND_LENGTH);
			sendIndex++;
			memset(Broadcast_buffer, 0, sizeof(Broadcast_buffer));
			denominator_flag = 0;
			Broadcast_flag = 0;
			
		}
	}
	else if(EVK_BOARDCAST_READ_FLAG == EVK_READ_BOARDCAST_START)
	{
		if((denominator%Broadcastmeterdelay) == 0 )
			denominator1 = (denominator%Broadcastmeterdelay)+1;
		else 
			denominator1 = (denominator%Broadcastmeterdelay);
		EVK_Broadcast_delaysend_end  = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(EVK_Broadcast_delaysend_end, EVK_Broadcast_delaysend_start) / denominator1;
		if(hoursElapsed >= 1.0)
		{
			evk_buffer_length = ((evk_boardcastbuffer[1] - 0xA0) << 8) + evk_boardcastbuffer[2] + 2;
			udf_Rafael_Evkdata(evk_boardcastbuffer,0xD1,evk_buffer_length);
			EVK_BOARDCAST_READ_FLAG = EVK_NOT_READ;
		}
	}
}

void flag_status(void)
{
	//FlagStatus   bitstatus = (FlagStatus)GPIO_ReadOutputDataBit(GPIOB, GPIO_Pins_0); 
	uint64_t  receivebusyflagend,  sendbusyflagend , continuebusyflagend,registertimeend,sendels61busyflagend,Broadcast_delaysend_end,Registrationprocesstimeout,Rafael_time_end,ObtainIPv6endTime,ChangeLeaderEnd;
	uint64_t RegisterTIMEOUT,Socket_CONNECT_Timeout,CFUN_flag_StartTimeout,ondemandreadingtimeout,ResetRFEnd;
	uint64_t OTA_FCtype_ENDTIME,OTA_ENDTIME;
	uint64_t OTA_CHECK_RT581_IDLE_EndTime;
	uint64_t OTA_SENDRT581_FlashCommand_Retry_EndTime,OTA_Erase_EndTime;
	uint64_t EVKREADEND;
	uint64_t EVK_Broadcast_delaysend_end,CSQ_Endtime,OTA_ResetEnd;
	CustomTm p = {0};
	double countdown = 0;
	int i;//denominator1 =0,
//	  CustomTm time_info_min = {0}, time_info_max = {0};
//    uint64_t min_time, max_time;
//    char buffer[26];

	custom_localtime(now_timer, &p);
	IWDG_ReloadCounter();

//	time_info_min.tm_year = 1970 - 1900; // Year 1970
//	time_info_min.tm_mon = 0;  // January
//	time_info_min.tm_mday = 1; // 1st
//	time_info_min.tm_hour = 0;
//	time_info_min.tm_min = 0;
//	time_info_min.tm_sec = 0;

//	printf("Calculating mktime64 for: year=%d, month=%d, day=%d, hour=%d, min=%d, sec=%d\n",
//				 time_info_min.tm_year, time_info_min.tm_mon, time_info_min.tm_mday,
//				 time_info_min.tm_hour, time_info_min.tm_min, time_info_min.tm_sec);

//	min_time = mktime64(&time_info_min);
//	if (min_time != (uint64_t)-1) {
//			custom_asctime(&time_info_min, buffer);
//			printf("Minimum valid time: %s\n", buffer);
//	} else {
//			printf("Failed to determine minimum valid time\n");
//	}

//	time_info_max.tm_year = 2100 - 1900; // Year 2100
//	time_info_max.tm_mon = 11;  // December
//	time_info_max.tm_mday = 31; // 31st
//	time_info_max.tm_hour = 23;
//	time_info_max.tm_min = 59;
//	time_info_max.tm_sec = 59;

//	printf("Calculating mktime64 for: year=%d, month=%d, day=%d, hour=%d, min=%d, sec=%d\n",
//				 time_info_max.tm_year, time_info_max.tm_mon, time_info_max.tm_mday,
//				 time_info_max.tm_hour, time_info_max.tm_min, time_info_max.tm_sec);

//	max_time = mktime64(&time_info_max);
//	if (max_time != (uint64_t)-1) {
//			custom_asctime(&time_info_max, buffer);
//			printf("Maximum valid time: %s\n", buffer);
//	} else {
//			printf("Failed to determine maximum valid time\n");
//	}

//	printf("min_time = %llu\n", (unsigned long long)min_time);
//	printf("max_time = %llu\n", (unsigned long long)max_time);
	log_info("%d / %d / %d   %d : %d : %d", p.tm_year + 1900, p.tm_mon + 1, p.tm_mday, p.tm_hour, p.tm_min, p.tm_sec);


	
	
#if LineDas  == 0	
	log_info("Das version                                     :      %s ", VERSION);

#elif LineDas  == 1
	log_info("Version                                         :      %s TO 6-5 ",VERSION);
#endif

#if NETWORKKEY_USE == 1
	#if NETWORKKEY_GROUP == 0
		log_info("- GROUP 0 networkkey version");
	#elif NETWORKKEY_GROUP == 1
		log_info("- GROUP 1 networkkey version");
	#elif NETWORKKEY_GROUP == 2
		log_info("- GROUP 2 networkkey version");
	#elif NETWORKKEY_GROUP == 3
		log_info("- GROUP 3 networkkey version");
	#elif NETWORKKEY_GROUP == 4
		log_info("- GROUP 4 networkkey version");
	#endif
#endif
	if(Basic_setting_ok)
		log_info("Rafel Thread version                            :      %s",RT581version);
	printf  ("Role                                            : ");
	switch (target_pos)
	{
	case 0:
			log_info("     Disabled");
			break;
	case 1:
			log_info("     Detached");
			break;
	case 2:
			log_info("     Child");
			break;
	case 3:
			log_info("     Router");
			break;
	case 4:
			log_info("     Leader");
			break;
	}

	
	
	printf("IPv4                                            :      ");
	for(i=0;i<4;i++)
	{
		printf("%d.",AM2_IP[i]);
		
	}
	if(MAA_flag == STATUS_REGISTRATION_COMPLETE)
		registartimestart = 0;
	else 
		NBIOT_Abnormal_State_Starttime = 0;
//	if(Broadcast_flag == 1)
//	{
//		if((denominator%150) == 0 )
//			denominator1 = (denominator%Broadcastmeterdelay)+1;
//		else 
//			denominator1 = (denominator%Broadcastmeterdelay);
//	}
	if(On_Demand_Reading_Type)
		ondemandreadingtimeout = (u32)now_time + RTC_CNT;
	if((target_pos != 4 && target_pos != 2 && target_pos != 3))
		Rafael_time_end = (u32)now_time + RTC_CNT;
	else 
		Rafael_time_end = 0;
	if (ipv6_output[0] == '\0')
		Rafael_time_end = (u32)now_time + RTC_CNT;
	else 
		Rafael_time_end = 0;

	if (receivebusyflag == 1) 
		receivebusyflagend = (u32)now_time + RTC_CNT;
	else 
		receivebusyflagend = 0;
	if (sendrfbusyflag == 1) 
		sendbusyflagend = (u32)now_time + RTC_CNT;
	else 
		sendbusyflagend = 0;
	if(sendels61busyflag == 1)
		sendels61busyflagend = (u32)now_time + RTC_CNT;
	else 
		sendels61busyflagend = 0;
	if (CONTINUE_BUSY == 1) 
		continuebusyflagend = (u32)now_time + RTC_CNT;
	else
		continuebusyflagend = 0;
	if((MAA_flag == STATUS_NOT_OBTAINED_KEY && register_steps >= 1 && registartimestart > 0) || (MAA_flag == STATUS_NOT_OBTAINED_KEY && NBIOTReady == STATUS_4G_Ready && registartimestart > 0))
		registertimeend = (u32)now_time + RTC_CNT;
	else 
		registertimeend =0;
	if(Broadcast_flag == 1)
		Broadcast_delaysend_end  = (u32)now_time + RTC_CNT;
	else
	{
		Broadcast_delaysend_start = 0;
		Broadcast_delaysend_end = 0;
	}
	switch(MAA_flag)
	{
		case 0:
		{
			log_info("\nMAA_flag                                        :      STATUS_NOT_OBTAINED_KEY ");
			break;
		}
		case 1:
		{
			log_info("\nMAA_flag                                        :      STATUS_OBTAINED_KEY ");
			break;
		}
		case 2:
		{
			log_info("\nMAA_flag                                        :      STATUS_SENT_ACK ");
			break;
		}
	  case 3:
		{
			log_info("\nMAA_flag                                        :      STATUS_REGISTRATION_COMPLETE ");
			break;
		}
		default:
		{
			break;
		}
	}
	if((target_pos != 4 && target_pos != 2 && target_pos != 3) && (ipv6_output[0] == '\0'))
	{
		countdown = Rafael_reset * 60.0 - (Rafael_time_end - Rafael_time);
		countdown = countdown < 0 ? 0 : countdown;
		log_info("Rafael not receiving status. \r\nResetting countdown timer                       :      %-6d      (s)", (int)countdown);	
		
	}
	else
	{
		log_info("The real IPv6 address is                        :      %s", ipv6_output);
	}

	if(KeyErrorflag == 1 && HESKEY == 1 && MAA_flag == STATUS_NOT_OBTAINED_KEY)
		printf("The server provided an incorrect key.\n");
	IWDG_ReloadCounter();
//	log_info("IPv6Flag                                        :      %d",IPv6Flag);
	if(IPv6Flag >= 1)
	{
		countdown = 30 - (ObtainIPv6endTime - ObtainIPv6StartTime);
		countdown = countdown < 0 ? 0 : countdown;
		log_info("Reacquire IPv6 countdown                        :      %-6d      (s)",(int)countdown);	
	}

	
	if(Basic_setting_ok != 1)
	{
		log_info("=========== Rafel Bootup step =================");
		log_info("Basic_setting_ok              :%-3d", Basic_setting_ok);
		log_info("IPv6Flag                      :%-3d SETTING_FLAG :      %-10d", IPv6Flag, SETTING_FLAG);
		log_info("step_count                    :%-3d bootupcount  :      %-10d ", step_count, bootupcount);
		log_info("===============================================");
	}
	
	if((MAA_flag == STATUS_NOT_OBTAINED_KEY && register_steps >= 1 && registartimestart > 0) || (MAA_flag == STATUS_NOT_OBTAINED_KEY && NBIOTReady == STATUS_4G_Ready && registartimestart > 0))
	{
		countdown = registerRetrytime * 100.0 - (registertimeend - registartimestart);
		countdown = countdown < 0 ? 0 : countdown;
	}
	else
		countdown = 0;
	
	if(MAA_flag == STATUS_NOT_OBTAINED_KEY)
	{
		log_info("Re-registration in progress. Countdown          :      %-6d      (s)", (int)countdown);	
	}
	if(MAA_flag == STATUS_OBTAINED_KEY	|| MAA_flag == STATUS_SENT_ACK)
	{
		Registrationprocesstimeout = (u32)now_time + RTC_CNT;
		countdown = (keyObtainedStatusIncorrecttimeout*60)-(Registrationprocesstimeout-RegistrationprocessStart);
		countdown = countdown < 0 ? 0 : countdown;
		if(MAA_flag == STATUS_OBTAINED_KEY)
			log_info("Key obtained but registration not yet complete,\r\nRemaining time until MAA_flag = STATUS_REGISTRATION_COMPLETE               :      %-6d      (s)", (int)countdown);	
		else
			log_info("Key received and ACK sent, but registration not yet complete,\r\nRemaining time until MAA_flag = STATUS_REGISTRATION_COMPLETE               :      %-6d      (s)", (int)countdown);	
	}
	else if(MAA_flag == STATUS_REGISTRATION_COMPLETE)
	{			
			RegistrationprocessStart = 0;
			Registrationprocesstimeout = 0;
	}
	if(MAA_flag != STATUS_REGISTRATION_COMPLETE)
	{
		countdown = 3900 - MAAFLAGN3;
		log_info("When MAA_flag is not equal to 3,");
		log_info("Restart the countdown                           :      %-6d      (s)", (int)countdown);
	}
	if(flag_Power_Off)
		log_info("flag_Power_Off                                  :      %-6d ", flag_Power_Off);
	if(STEP_CONTINUE_FLAG)
		log_info("STEP_CONTINUE_FLAG                              :      %-6d ", STEP_CONTINUE_FLAG);
	if (CONTINUE_BUSY)
  {
		countdown = (continuebusytime*10.0) - (continuebusyflagend-continuebusyflagstart);
		countdown = countdown < 0 ? 0 : countdown;
		log_info("Remaining time until CONTINUE_BUSY              :      %-6d      (s)", (int)countdown);
  }

	IWDG_ReloadCounter();
	if(receiveIndex != 0 || receivebusyflag != 0 || sendIndex != 0 || sendrfbusyflag != 0 || sendels61busyflag != 0)
	{
		log_info("=========== Queue Information =================");
		if(receiveIndex != 0 || receivebusyflag != 0)
		{
			log_info("Receive queue                                   :      %d / %d",receiveIndex,QUEUE_SIZE);		
			log_info("receivebusyflag                                 :      %d", receivebusyflag);
			if (receivebusyflag)
			{
					countdown = (receivebusytime*10.0) - (receivebusyflagend-receivebusyflagstart);
					countdown = countdown < 0 ? 0 : countdown;
					log_info("Remaining time until receivebusyflag            :      %-6d      (s)", (int)countdown);
			}
		}
		if(sendIndex != 0 || sendrfbusyflag != 0 || sendels61busyflag != 0)
		{
			log_info("Send queue                                      :      %d / %d",sendIndex,QUEUE_SIZE);	
			log_info("sendrfbusyflag                                  :      %d", sendrfbusyflag);
			log_info("sendels61busyflag                               :      %d", sendels61busyflag);
			
			//send rf queue 解除時間
			if (sendrfbusyflag)
			{
					countdown = (RFretrytime*10.0) - (sendbusyflagend-sendrfbusyflagstart);
					countdown = countdown < 0 ? 0 : countdown;
					log_info("Remaining time until sendrfbusyflag             :      %-6d      (s)", (int)countdown);
			}
			
			if (sendels61busyflag)
			{
					countdown = (sendbusytime*10.0) - (sendels61busyflagend-sendels61busyflagstart);
					countdown = countdown < 0 ? 0 : countdown;
					log_info("Remaining time until sendels61busyflag          :      %-6d      (s)", (int)countdown);
			}
		}		
		log_info("===============================================");
	}
	if (Broadcast_flag)
	{
			log_info("=========== Broadcast Count Starts =================");
			countdown = (denominator%Broadcastmeterdelay) - (Broadcast_delaysend_end - Broadcast_delaysend_start);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("Broadcast delay send                            :      %-6d      ", Broadcastmeterdelay);
			log_info("BroadCast sending countdown                     :      %-6d      (s)", (int)countdown);
			log_info("===================================================\r\n");
	}
	

	

	IWDG_ReloadCounter();
	
	if(target_pos == 4)
	{
		if(MAA_flag == STATUS_NOT_OBTAINED_KEY)
		{

		}
		else if(MAA_flag == STATUS_OBTAINED_KEY)
		{
			log_info("AM2 Registration process :");
			log_info("MAA_flag                                        :      %-6d ", MAA_flag);
			log_info("sst_flag                                        :      %-6d ", sst_flag);
		}
		else if(MAA_flag == STATUS_SENT_ACK)
		{
			log_info("AM2 Registration process :");
			log_info("MAA_flag                                        :      %-6d ", MAA_flag);
			log_info("FIRST_POWER_ON_FLAG                             :      %-6d ", FIRST_POWER_ON_FLAG);
			log_info("EVENT_LOG_POWER_ON                              :      %-6d ", EVENT_LOG_POWER_ON);
			log_info("NOT_COMPLETELY_POWER_OFF                        :      %-6d ", NOT_COMPLETELY_POWER_OFF);
		}


	}
	else if(target_pos == 2 || target_pos == 3)
	{
		if(MAA_flag == STATUS_NOT_OBTAINED_KEY)
		{
			log_info("AM1 Registration process :");
			log_info("MAA_flag                                        :      %-6d ", MAA_flag);
			log_info("read_targetpos                                  :      %-6d ", read_targetpos);			
		}
		else if(MAA_flag == STATUS_OBTAINED_KEY)
		{
			log_info("AM1 Registration process :");
			log_info("MAA_flag                                        :      %-6d ", MAA_flag);
			log_info("sst_flag                                        :      %-6d ", sst_flag);
		}
		else if(MAA_flag == STATUS_SENT_ACK)
		{
			log_info("AM1 Registration process :");
			log_info("MAA_flag                                        :      %-6d ", MAA_flag);
			log_info("FIRST_POWER_ON_FLAG                             :      %-6d ", FIRST_POWER_ON_FLAG);
			log_info("EVENT_LOG_POWER_ON                              :      %-6d ", EVENT_LOG_POWER_ON);
			log_info("NOT_COMPLETELY_POWER_OFF                        :      %-6d ", NOT_COMPLETELY_POWER_OFF);
		}
	}
	else 
	{
		log_info("Status not obtained");
	}
//	if (bitstatus == Bit_SET) {
//	log_info("GPIOB Pin 0 is high");
//	} else {
//	log_info("GPIOB Pin 0 is low");
//	}
	if(target_pos == 4)
	{
		if(ChangeLeaderFlag)
		{
			ChangeLeaderEnd  = (u32)now_time + RTC_CNT;
			countdown = 300 - (ChangeLeaderEnd-ChangeLeaderstart);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("ChangerLeaderFlag                               :      %-6d      ", ChangeLeaderFlag);
			log_info("Change Leader,send ack countdown                :      %-6d      (s)", (int)countdown);				
		}
		log_info("=============== 4G Information ====================");		
		switch(NBIOTReady)
		{
			case STATUS_4G_Inactive:
				log_info("NBIOT failed to start properly.\n");	
				log_info("NBIOTReady                                      :      STATUS_4G_Inactive     ");				
			break;
			case STATUS_4G_Pending:
				log_info("NBIOT is running the process.\n");
				log_info("NBIOTReady                                      :      STATUS_4G_Pending     ");		
			break;
			case STATUS_4G_Ready:
				log_info("NBIOT is now ready.");
				log_info("NBIOTReady                                      :      STATUS_4G_Ready     ");			
			break;
			default:
				log_info("NBIOTReady                                      :      %-6d     ", NBIOTReady);
				log_info("The 'NBIOTReady' flag is in an abnormal state");
			break;			
		}
		if(NBIOTReady != STATUS_4G_Ready)
		{
			countdown = 600 - NBIOTReady_Timeout;
			countdown = countdown < 0 ? 0 : countdown;		
			log_info("NBIOT startup process, module restart remaining :      %-6d      (s)", (int)countdown);	
		}
		IWDG_ReloadCounter();
		log_info("_NBIOTBootSteps has a total of 5 steps.\n");
		if(CFUN_flag_StartTime !=0)
		{
			CFUN_flag_StartTimeout = (u32)now_time + RTC_CNT;
			countdown = 3700 - (CFUN_flag_StartTimeout - CFUN_flag_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("4G connection has issues. Reset. countdown      :      %-6d      (s)", (int)countdown);
		}
		if(NBIOTBootSteps == INITSTATUS)
		{
			countdown = 30 - NBIOT_INIT_START_TIMEOUT;
			countdown = countdown < 0 ? 0 : countdown;		
			log_info("NBIOT initialization failed, restarting module  :      %-6d      (s)", (int)countdown);	
		}
		if(NBIOT_SEND_WAIT_RESPONSE_FLAG)
		{
			
			if(NBIOT_COMMAND_RESET_FLAG == NBIOT_COMMAND_RESET_START)
			{
				countdown = 30 - NBIOT_SEND_WAIT_RESPONSE_TIMEOUT;
				countdown = countdown < 0 ? 0 : countdown;
				log_info("NBIOT command did not receive a response,");
				log_info("sending restart command and waiting for response:      %-6d      (s)", (int)countdown);
			}
			else	
			{				
				countdown = 185 - NBIOT_SEND_WAIT_RESPONSE_TIMEOUT;
				countdown = countdown < 0 ? 0 : countdown;
				log_info("Command sent, waiting for response              :      %-6d      (s)", (int)countdown);
			}

		}
		log_info("===================================================\r\n");
	
		if(Socket_CONNECT)
		{
			log_info("============ Socket Information ===================");
			Socket_CONNECT_Timeout = (u32)now_time + RTC_CNT;
			countdown = 70 - (Socket_CONNECT_Timeout - Socket_CONNECT_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("Socket abnormal state. Restart countdown        :      %-6d      (s)", (int)countdown);
			log_info("===================================================\r\n");
		}
	
	
	}
	if(queueIndex > 0 || state != IDLE || uart_done_flag7_pending == 1 || uart7flagclearcount > 0)
	{
		log_info("============= Uart7 Information ==================");	
		if(bootupcount > 1)
			log_info("bootupcount                                     :      %-6x      ", bootupcount);
		if(queueIndex > 0)
			log_info("uart7 queue                                     :      %d  /  %d   ", queueIndex,UART7QUEUE_SIZE);
		if(state != IDLE)
			log_info("state                                           :      %-6x      ", state);
		if(uart_done_flag7_pending)
			log_info("uart_done_flag7_pending                         :      %-6d      ", uart_done_flag7_pending);
		if(uart7flagclearcount > 0)
			log_info("uart7flagclearcount                             :      %-6d      ", uart7flagclearcount);
		log_info("===================================================\r\n");
	}
	
	if(led_maa == 0 || led_sst == 0)
	{
		log_info("================== Light control =================");
		log_info("led_maa                                         :      %-6x      ", led_maa);
		log_info("led_sst                                         :      %-6x      ", led_sst);
		log_info("===================================================\r\n");
	}
	if((OTA_Role == OTA_LM || OTA_Role == OTA_Alone_RM || OTA_Role == OTA_Broadcast_RM || OTA_Role == OTA_RT581_LM) && OTASTART >= OTA_START)
	{
		log_info("============= OTA Information =====================");
		switch(OTA_Role)
		{
			case OTA_LM:
				log_info("OTA_Role                                        :      OTA_LM ");
			break;
			case OTA_Alone_RM:
				log_info("OTA_Role                                        :      OTA_Alone_RM ");
			break;
			case OTA_NO_ONE:
				log_info("OTA_Role                                        :      OTA_NO_ONE ");
			break;
			case OTA_Broadcast_RM:
				log_info("OTA_Role                                        :      OTA_Broadcast_RM ");
			break;
			case OTA_RT581_LM:
				log_info("OTA_Role                                        :      OTA_RT581_LM ");
			default:
				log_info("The 'OTA_Role' flag is in an abnormal state");
			break;
		}
		
		switch(OTASTART)
		{
			case OTA_NOT_STARTED:
				log_info("OTASTART                                        :      OTA_NOT_STARTED ");
			break;
			case OTA_START:
				log_info("OTASTART                                        :      OTA_START ");
			break;
			case OTA_DOWNLOAD:
				log_info("OTASTART                                        :      OTA_DOWNLOAD ");
			break;
			case OTA_VERIFY:
				log_info("OTASTART                                        :      OTA_VERIFY ");
			break;
			case OTA_VERIFY_FAIL:
				log_info("OTASTART                                        :      OTA_VERIFY_FAIL ");
			break;		
			case OTA_CHECK_RT581_IDLE:
				log_info("OTASTART                                        :      OTA_CHECK_RT581_IDLE ");
			break;
			case OTA_INSTALL:
				log_info("OTASTART                                        :      OTA_INSTALL ");
			break;
			case OTA_COMPLETE:
				log_info("OTASTART                                        :      OTA_COMPLETE ");
			break;
			default:
				log_info("The 'OTASTART' flag is in an abnormal state");
			break;
		}
		if(OTA_Role == OTA_Alone_RM)
			log_info("IPv6 target of OTA                              :      %s", OTA_IPv6);
		if(OTASTART >= OTA_START)
		{
			OTA_ENDTIME = (uint32_t)now_time + RTC_CNT;
			countdown = 4*60*60 - (OTA_ENDTIME - OTA_STARTTIME);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTA action timeout                              :      %-6d      (s)",(int)countdown);

		}
		
		if(OTASTART == OTA_DOWNLOAD)
		{
			
			OTA_FCtype_ENDTIME = (uint32_t)now_time + RTC_CNT;
			countdown = OTA_RetrySec - (OTA_FCtype_ENDTIME - OTA_FCtype_STARTTIME);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("current OTA package:                            :      %d / %d   ", current_OTA_package,OTA_totalPackets);
			log_info("OTA command resend countdown                    :      %-6d      (s)",(int)countdown);
		}
		if(OTASTART == OTA_CHECK_RT581_IDLE)
		{
			OTA_CHECK_RT581_IDLE_EndTime = (uint32_t)now_time + RTC_CNT;
			countdown = 60 - (OTA_CHECK_RT581_IDLE_EndTime - OTA_CHECK_RT581_IDLE_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTA check rt581 resend countdown                :      %-6d      (s)",(int)countdown);

		}
		if(OTAFAIL > 0)
		{
			log_info("OTAFAIL                                         :      %-6d      ",OTAFAIL);
		}
		if(OTASTART == OTA_ERASE)
		{
			OTA_Erase_EndTime = (uint64_t)now_time + RTC_CNT;
			countdown = 30 - (OTA_Erase_EndTime - OTA_Erase_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTA_ERASE_RETRY                               :      %-6d      (s)",(int)countdown);
		}
		if(OTASTART == OTA_INSTALL)
		{
			OTA_SENDRT581_FlashCommand_Retry_EndTime = (uint64_t)now_time + RTC_CNT;
			if(OTA_SENDRT581_FlashCommand_Retry_StartTime > OTA_SENDRT581_FlashCommand_Retry_EndTime)
				countdown = 110 - (OTA_SENDRT581_FlashCommand_Retry_EndTime - OTA_SENDRT581_FlashCommand_Retry_StartTime);
			else
				countdown = 10 - (OTA_SENDRT581_FlashCommand_Retry_EndTime - OTA_SENDRT581_FlashCommand_Retry_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			
			log_info("OTA_INSTALL_RETRY                               :      %-6d      (s)",(int)countdown);
		}
		if(OTASTART == OTA_CHECK_RT581_IDLE && OTA_Role == OTA_LM)
		{
			OTA_ResetEnd = (uint64_t)now_time + RTC_CNT;
			countdown = 60 - (OTA_ResetEnd - OTA_DelayReset);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTA LM update countdown                         :      %-6d      (s)",(int)countdown);
		}
		
		log_info("===================================================\r\n");		
	}
	if (EVK_READ_FLAG || EVK_BOARDCAST_READ_FLAG)
	{
			log_info("================= EVK READ ========================");
			if (EVK_READ_FLAG)
			{
					log_info("EVK_READ_FLAG                                   :      EVK_READ_START ");
					EVKREADEND = (uint64_t)now_time + RTC_CNT;
					countdown = 200 - (EVKREADEND - EVKREADSTART);
					countdown = countdown < 0 ? 0 : countdown;
					log_info("Remaining time until EVK_READ_FLAG              :      %-6d      (s)", (int)countdown);
			}
			if (EVK_BOARDCAST_READ_FLAG)
			{
					log_info("EVK_BOARDCAST_READ_FLAG                         :      %-6d ", EVK_BOARDCAST_READ_FLAG);
					EVK_Broadcast_delaysend_end = (uint64_t)now_time + RTC_CNT;
					countdown = (denominator%Broadcastmeterdelay) - (EVK_Broadcast_delaysend_end - EVK_Broadcast_delaysend_start);
					countdown = countdown < 0 ? 0 : countdown;
					log_info("Remaining time until EVK_BOARDCAST_READ_FLAG    :      %-6d      (s)", (int)countdown);
			}
			log_info("===================================================\r\n");
	}
	if(receivebusyflag || sendrfbusyflag || sendels61busyflag || On_Demand_Reading_Type || CONTINUE_BUSY || Broadcast_flag || ResetRF_Flag || Socket_CONNECT || 
	  RegisterFlag  || EVK_READ_FLAG || EVK_BOARDCAST_READ_FLAG || OTASTART || NBIOT_SEND_WAIT_RESPONSE_FLAG || NBIOT_COMMAND_RESET_FLAG || NBIOTBootSteps != NBIOT_Preliminary_Work_Completed || 
		NBIOTReady != STATUS_4G_Ready || QUERY_COMMAND_COUNT != 0)
	{
		log_info("=============================================================   Flag   =============================================================");
		if(receivebusyflag)
		{
			countdown = (receivebusyflagend-receivebusyflagstart);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("receivebusyflag               :%-21d Timeout                = %-10d receivecount              = %d", receivebusyflag, (receivebusytime * 10), (int)countdown);
		}
		
		if(sendrfbusyflag)
		{
			countdown = (sendbusyflagend-sendrfbusyflagstart);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("sendrfbusyflag                :%-21d Timeout                = %-10d sendcount                 = %d", sendrfbusyflag, (RFretrytime*10), (int)countdown);
		}
		if(sendels61busyflag)
		{
			countdown = (sendels61busyflagend-sendels61busyflagstart);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("sendels61busyflag             :%-21d Timeout                = %-10d sendcount                 = %d", sendels61busyflag, (sendbusytime*10), (int)countdown);
		}
		
		if(On_Demand_Reading_Type)
		{
			countdown = (ondemandreadingtimeout-ondemandreadingstart);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("On_Demand_Reading_Type        :%-21d Timeout                = %-10d OnDemandReadingcount      = %d", On_Demand_Reading_Type, (ondemandreadingtime * 10), (int)countdown);
		}
		if(CONTINUE_BUSY)
		{
			countdown = (continuebusyflagend-continuebusyflagstart);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("CONTINUE_BUSY                 :%-21d Timeout                = %-10d CointbusyCount            = %d", CONTINUE_BUSY, (continuebusytime*10), (int)countdown);
		}
		
		if(Broadcast_flag)
		{
			countdown = (Broadcast_delaysend_end - Broadcast_delaysend_start);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("Broadcast_flag                :%-21d Timeout                = %-10d BroadcastCount            = %d", Broadcast_flag, (denominator%Broadcastmeterdelay), (int)countdown);
		}	
		if(ResetRF_Flag)
		{
			ResetRFEnd = (u32)now_time + RTC_CNT;
			countdown = (ResetRFEnd -  ResetRFstart);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("ResetRF_Flag                  :%-21d Timeout                = %-10d Resetcout                 = %d", ResetRF_Flag, 40, (int)countdown);
		}
		if(Socket_CONNECT)
		{
			Socket_CONNECT_Timeout = (u32)now_time + RTC_CNT;
			countdown = (Socket_CONNECT_Timeout -  Socket_CONNECT_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("Socket_CONNECT                :%-21d Timeout                = %-10d SOCKETcout                = %d", Socket_CONNECT, 70, (int)countdown);
		}
		
		if(RegisterFlag && First_Count)
		{
			RegisterTIMEOUT = (u32)now_time + RTC_CNT;
			countdown = RegisterTIMEOUT - Register_StartTime;
			countdown = countdown < 0 ? 0 : countdown;
			log_info("RegisterFlag                  :%-21d Timeout                = %-10d Registercount             = %d", RegisterFlag, 3600,(int)countdown);
			
		}
		if(NBIOTBootSteps == INITSTATUS && NBIOT_SEND_WAIT_RESPONSE_FLAG == 0)
		{
			log_info("NBIOTBootSteps                :INITSTATUS            Timeout                = %-10d NBIOT_INIT_START_TIMEOUT  = %d", 30,NBIOT_INIT_START_TIMEOUT);
		}
		if(NBIOTReady != STATUS_4G_Ready)
		{
			switch(NBIOTReady)
			{
				case STATUS_4G_Inactive:	
					log_info("NBIOTReady                    :STATUS_4G_Inactive    Timeout                = %-10d NBIOTReady_Timeout        = %d", 600,NBIOTReady_Timeout);		
				break;
				case STATUS_4G_Pending:
					log_info("NBIOTReady                    :STATUS_4G_Pending     Timeout                = %-10d NBIOTReady_Timeout        = %d", 600,NBIOTReady_Timeout);
				break;
				default:
				break;			
			}
		}
		if(NBIOT_SEND_WAIT_RESPONSE_FLAG)
		{		
			if(NBIOT_COMMAND_RESET_FLAG == NBIOT_COMMAND_RESET_START)
			{
				log_info("NBIOT_COMMAND_RESET_FLAG      :COMMAND_RESET_START   Timeout                = %-10d NBIOT_WAITRESPONSE_TIMEOUT= %d", 30,NBIOT_SEND_WAIT_RESPONSE_TIMEOUT);	
			}
			else if(NBIOT_COMMAND_RESET_FLAG == NBIOT_COMMAND_RESET_END)
			{
				log_info("NBIOT_SEND_WAIT_RESPONSE_FLAG :Pin Reset             Timeout                = %-10d NBIOT_WAITRESPONSE_TIMEOUT= %d", 185,NBIOT_SEND_WAIT_RESPONSE_TIMEOUT);	
			}
			else
				log_info("NBIOT_SEND_WAIT_RESPONSE_FLAG :%-21d Timeout                = %-10d NBIOT_WAITRESPONSE_TIMEOUT= %d", NBIOT_SEND_WAIT_RESPONSE_FLAG, 185,NBIOT_SEND_WAIT_RESPONSE_TIMEOUT);			
			
			if(Hardware4GResetCount)
				log_info("Hardware4GResetCount          :%-21d Frequency limit        = %-10d ", Hardware4GResetCount,2);
		}
		if(QUERY_COMMAND_POLLING == START_QUERY_POLLING)
		{
			log_info("QUERY_COMMAND_POLLING         :START_QUERY_POLLING   Timeout                = %-10d QUERY_COMMAND_COUNT       = %d", QUERY_COMMAND_TIMEOUT,QUERY_COMMAND_COUNT);
		}
		if(OTASTART >= OTA_START)
		{
			OTA_ENDTIME = (uint32_t)now_time + RTC_CNT;
			countdown = (OTA_ENDTIME - OTA_STARTTIME);
			countdown = countdown < 0 ? 0 : countdown;
			switch(OTASTART)
			{
				case OTA_NOT_STARTED:	
					log_info("OTASTART                      :OTA_NOT_STARTED       Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				case OTA_START:
					log_info("OTASTART                      :OTA_START             Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				case OTA_DOWNLOAD:
					log_info("OTASTART                      :OTA_DOWNLOAD          Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				case OTA_VERIFY:
					log_info("OTASTART                      :OTA_VERIFY            Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				case OTA_VERIFY_FAIL:
					log_info("OTASTART                      :OTA_VERIFY_FAIL       Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				case OTA_CHECK_RT581_IDLE:
					log_info("OTASTART                      :OTA_CHECK_RT581_IDLE  Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				case OTA_INSTALL:
					log_info("OTASTART                      :OTA_INSTALL           Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				case OTA_COMPLETE:
					log_info("OTASTART                      :OTA_COMPLETE          Timeout                = %-10d OTA Timeout               = %d", OTATIMEOUT*60*60, (int)countdown);
				break;
				default:
					log_info("The 'OTASTART' flag is in an abnormal state");
				break;
			}
		}
		if(OTASTART == OTA_DOWNLOAD)
		{
			OTA_FCtype_ENDTIME = (uint32_t)now_time + RTC_CNT;
			countdown = (OTA_FCtype_ENDTIME - OTA_FCtype_STARTTIME);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTASTART                      :OTA_DOWNLOAD          Timeout                = %-10d OTA_FCtypeTimeout         = %d", OTA_RetrySec, (int)countdown);
		}
		if(OTASTART == OTA_CHECK_RT581_IDLE)
		{
			OTA_CHECK_RT581_IDLE_EndTime = (uint32_t)now_time + RTC_CNT;
			countdown = (OTA_CHECK_RT581_IDLE_EndTime - OTA_CHECK_RT581_IDLE_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTASTART                      :OTA_CHECK_RT581_IDLE  Timeout                = %-10d CHECK_RT581_IDLETimeout   = %d", 60, (int)countdown);
		}
		if(OTASTART == OTA_CHECK_RT581_IDLE && OTA_Role == OTA_LM)
		{
			OTA_ResetEnd = (uint64_t)now_time + RTC_CNT;
			countdown = (OTA_ResetEnd - OTA_DelayReset);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTA_Role                      :OTA_LM                Timeout                = %-10d OTA LM update countdown   = %d", 60, (int)countdown);
		}
		
		if(OTASTART == OTA_ERASE)
		{
			OTA_Erase_EndTime = (uint64_t)now_time + RTC_CNT;
			countdown =(OTA_SENDRT581_FlashCommand_Retry_EndTime - OTA_Erase_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("OTASTART                      :OTA_ERASE             Timeout                = %-10d OTA_ERASE_RETRY           = %d", 30, (int)countdown);
		}
		if(OTASTART == OTA_INSTALL)
		{
			OTA_SENDRT581_FlashCommand_Retry_EndTime = (uint64_t)now_time + RTC_CNT;
			if(OTA_SENDRT581_FlashCommand_Retry_StartTime > OTA_SENDRT581_FlashCommand_Retry_EndTime)
				countdown = (100 + OTA_SENDRT581_FlashCommand_Retry_EndTime - OTA_SENDRT581_FlashCommand_Retry_StartTime);
			else
				countdown = (OTA_SENDRT581_FlashCommand_Retry_EndTime - OTA_SENDRT581_FlashCommand_Retry_StartTime);
			countdown = countdown < 0 ? 0 : countdown;
			if(OTA_SENDRT581_FlashCommand_Retry_StartTime > OTA_SENDRT581_FlashCommand_Retry_EndTime)
				log_info("OTASTART                      :OTA_INSTALL           Timeout                = %-10d OTA_INSTALL_RETRY         = %d", 110, (int)countdown);
			else
				log_info("OTASTART                      :OTA_INSTALL           Timeout                = %-10d OTA_INSTALL_RETRY         = %d", 10, (int)countdown);

		}
		
		if(OTAFAIL > 1)
		{
			log_info("OTAFAIL                       :%-21d Frequency limit        = %-10d ",OTAFAIL ,3);
		}
		if(Flag_CSQ)
		{
			CSQ_Endtime = (uint64_t)now_time + RTC_CNT;
			countdown = (CSQ_Endtime - CSQ_Starttime);
			countdown = countdown < 0 ? 0 : countdown;
			log_info("Flag_CSQ                      :%-21d Timeout                = %-10d Registercount             = %d", Flag_CSQ, 30,(int)countdown);
		}
		if (EVK_READ_FLAG)
		{
				EVKREADEND= (uint64_t)now_time + RTC_CNT;
				countdown = (EVKREADEND - EVKREADSTART);
				countdown = countdown < 0 ? 0 : countdown;
		  	
				log_info("EVK_READ_FLAG                 :%-21d Timeout                = %-10d evkreadcount              = %d", EVK_READ_FLAG, 200, (int)countdown);
		}
		if (EVK_BOARDCAST_READ_FLAG)
		{
				EVK_Broadcast_delaysend_end = (uint64_t)now_time + RTC_CNT;
				countdown = (EVK_Broadcast_delaysend_end - EVK_Broadcast_delaysend_start);
				countdown = countdown < 0 ? 0 : countdown;
				log_info("EVK_BOARDCAST_READ_FLAG       :%-21d Timeout                = %-10d evkboardcastcount         = %d", EVK_BOARDCAST_READ_FLAG, (denominator%Broadcastmeterdelay), (int)countdown);
		}
	//	log_info("flag_Power_Off                :%-3d LastpSend              = %-10d LastpSendCount         = %d", flag_Power_Off, (denominator % 11), (int)countdown);
	//	log_info("NOT_COMPLETELY_POWER_OFF      :%-3d GetPoweronevent        = %-10d PowerOnCount           = %d", NOT_COMPLETELY_POWER_OFF, 10, (int)countdown);
		log_info("====================================================================================================================================\r\n");
	}

}

void udf_RF_atcmd(char *cmd)
{
	int len, i;
	char cmd_c;
	
	len = strlen(cmd);
	
	for (i=0; i<len; i++)
	{
		cmd_c=cmd[i];
		USART_SendData(UART7, cmd_c);
		while(!(UART7->STS & USART_FLAG_TXE));
	}
	
}
void sendAscii(char *str, u8 type) 
{
    int len = strlen(str);
    char *asciiStr = (char*)malloc(len+1); // dynamically allocate memory for asciiStr
    int i = 0;
    if(asciiStr == NULL) 
		{
        printf("Memory allocation failed\n");
        return;
    }

    for (i=0; i<len; i++) {
        asciiStr[i] = (unsigned char)str[i];  // convert char to ASCII
    }
    asciiStr[i] = '\0';  // null-terminate the asciiStr


    send_Rafael_command(asciiStr, type, len);

    free(asciiStr); // free the allocated memory
}
#if NETWORKKEY_USE == 1
void basic_settings(void)
{
	char strbuf[128];
	switch(SETTING_FLAG)
	{
		case 1:
			if(step_count == 0)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf("=============== 1. thread stop ===============\n\n");				
				sendAscii("thread stop",0xF1);
				step_count = 1;
			}
			break;
		case 2:
			if(step_count == 1)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf("=============== 2. leaderweight 128 ================\n\n");				
				sprintf(strbuf,"leaderweight %d",Leaderweight_num);
				sendAscii(strbuf,0xF1);
				step_count = 2;
				
				
				
			}
			break;
		case 3:
			if(step_count == 2)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf("=============== 3. dataset activetimestamp 1 ================\n\n");
				sendAscii("dataset activetimestamp 1",0xF1);
				step_count = 3;			
			}
			break;
		case 4:
			if(step_count == 3)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				sprintf(strbuf,"=============== 4. dataset panid 0x%02X ================\n\n",PANID_num);
				udf_printf(strbuf);
				sprintf(strbuf,"dataset panid 0x%02X",PANID_num);
				sendAscii(strbuf,0xF1);
				step_count = 4;			
			}
			break;
		case 5:
			if(step_count == 4)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				sprintf(strbuf,"=============== 5. dataset channel %d ================\n\n",Channel_num);
				udf_printf(strbuf);				
				sprintf(strbuf,"dataset channel %d",Channel_num);
				sendAscii(strbuf,0xF1);
				step_count = 5;	
			}
			break;
		case 6:
		if(step_count == 5)
		{
			Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
			udf_printf(" =============== 6. networkkey ================\n\n");
#if NETWORKKEY_GROUP == 0
			sendAscii("dataset networkkey 16112233445566778899aabbccddee66",0xF1);
#elif NETWORKKEY_GROUP == 1
			sendAscii("dataset networkkey 69112233445566778899aabbccddee69",0xF1);
#elif NETWORKKEY_GROUP == 2
			sendAscii("dataset networkkey 69112233445566778899aabbccddee70",0xF1);
#elif NETWORKKEY_GROUP == 3
			sendAscii("dataset networkkey 69112233445566778899aabbccddee71",0xF1);
#elif NETWORKKEY_GROUP == 4
			sendAscii("dataset networkkey 69112233445566778899aabbccddee72",0xF1);
#endif
			step_count = 6;
		}
		break;
		case 7:
			if(step_count == 6)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf(" =============== 7. dataset commit active ================\n\n");
				sendAscii("dataset commit active",0xF1);
				step_count = 7;
				
			
				
			}
			break;
		case 8:
			if(step_count == 7)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf(" =============== 8.  partitionid preferred 0x01 ================\n\n");
				sendAscii("partitionid preferred 0x01",0xF1);
				step_count = 8;
				
			
				
			}
			break;
			case 9:
			if(step_count == 8)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf(" =============== 9.  preferrouterid 1 ================\n\n");
				sendAscii("preferrouterid 1",0xF1);
				step_count = 9;
				
			
				
			}
			break;
		case 10:
			if(step_count == 9)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf("=============== 10. ifconfig up ================\n\n");
				sendAscii("ifconfig up",0xF1);
				step_count = 10;
			
			}
			break;
		case 11:
			if(step_count == 10)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf("=============== 11. thread start ================\n\n");
				sendAscii("thread start",0xF1);
				step_count = 11;							
			}
			break;
		case 12:
			if(step_count == 11)
			{	
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				udf_printf("=============== 12. state leader ================\n\n");
				sendAscii("state leader",0xF1);
				step_count = 12;
			}
			break;
		case 13:
			if(step_count == 12)
			{
				udf_printf("=============== 13. version ================\n\n");
				send_Rafael_command(0, 0xA0, 0);
				step_count = 13;
			}
			break;
		default:
			break;
	}



}
#elif NETWORKKEY_USE == 0
void basic_settings(void)
{
	char strbuf[128];
	switch(SETTING_FLAG)
	{
		case 1:
			if(step_count == 0)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 1. thread stop ===============\n\n");				
				sendAscii("thread stop",0xF1);
				step_count = 1;
			}
			break;
		case 2:
			if(step_count == 1)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 2. leaderweight 128 ================\n\n");				
				sprintf(strbuf,"leaderweight %d",Leaderweight_num);
				sendAscii(strbuf,0xF1);
				step_count = 2;
				
				
				
			}
			break;
		case 3:
			if(step_count == 2)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 3. dataset activetimestamp 1 ================\n\n");
				sendAscii("dataset activetimestamp 1",0xF1);
				step_count = 3;			
			}
			break;
		case 4:
			if(step_count == 3)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 4. dataset panid 0x%02x ================\n\n",PANID_num);

				sprintf(strbuf,"dataset panid 0x%02x",PANID_num);
				sendAscii(strbuf,0xF1);
				step_count = 4;			
			}
			break;
		case 5:
			if(step_count == 4)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 5. dataset channel %d ================\n\n",Channel_num);
			
				sprintf(strbuf,"dataset channel %d",Channel_num);
				sendAscii(strbuf,0xF1);
				step_count = 5;	
			}
			break;
		case 6:
			if(step_count == 5)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf(" =============== 6. dataset commit active ================\n\n");
				sendAscii("dataset commit active",0xF1);
				step_count = 6;			
			}
			break;
		case 7:
			if(step_count == 6)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf(" =============== 7.  partitionid preferred 0x01 ================\n\n");
				sendAscii("partitionid preferred 0x01",0xF1);
				step_count = 7;

			}
			break;
		case 8:
			if(step_count == 7)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf(" =============== 8.  preferrouterid 1 ================\n\n");
				sendAscii("preferrouterid 1",0xF1);
				step_count = 8;
				
			
				
			}
			break;
		case 9:
			if(step_count == 8)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 9. ifconfig up ================\n\n");
				sendAscii("ifconfig up",0xF1);
				step_count = 9;
			
			}
			break;
		case 10:
			if(step_count == 9)
			{
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 10. thread start ================\n\n");
				sendAscii("thread start",0xF1);
				step_count = 10;							
			}
			break;
		case 11:
			if(step_count == 10)
			{	
				Configuration_processtimestart = (uint64_t)now_time + RTC_CNT;
				printf("=============== 11. state leader ================\n\n");
				sendAscii("state leader",0xF1);
				step_count = 11;
			}
			break;
		case 12:
			if(step_count == 11)
			{
				udf_printf("=============== 12. version ================\n\n");
				send_Rafael_command(0, 0xA0, 0);
				step_count = 12;
			}
			break;
		case 13:
			if(step_count == 12)
			{
				
				step_count = 13;
			}
			break;
		default:
			break;
	}



}
#endif
void change_state(unsigned char *state_change)
{
	switch(state_change[0])
	{
		case 0://Disabled
			RT581_state_check = (uint64_t)now_time + RTC_CNT;
			target_pos = state_change[0];
			IPv6Flag = 0;
			ObtainIPv6StartTime = 0;
			break;
		case 1://Detached
			RT581_state_check = (uint64_t)now_time + RTC_CNT;
			target_pos = state_change[0];
			read_targetpos = 0;
			IPv6Flag = 0;
			ObtainIPv6StartTime = 0;
			//GPIO_ResetBits(GPIOB, GPIO_Pins_6);
			break;
		case 2://Child
			target_pos = state_change[0];
			Last_target_pos = target_pos;
			read_targetpos = 1;
			GPIO_SetBits(GPIOB, GPIO_Pins_6);
			IPv6Flag = 1;
			ChangeLeaderFlag = 0;
			ChangeLeaderstart = 0;
			ObtainIPv6StartTime = (uint64_t)now_time + RTC_CNT;
			send_Rafael_command(0, 0x70, 0);
			break;
		case 3://Router
			target_pos = state_change[0];
			Last_target_pos = target_pos;
			read_targetpos = 1;
			GPIO_SetBits(GPIOB, GPIO_Pins_6);
			IPv6Flag = 1;
			ChangeLeaderFlag = 0;
			ChangeLeaderstart = 0;
			ObtainIPv6StartTime = (uint64_t)now_time + RTC_CNT;
			send_Rafael_command(0, 0x70, 0);
			break;
		case 4://Leader
			target_pos = state_change[0];
			read_targetpos = 1;
			GPIO_SetBits(GPIOB, GPIO_Pins_6);
			IPv6Flag = 1;	
			if(target_pos == 4 && (Last_target_pos == 2 || Last_target_pos == 3))
			{
				Last_target_pos = target_pos;
				printf("change Leader\n");
				ChangeLeaderstart = (uint64_t)now_time + RTC_CNT;
				ChangeLeaderFlag = 1;
				ACK_function(3);
				
			}
			ObtainIPv6StartTime = (uint64_t)now_time + RTC_CNT;
			send_Rafael_command(0, 0x70, 0);
			break;
		default:
			printf("error \n");
			break;
	}
}
void Light_control(void)
{
		if(target_pos == 0 || target_pos == 1)
		{
			greenlight = 0;
			if (greenlight == 0)
			{
					GPIO_SetBits(GPIOA, GPIO_Pins_7);
					greenlight = 1;
					Delay2(50);
					GPIO_ResetBits(GPIOA, GPIO_Pins_7);
					greenlight = 0;
					Delay2(50);
					GPIO_SetBits(GPIOA, GPIO_Pins_7);
					greenlight = 1;
					Delay2(50);
					GPIO_ResetBits(GPIOA, GPIO_Pins_7);
					greenlight = 0;
			}
			
		}
		else if(target_pos == 4 || target_pos == 2 || target_pos == 3)
		{
			if (led_maa == 1 || led_sst == 1)
			{
					if (led_maa == 1 && led_sst == 1)
					{
							GPIO_SetBits(GPIOA, GPIO_Pins_7);
					}
					else
					{
							if (greenlight == 0)
							{
									GPIO_SetBits(GPIOA, GPIO_Pins_7);
									greenlight = 1;
							}
							else
							{
									GPIO_ResetBits(GPIOA, GPIO_Pins_7);
									greenlight = 0;
							}
					}
			}
		}
		
//    if (MAA_flag = STATUS_REGISTRATION_COMPLETE && GPIO_ReadInputDataBit(GPIOA, GPIO_Pins_8) == 1)
//    {
//	
//			GPIO_SetBits(GPIOB, GPIO_Pins_6);
//			if (target_pos == 2 || target_pos == 3 || target_pos == 4)
//			{
//				 GPIO_SetBits(GPIOA, GPIO_Pins_7);
//			}
//			else
//			{
//					if (greenlight == 0)
//					{
////                GPIO_SetBits(GPIOB, GPIO_Pins_6);
////                redlight = 1;
//							GPIO_SetBits(GPIOA, GPIO_Pins_7);
//							greenlight = 1;
//					}
//					else
//					{
//							GPIO_ResetBits(GPIOA, GPIO_Pins_7);
//							greenlight = 0;
//					}
//			}
//		}
//			

}
void flashsetfuntion(unsigned char *flashdata)
{
	int i=0, j=0;
	char flashbuffer[151]={0};
	ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 142);//0615
	printf("\nConfiguration_Page[12] =");
	for(i = 12, j = 0; i <= 26; i++,j++)
	{
		Configuration_Page[i] = flashdata[j];
		printf(" %02X ", flashdata[j]);
		
	}
	printf("\n");
	printf("Configuration_Page[96] =");
	for(i = 96,j = 15; i <= 97; i++,j++)
	{
		Configuration_Page[i] = flashdata[j];
		printf(" %02X ", flashdata[j]);
		
	}
	printf("\n");
	printf("Configuration_Page[138] =");
	for(i = 138,j = 17; i <= 141; i++,j++)
	{
		Configuration_Page[i] = flashdata[j];
		printf(" %02X ", flashdata[j]);
		
	}
	printf("\n");
	
	WriteFlashData(ConfigurationPage, Configuration_Page ,143);
	
	Leaderweight_num = Configuration_Page[12];

	//networkid
	Networkidtime_num = Configuration_Page[13]*256 +  Configuration_Page[14];
	
	//panid
	PANID_num = Configuration_Page[15]*256 +  Configuration_Page[16];
	
	//channel
	Channel_num = Configuration_Page[17];
	
	//send els61 timeout
	sendbusytime = Configuration_Page[18]*256 +  Configuration_Page[19];
		
	//send rf timeout
	RFretrytime =  Configuration_Page[20]*256 +  Configuration_Page[21];	
	
	//receive timeout
	receivebusytime = Configuration_Page[22]*256 +  Configuration_Page[23];	
	
	//continue busy timeout
	continuebusytime =	Configuration_Page[24]*256 +  Configuration_Page[25];	
	
	LoadprofileAB = Configuration_Page[26];//0616
	
	ondemandreadingtime = Configuration_Page[96]*256 + Configuration_Page[97];
	
	keyObtainedStatusIncorrecttimeout = Configuration_Page[138];
	
	registerRetrytime = Configuration_Page[139];
	
	Rafael_reset = Configuration_Page[140];
	
	Broadcastmeterdelay = Configuration_Page[141];
	
	
	ReadFlashData_Normal(ConfigurationPage, Configuration_Page, 142);//0615
	
	flashbuffer[0]=0x01;
	for(i=0;i<150;i++)
		flashbuffer[i+1] = Configuration_Page[i];
	udf_Rafael_data(TASK_ID,0xDD,&flashbuffer[0],3,143);

}
void reset_buffer(void)
{
    memset(uart_read_data3, 0, sizeof(uart_read_data3)); 
    uart_len3 = 0; 
    uart_done_flag3 = 0; 
}
void Auto_Read_AMobile2(void)
{
    CustomTm p = {0};
    
    int i = 0;
    char csq_command[1] = {0};    
    char Loadprofile_obis_data[20] = { 0x07, 0x01, 0x00, 0x63, 0x01, 0x00, 0xFF, 0x02,
                                        0x02, 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x04 };
    char Midnight_obis_data[20] = { 0x07, 0x00, 0x00, 0x15, 0x00, 0x05, 0xFF, 0x02,
                                    0x02, 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x01 };
    char Alt_obis_data[20] = { 0x07, 0x00, 0x00, 0x15, 0x00, 0x08, 0xFF, 0x02,
                               0x02, 0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x01 };
    char type_buff[1] ={0x03};
    if (MAA_flag == STATUS_REGISTRATION_COMPLETE && sst_flag == 0 && On_Demand_Reading_Type == 0)
    {
        if (AUTO_AA == 1 && AUTO_AA_FLAG == 1)
        {
            AUTO_AA_FLAG = 0;
            udf_Send_DISC(2);
        }
        
        if (flag_loadprofile_it == 1)
        {
            custom_localtime(now_timer, &p);
            Auto_Reading = 1;
            log_info("\n=== Automated Scheduling Broadcast to Read LoadProfile ===");
            printf("%d : %d : %d\n", p.tm_hour, p.tm_min, p.tm_sec);
					
            udf_Get_Loadprofile();
            auto_read_loadprofile = 1;
            flag_loadprofile_it = 0;
            On_Demand_Type = 3;
            Set_IP(&Broadcast_ip[0], 7);
						log_info("|---------------------------------------------------------|");
						CommandCheck((unsigned char *)type_buff ,Source_HES);
						log_info("|---------------------------------------------------------|");
            udf_Broadcast_Rafael_data(TASK_ID, 0x03, &Loadprofile_obis_data[0], 3, 19);
        }
        
        if (flag_midnight_it == 1)
        {
            Auto_Reading = 1;
            log_info("\n=== Automated Scheduling Broadcast to Read Midnight ===");
            udf_Get_Midnight();
            auto_read_Midnight = 1;
            flag_midnight_it = 0;
            On_Demand_Type = 4;
            for (i = 0; i <= 5; i++)
                NOTIFICATION_CODE[i] = 0;
            Set_IP(&Broadcast_ip[0], 7);
            
						log_info("|---------------------------------------------------------|");
						CommandCheck((unsigned char *)type_buff ,Source_HES);
						log_info("|---------------------------------------------------------|");
            udf_Broadcast_Rafael_data(TASK_ID, 0x03, &Midnight_obis_data[0], 3, 19);
        }
        
        if (flag_Alt_it == 1)
        {
            custom_localtime(now_timer, &p);
            Auto_Reading = 1;
            log_info("\n=== Automated Scheduling Broadcast to Read Alt ===");
            printf("%d : %d : %d\n", p.tm_hour, p.tm_min, p.tm_sec);
            
            udf_Get_ALT();
            auto_read_ALT = 1;
            flag_Alt_it = 0;
            On_Demand_Type = 5;
            Set_IP(&Broadcast_ip[0], 7);
						log_info("|---------------------------------------------------------|");
						CommandCheck((unsigned char *)type_buff ,Source_HES);
						log_info("|---------------------------------------------------------|");
						udf_Broadcast_Rafael_data(TASK_ID, 0x03, &Alt_obis_data[0], 3, 19);
        }
        
//        if (flag_Network_CSQ == 1)
//        {
////            udf_NBIOT_atcmd("\r\nAT+CSQ\r\n");
//            Set_IP(&Broadcast_ip[0], 7);
//            printf("broadcast\n");
//            udf_Broadcast_Rafael_data(TASK_ID, 0x17, &csq_command[0], 3, 0);
//        }
    }
}

int fputc(int ch, FILE *f) 
{
		if (printf_off == OPEN)
		{
			USART_SendData(USART2,(uint8_t)ch);
			while(!(USART2 -> STS & USART_FLAG_TXE));
			return ch;
		}
		 return EOF; 
}
void process_uart_data(void) 
{
     uint8_t incomingData;
    static uint16_t dataLength = 0;
    static uint16_t receivedDataCount = 0;
		int j = 3;
    while (buffer_read(&uartBuffer, &incomingData)) 
		{
        switch (state) 
				{
            case IDLE:
                if (incomingData == 0x93) 
								{
                    state = START;
                    receivedDataCount = 0;
                    UART7Handler_Queue[queueIndex][receivedDataCount++] = incomingData;
										if(UART7Errordebug == OPEN)
										{
											log_info("===== During uart7 reception =====");
											printf("%02X ",UART7Handler_Queue[queueIndex][0]);
										}
                }
                break;

            case START:
                dataLength = incomingData << 8;
                state = LEN1;
                UART7Handler_Queue[queueIndex][receivedDataCount++] = incomingData;
								if(UART7Errordebug == OPEN)
									printf("%02X ",UART7Handler_Queue[queueIndex][1]);
                break;

            case LEN1:
                dataLength |= incomingData;
                dataLength += 3;  // +3 to account for the first three bytes
                state = LEN2;
                UART7Handler_Queue[queueIndex][receivedDataCount++] = incomingData;
								if(UART7Errordebug == OPEN)
									printf("%02X ",UART7Handler_Queue[queueIndex][2]);
                break;

            case LEN2:
                UART7Handler_Queue[queueIndex][receivedDataCount++] = incomingData;
								if(UART7Errordebug == OPEN)
									printf("%02X ",UART7Handler_Queue[queueIndex][j++]);
                if (receivedDataCount >= dataLength) 
								{
                    if (receivedDataCount > dataLength && incomingData == 0x93 && uart_done_flag7_pending == 0 && receivedDataCount > 0) 
										{
                        uart_done_flag7_pending = 1;
                        state = START;
												
                    } 
										else 
										{
                        uart_done_flag7 = 1;
                        uart_done_flag7_pending = 0;
                        state = IDLE;

                        queueIndex++;
                        if (queueIndex >= UART7QUEUE_SIZE) 
												{
                            queueIndex = 0;
                        }
												
                    }
                }
                break;
								default:
									break;
        }
    }
}
int is_leap_year(int year) {
    return ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0));
}

int days_in_month(int month, int year) {
    switch (month) {
        case 0: case 2: case 4: case 6: case 7: case 9: case 11:
            return 31;
        case 3: case 5: case 8: case 10:
            return 30;
        case 1:
            return is_leap_year(year + 1900) ? 29 : 28;
        default:
            return 0;
    }
}

uint64_t mktime64(CustomTm *timeptr)
{
    uint64_t seconds = 0;
    int year, month;
		IWDG_ReloadCounter();
//    printf("Calculating mktime64 for: year=%d, month=%d, day=%d, hour=%d, min=%d, sec=%d\n",
//           timeptr->tm_year, timeptr->tm_mon, timeptr->tm_mday,
//           timeptr->tm_hour, timeptr->tm_min, timeptr->tm_sec);

    for (year = 1970; year < (timeptr->tm_year + 1900); year++) {
//        printf("Year: %d, adding seconds for year: %llu\n", year, is_leap_year(year) ? 366 * 24 * 3600 : 365 * 24 * 3600);
        seconds += is_leap_year(year) ? 366 * 24 * 3600 : 365 * 24 * 3600;
    }
		IWDG_ReloadCounter();
    for (month = 0; month < timeptr->tm_mon; month++) {
//        printf("Month: %d, adding seconds for month: %d\n", month, days_in_month(month, year) * 24 * 3600);
        seconds += days_in_month(month, year) * 24 * 3600;
    }
		IWDG_ReloadCounter();
    seconds += (timeptr->tm_mday - 1) * 24 * 3600;
    seconds += timeptr->tm_hour * 3600;
    seconds += timeptr->tm_min * 60;
    seconds += timeptr->tm_sec;
//    printf("Resulting seconds: %llu\n", seconds);
    return seconds;
}

void custom_localtime(uint64_t seconds, CustomTm *time) 
{
    int days, year;
    int month_days[] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

    time->tm_sec = seconds % 60;
    seconds /= 60;
    time->tm_min = seconds % 60;
    seconds /= 60;
    time->tm_hour = seconds % 24;
    days = seconds / 24;

    time->tm_wday = (days + 4) % 7; // 1970-01-01 ????

    year = 1970;
    while (1) {
        int days_in_year = is_leap_year(year) ? 366 : 365;
        if (days < days_in_year) break;
        days -= days_in_year;
        year++;
    }
    time->tm_year = year - 1900;

    if (is_leap_year(year)) month_days[1] = 29;
    else month_days[1] = 28;

    for (time->tm_mon = 0; time->tm_mon < 12; time->tm_mon++) {
        if (days < month_days[time->tm_mon]) break;
        days -= month_days[time->tm_mon];
    }
    time->tm_mday = days + 1;
}
void custom_asctime(const CustomTm *timeptr, char *buffer) {
    static const char *wday_name[] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };
    static const char *mon_name[] = { "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec" };

    sprintf(buffer, "%.3s %.3s %02d %02d:%02d:%02d %d\n",
            wday_name[timeptr->tm_wday],
            mon_name[timeptr->tm_mon],
            timeptr->tm_mday,
            timeptr->tm_hour,
            timeptr->tm_min,
            timeptr->tm_sec,
            timeptr->tm_year + 1900);
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
