#ifndef MAIN_H
#define MAIN_H
#include "at32f4xx.h"
#include "time.h"
#include <stdio.h>
#include <stdbool.h>

#define SF2000	946684800
#define USART_FLAG_TXE 0x40
#define BUFFER_SIZE 2048
#define CLOSEWAIT 1

#define STATUS_NOT_OBTAINED_KEY 0 // Status indicating the key has not been obtained
#define STATUS_OBTAINED_KEY     1 // Status indicating the key has been obtained
#define STATUS_SENT_ACK         2 // Status indicating the ACK has been sent after obtaining the key
#define STATUS_REGISTRATION_COMPLETE 3 // Status indicating the registration process is complete
#define  OPEN  1
#define  CLOSE 0


void udf_Check_USART1_IT(void);
void udf_Check_USART2_IT(void);
void udf_Check_USART3_IT(void);
void udf_Check_UART7_IT(void);
void udf_Check_USART1_MAIN(void); // frank,systick
void udf_Check_USART2_MAIN(void);
void udf_Check_USART3_MAIN(void);
void udf_Check_UART7_MAIN(void);
#define NETWORKKEY_USE 0//0: NO networkkey 1:use networkkey
#define NETWORKKEY_GROUD 4//0~4
#define LineDas 1// 0:基地台:台電 1:基地台:6-5

#define log_info_hexdump(name, buf, size)do {\
                printf("%s:\r\n",\
                name);\
                for(int i =0; i < size; i++) \
                    printf("%02x ", buf[i]);\
                printf("\r\n"); \
}while(0)
#define log_info(M, ...) printf(M"\r\n", ##__VA_ARGS__)
#define EVK_READ_BOARDCAST_START 1
#define EVK_READ_START      1
#define EVK_NOT_READ        0
typedef struct {
    int tm_sec;
    int tm_min;
    int tm_hour;
    int tm_mday;
    int tm_mon;
    int tm_year;
    int tm_wday;
} CustomTm;
void custom_asctime(const CustomTm *timeptr, char *buffer);
int is_leap_year(int year);
int days_in_month(int month, int year);
uint64_t mktime64(CustomTm  *timeptr);
void custom_localtime(uint64_t seconds, CustomTm  *time);
void custom_asctime(const CustomTm *timeptr, char *buffer);
void Delay2(uint32_t nTime);
void udf_printf(char *msg);
void udf_GetData_Request(uint8_t * obis_data, uint16_t ic_index, uint8_t source);
int32_t udf_AES_GCM_Decrypt(uint8_t * gcm_ek, uint8_t * gcm_aad, uint8_t * gcm_iv, 
	uint8_t * gcm_ct, uint8_t * gcm_tag, uint8_t * gcm_pt, uint16_t gcm_ctlen, uint16_t gcm_aadlen);
void udf_Systick_AMobile2(void);
void RFSTART(void);
extern uint8_t read_targetpos,target_pos,Leadergetip_Reply,uart_done_flag7;
extern char Virtual_leader_ipv6[40];
extern uint64_t RTC_CNT,now_timer,MAAFlagNot3,Rafael_time,registartimestart;
extern uint32_t uart_wait_cnt3;
extern uint64_t now_time,sendels61busyflagstart;
extern uint32_t irq_count;
extern uint8_t func1, func2,MAA_flag,RFSendFlag,rememberAddressFlag,waitNextBlockFlag, RESTART_FLAG,sendels61busyflag,flag_Power_Off,led_sst;
extern unsigned char uart_read_data2[1500],uart_read_data7[1500];
extern uint16_t uart_len1, uart_len2, ic_count,RFCOUNT,WaitBlockCount, RESTART_COUNT,uart_len7,uart_len3;
extern uint8_t tpc_guk[16], tpc_dk[16], tpc_s_iv[12], tpc_gcm_ak[17], ucMeterPacket[350], riva_mark,Rafael_flag;
extern uint8_t Key_Restart;
extern uint8_t read_targetpos,target_pos,Leadergetip_Reply,uart_wait_doneflag3,uart_done_flag3;
extern uint16_t KeyResCount,MAAFLAGN3,NBIOT_Data_Len;
extern int printf_off,childdata_len;
void Set_IP(char *data,u8 len);
extern int ping_wait;
extern uint8_t Socket_CONNECT;
extern uint64_t Socket_CONNECT_StartTime;
unsigned short calculate_checksum(char *data, int len);
#define UART7QUEUE_SIZE 10
#define COMMAND_LENGTH 1500
#define WAIT_MAX7 10
#define Source_HES 1
#define Source_RT581 2
extern unsigned char Configuration_Page[200];
extern unsigned char UART7Handler_Queue[UART7QUEUE_SIZE][COMMAND_LENGTH];
extern uint16_t queueIndex;
void udf_printf(char *msg);
typedef enum {
    IDLE,
    START,
    LEN1,
    LEN2,
    DATA
} UART7_State;
extern UART7_State state;

extern uint64_t NBIOT_Abnormal_State_Starttime,CFUN_flag_StartTime;
extern int sendIndex;
extern uint32_t uart_wait_cnt7;
extern uint8_t uart_done_flag7_pending;
int fputc(int ch, FILE *f);
extern uint8_t Flag_CSQ;
extern uint8_t flag_Network_CSQ;
extern int TASK_ID;
extern int8_t NBIOT_CSQ;
void udf_Rafael_data(u16 task_id,u8 type,char *meter_data,u8 Rafael_command,u16 meter_len);
typedef struct {
    uint8_t buffer[BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} CircularBuffer;
extern CircularBuffer uartBuffer;
extern CircularBuffer uart3_buffer;
void buffer_init(CircularBuffer *cb);
void buffer_write(CircularBuffer *cb, uint8_t data);
bool buffer_read(CircularBuffer *cb, uint8_t *data);
void WriteFlashData(uint32_t WriteAddress, unsigned char data[], uint32_t num);
extern char ipv6_output[40];
void send_Rafael_command(char *command_data,u8 Rafael_command,u16 command_len);
void ReadFlashData_Normal(uint32_t ReadAddress, uint8_t *dest_Data, uint32_t num);
extern uint8_t UART7Errordebug;
extern uint8_t NBdebug;
void WriteFlashData_Word(uint32_t flashAddress, unsigned char *data, uint16_t dataLength);
void ReadFlashData_Word(uint32_t ReadAddress, uint8_t *dest_Data, uint32_t num);
extern uint8_t ReadFlash_DEBUG ;
extern unsigned char uart_read_data3[1500];
extern uint8_t SrtDst_flag;
extern size_t ipv6_length;
extern CustomTm begin;
extern char Broadcast_ip[7];
extern uint8_t OTA_IPv6_len;
extern uint8_t SET_TOU_C2_Start ,SET_TOU_C1_INDEX ,SET_TIME_C0_INDEX ;
extern char OTA_IPv6[40];
extern uint8_t EVK_READ_FLAG;
extern uint8_t EVK_BOARDCAST_READ_FLAG;
void CommandCheck(unsigned char *data, uint8_t Source_TYPE);
void SourceDestinationCheck(unsigned char *data,uint8_t Source_TYPE);
void convertToHex(const char* asciiStr, unsigned char* hexArray, int* hexLen);
unsigned long long combineHexValues(unsigned char* hexArray, int hexLen);
void processHexData(const unsigned char* data, int len, unsigned char* hexArray, int* hexLen);
void process_uart_data(void);
void udf_Broadcast_Rafael_data(u16 task_id,u8 type,char *meter_data,u8 Rafael_command,u16 meter_len);
void udf_Set_Transmit(unsigned char obisTXT[],unsigned char plainTXT[], uint16_t plainTXT_Len, uint32_t frameNum, uint8_t lastNum);
void evaluate_commandAM2(unsigned char  *recvbuf);
extern uint8_t UART3Initializationflag;
extern int sendbusytime;
extern uint64_t UART3InitializationSTART;
uint16_t buffer_data_available(CircularBuffer *cb);
void debug_uart_buffer(CircularBuffer *Buffer);
void buffer_write_with_wait(CircularBuffer *cb, uint8_t incomingData) ;
void udf_Rafael_data(u16 task_id,u8 type,char *meter_data,u8 Rafael_command,u16 meter_len);
extern uint8_t POLLING_FLAG;
#endif
