
#ifndef APP_NBIOT_H
#define APP_NBIOT_H


#include <stdint.h>
#include "time.h"
#include "main.h"
#define STATUS_4G_Ready		  3	
#define STATUS_4G_Pending   2
#define STATUS_4G_Boot      1
#define STATUS_4G_Inactive  0
#define CHECKNBIOTTIME      20 //Min
#define EVK_READ_BOARDCAST_START 1
#define EVK_READ_START      1
#define EVK_NOT_READ        0

#define NBIOT_COMMAND_RESET_IDLE  0
#define NBIOT_COMMAND_RESET_START 1
#define NBIOT_COMMAND_RESET_END   2

#define START_QUERY_POLLING 1
#define STOP_QUERY_POLLING 0
extern uint8_t NBIOTReady;
void NBIOT_SET_FUNCTION(void);
extern char APN[80];
extern uint8_t NBIOT_SET_FLAG;
void NBIOT_Process_Command(uint8_t* data, uint16_t length);
void process_uart3_data(void);
#define UART3QUEUE_SIZE 2
extern uint8_t NBINDEX;
extern uint8_t uart_done_flag3_pending;
extern unsigned char NBIOT_Queue[UART3QUEUE_SIZE][1500];
void NBQUEUE_function(void);
void NBIOT_SendFunction(char *data,uint8_t packet_type,uint8_t nb_command,uint16_t payload_length);
void NBIOTPeriodicDetection(void);
typedef enum {
    NB_START_HEADER,
		NB_PACKETTPYE,
		NB_COMMAND,
    NB_LEN1,
    NB_LEN2,
		NB_DATA,
		NB_END,
    NB_NEXTCOMMAND
}_NBIOT_State;
extern _NBIOT_State NBIOT_State;
typedef enum
{
	_IDLE,
	_BUSY,
}_NBIOTSendStatus;
extern _NBIOTSendStatus NBIOTSendStatus;
typedef enum
{
	INITSTATUS,
	NBIOT_Preliminary_Work_Completed
} _NBIOTBootSteps;
extern _NBIOTBootSteps NBIOTBootSteps;
void udf_NBIOT_Bootup(void);
void udf_NBIOTBootSteps_Actions(void);
extern uint8_t nbiot_wait;
extern uint8_t NBIOTReady;
extern uint8_t AM2_IP[4];	
extern uint16_t SOCKET_PORT;
extern char DNS_address[8];
// Command handler function type
typedef void (*CommandHandler)(uint8_t* payload_data, uint16_t payload_length,uint8_t command);
typedef struct {
    uint8_t command;
    char description[64];  // Expand length to accommodate detailed descriptions
    uint8_t available;
    char note[128];        // Expand length to accommodate detailed notes
		CommandHandler handler;
} CommandDefinition;
typedef struct {
    uint8_t packet_type;
    const CommandDefinition* commands;
    uint8_t command_count;
} PacketTypeDefinition;
CommandDefinition* find_command(const CommandDefinition* commands, uint8_t command_count, uint8_t command);
void NBIOT_Manual_Command(char *data);
extern const char *ip_domain;
extern uint16_t NB_SendTimeout;
void printAllCommands(void);
typedef struct{
	char Commandbuffer[COMMAND_LENGTH];
	uint16_t Command_length;
	uint8_t Retry_count;
}LAST_SEND_Command;
extern LAST_SEND_Command lastCommand;
extern uint16_t NBIOT_SEND_WAIT_RESPONSE_TIMEOUT,NBIOTReady_Timeout;
extern uint8_t NBIOT_SEND_WAIT_RESPONSE_FLAG,NBIOT_COMMAND_RESET_FLAG,NBIOT_INIT_START_TIMEOUT,Hardware4GResetCount;
void NBIOT_flag_based_time_counting_funtion(void);
unsigned char calculate_crc(unsigned char *data, int len);
void reverseArray(char* src, char* dest, int length) ;
void SourceDestinationCheck(unsigned char *data,uint8_t Source_TYPE);
void CommandCheck(unsigned char *data, uint8_t Source_TYPE);
extern uint8_t NB_Transmit_Fail_Flag,NB_Transmit_Fail_RetryCount;
extern uint8_t NBTESET,TIMEOUTTEST,NBtest;
extern uint16_t QUERY_COMMAND_COUNT,QUERY_COMMAND_TIMEOUT;
extern uint8_t QUERY_COMMAND_POLLING;
#endif

