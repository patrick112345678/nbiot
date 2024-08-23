#include <stdio.h>
#include "crypto.h"

#include "eeprom.h"
#include "uart.h"
#include <string.h>
#include "time.h"
#include "loadprofile.h"
#include "event.h"
#include "rtc.h"
#include "APP_NBIOT.h"
#include <ctype.h>
#include "time.h"
#include "main.h"
#include "OTA.h"
char APN[80];
uint8_t NBIOT_wait = 0;
uint16_t SOCKET_PORT = 0;
uint8_t NBIOTCommandRetryCount = 0;
uint8_t NBIOTCFUNCount = 0;
uint32_t _NBIOTBootStepsTimeout = 0;
uint8_t NBIOT_ResetCount = 0;
uint8_t AM2_IP[4];		
int ce;
int busy_idle = 0;
int NBIOT_idle = 0;
char NBIOT_databuff[1500];
uint8_t Client_channel = 0;
uint8_t NBIOTReady = 0;
uint8_t Hardware4GResetCount = 0;
time_t NBIOTSTATUSCHECKSTARTTIME;
int Channels[8];
int ChannelCount;
uint8_t NBIOTSENDCOUNT = 0;
uint8_t NBIOTSendStatusCount = 0;
uint8_t NBIOT_SendNOResponseCount = 0;
uint8_t CME_ERRORCOUNT = 0;
uint16_t NBIOT_Data_Len = 0;
unsigned char NBIOT_Queue[UART3QUEUE_SIZE][1500];
uint8_t NBINDEX = 0;
uint8_t NbiotReady = STATUS_4G_Inactive;
 _NBIOT_State NBIOT_State = NB_START_HEADER;
uint8_t nbiot_wait = 0;
_NBIOTSendStatus NBIOTSendStatus = _IDLE;
_NBIOTBootSteps NBIOTBootSteps = INITSTATUS;
char DNS_address[8] = {0x0A,0x01,0x01,0xFA,0x0A,0x01,0x07,0xFA};
uint16_t NB_SendTimeout = 0xffff;
LAST_SEND_Command lastCommand;
uint16_t NBIOT_SEND_WAIT_RESPONSE_TIMEOUT = 0;
uint8_t NBIOT_SEND_WAIT_RESPONSE_FLAG = 0;
uint8_t NBIOT_COMMAND_RESET_FLAG = 0;
uint8_t NBIOT_INIT_START_TIMEOUT = 0;
uint16_t NBIOTReady_Timeout = 0;
void reverseArray(char* src, char* dest, int length);
uint8_t NB_Transmit_Fail_Flag = 0,NB_Transmit_Fail_RetryCount = 0;
uint8_t NBTESET = 0,TIMEOUTTEST = 1,NBtest = 0;

//query command setting
uint16_t QUERY_COMMAND_COUNT = 0;
uint16_t QUERY_COMMAND_TIMEOUT = 180;//Send Query Command Polling Time
uint8_t QUERY_COMMAND_POLLING = STOP_QUERY_POLLING;

#if LineDas == 1
const char *ip_domain = "218.211.170.209";
//const char *ip_domain = "epc.aimigotek.com";
#elif LineDas == 0
//const char *ip_domain = "das.com";
const char *ip_domain = "10.1.1.61";
#endif

//////// NBIOT Command ///////////////////////
void handle_commands_0x00(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	

	char temp_buffer[15];
	uint8_t reason = payload_data[0];
	if(payload_length > 1500)
	{
		log_info("|----------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}  
	switch (command) 
	{
        case 0x00:
						printf("| Reason               : ");
						switch(reason)
						{
                case 0x20:
                    printf("Waiting receving data from TCP Socket\n");
										log_info("| Timeout              : %d (s)", payload_data[7]);
                    break;
                case 0x40:
                    printf("Waiting receving data from UDP Socket\n");
										log_info("| Timeout              : %d (s)", payload_data[7]);
                    break;
                default:
                    printf("Unknown reason\n");
                    break;
            }
            break;
        case 0x01:
            log_info("| DNS Primary Address  : %d.%d.%d.%d",payload_data[6],payload_data[7],payload_data[8],payload_data[9]);
						log_info("| DNS Second Address   : %d.%d.%d.%d",payload_data[10],payload_data[11],payload_data[12],payload_data[13]);
            break;
				case 0x02:
						if (payload_data != NULL) 
						{
							memcpy(temp_buffer, &payload_data[6], payload_length);
							temp_buffer[payload_length] = '\0'; 

							log_info("| Timeout              : %s", temp_buffer);
						}
						else 
						{
							log_info("| Timeout              : Payload data is too short or NULL");
						}
            break;
        default:
            printf("Unknown command      : %02X\n", command);
            break;
    }

  ;  
}
void handle_commands_0x08(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{     
}
void handle_commands_0x10(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{  	
}
void handle_commands_0x18(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{      
}
void handle_commands_0x20(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{   
}
void handle_commands_0x40(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{    
}
void handle_commands_0xA0(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	uint8_t reason = payload_data[6];
	if(payload_length > 1500)
	{
		log_info("|----------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	} 
	switch (command) 
	{
			case 0x00:
					printf("| Reason               : ");
					switch (reason) 
					{
							case 0x00:
									printf("GNSS OFF\n");
									break;
							case 0x01:
									printf("GNSS ON\n");
									break;
							default:
									printf("Unknown reason\n");
									break;
					}
					break;
			default:
					printf("Unknown command      : %02X\n", command);
					break;
	}  
  
}
void handle_commands_0xA8(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{      
}
void handle_commands_0xD0(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	uint8_t reason = payload_data[0];
	uint8_t APN_buffer[50];
	uint8_t print_length;
	
	switch(command)
	{
		case 0x00://Timeout
		{
			if(reason == 0x20)
			{
				log_info("| Reason               : Waiting receving data from TCP Socket");
			}	
			else if(reason == 0x40)
				log_info("| Reason               : Waiting receving data from UDP Socket");
			log_info("| Timeout              : %-2d (s)",payload_data[1]);			
		}
		break;
		case 0x01://DNS
		{
			log_info("| DNS Primary Address  : %d.%d.%d.%d",payload_data[0],payload_data[1],payload_data[2],payload_data[3]);
			log_info("| DNS Second Address   : %d.%d.%d.%d",payload_data[4],payload_data[5],payload_data[6],payload_data[7]);
		}
		break;
		case 0x02://APN
		{
			print_length = payload_length;
			memcpy(APN_buffer,payload_data,print_length);
			APN_buffer[print_length] = '\0'; 
			log_info("| APN Name             : %s",APN_buffer);
		}
		break;
		default:
			log_info("| Data                 : Unknown Data");
		break;
	}
	log_info("|-------------------------------------------------------------------|");  
}
void handle_commands_0xD1(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	uint32_t cell_id, tac, cell_mcc_mnc;
	uint8_t print_length;
	uint8_t i;
	uint8_t temp[4];
	uint16_t mcc;
	uint16_t mnc; 
	char payload_buffer[65];
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}  
	switch (command) 
	{
        case 0x00:
				{
						 {
							 if (payload_length < 12) 
							 {
								 log_info("|-------------------------------------------------------------------|");
								 printf("Payload data is too short\n");
								 return;
							 }
							 cell_id = (uint32_t)((payload_data[3] << 24) | (payload_data[2] << 16) | (payload_data[1] << 8) | payload_data[0]);
							 tac = (uint32_t)((payload_data[7] << 24) | (payload_data[6] << 16) | (payload_data[5] << 8) | payload_data[4]);
							 cell_mcc_mnc = (uint32_t)((payload_data[11] << 24) | (payload_data[10] << 16) | (payload_data[9] << 8) | payload_data[8]);
							 mcc = (uint16_t)(cell_mcc_mnc >> 16); 
							 mnc = (uint16_t)(cell_mcc_mnc & 0xFFFF); 
							 log_info("| Cell ID              : %u", cell_id);
							 log_info("| TAC                  : %u", tac);
							 log_info("| MCC                  : %u", mcc);
							 log_info("| MNC                  : %u", mnc);
							 log_info("|-------------------------------------------------------------------|");
							 printf("+------+------------------|---------------+------------------+-----------+--------+---------------------------------------+\n");
							 printf("| Item | Description      | Bytes of Item |   Data Content   | Data Type | Unit   | Note                                  |\n");
							 printf("|------|------------------|---------------|------------------|-----------|--------|---------------------------------------|\n");
							 printf("| 1    | Cell ID          | 4             |   0x%08X     | UINT32    | number |                                       |\n", cell_id);
							 printf("| 2    | TAC              | 4             |   0x%08X     | UINT32    | number |                                       |\n", tac);
							 printf("| 3    | Cell MCC, MNC    | 4             |   0x%08X     | UINT32    | number | High Half Word: MCC                   |\n", cell_mcc_mnc);
							 printf("|      |                  |               |                  |           |        | Low Half Word: MNC                    |\n");
							 printf("+------+------------------|---------------+------------------+-----------+--------+---------------------------------------+\n");
						 }
				}
				break;
        case 0x01:
				{
					if (payload_data != NULL) 
					{
						print_length = payload_length;
						memcpy(payload_buffer, &payload_data[0], print_length);
						payload_buffer[print_length] = '\0'; 
						log_info("| F/W Version          : %s", payload_buffer);
					}
					else 
					{
						log_info("| F/W Version          : Payload data is too short or NULL");
					}
				}
        break;
				case 0x02:
			  {
			 		log_info("| Rssi                 : %d",payload_data[0]);
					log_info("| ber                  : %d",payload_data[1]);
		  	}
			  break;
				case 0x03:
				{

					log_info("| IPV4                 : %d.%d.%d.%d",payload_data[0],payload_data[1],payload_data[2],payload_data[3]);
					log_info("| IPV6                 : %d.%d.%d.%d.%d.%d.%d.%d.%d.%d.%d.%d.%d.%d.%d.%d",
										 (int)payload_data[4], (int)payload_data[5], (int)payload_data[6], (int)payload_data[7],
										 (int)payload_data[8], (int)payload_data[9], (int)payload_data[10], (int)payload_data[11],
										 (int)payload_data[12], (int)payload_data[13], (int)payload_data[14], (int)payload_data[15],
										 (int)payload_data[16], (int)payload_data[17], (int)payload_data[18], (int)payload_data[19]);
					if(NBIOTBootSteps != NBIOT_Preliminary_Work_Completed)
					{
						for(i = 0; i < 4; i++)
							AM2_IP[i] = payload_data[i];
					}
				}
				break;
				case 0x04:
						 {
							  if (payload_data != NULL) 
								{
									print_length = payload_length;
									memcpy(payload_buffer, &payload_data[0], print_length);
									payload_buffer[print_length] = '\0'; 
									log_info("| Module Name          : %s",payload_buffer);
								}
								else 
								{
									log_info("| Module Name          : Payload data is too short or NULL");
								}
					   }
						 break;
        default:
            printf("Unknown command      : %02X.\n", command);
            break;
    }

  
    
	log_info("|-------------------------------------------------------------------|");  
}
void handle_commands_0xD2(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	uint8_t ipv6_len = 0;
	uint8_t ipv6check=0;
	int i = 0;
	char OTAbuffer[2]={0};
	char recv_c;
	unsigned char timeobis[9] ={8,0,0,1,0,0,255,2,0};
	  
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	if(QUERY_COMMAND_POLLING == START_QUERY_POLLING)
		QUERY_COMMAND_COUNT = 0; //query command reset

	if(SrtDst_flag == OPEN && printf_off == OPEN)
	{
		SourceDestinationCheck((unsigned char *)&payload_data[11],Source_HES);						
	}
	CommandCheck((unsigned char *)&payload_data[payload_data[11]+ 12],Source_HES);
	log_info("|-------------------------------------------------------------------|");     
	if(target_pos == 4)
	{
		ipv6_len = payload_data[11];//0617
	
		if((payload_data[ipv6_len + 12]  == 0xC0 || payload_data[ipv6_len + 12]  == 0x20) && OTASTART == OTA_NOT_STARTED )//set time without encrypt
		{
			
			for(i = 12; i < 12 + payload_data[11]; i++)
			{
				if(payload_data[i] == ipv6_output[i-12])
				{
					ipv6check++;
				}
			}
			if(ipv6check == ipv6_length && EVK_READ_FLAG != EVK_READ_START)//判斷ipv6是否正確
			{
				if(payload_data[ipv6_len + 12]  == 0x20)
				{
					Set_IP(&Broadcast_ip[0],7);
					udf_Broadcast_Rafael_data(TASK_ID, 0xC0,(char *)&payload_data[ipv6_len + 15],3,(payload_data[8]*256+payload_data[9] - 2 - ipv6_len - 1 ) );									
				}
				if(payload_data[ipv6_len + 13]*256 + payload_data[ipv6_len + 14] < 65535)
					TASK_ID = payload_data[ipv6_len + 13]*256 + payload_data[ipv6_len + 14];
				
				begin.tm_year = (payload_data[ipv6_len+16] * 256 + payload_data[ipv6_len+17] - 1900); 
				begin.tm_mon  = payload_data[ipv6_len+18] - 1;
				begin.tm_mday = payload_data[ipv6_len+19];
				begin.tm_hour = payload_data[ipv6_len+21];
				begin.tm_min  = payload_data[ipv6_len+22];
				begin.tm_sec  = payload_data[ipv6_len+23];//bob//0614
				RTC_CNT =0;
				now_time = mktime64(&begin);//19 
				//修改時間 + 時間差  = 現在時間
				SET_TIME_C0_INDEX = 1;//0714
				udf_Set_Transmit(timeobis,&payload_data[ipv6_len+15],13,0,0);		//0617	
			}
			
			else if(ipv6check != ipv6_length)
			{
//							ELS61_Message_Queue(payload_data,cavli_commandLength+13, 1);
				Set_IP((char *)&payload_data[12],payload_data[11]);
				
				//payload_data[payload_data[8]*256 + payload_data[9] + 9] = calculate_checksum((char *)&payload_data[7],(payload_data[8]*256 + payload_data[9] + 2));
//						printf("\n\rchecksum = %02X \n\r", strbuf);
				printf("=========== Send Am1 Buff ============\n\r");
				for(i = 7;i<= (payload_data[8]*256 + payload_data[9] + 9);i++)
				{
					printf("%02X ",payload_data[i]);
					
					
				}
				printf("\n\r=========================================\n\r");
				for(i = 7;i<= (payload_data[8]*256 + payload_data[9] + 9);i++)
				{
					recv_c=payload_data[i];
					USART_SendData(UART7, recv_c);
					while(!(UART7->STS & USART_FLAG_TXE));
				}
				memset(payload_data,0x00,1500);
			}
			else
			{
				if( EVK_READ_FLAG == EVK_READ_START && ipv6check == ipv6_length)
				{
					log_info("EVK MODE");
				}
			}
		
		
		}
		else if(payload_data[ipv6_len + 12]  == 0xFF || payload_data[ipv6_len + 12]  == 0xFE || payload_data[ipv6_len + 12]  == 0xEF || payload_data[ipv6_len + 12]  == 0xFD)
		{	
			for(i = 12; i < 12 + payload_data[11]; i++)
			{
				if(payload_data[i] == ipv6_output[i-12])
				{
					ipv6check++;
				}
			}
			if(payload_data[ipv6_len + 12]  == 0xEF)//RM Broadcast
			{
				if(ipv6check == ipv6_length)
				{
					log_info("RM OTA Broadcast.");
					OTA_Role = OTA_Broadcast_RM;
					OTA_SaveFlash(&payload_data[0]);		
				}
				else
				{
					log_info("Not my Command.");
				}
			}
			else if(payload_data[ipv6_len + 12]  == 0xFE)//OTA Alone
			{
				
				if(ipv6check == ipv6_length)
				{
					log_info("LM OTA");
					OTA_Role = OTA_LM;
					OTA_SaveFlash(&payload_data[0]);		
				}
				else
				{
					memset(OTA_IPv6,0,sizeof(OTA_IPv6));
					OTA_Role = OTA_Alone_RM;
					OTA_IPv6_len = ipv6_len;
					log_info("OTA IPv6 len : %d",OTA_IPv6_len);
					memcpy(OTA_IPv6,&payload_data[12],OTA_IPv6_len);
					log_info("OTA Alone RM ipv6 : %s",OTA_IPv6);
					OTA_SaveFlash(&payload_data[0]);		
				}
			}														
			else if(payload_data[ipv6_len + 12]  == 0xFD)//OTA LM RT581
			{
				if(ipv6check == ipv6_length)
				{
					OTA_Role = OTA_RT581_LM;
					log_info("LM RT581 OTA Broadcast.");
					OTA_SaveFlash(&payload_data[0]);		
				}
				else
				{
					log_info("Not my Command.");
				}
			}
													
		}	
		else if(payload_data[ipv6_len + 12]  == 0x30 )//OTA TIMEOUT SETTING
		{
			for(i = 12; i < 12 + payload_data[11]; i++)
			{
				if(payload_data[i] == ipv6_output[i-12])
				{
					ipv6check++;
				}
			}
			if(ipv6check == ipv6_length)
			{
				OTA_RetrySec = payload_data[ipv6_len + 15];
				OTATIMEOUT = payload_data[ipv6_len + 16];
				log_info("Set OTA timeout : ");
				log_info("OTA_RetrySec : %d",OTA_RetrySec);
				log_info("OTATIMEOUT   : %d",OTATIMEOUT);
				if(payload_data[ipv6_len + 13]*256 + payload_data[ipv6_len + 14] < 65535)
					TASK_ID = payload_data[ipv6_len + 13]*256 + payload_data[ipv6_len + 14];
				OTAbuffer[0] = OTA_RetrySec;
				OTAbuffer[1] = OTATIMEOUT;
				udf_Rafael_data(TASK_ID,0x31,OTAbuffer,3,2);
			}
			else
			{
				log_info("Not my Command.");
			}
		}
		else if(payload_data[ipv6_len + 12]  == 0x31 )//Read OTA SETTING
		{
			for(i = 12; i < 12 + payload_data[11]; i++)
			{
				if(payload_data[i] == ipv6_output[i-12])
				{
					ipv6check++;
				}
			}
			if(ipv6check == ipv6_length)
			{
				log_info("Read OTA timeout : ");
				log_info("OTA_RetrySec : %d",OTA_RetrySec);
				log_info("OTATIMEOUT   : %d",OTATIMEOUT);
				if(payload_data[ipv6_len + 13]*256 + payload_data[ipv6_len + 14] < 65535)
					TASK_ID = payload_data[ipv6_len + 13]*256 + payload_data[ipv6_len + 14];
				OTAbuffer[0] = OTA_RetrySec;
				OTAbuffer[1] = OTATIMEOUT;
				udf_Rafael_data(TASK_ID,0x31,OTAbuffer,3,2);
			}
			else
			{
				log_info("Not my Command.");
			}
		}
		else 
		{
			if(OTASTART == OTA_NOT_STARTED)
				evaluate_commandAM2(&payload_data[0]);
			else
				log_info("OTA in progress....");
		}
	}





}
void handle_commands_0xD4(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	if(SrtDst_flag == OPEN && printf_off == OPEN)
	{
		SourceDestinationCheck((unsigned char *)&payload_data[11],Source_HES);						
	}
	CommandCheck((unsigned char *)&payload_data[payload_data[11]+ 12],Source_HES);
	log_info("|-------------------------------------------------------------------|");   
}
void handle_commands_0xDA(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	int32_t latitude;
	int32_t longitude;
	double latitude_in_degrees; 
	double longitude_in_degrees; 
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	if(command == 0x00)
	{
		latitude = (int32_t)((payload_data[3] << 24) | (payload_data[2] << 16) | (payload_data[1] << 8) | payload_data[0]);
		longitude = (int32_t)((payload_data[7] << 24) | (payload_data[6] << 16) | (payload_data[5] << 8) | payload_data[4]);
		latitude_in_degrees = latitude * 1e-7;
    longitude_in_degrees = longitude * 1e-7;
		log_info("| Latitude             : %-10f deg", latitude_in_degrees);
		log_info("| Longitude            : %-10f deg", longitude_in_degrees);
	}
	else
	{
		log_info("| Command              : Unknow Command");
	}
	log_info("|-------------------------------------------------------------------|"); 
}
void handle_commands_0xE0(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	log_info("|-------------------------------------------------------------------|");    
}
void handle_commands_0xE1(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	if(command == 0x00)
	{
		NBIOTBootSteps = INITSTATUS;
		NBIOT_INIT_START_TIMEOUT = 0;
	}
	log_info("|-------------------------------------------------------------------|"); 	 
}
void handle_commands_0xE2(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	lastCommand.Retry_count = 0;
	sendels61busyflag = 0;  
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	log_info("|-------------------------------------------------------------------|");     
}
void handle_commands_0xE4(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	log_info("|-------------------------------------------------------------------|"); 
}
void handle_commands_0xEA(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}
	if(command == 0x00)
	{
		if(NBIOTBootSteps != NBIOT_Preliminary_Work_Completed)
		{
//			NBIOTBootSteps = NBIOT_Preliminary_Work_Completed;
			NBIOTReady = STATUS_4G_Ready;
		}
	}
	else if(command == 0x01)
	{

	}
	log_info("|-------------------------------------------------------------------|"); 	
}
void handle_commands_0xEF(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	uint8_t reason = payload_data[0];
	
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}   
	switch (command) 
	{
			case 0x00:
			{
				printf("| Reason               : ");
				switch (reason) 
				{
						case 0x00:
								printf("Power UP\n");
								break;
						case 0x01:
								printf("H/W Reset\n");
								break;
						case 0x02:
								printf("S/W Reset\n");
								break;
						case 0x03:
								printf("H/W Watch Dog Reset\n");
								break;
						case 0x04:
								printf("S/W Watch Dog Reset\n");
								break;
						default:
								printf("Unknown reason\n");
								break;
				}
			}		
			break;
			case 0x01:
			{
				printf("| Reason               : ");
				switch (reason) 
				{
					case 0x20:
					{
								printf("Waiting receving data from TCP Socket\n");
								sendels61busyflag = 0;  
					}	
					break;
					case 0x40:
					{
								printf("Waiting receving data from UDP Socket\n");
					}
					break;
					default:
					{
								printf("Unknown reason\n");
					}
					break;
				}
			}		
			break;
			default:
			{
				printf("Unknown command      : %02X.\n", command);
			}
			break;
	}  
	if(command == 0x00)
	{
		NBIOTReady = STATUS_4G_Ready;
		NBIOTBootSteps = NBIOT_Preliminary_Work_Completed;
		NBIOTSendStatus = _IDLE;
		NBIOT_INIT_START_TIMEOUT = 0;
		sendels61busyflag = 0;  
		nbiot_wait = 3;
	}
	log_info("|-------------------------------------------------------------------|");     
}
void handle_commands_0xFA(uint8_t* payload_data, uint16_t payload_length,uint8_t command) 
{
	uint8_t reason = payload_data[0];
	if(payload_length > 1500)
	{
		log_info("|-------------------------------------------------------------------|");     
		log_info("The payload length was determined incorrectly, exceeding the expected length.");
		return;
	}  
	switch (command) 
	{
        case 0x00:
					printf("| Reason               : ");
            switch (reason) 
						{
                case 0x00:
                    printf("Already closed\n");
                    break;
                case 0x01:
                    printf("Already opened\n");
                    break;
                case 0xFF:
                    printf("Module does not have GNSS\n");
                    break;
                default:
                    printf("Unknown reason\n");
                    break;
            }
            break;
        case 0x80:
            break;
        default:
            printf("Unknown command      : %02X\n", command);
            break;
   }
	 log_info("|-------------------------------------------------------------------|");  
}
void handle_commands_0xFF(uint8_t* payload_data, uint16_t payload_length, uint8_t command) 
{    
    uint8_t reason = payload_data[2];
		
		if(payload_length > 1500)
		{
			log_info("|-------------------------------------------------------------------|");     
			log_info("The payload length was determined incorrectly, exceeding the expected length.");
			return;
		}  
		printf("| Reason               : ");		
    switch (command) 
		{
        case 0x00:
				{
					log_info("CRC Error");
				}
				break;
        case 0x01:
				{
					log_info("Format Error");
				}
				break;
        case 0x02:
				{
					log_info("Range is Overflow Error");
				}
				break;
        case 0x03:
				{
					switch (reason) 
					{
							case 0x00:
							{
									printf("Transmit Data is Fail. Detail: ");
									printf("Unable to connect to the base station\n");
							}
							break;
							case 0x10:
							{
									printf("Transmit Data is Fail. Detail: ");
									printf("SIM card not found\n");
							}
							break;
							case 0x20:
							{
									printf("Transmit Data is Fail. Detail: ");
									printf("Unable to connect to TCP Server\n");
							}
							break;
							case 0xF0:
							{
									printf("Transmit Data is Fail. Detail: ");
									printf("Unable to open Socket\n");
							}
							break;
							case 0xFF:
									printf("The Timeout value of 0x2000/0x4000 is valid. The transmission was successful, but no data was received from the server\n");
									break;
							default:
							{
									printf("Transmit Data is Fail. Detail: ");
									printf("Unknown reason.\n");
							}
							break;
					}
					if(reason != 0xff)
					{
						
						NB_Transmit_Fail_Flag = 1;
						log_info("NB_Transmit_Fail_Flag = %d",NB_Transmit_Fail_Flag);
					}
					
				}
				break;
				case 0x04:
				{
					printf("Internal Fail. Detail: ");
					switch(reason)
					{
						case 0x00:
							{
								 printf("Unable to connect to the base station.\n");
							}
							break;
						case 0x10:
							{
								 printf("SIM card not found.Reset Module...\n");
								 NBIOT_SendFunction(NULL,0x10,0x00,0);
							}
							break;
						case 0xFF:
							{
								printf("Unknown error.\n");
							}
							break;
						default:
								printf("Unknown reason.\n");
								break;
							
					}
					
				}
				break;
        default:
				{
					printf("Unknown command      : %02X.\n", command);
				}
				break;
    }
		if(NB_Transmit_Fail_Flag == 0)
		{
			sendels61busyflag = 0;  
		}
		log_info("|-------------------------------------------------------------------|");     
}
const CommandDefinition commands_0x00[] = {
    {0x00, "Set Timeout", 1, "Set various timeout parameters and write to Flash",handle_commands_0x00},
    {0x01, "Set DNS", 1, "Set DNS and write to Flash",handle_commands_0x00},
		{0x02, "Set APN", 1, "Set APN to Flash",handle_commands_0x00},
};
const CommandDefinition commands_0x08[] = {
    {0x00, "Get Timeout", 1, "Retrieve various timeouts from Flash",handle_commands_0x08},
		{0x01, "Get DNS", 1, "Retrieve DNS from Flash",handle_commands_0x08},
		{0x02, "Get APN", 1, "Retrieve APN from Flash",handle_commands_0x08}		
};
const CommandDefinition commands_0x10[] = {
    {0x00, "ACK for Request Module Reboot", 1, "Confirmation of module restart request.",handle_commands_0x10},		
};
const CommandDefinition commands_0x18[] = {
    {0x00, "Get Cell Information", 1, "Read cell-related data",handle_commands_0x18},
		{0x01, "Get F/W Version", 1, "Read F/W Version",handle_commands_0x18},
		{0x02, "Get Signal Quality", 1, "Read Signal Quality",handle_commands_0x18},
		{0x03, "Get Assigned IP", 1, "Read Assigned IP",handle_commands_0x18},
		{0x04, "Get Module Name", 1, "Read Module Name",handle_commands_0x18},
		
};
const CommandDefinition commands_0x20[] = {
    {0x00, "Send Data", 1, "Send data from TCP",handle_commands_0x20},	
};
const CommandDefinition commands_0x40[] = {
    {0x00, "Send Data", 1, "Send data from UDP",handle_commands_0x40},	
};
const CommandDefinition commands_0xA0[] = {
    {0x00, "Turn On / Turn Off", 1, "Enable/disable GNSS",handle_commands_0xA0},	
};
const CommandDefinition commands_0xA8[] = {
    {0x00, "Get GNSS Position", 1, "Read GNSS location",handle_commands_0xA8},	
};
const CommandDefinition commands_0xD0[] = {
    {0x00, "Return Timeout", 1, "Read various timeouts from Flash and return",handle_commands_0xD0},
		{0x01, "Return DNS", 1, "Read DNS from Flash and return",handle_commands_0xD0},
		{0x02, "Return APN", 1, "Read APN from Flash and return",handle_commands_0xD0}
		
};
const CommandDefinition commands_0xD1[] = {
    {0x00, "Return Cell Information", 1, "Return cell-related data",handle_commands_0xD1},
		{0x01, "Return F/W Version", 1, "Return F/W Version",handle_commands_0xD1},	
		{0x02, "Return Signal Quality", 1, "Return Signal Quality",handle_commands_0xD1},
		{0x03, "Return Assigned IP", 1, "Return Assigned IP",handle_commands_0xD1},
		{0x04, "Return Module Name", 1, "Return Module Name",handle_commands_0xD1},
};
const CommandDefinition commands_0xD2[] = {
    {0x00, "Received Data", 1, "Received Data from TCP",handle_commands_0xD2},		
};
const CommandDefinition commands_0xD4[] = {
    {0x00, "Received Data", 1, "Received Data from UDP",handle_commands_0xD4},		
};
const CommandDefinition commands_0xDA[] = {
    {0x00, "Return GNSS Position", 1, "Return GNSS location",handle_commands_0xDA},	
};
const CommandDefinition commands_0xE0[] = {
    {0x00, "ACK for Set Timeout", 1, "Confirmation of setting various timeouts to Flash",handle_commands_0xE0},
    {0x01, "ACK for Set DNS ", 1, "Confirmation of setting DNS to Flash",handle_commands_0xE0},
		{0x02, "ACK for Set APN", 1, "Confirmation of setting APN to Flash",handle_commands_0xE0},
		{0x80, "Get Timeout", 1, "Confirmation of retrieving various timeouts from Flash",handle_commands_0xE0},
    {0x81, "Get DNS ", 1, "Confirmation of retrieving DNS from Flash",handle_commands_0xE0},
		{0x82, "Get APN", 1, "Confirmation of retrieving APN from Flash",handle_commands_0xE0},
};
const CommandDefinition commands_0xE1[] = {
		{0x00, "ACK for Request Module Reboot", 1, "Confirmation of module restart request",handle_commands_0xE1},	
    {0x80, "ACK for Get Cell Information", 1, "Confirmation of reading cell-related data",handle_commands_0xE1},
		{0x81, "ACK for Get F/W Version", 1, "Confirmation of reading F/W Version-related data",handle_commands_0xE1},
		{0x82, "ACK for Get Signal Quality", 1, "Confirmation of reading Signal Quality-related data",handle_commands_0xE1},
		{0x83, "ACK for Get Assigned IP", 1, "Confirmation of reading Assign IP-related data",handle_commands_0xE1},
		{0x84, "ACK for Get Module Name", 1, "Confirmation of reading Module Name-related data",handle_commands_0xE1},
};
const CommandDefinition commands_0xE2[] = {
    {0x00, "ACK for Send Data", 1, "Confirmation of sending data from TCP",handle_commands_0xE2},	
};
const CommandDefinition commands_0xE4[] = {
    {0x00, "ACK for Send Data", 1, "Confirmation of sending data from UDP",handle_commands_0xE4},	
};
const CommandDefinition commands_0xEA[] = {
    {0x00, "ACK for Turn On/Off", 1, "Confirmation of enabling/disabling GNSS",handle_commands_0xEA},	
		{0x80, "Get GNSS Position", 1, "Confirmation of reading GNSS location",handle_commands_0xEA}
};
const CommandDefinition commands_0xEF[] = {
    {0x00, "Module Boot", 1, "Module started",handle_commands_0xEF},	
		{0x01, "Timeout Notify", 1, "Various timeout notifications",handle_commands_0xEF}
};
const CommandDefinition commands_0xFA[] = {
    {0x00, "Fail for Turned On/Off", 1, "Failed to enable/disable GNSS",handle_commands_0xFA},	
		{0x80, "Fail for Get GNSS Position", 1, "Failed to read GNSS location",handle_commands_0xFA}
};
const CommandDefinition commands_0xFF[] = {
    {0x00, "CRC Error", 1, "When the CRC calculated from the payload does not match the CRC",handle_commands_0xFF},	
		{0x01, "Format Error", 1, "When the payload length does not match the payload data",handle_commands_0xFF},
		{0x02, "Range is Overflow", 1, "When the item's value is out of range",handle_commands_0xFF},	
		{0x03, "Transmit Data is Fail", 1, "Failed to send data",handle_commands_0xFF},	
		{0x04, "Internal Fail", 1, "Internal error",handle_commands_0xFF},
		
		
};
const PacketTypeDefinition packet_types[] = {
	 {0x00, commands_0x00, sizeof(commands_0x00) / sizeof(CommandDefinition)},
	 {0x08, commands_0x08, sizeof(commands_0x08) / sizeof(CommandDefinition)},	 
	 {0x10, commands_0x10, sizeof(commands_0x10) / sizeof(CommandDefinition)},
	 {0x18, commands_0x18, sizeof(commands_0x18) / sizeof(CommandDefinition)},
	 {0x20, commands_0x20, sizeof(commands_0x20) / sizeof(CommandDefinition)},
	 {0x40, commands_0x40, sizeof(commands_0x40) / sizeof(CommandDefinition)},
	 {0xa0, commands_0xA0, sizeof(commands_0xA0) / sizeof(CommandDefinition)},
	 {0xa8, commands_0xA8, sizeof(commands_0xA8) / sizeof(CommandDefinition)},
	 {0xD0, commands_0xD0, sizeof(commands_0xD0) / sizeof(CommandDefinition)},
	 {0xD1, commands_0xD1, sizeof(commands_0xD1) / sizeof(CommandDefinition)},
	 {0xD2, commands_0xD2, sizeof(commands_0xD2) / sizeof(CommandDefinition)},
	 {0xD4, commands_0xD4, sizeof(commands_0xD4) / sizeof(CommandDefinition)},
	 {0xDA, commands_0xDA, sizeof(commands_0xDA) / sizeof(CommandDefinition)},
	 {0xE0, commands_0xE0, sizeof(commands_0xE0) / sizeof(CommandDefinition)},
	 {0xE1, commands_0xE1, sizeof(commands_0xE1) / sizeof(CommandDefinition)},
	 {0xE2, commands_0xE2, sizeof(commands_0xE2) / sizeof(CommandDefinition)},
	 {0xE4, commands_0xE4, sizeof(commands_0xE4) / sizeof(CommandDefinition)},
	 {0xEA, commands_0xEA, sizeof(commands_0xEA) / sizeof(CommandDefinition)},
	 {0xEF, commands_0xEF, sizeof(commands_0xEF) / sizeof(CommandDefinition)},
	 {0xFA, commands_0xFA, sizeof(commands_0xFA) / sizeof(CommandDefinition)},
	 {0xFF, commands_0xFF, sizeof(commands_0xFF) / sizeof(CommandDefinition)}
};
#define PACKET_TYPE_COUNT (sizeof(packet_types) / sizeof(PacketTypeDefinition))
////////////////////////////////////////////////
void reverseArray(char* src, char* dest, int length) 
{
	int i = 0;
	for (i = 0; i < length; i++) 
	{
			dest[i] = src[length - 1 - i];
	}
}
void udf_NBIOTBootSteps_Actions(void)
{
	char GNSS_buffer[1]={0x01};
	printf("NBIOT Step Finish: %d / %d\r\n",NBIOTBootSteps,NBIOT_Preliminary_Work_Completed);
	NBIOTReady = STATUS_4G_Pending;
	NBIOT_INIT_START_TIMEOUT = 0;
}

static void checkNBIOTBootStepsFlag(void)
{
	if (nbiot_wait > 0 && --nbiot_wait == 0)
	{       
		if(NBIOTSendStatus == _IDLE)
		{
				if(NBIOTBootSteps != INITSTATUS && NBIOTBootSteps != NBIOT_Preliminary_Work_Completed)
				{
						udf_NBIOTBootSteps_Actions();
				}
		}
		nbiot_wait = 3;	
	}
}
void NBIOTPeriodicDetection(void)
{
	checkNBIOTBootStepsFlag();
}
void NBQUEUE_function(void)
{
	int i = 0;
	if (NBINDEX > 0)
	{
			// Reset uart_len3 before starting a new packet
			uart_len3 = 0;

			printf("NBIOT queue : %d/%d\n",NBINDEX,2);
			

			// The length of data in the packet. Adjust this according to how your data is formatted.
			uart_len3 = NBIOT_Queue[0][5]*256 + NBIOT_Queue[0][4] + 9;
			
			// Copy the data from the queue to uart_read_data7
			for (i = 0; i < uart_len3; i++)
			{
					uart_read_data3[i] = NBIOT_Queue[0][i];
			}

			// Process the received data
			NBIOT_Process_Command(uart_read_data3,uart_len3);
			memset(uart_read_data3,0,sizeof(uart_read_data3));
			uart_len3=0;
			uart_wait_cnt3=0;
			uart_done_flag3=0; // continue other action
			// Decrease the queueIndex
			NBINDEX--;
			// Shift all packets in the queue to the front
			memcpy(NBIOT_Queue[0], NBIOT_Queue[1], 1500);
			memset(NBIOT_Queue[1], 0, 1500);
	}
}
void process_uart3_data(void)
{
    uint8_t incomingData;
    static uint16_t dataLength = 0;
    static uint16_t receivedDataCount = 0;
    static uint8_t syncFlag = 0;  // Used to detect the start of the data packet (AA AB sequence)
    static uint8_t endFlag = 0;   // Used to detect the end of the data packet (AB AA sequence)
		static uint8_t NextsyncFlag = 0;
    int i;
		if(NBdebug == 1)
		{
			log_info("========== Uart3 Receive ==========");
			for (i = 0; i < uart_len3; i++)
			{
					printf("%02X ", uart_read_data3[i]);
			}
			printf("\n");
			log_info("===================================");
		}
		memset(NBIOT_Queue,0,0);
		for (i = 0; i <= uart_len3; i++)
    {
			incomingData = uart_read_data3[i];
			switch (NBIOT_State) 
			{
					case NB_START_HEADER:
					{
						if (syncFlag == 0 && incomingData == 0xAA)							
						{
							syncFlag = 1;  
							receivedDataCount = 0;
							NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
							NBIOT_State = NB_START_HEADER;
							if(NBdebug == 2)
							{
								printf("===== NBIOT reception started =====\n");
								printf("%02X ", NBIOT_Queue[NBINDEX][0]);
							}
						} 
						else if (syncFlag == 1 && incomingData == 0xAB) 
						{
							syncFlag = 2;  
							NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;	
							NBIOT_State = NB_PACKETTPYE;
							if(NBdebug == 2)
								printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
						
						} 
						else
						{
							syncFlag = 0;  
							receivedDataCount = 0;
						}
					}	
					break;

					case NB_PACKETTPYE:
					{
						NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
						NBIOT_State = NB_COMMAND;
						if(NBdebug == 2)
							printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
					}
					break;

					case NB_COMMAND:
					{
						NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
						NBIOT_State = NB_LEN1;
						if(NBdebug == 2)
							printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
					}
					break;

					case NB_LEN1:
					{
						dataLength = 0;
						dataLength = incomingData;
						NBIOT_State = NB_LEN2;
						NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
						if(NBdebug == 2)
							printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
					}
					break;

					case NB_LEN2:
					{
						NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
						dataLength |= (incomingData << 8);
						dataLength += 9;
						
						if(dataLength > BUFFER_SIZE) 
						{
								printf("NBIOT dataLength Error!\n");
								memset(NBIOT_Queue[NBINDEX], 0, BUFFER_SIZE);
								endFlag = 0;
								syncFlag = 0;
								receivedDataCount = 0;
								NBIOT_State = NB_START_HEADER;
								return;
						}
						NBIOT_State = NB_DATA;
						if(NBdebug == 2)
							printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
					}
					break;

					case NB_DATA:
					{
						NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
						if(NBdebug == 2)
							printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
						
						//printf("NB_DATA receivedDataCount =%d dataLength =%d\n", receivedDataCount, dataLength);
						if (receivedDataCount == (dataLength - 2)) 
						{
								NBIOT_State = NB_END;
						}
					}
					break;

					case NB_END:
					{
							NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
							if(NBdebug == 2)
								printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
							if (endFlag == 0 && incomingData == 0xAB) 
							{
									endFlag = 1;
//								printf("endFlag =1 %02X\n", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
							} 
							else if (receivedDataCount == dataLength && endFlag == 1 && incomingData == 0xAA) 
							{
//									printf("endFlag =2 %02X\n", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
									endFlag = 2;
									uart_done_flag3 = 1;
									uart_done_flag3_pending = 0;
									NBINDEX++;

									if(NBINDEX > UART3QUEUE_SIZE) 
									{
											NBINDEX = 0;
									}
							} 
							else if (receivedDataCount > dataLength && endFlag == 2 && NextsyncFlag == 0 && incomingData == 0xAA) 
							{
									NextsyncFlag = 1;
									receivedDataCount = 0;
									NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
//									printf("NextsyncFlag = %d\n", NextsyncFlag);
//									printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
							} 
							else if (endFlag == 2 && NextsyncFlag == 1 && incomingData == 0xAB) 
							{
									NextsyncFlag = 2;
									NBIOT_State = NB_NEXTCOMMAND;
//									printf("NextsyncFlag = %d\n", NextsyncFlag);
//									printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
							} 
							else
							{
									endFlag = 0;
									syncFlag = 0;
									receivedDataCount = 0;
									NBIOT_State = NB_START_HEADER;
									return;
							}
					}
					break;

					case NB_NEXTCOMMAND:
					{
						NBIOT_Queue[NBINDEX][receivedDataCount++] = incomingData;
						if(NBdebug == 2)
								printf("%02X ", NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
//						printf("== Packet Complete ==\nreceivedDataCount = %d dataLength = %d\n", receivedDataCount, dataLength);
//						printf("NB_NEXTCOMMAND  NBIOT_Queue[NBINDEX][%d] = %02X\n ",receivedDataCount-1, NBIOT_Queue[NBINDEX][receivedDataCount - 1]);
						endFlag = 0;
						NextsyncFlag = 0;
						uart_done_flag3_pending = 1;
						
						NBIOT_State = NB_COMMAND;
					}
					break;

					default:
							break;
			}
		}

}
void NBIOT_SendFunction(char *payload_data,uint8_t packet_type,uint8_t command,uint16_t payload_length)
{
	char NB_buffer[1500];
	char start_header[2] = {0xAA, 0xAB};
	char end_header[2] = {0xAB, 0xAA};
	uint16_t index = 0,port = 2222/*5782*/;
	uint16_t i = 0; 
  uint16_t additional_length = 0;
	uint8_t das_type = payload_data[payload_data[17] + 18];
	
	ip_domain = "epc.aimigotek.com";
	port = 5782;
	

	NBIOT_SEND_WAIT_RESPONSE_FLAG = 1; 
	
	//log_info("payload length = %d",payload_length);
	// Calculate additional length if packet type is 0x20 or 0x40
	if (packet_type == 0x20 || packet_type == 0x40)		
	{
		additional_length = 32 + 2 + 2; // IP/Domain (32 bytes) + Port (2 bytes) + Timeout (2 bytes)    
	}
	if(payload_length > 1420)
	{
		log_info("Payload data is too long, it may contain errors.");
		return;
	}	
	NB_buffer[index++] = start_header[0];
	NB_buffer[index++] = start_header[1];
	NB_buffer[index++] = packet_type;
	NB_buffer[index++] = command;
  NB_buffer[index++] = (payload_length + additional_length) & 0xFF;
	NB_buffer[index++] = ((payload_length + additional_length) >> 8) & 0xFF;
	
	if (packet_type == 0x20 || packet_type == 0x40) 
	{
		 // Append IP/Domain
		memset(&NB_buffer[index], 0, 32); // Initialize the next 32 bytes to 0
		memcpy(&NB_buffer[index], ip_domain, strlen(ip_domain)); // Copy ip_domain to NB_buffer
		index += 32;

		// Append Port		
		NB_buffer[index++] = port & 0xFF; // Low byte of port
		NB_buffer[index++] = (port >> 8) & 0xFF; // High byte of port

		// Append Timeout
		if(das_type == 0x01 || das_type == 0x02 || das_type == 0xFC ||  das_type == 0x28)
		{
				NB_SendTimeout = 0x003C;

		}
		else
		{
			NB_SendTimeout = 0xffff;
		}
	
		NB_buffer[index++] = NB_SendTimeout & 0xFF; // Low byte of timeout
		NB_buffer[index++] = (NB_SendTimeout >> 8) & 0xFF; // High byte of timeout

  }
	memcpy(&NB_buffer[index],payload_data,payload_length);
	index += payload_length;
	if(packet_type == 0x20 || packet_type == 0x40)
	{
		NB_buffer[index++] = calculate_crc((unsigned char *)&NB_buffer[2],(payload_length + additional_length + 4));
	}
	else
		NB_buffer[index++] = calculate_crc((unsigned char *)&NB_buffer[2],(payload_length+4));
	NB_buffer[index++] = end_header[0];
	NB_buffer[index++] = end_header[1];
	log_info("|--------------------- Send Command Parsing ---------------------|");	  
	log_info("| Packet Type          : %02X ", packet_type);
	log_info("| Command              : %02X ", command);
	log_info("| Payload Length       : %-4d "  , payload_length);
	if (packet_type == 0x20 || packet_type == 0x40)
	{
		log_info("| IP/Domain            : %s "  , ip_domain);
		log_info("| Port                 : %d "  , port);
		if(NB_SendTimeout == 0xffff)
			log_info("| Timeout              : Don't wait or don't need to receive");
		else
			log_info("| Timeout              : %-4d "  , NB_SendTimeout);
	}

	for (i = 0; i < 8; i++) 
	{
			// If a matching packet type is found
			if (packet_types[i].packet_type == packet_type) 
			{
					// Find the specific command in the command list of the matching packet type
					CommandDefinition* cmd_def = find_command(packet_types[i].commands, packet_types[i].command_count, command);
				
					if (cmd_def) 
					{
								
								// Otherwise, print the command description and note as usual
								log_info("| Command Description  : %s", cmd_def->description);
								log_info("| Command Note         : %s", cmd_def->note);

							// Execute the corresponding action based on the command
							  // Check if handler is not NULL before calling
                if (cmd_def->handler != NULL) 
								{
                    cmd_def->handler((uint8_t *)NB_buffer, payload_length,command);
                } 
								else
								{
                    log_info("No handler defined for Command: %s", cmd_def->description);
                }
					} 
					else 
					{
							// If the command is not found in the command list, print an error message
							log_info("| Command not found in command table for packet type %02X", packet_type);
					}
					if(packet_type == 0x20 || packet_type == 0x40)
					{
						if(SrtDst_flag == OPEN && printf_off == OPEN)
						{
							SourceDestinationCheck((unsigned char *)&payload_data[17],Source_RT581);						
						}
						CommandCheck((unsigned char*)&das_type,Source_RT581);
					}
					log_info("|----------------------------------------------------------------|");  
					log_info("===== Send to NBIOT =====");
					for(i = 0 ; i < index; i++)
					{
						printf("%02X ",NB_buffer[i]);
						USART_SendData(USART3, NB_buffer[i]);
						while(!(USART3->STS & USART_FLAG_TXE));
					}
					log_info("\n=========================");
					//NBIOTSendStatus = _IDLE;
					uart_len3=0;
					uart_wait_cnt3=0;
					uart_done_flag3=0; // continue other action
					return;
			}
	}
	// If no matching packet type is found, print an error message
	log_info("Packet type %02X not found in packet type table", packet_type);

	
	
}

// Function to compare commands, used for binary search
int compare_command(const void *a, const void *b) 
{
    uint8_t command_a = ((CommandDefinition *)a)->command;
    uint8_t command_b = ((CommandDefinition *)b)->command;
    return command_a - command_b;
}

// Function to find a command in the command list
CommandDefinition* find_command(const CommandDefinition* commands, uint8_t command_count, uint8_t command) 
{
		CommandDefinition key;
		key.command = command;
    return (CommandDefinition*)bsearch(&key, commands, command_count, sizeof(CommandDefinition), compare_command);
}

// Function to process and handle commands
void NBIOT_Process_Command(uint8_t* data, uint16_t length) 
{
	uint16_t i = 0;
	uint8_t packet_type = data[2];
	uint8_t command = data[3];
	uint16_t payload_length = (data[5] << 8) | data[4];
	uint8_t* payload_data = &data[6];
  if (length < 6) 
	{ 
			printf("Invalid packet length\n");
			return;
	}
	log_info("uart_len3 = %d",uart_len3);
	log_info("========== NBIOT Receive ==========");
	for (i=0; i<uart_len3; i++)
	{	
		printf("%02X ",data[i]);

	}
	log_info("\n===================================");
	
	
	CFUN_flag_StartTime = (uint64_t)now_time + RTC_CNT;
	//receive, command reset flag & timeout
	NBIOT_SEND_WAIT_RESPONSE_FLAG = 0;
	NBIOT_SEND_WAIT_RESPONSE_TIMEOUT = 0;
	NBIOT_COMMAND_RESET_FLAG = NBIOT_COMMAND_RESET_IDLE;

	log_info("|--------------------- Receive Command Parsing ---------------------|");
	if(data[payload_length + 6] != calculate_crc((unsigned char *)&data[2],(payload_length+4)))
	{
		log_info("CRC ERROR");
		return;
	}
	
	log_info("| Packet Type          : %02X", packet_type);
	log_info("| Command              : %02X", command);
	log_info("| Payload Length       : %d"  , payload_length);
	// Iterate through all defined packet types
	for (i = 8; i < PACKET_TYPE_COUNT; i++) 
	{
			// If a matching packet type is found
			if (packet_types[i].packet_type == packet_type) 
			{
					// Find the specific command in the command list of the matching packet type
					CommandDefinition* cmd_def = find_command(packet_types[i].commands, packet_types[i].command_count, command);
					if (cmd_def) 
					{
								// If the command is found, add a condition to check payload_data[2]
								if (packet_type == 0xff && cmd_def->command == 0x03 && (uint8_t)payload_data[2] == 0xff) 
								{

										log_info("| Command Description  : %s", "ACK For Send Data, Timeout Set");
										log_info("| Command Note         : %s", "Transmission successful, timeout set, but no command received from server");
								} 
								else 
								{
										// Otherwise, print the command description and note as usual
										log_info("| Command Description  : %s", cmd_def->description);
										log_info("| Command Note         : %s", cmd_def->note);
								}

							// Execute the corresponding action based on the command
							  // Check if handler is not NULL before calling
                if (cmd_def->handler != NULL) 
								{
                    cmd_def->handler(payload_data, payload_length,command);
                } 
								else
								{
                    log_info("No handler defined for Command: %s", cmd_def->description);
                }
								
					} 
					else 
					{
							// If the command is not found in the command list, print an error message
							log_info("| Command not found in command table for packet type %02X", packet_type);
					}
					   
					return;
			}
	}

	// If no matching packet type is found, print an error message
	log_info("Packet type %02X not found in packet type table", packet_type);

 
}

void udf_NBIOT_Bootup(void)
{
		// LDO reset 4G
	GPIO_ResetBits(GPIOB, GPIO_Pins_7);
	Delay2(5000);
	GPIO_SetBits(GPIOB, GPIO_Pins_7);
	Delay2(100);
	Delay2(1000);
	
	GPIO_ResetBits(GPIOA, GPIO_Pins_4);
	Delay2(500);
	GPIO_SetBits(GPIOA, GPIO_Pins_4);	
	Delay2(500);
//	GPIO_ResetBits(GPIOA, GPIO_Pins_4);

		
}
void NBIOT_Manual_Command(char *data)
{
	char *argv[4];
  int argc = 0;
  char *token;
  const char *payload_str;
	size_t payload_str_len;
	size_t payload_length = 0;
	char payload[256];
	uint8_t commandtype,payload_type;
	char byte_str[3];
	int i;
	token = strtok((char *)uart_read_data2, " ");
    while (token != NULL && argc < 4) {
        argv[argc++] = token;
        token = strtok(NULL, " ");
    }

    if (argc >= 3) 
		{


        payload_type = (uint8_t)strtol(argv[1], NULL, 16);         
        commandtype = (uint8_t)strtol(argv[2], NULL, 16);

        if (argc == 4) 
				{
                payload_str = argv[3];
                payload_str_len = strlen(payload_str);
                for (i = 0; i < payload_str_len && payload_length < sizeof(payload); i += 2) 
								{
                    byte_str[0] = payload_str[i];
                    byte_str[1] = payload_str[i + 1];
                    byte_str[2] = '\0';
										if(payload_length > 255)
										{
											log_info("payload length is too long.");
											
										}
										else
											payload[payload_length++] = (uint8_t)strtol(byte_str, NULL, 16);
                }
        }
				
				if(payload_length > 1)
				{
					if(payload_type == 0x00 || payload_type == 0x20 || payload_type == 0xA0)
					{
						log_info("\nPayload : ");
						for (i = 0; i < payload_length - 1; i++) 
						{
							printf("0x%02X ", payload[i]);
						}
						printf("\n");
					}
				}
				switch(payload_type)
				{
					case 0x00:
						{ 
						}
						break;
					case 0x08:
						{
							if(commandtype != 0x00 && commandtype != 0x01 && commandtype != 0x02)
							{
								log_info("Command error: For payload type 0x08, only commands 0x00, 0x01, 0x02 can be set.");
								return;
							}
						}
						break;
					case 0x10:
						{
							if(commandtype != 0x00)
							{
								log_info("Command error: For payload type 0x10, only commands 0x00 can be set.");
								return;
							}
						}
						break;
					case 0x18:
						{
							if(commandtype != 0x00 && commandtype != 0x01 && commandtype != 0x02 && commandtype != 0x03 && commandtype != 0x04)
							{
								log_info("Command error: For payload type 0x18, only commands 0x00, 0x01, 0x02, 0x03, and 0x04 can be set.");
								return;
							}
						}
						break;
					case 0x20:
						{
							if(commandtype != 0x00)
							{
								log_info("Command error: For payload type 0x20, only commands 0x00 can be set.");
								return;
							}								
						}
						break;
					case 0x40:
						{
							if(commandtype != 0x00)
							{
								log_info("Command error: For payload type 0x40, only commands 0x00 can be set.");
								return;
							}
								
						}
						break;
					case 0xa0:
						{
							if(commandtype != 0x00)
							{
								log_info("Command error: For payload type 0xA0, only commands 0x00 can be set.");
								return;
							}
								
						}
						break;
					case 0xa8:
						{
							if(commandtype != 0x00)
							{
								log_info("Command error: For payload type 0xA8, only commands 0x00 can be set.");
								return;
							}
								
						}
						break;
					default:
						{
							log_info("Packet type %02X not found in packet type table", payload_type);
							return;
						}
				}
				if(payload_type <= 0xA8)
				{
					if(payload_type == 0x00 || payload_type == 0x20 || payload_type == 0x40 || payload_type == 0xA0)
					{
						if(payload_length == 0)
						{
							log_info("\n|------------------------------------------------------------------------------|");
							log_info("| For Packet Types 0x00, 0x20, 0x40 or 0xA0, you need to provide Payload data. |");
							log_info("| For more details, type 'command' to see usage instructions.                  |");
							log_info("|------------------------------------------------------------------------------|");
							if(payload_type == 0x00)
							{
								switch(commandtype)
								{
									case 0x00:
									{
										log_info("\nPayload data error; it should only be 2 bytes for payload 0x20 and 0x40.");
										log_info("+------+------+-------------+----------+-------------+----------+----------+---------+------+------+");
										log_info("|      |      | Packet Type | Command  | Payload Len |   Kind   | Timeout  |   CRC   |      |      |");
										log_info("+------+------+-------------+----------+-------------+----------+----------+---------+------+------+");
										log_info("| 0xAA | 0xAB |     0x00    |   0x00   |    0x0002   | (1 Byte) | (1 Byte) |(1 Byte) | 0xAB | 0xAA |");
										log_info("+------+------+-------------+----------+-------------+----------+----------+---------+------+------+\n");
										log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");
										log_info("|Item| Description |Bytes of Item| Data Content (Data Length)  | Data Type |  Unit  |                  Note                    |");
										log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");
										log_info("|  1 | Kind        |      1      |            0xXX             |   UINT8   | number | 0x20: Waiting receiving data from TCP    |");
										log_info("|    |             |             |                             |           |        | Socket                                   |");
										log_info("|    |             |             |                             |           |        | 0x40: Waiting receiving data from UDP    |");
										log_info("|    |             |             |                             |           |        | Socket                                   |");
										log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");
										log_info("|  2 | Timeout     |      1      |            0xXX             |   UINT8   | Second |                                          |");
										log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");

									}
									break;
									case 0x01:
									{
											log_info("\n+------+------+-------------+----------+-------------+-----------------------+----------------------+---------+------+------+");
											log_info("|      |      | Packet Type | Command  | Payload Len |  DNS Primary Address  |  DNS Second Address  |   CRC   |      |      |");
											log_info("+------+------+-------------+----------+-------------+-----------------------+----------------------+---------+------+------+");
											log_info("| 0xAA | 0xAB |     0x00    |   0x01   |    0x0008   |      (4 Byte)         |       (4 Byte)       |(1 Byte) | 0xAB | 0xAA |");
											log_info("+------+------+-------------+----------+-------------+-----------------------+----------------------+---------+------+------+\n");
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
											log_info("|Item| Description        |Bytes of Item| Data Content     | Data Type      | Unit |                  Note                     |");
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
											log_info("|  1 | DNS Primary Address|      4      |    0xXXXXXXXX    |   UINT8 Array  | IPV4 | Ex: 10.1.1.30                             |");
											log_info("|    |                    |             |                  |                |      | 0xIP3 IP2 IP1 IP0 => 0x0A01011E           |");
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
											log_info("|  2 | DNS Second Address |      4      |    0xXXXXXXXX    |   UINT8 Array  | IPV4 | Ex: 10.1.1.30                             |");
											log_info("|    |                    |             |                  |                |      | 0xIP3 IP2 IP1 IP0 => 0x0A01012E           |");
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
									}
									break;
									case 0x02:
									{
										 log_info("\n+------+-------------+-------------+----------------+-------------+------+------+\n"
															"| Item | Description | Bytes of Item | Data Content | Data Type   | Unit | Note |\n"
															"+------+-------------+-------------+----------------+-------------+------+------+\n"
															"|  1   | APN Name    | 1~64         | 1~64 Bytes    | ASCII Array |String|      |\n"
															"+------+-------------+-------------+----------------+-------------+------+------+\n");

									}
									break;
									case 0xff:
									{
									}
									break;
									default:
									{
										log_info("Command error: For payload type 0x00, only commands 0x00, 0x01, 0x02, and 0xFF can be set.");
									}
									break;
								}
							}
							else if(payload_type == 0x20 || payload_type == 0x40)
							{
								log_info("\n+----+-------------+-------------+------------------+-----------+--------+----------------------------------------------+");
								log_info("|Item| Description |Bytes of Item| Data Content     | Data Type |  Unit  |                  Note                        |");
								log_info("+----+-------------+-------------+------------------+-----------+--------+----------------------------------------------+");
								log_info("|  1 | IP/Domain   |      32     |     0xXXXXXXXX   |   ASCII   | String | IP: 10.1.1.30\\0                              |");
								log_info("|    |             |             |                  |           |        | Domain Name: das.com\\0                       |");
								log_info("+----+-------------+-------------+------------------+-----------+--------+----------------------------------------------+");
								log_info("|  2 | Port        |       2     |      0xXXXXX     |   UINT16  | number |                                              |");
								log_info("+----+-------------+-------------+------------------+-----------+--------+----------------------------------------------+");
								log_info("|  3 | Timeout     |       2     |      0xXXXX      |   UINT16  | Second | 0x0000: Use Configuration: Waiting to receive|");
								log_info("|    |             |             |                  |           |        | data from TCP Socket value                   |");
								log_info("|    |             |             |                  |           |        | 0x0014~0x00FF: Valid values                  |");
								log_info("|    |             |             |                  |           |        | 0xFFFF: Don't wait or don't need to receive  |");
								log_info("|    |             |             |                  |           |        | Others: PT: 0xFF, Command: 0x02              |");
								log_info("+----+-------------+-------------+------------------+-----------+--------+----------------------------------------------+");
								log_info("|  4 | Data        |    1~1500   |   1~1500 Bytes   | INT8 Array| binary |                                              |");
								log_info("+----+-------------+-------------+------------------+-----------+--------+----------------------------------------------+");


							}
							else
							{
								log_info("\n+------+------+-------------+----------+---------------+-------------+----------+------+------+");
								log_info("|      |      | Packet Type | Command  | Payload Len   |  APN Name   |   CRC    |      |      |");
								log_info("+------+------+-------------+----------+---------------+------------------------+------+------+");
								log_info("| 0xAA | 0xAB |     0x00    |   0x02   | 0x0001~0x0040 | (1~64 Byte) | (1 Byte) | 0xAB | 0xAA |");
								log_info("+------+------+-------------+----------+---------------+------------------------+------+------+\n");
								log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
								log_info("|Item| Description |Bytes of Item| Data Content   | Data Type | Unit |       Note     |");
								log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
								log_info("|  1 | On/Off      |      1      |     0xXX       |   UINT8   |      | 0x00: Off      |");
								log_info("|    |             |             |                |           |      | 0x01: On       |");
								log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");

							}
						}
						else
						{
							if(payload_type == 0x00)
							{
								switch(commandtype)
								{
									case 0x00:
									{
											if((payload_length-1) > 2 || (payload_length-1) == 1 || (payload[0] != 0x20 && payload[0] != 0x40))
											{
												log_info("Payload data error; it should only be 2 bytes for payload 0x20 and 0x40.");
												log_info("+------+------+-------------+----------+-------------+----------+----------+---------+------+------+");
												log_info("|      |      | Packet Type | Command  | Payload Len |   Kind   | Timeout  |   CRC   |      |      |");
												log_info("+------+------+-------------+----------+-------------+----------+----------+---------+------+------+");
												log_info("| 0xAA | 0xAB |     0x00    |   0x00   |    0x0002   | (1 Byte) | (1 Byte) |(1 Byte) | 0xAB | 0xAA |");
												log_info("+------+------+-------------+----------+-------------+----------+----------+---------+------+------+\n");

												log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");
												log_info("|Item| Description |Bytes of Item| Data Content (Data Length)  | Data Type |  Unit  |                  Note                    |");
												log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");
												log_info("|  1 | Kind        |      1      |            0xXX             |   UINT8   | number | 0x20: Waiting receiving data from TCP    |");
												log_info("|    |             |             |                             |           |        | Socket                                   |");
												log_info("|    |             |             |                             |           |        | 0x40: Waiting receiving data from UDP    |");
												log_info("|    |             |             |                             |           |        | Socket                                   |");
												log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");
												log_info("|  2 | Timeout     |      1      |            0xXX             |   UINT8   | Second |                                          |");
												log_info("+----+-------------+-------------+-----------------------------+-----------+--------+------------------------------------------+");
											}
											else
												NBIOT_SendFunction(payload, payload_type, commandtype,payload_length-1);
									}
									break;
									case 0x01:
									{
										if((payload_length-1) != 8)
										{
											log_info("Payload data error.");
											log_info("+------+------+-------------+----------+-------------+-----------------------+----------------------+---------+------+------+");
											log_info("|      |      | Packet Type | Command  | Payload Len |  DNS Primary Address  |  DNS Second Address  |   CRC   |      |      |");
											log_info("+------+------+-------------+----------+-------------+-----------------------+----------------------+---------+------+------+");
											log_info("| 0xAA | 0xAB |     0x00    |   0x01   |    0x0008   |      (4 Byte)         |       (4 Byte)       |(1 Byte) | 0xAB | 0xAA |");
											log_info("+------+------+-------------+----------+-------------+-----------------------+----------------------+---------+------+------+\n");
											
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
											log_info("|Item| Description        |Bytes of Item| Data Content     | Data Type      | Unit |                  Note                     |");
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
											log_info("|  1 | DNS Primary Address|      4      |    0xXXXXXXXX    |   UINT8 Array  | IPV4 | Ex: 10.1.1.30                             |");
											log_info("|    |                    |             |                  |                |      | 0xIP3 IP2 IP1 IP0 => 0x0A01011E           |");
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
											log_info("|  2 | DNS Second Address |      4      |    0xXXXXXXXX    |   UINT8 Array  | IPV4 | Ex: 10.1.1.30                             |");
											log_info("|    |                    |             |                  |                |      | 0xIP3 IP2 IP1 IP0 => 0x0A01012E           |");
											log_info("+----+--------------------+-------------+------------------+----------------+------+-------------------------------------------+");
									
										}
										else
											NBIOT_SendFunction(payload, payload_type, commandtype,payload_length-1);
									}
									break;
									case 0x02:
									{
										if((payload_length -1) < 1 || (payload_length -1) >  64)
										{
											log_info("\n+------+------+-------------+----------+---------------+-------------+----------+------+------+");
											log_info("|      |      | Packet Type | Command  | Payload Len   |  APN Name   |   CRC    |      |      |");
											log_info("+------+------+-------------+----------+---------------+------------------------+------+------+");
											log_info("| 0xAA | 0xAB |     0x00    |   0x02   | 0x0001~0x0040 | (1~64 Byte) | (1 Byte) | 0xAB | 0xAA |");
											log_info("+------+------+-------------+----------+---------------+------------------------+------+------+\n");
											log_info("+------+-------------+-------------+----------------+-------------+------+------+\n"
																"| Item | Description | Bytes of Item | Data Content | Data Type   | Unit | Note |\n"
																"+------+-------------+-------------+----------------+-------------+------+------+\n"
																"|  1   | APN Name    | 1~64         | 1~64 Bytes    | ASCII Array |String|      |\n"
																"+------+-------------+-------------+----------------+-------------+------+------+\n");

										}
										else
											NBIOT_SendFunction(payload, payload_type, commandtype,payload_length-1);
									}
									break;
									case 0xff:
									{
										NBIOT_SendFunction(payload, payload_type, commandtype,payload_length-1);
									}
									break;
									default:
									{
										log_info("Command error: For payload type 0x00, only commands 0x00, 0x01, 0x02, and 0xFF can be set.");
									}
									break;
								}
							}
							
							if(payload_type == 0x20)
							{
								NBIOT_SendFunction(payload, payload_type, commandtype,payload_length-1);
							}
							if(payload_type == 0x40)
							{
								NBIOT_SendFunction(payload, payload_type, commandtype,payload_length-1);
							}
							if(payload_type == 0xA0)
							{
								if(payload[0] == 0x00 || payload[0] == 0x01)
								{
									if((payload_length-1) == 1)
										NBIOT_SendFunction(payload, payload_type, commandtype,payload_length-1);
									else
									{
										log_info("Payload data error.");
										log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
										log_info("|Item| Description |Bytes of Item| Data Content   | Data Type | Unit |       Note     |");
										log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
										log_info("|  1 | On/Off      |      1      |     0xXX       |   UINT8   |      | 0x00: Off      |");
										log_info("|    |             |             |                |           |      | 0x01: On       |");
										log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
									}
									
								}
								else
								{
									log_info("\nPayload data error.");
									log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
									log_info("|Item| Description |Bytes of Item| Data Content   | Data Type | Unit |       Note     |");
									log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
									log_info("|  1 | On/Off      |      1      |     0xXX       |   UINT8   |      | 0x00: Off      |");
									log_info("|    |             |             |                |           |      | 0x01: On       |");
									log_info("+----+-------------+-------------+----------------+-----------+------+----------------+");
								}
							}
						}
						
					}
					else
					{
						printf("\n");
						NBIOT_SendFunction(NULL, payload_type, commandtype,0);
					}
				}
				else
				{
					log_info("Packet Type Error.");
				}
    } 
		else 
		{
			log_info("\n|-----------------------------------------------------------------------------------|");
			log_info("| Usage: ATcommand <Packet Type> <command> <payload data>                           |");
			log_info("| All values should be provided in hexadecimal format.                              |");
			log_info("| For Packet Types 0x00, 0x20, or 0xA0, you must also provide payload data.         |");
			log_info("| Example:                                                                          |");
			log_info("| ATcommand 00 00 2010   (Packet Type: 0x00, Command: 0x00, Payload: 0x20 0x10)     |");
			log_info("| ATcommand 20 02 7EA003 (Packet Type: 0x20, Command: 0x02, Payload: 0x7E 0xA0 0x03)|");
			log_info("| ATcommand 08 00        (Packet Type: 0x08, Command: 0x00, Payload: NULL)          |" );
			log_info("|-----------------------------------------------------------------------------------|");

		}
   
}

void printAllCommands(void) 
{
		uint8_t i=0,j=0;
		log_info("\n|-----------------------------------------------------------------------------------|");
    for (i = 0; i < 7; i++) 
	  {
				const PacketTypeDefinition *packet = &packet_types[i];
        for (j = 0; j < packet->command_count; ++j) 
			  {
					 const CommandDefinition *cmd = &packet->commands[j];
				 	 log_info("| NBCommand %02X %02X [ %s ]", packet->packet_type, cmd->command, cmd->note);
        }
    }
		log_info("|-----------------------------------------------------------------------------------|");
}
void NBIOT_flag_based_time_counting_funtion(void)
{
	double hoursElapsed;
	uint64_t sendbusyflagend;
	uint64_t uart3Initializationend,CFUN_flag_StartTimeout;
		//檢查uart3 的狀態並逕行相應處理
	if (NBIOT_State != NB_START_HEADER || uart_done_flag3_pending != 0) 
	{
		if(UART3Initializationflag == 0)
		{
			UART3InitializationSTART = (u32)now_time + RTC_CNT;
			UART3Initializationflag = 1;
		}
		else
		{
			uart3Initializationend  = (u32)now_time + RTC_CNT;
		}
		hoursElapsed = difftime(uart3Initializationend, UART3InitializationSTART) / 3.0;//3sec 
		if(hoursElapsed >= 1.0)
		{
			
			printf("UART3 IRQ handler state or uart_done_flag3_pending error!\n");
			NBIOT_State = NB_START_HEADER;
			UART3Initializationflag = 0;
			uart_done_flag3_pending = 0;
			UART3InitializationSTART = 0;
			USART_ClearITPendingBit(USART3, USART_INT_RDNE); 
			
		}
	}
	else if(NBIOT_State == NB_START_HEADER && uart_done_flag3_pending == 0)
	{
			UART3Initializationflag = 0;
			UART3InitializationSTART = 0;
	}	      	
	if (sendels61busyflag == 1) 
	{
		sendbusyflagend = (u32)now_time + RTC_CNT;
		hoursElapsed = difftime(sendbusyflagend, sendels61busyflagstart) / (sendbusytime * 10.0);//3min
		if(hoursElapsed >= 1.0)
		{			
			printf("send NBIOT busy queue error\n\r");
			sendels61busyflag = 0;
			memset(lastCommand.Commandbuffer,0,COMMAND_LENGTH);
			lastCommand.Retry_count=0;
			sendels61busyflagstart = (u32)now_time + RTC_CNT;
		}
		
	}
	if(NBIOT_SEND_WAIT_RESPONSE_FLAG)
	{
		NBIOT_SEND_WAIT_RESPONSE_TIMEOUT++;
		if(NBIOT_SEND_WAIT_RESPONSE_TIMEOUT > 185)
		{ 
			log_info("Sending command to NB-IoT no respone.\nReset device...");
			log_info("-----------------------------------------------------------------------------------");
			NBIOT_SEND_WAIT_RESPONSE_TIMEOUT = 0;
			if(NBIOT_COMMAND_RESET_FLAG == NBIOT_COMMAND_RESET_IDLE)
				NBIOT_COMMAND_RESET_FLAG = NBIOT_COMMAND_RESET_START;
			if(NBIOT_COMMAND_RESET_FLAG == NBIOT_COMMAND_RESET_START)
			{
				NBIOT_SendFunction(NULL,0x10,0x00,0);
			}
			else
			{
				udf_NBIOT_Bootup();
				Hardware4GResetCount++;
				if(Hardware4GResetCount > 2)
				{
						printf("Hardware4GResetCount > 2 Reset\r\n");
						NVIC_SystemReset();
				}
			}
		}
		if(NBIOT_COMMAND_RESET_FLAG == NBIOT_COMMAND_RESET_START && NBIOT_SEND_WAIT_RESPONSE_TIMEOUT > 30)
		{
			NBIOT_COMMAND_RESET_FLAG = NBIOT_COMMAND_RESET_END;
			NBIOT_SEND_WAIT_RESPONSE_TIMEOUT = 0;
			udf_NBIOT_Bootup();
			Hardware4GResetCount++;
			
		}
	}
	else if(NBIOTBootSteps == INITSTATUS)
	{
		NBIOT_INIT_START_TIMEOUT++;
		if(NBIOT_INIT_START_TIMEOUT >= 30)
		{
				log_info("NBIOT initialization failed, command reset module.");
				NBIOT_SEND_WAIT_RESPONSE_FLAG = 1;
			  NBIOT_COMMAND_RESET_FLAG = NBIOT_COMMAND_RESET_START;
				NBIOT_SEND_WAIT_RESPONSE_TIMEOUT = 185;
				NBIOT_INIT_START_TIMEOUT = 0;
		}
	}
	if(NBIOTReady != STATUS_4G_Ready)
	{
		NBIOTReady_Timeout++;
		if(NBIOTReady_Timeout >= 600)
		{
			printf("NBIOT startup process exceeds ten minutes, reset the module.");
			NVIC_SystemReset();
		}
	}
	else
	{
		NBIOTReady_Timeout = 0;
	}
	if(CFUN_flag_StartTime != 0)
	{
		CFUN_flag_StartTimeout = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(CFUN_flag_StartTimeout, CFUN_flag_StartTime) / 3700;
		if(hoursElapsed >= 1.0)
		{
			printf("4G connection has issues. Reset.");
			NBIOT_SendFunction(NULL,0x10,0x00,0);
			CFUN_flag_StartTime = 0;		
		}
	}

	if(NB_Transmit_Fail_Flag)
	{
		NB_Transmit_Fail_RetryCount++;
		if(NB_Transmit_Fail_RetryCount > 2)//2sec 
		{
			lastCommand.Retry_count++;
			if(lastCommand.Retry_count < 5)
			{
				log_info("Sending Timeout,Retrying %d count ",lastCommand.Retry_count);
				if(lastCommand.Commandbuffer[11+lastCommand.Commandbuffer[11]+1] == 0x02)
				{
					log_info("register start reset");
					registartimestart = (u32)now_time + RTC_CNT;
				}
				else if(QUERY_COMMAND_POLLING == START_QUERY_POLLING && lastCommand.Commandbuffer[11+lastCommand.Commandbuffer[11]+1] == 0x28)
				{
					log_info("Periodic Query For Server Command Failed, Retrying.");
					QUERY_COMMAND_COUNT = 0;
				}
				sendels61busyflag = 1;
				NBIOT_SendFunction(lastCommand.Commandbuffer,0x20,0x00,lastCommand.Command_length);
			}
			else
			{
				log_info("Sending Timeout, exceeded retry limit: %d", lastCommand.Retry_count);
				NBIOTBootSteps = INITSTATUS;
				NBIOT_SendFunction(NULL,0x10,0x00,0);
				lastCommand.Retry_count = 0;
			}
			NB_Transmit_Fail_Flag = 0;
			NB_Transmit_Fail_RetryCount = 0;
		}
		
	}

	if(NBIOTReady == STATUS_4G_Ready && MAA_flag == STATUS_REGISTRATION_COMPLETE)
	{
		QUERY_COMMAND_POLLING = START_QUERY_POLLING; 	
	}
	else
	{
		QUERY_COMMAND_POLLING = STOP_QUERY_POLLING; 
	}
	if(QUERY_COMMAND_POLLING == START_QUERY_POLLING)
	{
		QUERY_COMMAND_COUNT++;
		if(QUERY_COMMAND_COUNT > QUERY_COMMAND_TIMEOUT)
		{
			
			udf_Rafael_data(0x0001,0x28,NULL,3,0);
			QUERY_COMMAND_COUNT = 0;
		}
	}

	
}
unsigned char calculate_crc(unsigned char *data, int len) 
{
    unsigned char crc = 0x00;
    int i;
		if(CRCCHECK == OPEN)
		{
			log_info("CRC: ");
			for (i = 0; i < len; i++) 
				printf("%02X ",data[i]);
			printf("\n");
		}
		for (i = 0; i < len; i++) 
		{
        crc ^= data[i];
    }
    return crc;
}
