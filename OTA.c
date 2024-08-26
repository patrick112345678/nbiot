#include "at32f4xx.h"
#include "OTA.h"
#include "main.h"
#include "uart.h"
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

void FW_MD5Generation(unsigned char *rawDataTXT, uint32_t rawDataLength, uint8_t initialFlag);
MD5ctx_stt MD5Context; // The MD5 context
unsigned char FWMD5generation[CRL_MD5_SIZE] = {0}, FWblocksStatus[512] = {0};
uint64_t OTA_STARTTIME,OTA_FCtype_STARTTIME;
_OTASTART OTASTART = OTA_NOT_STARTED;
uint32_t OTA_totalPackets = 0; 
uint32_t ota_current_packet = 0;
char OTAPackets[2];
uint32_t wFlashAddr = FLASH_BKP_ADDR;
char OTA_MDK[16];
int OTA_TASK_ID = 0;
#define OTA_LM 3
#define OTA_Broadcast_RM 2
#define OTA_Alone_RM 1
#define OTA_NO_ONE 0
uint8_t OTA_Role = OTA_NO_ONE;
int finalOtaPacketLength = 0;
uint64_t OTA_CHECK_RT581_IDLE_StartTime;
uint64_t OTA_SENDRT581_FlashCommand_Retry_StartTime;
uint64_t OTA_Erase_StartTime;
uint32_t  current_OTA_package = 1;
uint8_t OTADEBUG = CLOSE;
uint8_t OTAFAIL = 0;
uint8_t OTA_C0COMMAND = 1;
uint8_t CRCCHECK = CLOSE;
uint8_t OTA_RetrySec = 30;
uint8_t OTATIMEOUT = 6; 
uint8_t RT581_UNRESPOND_COUNT = 0;
uint64_t OTA_DelayReset;
void OTA_RetryCommand(void)
{
	unsigned char ReadOTAflashbuff[1030];
	uint64_t OTA_FCtype_ENDTIME,OTA_ENDTTIME,OTA_CHECK_RT581_IDLE_EndTime,OTA_SENDRT581_FlashCommand_Retry_EndTime,OTA_Erase_EndTime,OTA_ResetEnd;
	double hoursElapsed;
	char check_ota[1]={0};
	if(OTASTART == OTA_DOWNLOAD)
	{
		OTA_FCtype_ENDTIME = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(OTA_FCtype_ENDTIME, OTA_FCtype_STARTTIME) / (OTA_RetrySec);//30sec
		if(hoursElapsed >= 1.0)
		{
			log_info("Retry FC Command");
			OTA_FCtype_STARTTIME = (uint64_t)now_time + RTC_CNT;
			udf_Rafael_data(OTA_TASK_ID,0xFC,OTAPackets,3,2);
		}
	}
	if(OTASTART >= OTA_START)
	{
		OTA_ENDTTIME = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(OTA_ENDTTIME, OTA_STARTTIME) / (OTATIMEOUT*3600);//4hr
		if(hoursElapsed >= 1.0)
		{
			log_info("OTA action timeout");
			OTASTART = OTA_NOT_STARTED;
		}
	}
	if(OTASTART == OTA_CHECK_RT581_IDLE && OTA_Role != OTA_LM)
	{
		OTA_CHECK_RT581_IDLE_EndTime = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(OTA_CHECK_RT581_IDLE_EndTime, OTA_CHECK_RT581_IDLE_StartTime) / (60);//60hr
		if(hoursElapsed >= 1.0)
		{
			log_info("Retry OTA Check RT581 IDLE");
			OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			send_Rafael_command(check_ota, 0xC0, 0);
		}
	}
	else if(OTASTART == OTA_CHECK_RT581_IDLE && OTA_Role == OTA_LM)
	{
		OTA_ResetEnd = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(OTA_ResetEnd, OTA_DelayReset) / (60);
		if(hoursElapsed >= 1.0)
		{
			FLASH_Unlock();
			FLASH_ErasePage(APP_UPGRADE_FLAG_ADDR);
			FLASH_ProgramWord(APP_UPGRADE_FLAG_ADDR, APP_UPGRADE_FLAG);
			FLASH_Lock();
			Delay2(100);
			NVIC_SystemReset(); // Software Reset
		}
	}
	if(OTASTART == OTA_ERASE)
	{
		OTA_Erase_EndTime = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(OTA_Erase_EndTime, OTA_Erase_StartTime) / (30);//60hr
		if(hoursElapsed >= 1.0)
		{
			log_info("Retry Erase RT581 flash");
			OTA_Erase_StartTime = (uint64_t)now_time + RTC_CNT;
			send_Rafael_command(check_ota, 0xC2, 0);
		}
	}
	if(OTASTART == OTA_INSTALL)
	{
		OTA_SENDRT581_FlashCommand_Retry_EndTime = (uint64_t)now_time + RTC_CNT;
		hoursElapsed = difftime(OTA_SENDRT581_FlashCommand_Retry_EndTime, OTA_SENDRT581_FlashCommand_Retry_StartTime) / 10;
		if(hoursElapsed >= 1.0)
		{
			RT581_UNRESPOND_COUNT++;
			log_info("Resend the OTA flash command to the RT581");
			OTA_SENDRT581_FlashCommand_Retry_StartTime = (uint64_t)now_time + RTC_CNT;
			if(RT581_UNRESPOND_COUNT > 3)
			{
				RT581_UNRESPOND_COUNT = 0;
				log_info("RT581 NO Respond.\nRT581 RESTART.");
				RFSTART();
				OTA_SENDRT581_FlashCommand_Retry_StartTime = (uint64_t)now_time + RTC_CNT + 100;
			}
			wFlashAddr = FLASH_BKP_ADDR + 1024 * ota_current_packet;
			if(ota_current_packet == (OTA_totalPackets - 1))
			{
				ReadFlashData_Word(wFlashAddr, ReadOTAflashbuff, finalOtaPacketLength);
				send_OTARafael_command((char *)ReadOTAflashbuff,finalOtaPacketLength);
			}
			else
			{
				ReadFlashData_Word(wFlashAddr, ReadOTAflashbuff, 1024);
				send_OTARafael_command((char *)ReadOTAflashbuff,1024);
			}
		}
	}

}
void OTA_Action(void)
{
	if(OTASTART >= OTA_START)
	{
		OTA_RetryCommand();
		if(OTASTART >= OTA_CHECK_RT581_IDLE)
			OTA_function();
	}
}
void send_OTARafael_command(char *command_data,u16 command_len)
{
	char Rafael_data[1500],recv_c;
	int i = 0,Rafael_datalen = 0,len = 0;
	
	//total len
	Rafael_datalen = command_len + 10; 
	
	//header
	Rafael_data[0] = 0x93;
	
	//Rafael_data[1] = 0x00;

	Rafael_data[1] = (Rafael_datalen)/256;
	Rafael_data[2] = (Rafael_datalen)%256;
	
	//Rafael type
	Rafael_data[3] = 0xC3;

	//current_packet
	Rafael_data[4] = (uint8_t)(ota_current_packet >> 24);  
	Rafael_data[5] = (uint8_t)(ota_current_packet >> 16);  
	Rafael_data[6] = (uint8_t)(ota_current_packet >> 8);   
	Rafael_data[7] = (uint8_t)(ota_current_packet); 
	
	//segments_size
	Rafael_data[8] = 0x04;
	Rafael_data[9] = 0x00;
	
	//packet_lens
	Rafael_data[10] = command_len / 256;
	Rafael_data[11] = command_len % 256;

	for(i = 0; i < command_len; i++)
		Rafael_data[i+12] = command_data[i];
	len = 12 + command_len;
	
	Rafael_data[len] = calculate_checksum((char *)&Rafael_data[0],len);
	
	
	
	IWDG_ReloadCounter();
	if(OTADEBUG == OPEN)
	{
		printf("send OTA command \n");
		for(i=0;i<=len;i++)
		{
			printf("%02X ",Rafael_data[i]);
			
		}
		printf("\n");
	}
	for(i=0;i<=len;i++)
	{
		recv_c=Rafael_data[i];
		USART_SendData(UART7, recv_c);
		while(!(UART7->STS & USART_FLAG_TXE));
	}
	memset(Rafael_data, 0, sizeof(Rafael_data));
	
}


void OTA_SEND_RT581_Action(void)
{
	char check_ota[1]={0};
	unsigned char ReadOTAflashbuff[1030];
	if(ota_current_packet == (OTA_totalPackets - 1))
	{
		OTA_SENDRT581_FlashCommand_Retry_StartTime = (uint64_t)now_time + RTC_CNT;
		log_info("transmitted up to the last packet");
		wFlashAddr = FLASH_BKP_ADDR + 1024 * ota_current_packet;
		log_info("Flash read from address : %d",wFlashAddr);	
		ReadFlashData_Word(wFlashAddr, ReadOTAflashbuff, finalOtaPacketLength);
		printf("\n");
		

		send_OTARafael_command((char *)ReadOTAflashbuff,finalOtaPacketLength);
	}
	else if(ota_current_packet == OTA_totalPackets)
	{
		send_Rafael_command(check_ota, 0xC4, 0);
		OTASTART = OTA_COMPLETE;			
		ota_current_packet = 0;
	}
	else
	{		
		OTA_SENDRT581_FlashCommand_Retry_StartTime = (uint64_t)now_time + RTC_CNT;
		OTASTART = OTA_INSTALL;
		log_info("Sent OTA data up to packet number: %d", ota_current_packet);
		wFlashAddr = FLASH_BKP_ADDR + 1024 * ota_current_packet;
		log_info("Flash read from address : %d",wFlashAddr);	
		ReadFlashData_Word(wFlashAddr, ReadOTAflashbuff, 1024);
		printf("\n");
		send_OTARafael_command((char *)ReadOTAflashbuff,1024);
		Delay2(100);
		
	}
}
void OTA_function(void)
{
	char check_ota[1]={0};
	if(OTASTART == OTA_CHECK_RT581_IDLE)
	{
//		if(OTA_Role == OTA_LM)
//		{
//			OTA_DelayReset = (uint64_t)now_time + RTC_CNT;			
//		}
		if(OTA_Role != OTA_LM)
		{
//			OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			if(OTA_C0COMMAND == 1)
			{
				send_Rafael_command(check_ota, 0xC0, 0);
				OTA_C0COMMAND = 2;
			}
		}
	}
	
}
void Check_OTA_state(int recvbuf)
{
	char erase_rt581[1]={0};
	switch(recvbuf)
	{
		case 0x10:
		{
			if(OTASTART ==  OTA_NOT_STARTED && OTA_Role == OTA_NO_ONE)
				log_info("OTA IDLE.");	
			else
			{
				log_info("OTA IDLE. OTA RT581 Flash erase start");	
				OTA_Erase_StartTime = (uint64_t)now_time + RTC_CNT;
				send_Rafael_command(erase_rt581, 0xC2, 0);
			}
			
		}
		break;
		case 0x11:
		{
			if(OTASTART ==  OTA_NOT_STARTED && OTA_Role == OTA_NO_ONE)
				log_info("OTA DATA SENDING.");
			else
			{
				log_info("OTA DATA SENDING.");
				OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			}
		}
		break;
		case 0x12:
		{
			if(OTASTART ==  OTA_NOT_STARTED && OTA_Role == OTA_NO_ONE)
				log_info("OTA DATA RECEIVING.");
			else
			{
				log_info("OTA DATA RECEIVING.");
				OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			}
		}
		break;
		case 0x13:
		{
			if(OTASTART ==  OTA_NOT_STARTED && OTA_Role == OTA_NO_ONE)
				log_info("OTA UNICASE RECEIVING.");
			else
			{
				log_info("OTA UNICASE RECEIVING.");
				OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			}
		}
		break;
		case 0x14:
		{
			if(OTASTART ==  OTA_NOT_STARTED && OTA_Role == OTA_NO_ONE)
				log_info("OTA_REQUEST_SENDING.");
			else
			{
				log_info("OTA_REQUEST_SENDING.");
				OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			}
		}
		break;
		case 0x15:
		{
			if(OTASTART ==  OTA_NOT_STARTED && OTA_Role == OTA_NO_ONE)
				log_info("OTA DONE.");
			else
			{
				log_info("OTA DONE.");
				OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			}
		}
		break;
		case 0x16:
		{
			if(OTASTART ==  OTA_NOT_STARTED && OTA_Role == OTA_NO_ONE)
				log_info("OTA REBOOT.");
			else
			{
				log_info("OTA REBOOT.");
				OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
			}
		}
		break;
		default:
		
		break;
		
	}

}
void OTA_SaveFlash(unsigned char *recvbuf)
{
	uint8_t ipv6_len,ota_md5_flag;
	uint8_t OTA_DATA_BYTE,ipv6check;
	uint32_t otaPackets;
	int ota_len = 0;
	int i = 0;
	char checkmd5[1];
	bool eraseSuccessful;
	ipv6_len = recvbuf[11];
	OTA_TASK_ID = recvbuf[ipv6_len + 13]*256 + recvbuf[ipv6_len + 14];
	for(i = 12; i < 12 + recvbuf[11]; i++)
	{
		if(recvbuf[i] == ipv6_output[i-12])
		{
			ipv6check++;
		}
	}
	
	
	///// OTA START ///////
	if(recvbuf[ipv6_len + 12]  == 0xEF || recvbuf[ipv6_len + 12]  == 0xFE || recvbuf[ipv6_len + 12]  == 0xFD)
	{
		OTA_STARTTIME = (uint64_t)now_time + RTC_CNT;
		OTASTART = OTA_START;
		log_info("OTA_MDK:");
		for(i =	0;  i < 16; i++)
		{
			OTA_MDK[i] = recvbuf[ipv6_len + 15  + i];
			printf("%02X ",OTA_MDK[i]);
		}
		printf("\n");
		OTAPackets[0]= 0x00;
		OTAPackets[1]= 0x01;
		OTA_FCtype_STARTTIME = (uint64_t)now_time + RTC_CNT;
		OTASTART = OTA_DOWNLOAD;
		udf_Rafael_data(OTA_TASK_ID,0xFC,OTAPackets,3,2);
	}
	
	//// OTA DOWNLOAD //////
	else
	{
		if(OTASTART == OTA_DOWNLOAD)
		{
			OTA_totalPackets = recvbuf[ipv6_len + 17]; 
			OTA_DATA_BYTE = ipv6_len + 15;
			otaPackets = (recvbuf[OTA_DATA_BYTE + 3] << 24) | (recvbuf[OTA_DATA_BYTE + 4] << 16) | (recvbuf[OTA_DATA_BYTE + 5] << 8) | recvbuf[OTA_DATA_BYTE + 6];
			
			if(OTAPackets[0]*256 + OTAPackets[1] == otaPackets)
			{
				if(otaPackets < OTA_totalPackets)
					log_info("Save OTA data up to packet number: %d", otaPackets);
				else
					log_info("transmitted up to the last packet");
					
				if(otaPackets == 1)
				{
					ota_md5_flag = 0;
				}
				else if(otaPackets == OTA_totalPackets)
				{
					ota_md5_flag = 2;
				}
				else
					ota_md5_flag = 1;
				//first buffer
				if(otaPackets == 1)
				{
					//Reset md5
					memset(FWMD5generation, 0, sizeof(FWMD5generation));
					
					current_OTA_package = 1;
					eraseSuccessful = EraseFlashAndRetry(FLASH_BKP_ADDR, 240, 2048, 3); 
					if (!eraseSuccessful) 
					{
						log_info("Failed to erase flash after retries");
						checkmd5[0] = 2;
						udf_Rafael_data(OTA_TASK_ID,0xFB,checkmd5,3,1); 
						OTASTART = OTA_NOT_STARTED;
						OTA_Role = OTA_NO_ONE;
					}
					else
					{
						wFlashAddr = FLASH_BKP_ADDR;
						ota_len = (recvbuf[OTA_DATA_BYTE + 7] *256 + recvbuf[OTA_DATA_BYTE + 8]);
						log_info("ota_len = %d",ota_len);
						
						//md5 
						FW_MD5Generation(&recvbuf[OTA_DATA_BYTE + 9], ota_len, ota_md5_flag);
						
										
						//write flash
						log_info("flash save to: %d",wFlashAddr);
						WriteFlashData_Word(wFlashAddr, &recvbuf[OTA_DATA_BYTE + 9] ,ota_len);
						OTAPackets[0]= 0x00;
						OTAPackets[1]= 0x02;
						OTA_FCtype_STARTTIME = (uint64_t)now_time + RTC_CNT;
						udf_Rafael_data(OTA_TASK_ID,0xFC,OTAPackets,3,2);
					}
				}
				else
				{		
					ota_current_packet++;
					current_OTA_package = otaPackets;
					OTAPackets[0] = (otaPackets+1)/256;
					OTAPackets[1] = (otaPackets+1)%256;
					ota_len = (recvbuf[OTA_DATA_BYTE + 7] *256 + recvbuf[OTA_DATA_BYTE + 8]);
					log_info("ota_len = %d",ota_len);
					//md5 
					FW_MD5Generation(&recvbuf[OTA_DATA_BYTE + 9], ota_len, ota_md5_flag);	
					
					
					//write flash
					wFlashAddr = FLASH_BKP_ADDR + 1024 * (otaPackets-1) ;
					log_info("flash save to: %d",wFlashAddr);
					WriteFlashData_Word(wFlashAddr, &recvbuf[OTA_DATA_BYTE + 9] ,ota_len);
					//last buffer
					if(otaPackets == OTA_totalPackets)
					{
						OTASTART = OTA_VERIFY;
						finalOtaPacketLength = ota_len;
						//check md5
						log_info("FWMD5generation:");
						for(i = 0; i< 16; i++)
						{
							printf("%02X ",FWMD5generation[i]);
						}
						printf("\n");
						if (memcmp(OTA_MDK, FWMD5generation, 16) == 0)
						{
							OTA_CHECK_RT581_IDLE_StartTime = (uint64_t)now_time + RTC_CNT;
							OTASTART = OTA_CHECK_RT581_IDLE;
							checkmd5[0] = 1;
							udf_Rafael_data(OTA_TASK_ID,0xFB,checkmd5,3,1);
							OTAPackets[0]= 0x00;
							OTAPackets[1]= 0x01;
							Delay2(200);
							checkmd5[0] = 0;
							udf_Rafael_data(OTA_TASK_ID,0xFA,checkmd5,3,1);
							if(OTA_Role == OTA_LM)
							{
								OTA_DelayReset = (uint64_t)now_time + RTC_CNT;		
//								// receieve new code write flag
//								FLASH_Unlock();
//								FLASH_ErasePage(APP_UPGRADE_FLAG_ADDR);
//								FLASH_ProgramWord(APP_UPGRADE_FLAG_ADDR, APP_UPGRADE_FLAG);
//								FLASH_Lock();
//								Delay2(100);
//								NVIC_SystemReset(); // Software Reset
							}
						}
						else 
						{
							OTASTART = OTA_VERIFY_FAIL;
							checkmd5[0] = 0;
							OTAPackets[0]= 0x00;
							OTAPackets[1]= 0x01;
							udf_Rafael_data(OTA_TASK_ID,0xFB,checkmd5,3,1);
							Delay2(200);
							//retry ota
							udf_Rafael_data(OTA_TASK_ID,0xFC,OTAPackets,3,2);
						}
					}
					else
					{
						OTA_FCtype_STARTTIME = (uint64_t)now_time + RTC_CNT;
						udf_Rafael_data(OTA_TASK_ID,0xFC,OTAPackets,3,2);
					}
				}
			}
			else
			{
				log_info("OTA packet count error, resending");
				udf_Rafael_data(OTA_TASK_ID,0xFC,OTAPackets,3,2);
			}
		}
	}


	
}
bool EraseFlashAndRetry(uint32_t startAddress, uint32_t numPages, uint32_t pageSize, int maxRetries) 
{
    while (maxRetries-- > 0) 
		{
        if (EraseFlashPages(startAddress, numPages, pageSize)) 
				{
            log_info("Erase successful after %d retries", maxRetries);
            return true;
        }
        log_info("Erase retry... %d retries left", maxRetries);
        Delay2(100);
    }
    log_info("Erase ultimately failed after retries");
    return false;
}
bool EraseFlashPages(uint32_t startAddress, uint32_t numPages, uint32_t pageSize) 
{
    uint32_t currentAddress = startAddress;
		int i = 0;
		FLASH_Unlock();
    for (i = 0; i < numPages; i++) 
		{
        FLASH_Status eraseStatus = FLASH_ErasePage(currentAddress);
        if (eraseStatus != FLASH_PRC_DONE) 
				{
            log_info("Erase failed at address: %d with status: %d", currentAddress, eraseStatus);
            return false;  
        }
        currentAddress += pageSize;
				IWDG_ReloadCounter();
    }
    log_info("Erase completed successfully!");
		FLASH_Lock();
    return true;  
}

void FW_MD5Generation(unsigned char *rawDataTXT, uint32_t rawDataLength, uint8_t initialFlag)
{	
	int32_t outSize, retval;
	uint16_t i = 0, MD5appendLen = 0;
	#if DEBUG_SWITCH
	char strbuf[50] = {0};
	#endif
	//udf_printf("/////in FW_MD5Generation()/////\n\r");
	
	// Initialize Context Flag with default value
	MD5Context.mFlags = E_HASH_DEFAULT;
	// Set the required digest size to be of 16 bytes (the maximum allowed by MD5)
	MD5Context.mTagSize = CRL_MD5_SIZE;
	#if DEBUG_SWITCH 

	// call init function
	sprintf(strbuf, "initialFlag = %02d\n\r", initialFlag);
	udf_printf(strbuf);
	#endif
	if(initialFlag == 0){/*MD5 TEST*///for the first block initial		
	//	udf_printf("MD5_Init()\n\r");
		retval = MD5_Init(&MD5Context);
		if (retval != HASH_SUCCESS){
	//		udf_printf("MD5_Init ERROR!!!\n\r");
			while(1){}
		}
	}
	
	// Loop to perform four calls to MD5_Append, each processing 256 bytes
	//udf_printf("MD5_Append()\n\r");
	for (i = 0; i < rawDataLength; i += 256)
	{ //Process i bytes of the message. 
		MD5appendLen = ((rawDataLength - i) > 256)? 256 : rawDataLength - i;
		#if DEBUG_SWITCH 
		sprintf(strbuf, "MD5appendLen = %03d\n\r", MD5appendLen);
		udf_printf(strbuf);
		#endif
		retval = MD5_Append(&MD5Context, rawDataTXT + i, MD5appendLen);
		if (retval != HASH_SUCCESS){
		//	udf_printf("MD5_Append ERROR!!!\n\r");
			while(1){}
		}
	}
	
	if(initialFlag == 2){/*MD5 TEST*///Generate the message digest
		//udf_printf("MD5_Finish()\n\r");
		retval = MD5_Finish(&MD5Context, FWMD5generation, &outSize);
		if (retval != HASH_SUCCESS){
		//	udf_printf("MD5_Finish ERROR!!!\n\r");
			while(1){}
		}
	}
}


