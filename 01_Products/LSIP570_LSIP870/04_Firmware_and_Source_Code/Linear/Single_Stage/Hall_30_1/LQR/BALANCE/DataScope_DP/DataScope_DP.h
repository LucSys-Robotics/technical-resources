  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/

#ifndef __DATA_PRTOCOL_H
#define __DATA_PRTOCOL_H
 
 
extern unsigned char DataScope_OutPut_Buffer[42];	   //Pending frame buffer


void DataScope_Get_Channel_Data(float Data,unsigned char Channel);    // Write channel data to the pending frame buffer

unsigned char DataScope_Data_Generate(unsigned char Channel_Number);  // Generate the transmit frame 
 
 
#endif 



