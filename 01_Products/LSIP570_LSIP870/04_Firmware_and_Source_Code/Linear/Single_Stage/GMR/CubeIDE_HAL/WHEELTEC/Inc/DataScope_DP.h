/*
 * DataScope_DP.h
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */

#ifndef INC_DATASCOPE_DP_H_
#define INC_DATASCOPE_DP_H_

extern unsigned char DataScope_OutPut_Buffer[42];	   //Pending frame buffer
void DataScope_Get_Channel_Data(float Data,unsigned char Channel);    // Write channel data to the pending frame buffer
unsigned char DataScope_Data_Generate(unsigned char Channel_Number);  // Generate the transmit frame

#endif /* INC_DATASCOPE_DP_H_ */
