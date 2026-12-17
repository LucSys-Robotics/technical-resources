#include "ioi2c.h"
#include "sys.h"
#include "delay.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
/**************************Implementation********************************************
*Prototype: void IIC_Init(void)
*Function: initialize the I2C interface pins
*******************************************************************************/
void IIC_Init(void)
{			
	RCC->APB2ENR|=1<<3;//Enable the PORTB peripheral clock first 							 
	GPIOB->CRH&=0XFFFFFF00;//PB8/9 push-pull outputs 
	GPIOB->CRH|=0X00000033;	   
}

/**************************Implementation********************************************
*Prototype: void IIC_Start(void)
*Function: generate an I2C START condition
*******************************************************************************/
int IIC_Start(void)
{
	SDA_OUT();     //Set SDA as output
	IIC_SDA=1;
	if(!READ_SDA)return 0;	
	IIC_SCL=1;
	delay_us(1);
 	IIC_SDA=0;//START:when CLK is high,DATA change form high to low 
	if(READ_SDA)return 0;
	delay_us(1);
	IIC_SCL=0;//Hold the I2C bus for data transmission or reception 
	return 1;
}

/**************************Implementation********************************************
*Prototype: void IIC_Stop(void)
*Function: generate an I2C STOP condition
*******************************************************************************/	  
void IIC_Stop(void)
{
	SDA_OUT();//Set SDA as output
	IIC_SCL=0;
	IIC_SDA=0;//STOP:when CLK is high DATA change form low to high
 	delay_us(1);
	IIC_SCL=1; 
	IIC_SDA=1;//Send the I2C STOP condition
	delay_us(1);							   	
}

/**************************Implementation********************************************
*Prototype: u8 IIC_Wait_Ack(void)
*Function: wait for acknowledgment 
//Returns: 1 = acknowledgment failed
//        0 = acknowledgment received
*******************************************************************************/
int IIC_Wait_Ack(void)
{
	u8 ucErrTime=0;
	SDA_IN();      //Set SDA as input  
	IIC_SDA=1;
	delay_us(1);	   
	IIC_SCL=1;
	delay_us(1);	 
	while(READ_SDA)
	{
		ucErrTime++;
		if(ucErrTime>50)
		{
			IIC_Stop();
			return 0;
		}
	  delay_us(1);
	}
	IIC_SCL=0;//Drive the clock low 	   
	return 1;  
} 

/**************************Implementation********************************************
*Prototype: void IIC_Ack(void)
*Function: generate ACK
*******************************************************************************/
void IIC_Ack(void)
{
	IIC_SCL=0;
	SDA_OUT();
	IIC_SDA=0;
	delay_us(1);
	IIC_SCL=1;
	delay_us(1);
	IIC_SCL=0;
}
	
/**************************Implementation********************************************
*Prototype: void IIC_NAck(void)
*Function: generate NACK
*******************************************************************************/	    
void IIC_NAck(void)
{
	IIC_SCL=0;
	SDA_OUT();
	IIC_SDA=1;
	delay_us(1);
	IIC_SCL=1;
	delay_us(1);
	IIC_SCL=0;
}
/**************************Implementation********************************************
*Prototype: void IIC_Send_Byte(u8 txd)
*Function: transmit one byte over I2C
*******************************************************************************/		  
void IIC_Send_Byte(u8 txd)
{                        
    u8 t;   
	SDA_OUT(); 	    
    IIC_SCL=0;//Drive the clock low to start data transfer
    for(t=0;t<8;t++)
    {              
        IIC_SDA=(txd&0x80)>>7;
        txd<<=1; 	  
		delay_us(1);   
		IIC_SCL=1;
		delay_us(1); 
		IIC_SCL=0;	
		delay_us(1);
    }	 
} 	 
  
/**************************Implementation********************************************
*Prototype: bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t data)
*Function:		
*******************************************************************************/
int i2cWrite(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *data)
{
		int i;
    if (!IIC_Start())
        return 1;
    IIC_Send_Byte(addr << 1 );
    if (!IIC_Wait_Ack()) {
        IIC_Stop();
        return 1;
    }
    IIC_Send_Byte(reg);
    IIC_Wait_Ack();
		for (i = 0; i < len; i++) {
        IIC_Send_Byte(data[i]);
        if (!IIC_Wait_Ack()) {
            IIC_Stop();
            return 0;
        }
    }
    IIC_Stop();
    return 0;
}
/**************************Implementation********************************************
*Prototype: bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t data)
*Function:		
*******************************************************************************/
int i2cRead(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf)
{
    if (!IIC_Start())
        return 1;
    IIC_Send_Byte(addr << 1);
    if (!IIC_Wait_Ack()) {
        IIC_Stop();
        return 1;
    }
    IIC_Send_Byte(reg);
    IIC_Wait_Ack();
    IIC_Start();
    IIC_Send_Byte((addr << 1)+1);
    IIC_Wait_Ack();
    while (len) {
        if (len == 1)
            *buf = IIC_Read_Byte(0);
        else
            *buf = IIC_Read_Byte(1);
        buf++;
        len--;
    }
    IIC_Stop();
    return 0;
}


/**************************Implementation********************************************
*Prototype: u8 IIC_Read_Byte(unsigned char ack)
*Function: read one byte; ack=1 sends ACK, ack=0 sends NACK 
*******************************************************************************/  
u8 IIC_Read_Byte(unsigned char ack)
{
	unsigned char i,receive=0;
	SDA_IN();//Set SDA as input
    for(i=0;i<8;i++ )
	{
        IIC_SCL=0; 
        delay_us(2);
		IIC_SCL=1;
        receive<<=1;
        if(READ_SDA)receive++;   
		delay_us(2); 
    }					 
    if (ack)
        IIC_Ack(); //Send ACK 
    else
        IIC_NAck();//Send NACK  
    return receive;
}

/**************************Implementation********************************************
*Prototype: unsigned char I2C_ReadOneByte(unsigned char I2C_Addr,unsigned char addr)
*Function: read one register from the specified device
I2C_Addr: target device address
		addr: register address
Returns: value read
*******************************************************************************/ 
unsigned char I2C_ReadOneByte(unsigned char I2C_Addr,unsigned char addr)
{
	unsigned char res=0;
	
	IIC_Start();	
	IIC_Send_Byte(I2C_Addr);	   //Send the write command
	res++;
	IIC_Wait_Ack();
	IIC_Send_Byte(addr); res++;  //Send the address
	IIC_Wait_Ack();	  
	//IIC_Stop(); // Generate a STOP condition	
	IIC_Start();
	IIC_Send_Byte(I2C_Addr+1); res++;          //Enter receive mode			   
	IIC_Wait_Ack();
	res=IIC_Read_Byte(0);	   
    IIC_Stop();//Generate a STOP condition

	return res;
}


/**************************Implementation********************************************
*Prototype: u8 IICreadBytes(u8 dev, u8 reg, u8 length, u8 *data)
*Function: read length values from the specified device and register
dev: target device address
		reg: register address
		length: number of bytes to read
		*data: destination pointer for received data
Returns: number of bytes read
*******************************************************************************/ 
u8 IICreadBytes(u8 dev, u8 reg, u8 length, u8 *data){
    u8 count = 0;
	
	IIC_Start();
	IIC_Send_Byte(dev);	   //Send the write command
	IIC_Wait_Ack();
	IIC_Send_Byte(reg);   //Send the address
    IIC_Wait_Ack();	  
	IIC_Start();
	IIC_Send_Byte(dev+1);  //Enter receive mode	
	IIC_Wait_Ack();
	
    for(count=0;count<length;count++){
		 
		 if(count!=length-1)data[count]=IIC_Read_Byte(1);  //Read with ACK
		 	else  data[count]=IIC_Read_Byte(0);	 //Send NACK for the last byte
	}
    IIC_Stop();//Generate a STOP condition
    return count;
}

/**************************Implementation********************************************
*Prototype: u8 IICwriteBytes(u8 dev, u8 reg, u8 length, u8* data)
*Function: write multiple bytes to the specified device and register
dev: target device address
		reg: register address
		length: number of bytes to write
		*data: start address of transmit data
Returns: success status
*******************************************************************************/ 
u8 IICwriteBytes(u8 dev, u8 reg, u8 length, u8* data){
  
 	u8 count = 0;
	IIC_Start();
	IIC_Send_Byte(dev);	   //Send the write command
	IIC_Wait_Ack();
	IIC_Send_Byte(reg);   //Send the address
    IIC_Wait_Ack();	  
	for(count=0;count<length;count++){
		IIC_Send_Byte(data[count]); 
		IIC_Wait_Ack(); 
	 }
	IIC_Stop();//Generate a STOP condition

    return 1; //status == 0;
}

/**************************Implementation********************************************
*Prototype: u8 IICreadByte(u8 dev, u8 reg, u8 *data)
*Function: read one register from the specified device
dev: target device address
		reg: register address
		*data: destination address for received data
Return 1
*******************************************************************************/ 
u8 IICreadByte(u8 dev, u8 reg, u8 *data){
	*data=I2C_ReadOneByte(dev, reg);
    return 1;
}

/**************************Implementation********************************************
*Prototype: unsigned char IICwriteByte(unsigned char dev, unsigned char reg, unsigned char data)
*Function: write one byte to the specified device and register
dev: target device address
		reg: register address
		data: byte to write
Return 1
*******************************************************************************/ 
unsigned char IICwriteByte(unsigned char dev, unsigned char reg, unsigned char data){
    return IICwriteBytes(dev, reg, 1, &data);
}

/**************************Implementation********************************************
*Prototype: u8 IICwriteBits(u8 dev,u8 reg,u8 bitStart,u8 length,u8 data)
*Function: read-modify-write multiple bits in a register byte
dev: target device address
		reg: register address
		bitStart: first target bit
		length: number of bits
		data: replacement bit values
Return 1 on success 
 		Return 0 on failure
*******************************************************************************/ 
u8 IICwriteBits(u8 dev,u8 reg,u8 bitStart,u8 length,u8 data)
{

    u8 b;
    if (IICreadByte(dev, reg, &b) != 0) {
        u8 mask = (0xFF << (bitStart + 1)) | 0xFF >> ((8 - bitStart) + length - 1);
        data <<= (8 - length);
        data >>= (7 - bitStart);
        b &= mask;
        b |= data;
        return IICwriteByte(dev, reg, b);
    } else {
        return 0;
    }
}

/**************************Implementation********************************************
*Prototype: u8 IICwriteBit(u8 dev, u8 reg, u8 bitNum, u8 data)
*Function: read-modify-write one bit in a register byte
dev: target device address
		reg: register address
		bitNum: target bit number
		data: zero clears the bit; nonzero sets it
Return 1 on success 
 		Return 0 on failure
*******************************************************************************/ 
u8 IICwriteBit(u8 dev, u8 reg, u8 bitNum, u8 data){
    u8 b;
    IICreadByte(dev, reg, &b);
    b = (data != 0) ? (b | (1 << bitNum)) : (b & ~(1 << bitNum));
    return IICwriteByte(dev, reg, b);
}

//------------------End of File----------------------------
