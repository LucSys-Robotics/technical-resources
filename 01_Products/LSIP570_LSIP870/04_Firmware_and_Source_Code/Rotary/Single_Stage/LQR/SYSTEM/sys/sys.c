#include "sys.h" 
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
//Set the vector-table offset address
//NVIC_VectTab: base address
//Offset: address offset			 
void MY_NVIC_SetVectorTable(u32 NVIC_VectTab, u32 Offset)	 
{ 	   	 
	SCB->VTOR = NVIC_VectTab|(Offset & (u32)0x1FFFFF80);//Set the NVIC vector-table offset register
	//Select whether the vector table is in code memory or RAM
}
//Set the NVIC priority grouping
//NVIC_Group: priority group 0-4 (five groups) 		   
void MY_NVIC_PriorityGroupConfig(u8 NVIC_Group)	 
{ 
	u32 temp,temp1;	  
	temp1=(~NVIC_Group)&0x07;//Extract the low three bits
	temp1<<=8;
	temp=SCB->AIRCR;  //Read the previous configuration
	temp&=0X0000F8FF; //Clear the previous grouping
	temp|=0X05FA0000; //Write the key
	temp|=temp1;	   
	SCB->AIRCR=temp;  //Set the priority grouping	    	  				   
}
//Configure NVIC 
//NVIC_PreemptionPriority: preemption priority
//NVIC_SubPriority: subpriority
//NVIC_Channel: interrupt number
//NVIC_Group: priority group 0-4
//Priority values must fit the selected group to avoid unexpected behavior
//Priority grouping:
//Group 0: 0 preemption bits, 4 subpriority bits
//Group 1: 1 preemption bit, 3 subpriority bits
//Group 2: 2 preemption bits, 2 subpriority bits
//Group 3: 3 preemption bits, 1 subpriority bit
//Group 4: 4 preemption bits, 0 subpriority bits
//Lower NVIC_SubPriority and NVIC_PreemptionPriority numbers have higher priority	   
void MY_NVIC_Init(u8 NVIC_PreemptionPriority,u8 NVIC_SubPriority,u8 NVIC_Channel,u8 NVIC_Group)	 
{ 
	u32 temp;	
	MY_NVIC_PriorityGroupConfig(NVIC_Group);//Set the priority grouping
	temp=NVIC_PreemptionPriority<<(4-NVIC_Group);	  
	temp|=NVIC_SubPriority&(0x0f>>NVIC_Group);
	temp&=0xf;//Extract the low four bits  
	NVIC->ISER[NVIC_Channel/32]|=(1<<NVIC_Channel%32);//Set the interrupt-enable bit; reverse the operation to clear it 
	NVIC->IP[NVIC_Channel]|=temp<<4;//Set subpriority and preemption priority   	    	  				   
} 
//Configure external interrupts
//For GPIOA-G only; excludes PVD, RTC and USB wakeup
//Parameters:
//GPIOx: 0-6 represent GPIOA-G
//BITx: pin bit to enable
//TRIM: trigger mode; 1 = falling edge, 2 = rising edge, 3 = both edges
//Configure one pin per call; call repeatedly for multiple pins
//This function enables the corresponding interrupt and interrupt-mask line   	    
void Ex_NVIC_Config(u8 GPIOx,u8 BITx,u8 TRIM) 
{
	u8 EXTADDR;
	u8 EXTOFFSET;
	EXTADDR=BITx/4;//Determine the interrupt-register group
	EXTOFFSET=(BITx%4)*4; 
	RCC->APB2ENR|=0x01;//Enable the alternate-function I/O clock			 
	AFIO->EXTICR[EXTADDR]&=~(0x000F<<EXTOFFSET);//Clear the previous configuration
	AFIO->EXTICR[EXTADDR]|=GPIOx<<EXTOFFSET;//Map EXTI.BITx to GPIOx.BITx 
	//Configure automatically
	EXTI->IMR|=1<<BITx;//  Enable interrupts on line BITx
	//EXTI->EMR|=1<<BITx; // Unmask line BITx events; leaving this active works on hardware but prevents interrupt entry in software simulation
 	if(TRIM&0x01)EXTI->FTSR|=1<<BITx;//Trigger line BITx on falling edges
	if(TRIM&0x02)EXTI->RTSR|=1<<BITx;//Trigger line BITx on rising edges
} 	  
//Do not reset all peripherals here; this would at least disable serial operation		    
//Reset all clock registers		  
void MYRCC_DeInit(void)
{	
 	RCC->APB1RSTR = 0x00000000;//Reset complete			 
	RCC->APB2RSTR = 0x00000000; 
	  
  	RCC->AHBENR = 0x00000014;  //Enable flash and SRAM clocks in sleep mode; disable the others	  
  	RCC->APB2ENR = 0x00000000; //Disable peripheral clocks			   
  	RCC->APB1ENR = 0x00000000;   
	RCC->CR |= 0x00000001;     //Enable the internal high-speed oscillator HSION	 															 
	RCC->CFGR &= 0xF8FF0000;   //Reset SW[1:0], HPRE[3:0], PPRE1[2:0], PPRE2[2:0], ADCPRE[1:0] and MCO[2:0]					 
	RCC->CR &= 0xFEF6FFFF;     //Reset HSEON, CSSON and PLLON
	RCC->CR &= 0xFFFBFFFF;     //Reset HSEBYP	   	  
	RCC->CFGR &= 0xFF80FFFF;   //Reset PLLSRC, PLLXTPRE, PLLMUL[3:0] and USBPRE 
	RCC->CIR = 0x00000000;     //Disable all interrupts		 
	//Configure the vector table				  
#ifdef  VECT_TAB_RAM
	MY_NVIC_SetVectorTable(0x20000000, 0x0);
#else   
	MY_NVIC_SetVectorTable(0x08000000,0x0);
#endif
}
//THUMB instructions do not support inline assembly here
//Use the following implementation to execute WFI  
__asm void WFI_SET(void)
{
	WFI;		  
}
//Disable all interrupts
__asm void INTX_DISABLE(void)
{
	CPSID I;		  
}
//Enable all interrupts
__asm void INTX_ENABLE(void)
{
	CPSIE I;		  
}
//Set the stack-top address
//addr: stack-top address
__asm void MSR_MSP(u32 addr) 
{
    MSR MSP, r0 			//set Main Stack value
    BX r14
}

//Enter standby mode	  
void Sys_Standby(void)
{
	SCB->SCR|=1<<2;//Set SLEEPDEEP (SYS->CTRL)	   
  	RCC->APB1ENR|=1<<28;     //Enable the power-interface clock	    
 	PWR->CSR|=1<<8;          //Configure WKUP for wakeup
	PWR->CR|=1<<2;           //Clear the wakeup flag
	PWR->CR|=1<<1;           //Set PDDS		  
	WFI_SET();				 //Execute WFI		 
}	     
//Software system reset   
void Sys_Soft_Reset(void)
{   
	SCB->AIRCR =0X05FA0000|(u32)0x04;	  
} 		 
//Configure JTAG mode
//mode: 00 = JTAG and SWD enabled, 01 = SWD enabled, 10 = both disabled	   
//#define JTAG_SWD_DISABLE   0X02
//#define SWD_ENABLE         0X01
//#define JTAG_SWD_ENABLE    0X00		  
void JTAG_Set(u8 mode)
{
	u32 temp;
	temp=mode;
	temp<<=25;
	RCC->APB2ENR|=1<<0;     //Enable the alternate-function clock	   
	AFIO->MAPR&=0XF8FFFFFF; //Clear MAPR bits 26:24
	AFIO->MAPR|=temp;       //Set JTAG mode
} 
//Initialize the system clock
//pll: multiplication factor, 2-16		 
void Stm32_Clock_Init(u8 PLL)
{
	unsigned char temp=0;   
	MYRCC_DeInit();		  //Reset and configure the vector table
 	RCC->CR|=0x00010000;  //Enable the external high-speed oscillator HSEON
	while(!(RCC->CR>>17));//Wait for the external oscillator to become ready
	RCC->CFGR=0X00000400; //APB1=DIV2;APB2=DIV1;AHB=DIV1;
	PLL-=2;//Subtract two from the multiplier encoding
	RCC->CFGR|=PLL<<18;   //Set the PLL multiplication factor, 2-16
	RCC->CFGR|=1<<16;	  //PLLSRC ON 
	FLASH->ACR|=0x32;	  //Two flash wait states

	RCC->CR|=0x01000000;  //PLLON
	while(!(RCC->CR>>25));//Wait for PLL lock
	RCC->CFGR|=0x00000002;//Select PLL as the system clock	 
	while(temp!=0x02)     //Wait for the system-clock switch to PLL
	{   
		temp=RCC->CFGR>>2;
		temp&=0x03;
	}    
}		    




























