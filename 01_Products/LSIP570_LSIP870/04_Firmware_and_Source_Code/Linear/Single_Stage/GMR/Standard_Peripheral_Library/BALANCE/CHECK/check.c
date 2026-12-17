/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update£º2021-12-09

All rights reserved
***********************************************/
#include "check.h"
#include "delay.h"
#include "led.h"
/**************************************************************************
Function: OLED display, angle-sensor alignment detection and adjustment
Parameters: none
Returns: none
**************************************************************************/
void Tips(void)
{
	static u8 i=0;     //Timing variable
	u8 key;            //Key value
	static u8 count=0; //Count valid ADC readings
	
begin: //Entry label: return here after angle-sensor adjustment
	
		if(tips_flag ==1 )  //On the first run, tips_flag=0 skips this section
		{
			tips_flag=0;                 //After an alignment check, re-enable the required interrupts and refresh the OLED
			
		//Restore interrupts masked on entry to setup mode
		 EXTI->IMR |= 1<<5;	
		 EXTI->IMR |= 1<<7;
		 EXTI->IMR |= 1<<11;
		 EXTI->IMR |= 1<<12;	
     TIM1->DIER |= 0x01;			
		 OLED_Clear(); //Clear the display before normal operation
		}
		
		//Normal operation executes this step; other functions are used only in alignment mode
		else
		oled_show();  //Enable the display		

	  key = Long_Press(); //Scan keys; hold for about 1 s to enter alignment mode
		if(key==1)
		{
			system_start=1;
		}
		
 //A user long press sets system_start=1 and enters adjustment
  if(system_start==1)
	 {
		 system_start=0;    //Prevent re-entry into angle adjustment; this function runs once after power-up
		 OLED_Clear();     //Clear the display
		 tips_flag = 1;	  //Set tips_flag=1 so correct alignment restores all interrupts and refreshes the OLED once
		 PWMB=0;         //Stop the motor to prevent a retained command from keeping it moving
		 
	 //Mask the application interrupts during adjustment
		 EXTI->IMR &= ~(1<<5);	
		 EXTI->IMR &= ~(1<<7);
		 EXTI->IMR &= ~(1<<11);
		 EXTI->IMR &= ~(1<<12);
		 TIM1->DIER &= 0xFE;   //Temporarily disable the TIM1 interrupt in adjustment mode
		 
	//Prompt page
   while(1)
  {
		  page_tips:	         //Prompt page	
		   key = click();
			 show_Tips();     //Display: start the angle-sensor installation check, follow the prompts and press User to confirm
		   delay_ms(30);   //Debounce to prevent advancing two pages when scrolling
       if(key==5)    //User advances to the next step; Previous exits adjustment
			 {
				 OLED_Clear();  
				 while(1)
				 {
					 page_0:          //Page 0
					 delay_ms(30);   //Debounce to prevent advancing two pages when scrolling
					 key = click(); //Check the key
					 step_0();     //Display: secure the pendulum, let the rod hang vertically at rest and press Next
					 if(key==11)//Next page
					 {
						 OLED_Clear();
						 while(1)  
						 {
			         page_1:	        //Enter page 1 
           		 step_1();     //Display: loosen the two screws connecting the rod and angle sensor, then turn the adjustment knob
							 delay_ms(30);   //Debounce to prevent advancing two pages when scrolling
							 key = click();  //Check the key
							 if(key==11)   //Next page
							 {
								 OLED_Clear();
								 while(1) 
								 {
									 page_2:            //Enter page 2
									 step_2();        //Display: with the rod hanging vertically, set ADC to 1015-1025, then tighten the rod/sensor screws
									 delay_ms(30);    //Debounce to prevent advancing two pages when scrolling
									 key = click();  //Check the key
									 if(key ==11)    //Next page
									 {
						    		 OLED_Clear();
										 while(1)
										 {
											 page_3:        //Enter page 3
											 Angle_Balance=Get_Adc_Average(3,15);  //Page 3 reads the ADC for alignment
											 step_3();    //Display: tighten the two sensor screws and press User to check
											 delay_ms(50);   //Debounce and slow the display refresh so ADC readings remain readable
											 key = click();   //Check the key
											 if(key==12)   //Previous returns to page 2
											 {
												 OLED_Clear();
												 goto page_2;
											 }																		 
											 else if (key==5)  //User starts the alignment check
											 {
												 OLED_Clear();
												 i=0;
												 key = 10;//Reuse key as the countdown variable in this step
												 while(1)
												 {
													 Angle_Balance=Get_Adc_Average(3,15); //Read the ADC value
													 OLED_ShowNumber(88,16,key,2,16); //Display the countdown
													 check_display(); //Display: checking alignment...10; keep the rod stationary											 
													 count++; //Use count for timing
													 delay_ms(30); //Add a short delay to extend the check interval
													 if(count<=200) //While count<=200, count valid angle samples
													 {
															 if(Angle_Balance>=1010&&Angle_Balance<=1030) //Check the angle while count<200
															 {
																 i++;
																 if(i>150)  //Accept alignment when 150 valid samples are obtained while count<200
																 {
																	 OLED_Clear();
																	 while(1)
																	 {
																		 count=0;
																		 success_display(); //Show success and wait for User
																		 if(click()==5) goto begin;		//User exits the complete adjustment routine	
																	 }
																 }
															 }
															 if(count%20==1)  //Countdown of approximately 8-10 s
															 {
																 key--;
															 }
													 }
													 
													 else //If insufficient valid samples are obtained while count<=200, return to adjustment
													 {
														 count=0; //Clear the static timing variable
														 OLED_Clear();   //Clear the display
														 fail_display(); //Display: check failed; repeat adjustment
														 delay_ms(3000);
														 delay_ms(2000);  //Hold the prompt briefly
														 OLED_Clear();
														 goto page_3;    //Return to the adjustment screen
													 }														
												 }
											 }
										 }
									 }
									 else if (key ==12) {OLED_Clear();goto page_1; } //Previous (X1) returns from page 2 to page 1
								 }				 
							 }
						  else if(key==12) {OLED_Clear();goto page_0;}  //Previous (X1) returns from page 1 to page 0
						 }
					 }
            else if (key==12) {OLED_Clear();goto page_tips;}	//Previous (X1) returns from page 0 to the prompt page				 
				 }		 			 				 
			 }
			 else if (key==12) {goto begin;}  //Handle the user's selection on the start page
		 }			 	 
	 }
}
