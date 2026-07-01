#include "i2c.h"
#include "i2c_test.h"
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"

#include "ht16k33.h"
#include "ms523.h"
#include "pca9685.h"
#include "pca9557.h"
#include "main.h"

//Each sub board I2C address
i2c_addr_def e1_nixie_tube_addr;
i2c_addr_def e1_rgb_led_addr;
i2c_addr_def e2_fan_addr;
i2c_addr_def e3_curtain_addr;
i2c_addr_def s1_key_addr;
i2c_addr_def s5_nfc_addr;
i2c_addr_def s6_ult_addr;
i2c_addr_def s7_ir_addr;

static uint8_t speed = 0;								//E2 FAN speed (static避免与user_app.c冲突)
static uint8_t color = 0;								//E1 RGB LED color
uint8_t curtain_sts;									//E3 curtain on_off status
uint8_t	curtain_ctl_flag = 0;					//E3 curtain control flag
uint8_t curtain_ctl;									//E3 curtain on off control
uint8_t	photo_sw_sts;									//E3 photo switch status
uint8_t mode;													//control mode

uint8_t ir_status;						//IR sensor status
uint8_t ir_ctl_flag = 0;			//IR sensor control flag

/*!
    \brief      print I2C device initialization status
    \param[in]  device_name: device name string
    \param[in]  addr_def: pointer to i2c_addr_def structure
    \param[out] none
    \retval     none
*/
void print_i2c_device_status(const char* device_name, i2c_addr_def* addr_def)
{
    #ifdef PRINT_DEBUG_INFO
        if(addr_def->flag)
        {
            if(addr_def->periph == I2C0)
                printf("%s@I2C0#0x%X init OK!\n", device_name, addr_def->addr);
            else
                printf("%s@I2C1#0x%X init OK!\n", device_name, addr_def->addr);
        }
        else
        {
            printf("%s init FAIL!\n", device_name);
        }
    #endif
}

/*!
    \brief      ultrasonic sensor test (已修复 - 移除自动风扇控制)
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Ultra_Data_test(void)
{
	uint8_t	recvdata[2];
	uint16_t display;
	uint8_t data;
	uint8_t sts;
	//read the distance
	sts = i2c_read(s6_ult_addr.periph,s6_ult_addr.addr,GD32F330_READ_CMD,recvdata,2);
	if(sts)
	{
		display = (recvdata[0] << 8) | recvdata[1];
		
		/* ★★★ 已注释 - 让 user_app 完全控制风扇 ★★★
		if(mode)
		{
			if(display < 500)
			{
				speed = 1;		
			}
			else if((display < 700))
			{
				speed = 2;
			}
			else if((display < 1000))
			{
				speed = 3;
			}
			else
			{
				speed = 0;
			}
			if(speed != 0) {
				printf("S6 distance: %d, E2-FAN speed: %d\n", display, speed);
			}
			pc9685_motor_control(e2_fan_addr.periph,e2_fan_addr.addr,speed);	
		}
		★★★ 注释结束 ★★★ */
	}
	else
	{
		display = 0;
	}
	
	//Display to nixie tube
	data = display%10;
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,4,data);
	
	data = (display/10)%10;
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,3,data);
	
	data = (display/100)%10;
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,2,data);
	
	data = (display/1000)%10;
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,1,data);
}

/*!
    \brief      nixie tube display,display 1234
    \param[in]  none
    \param[out] none
    \retval     none
*/
void ht16k33_display_test(void)
{
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,1,1);
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,2,2);
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,3,3);
	ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,4,4);
}


/*!
    \brief      rgb led display
    \param[in]  i2c_periph,I2C0 or I2C1
		\param[in]  i2c_addr, e1 rgb led i2c address
	  \param[in]  num,1:Warm white;2:White;3:Cold white
    \param[out] none
    \retval     none
*/

void pc9685_rgb_led_control(uint32_t i2c_periph,uint8_t i2c_addr,uint8_t num)
{	
		
		switch(num)
		{
		case 0:
			setPWM_off(i2c_periph,i2c_addr);
			break;
		case 1:
			setPWM(i2c_periph,i2c_addr,0,0x0000,0x0010);
			setPWM(i2c_periph,i2c_addr,1,0x0199,0x0C00);
			setPWM(i2c_periph,i2c_addr,2,0x0000,0x0010);
			break;
		case 2:
			setPWM(i2c_periph,i2c_addr,0,0x0199,0x0800);
			setPWM(i2c_periph,i2c_addr,1,0x0199,0x0800);
			setPWM(i2c_periph,i2c_addr,2,0x0000,0x0010);
			break;		
		case 3:
			setPWM(i2c_periph,i2c_addr,0,0x0000,0x0010);
			setPWM(i2c_periph,i2c_addr,1,0x0000,0x0010);
			setPWM(i2c_periph,i2c_addr,2,0x0199,0x0C00);
			break;  
		default:
			setPWM_off(i2c_periph,i2c_addr);
			break;
		}
}

/*!
    \brief      pc9685_motor control program
		\param[in]  i2c_periph,I2C0 or I2C1
		\param[in]  i2c_addr, e2 rgb led i2c address
		\param[in]  num,0:off;1:low speed;2:Medium speed;3:high speed
    \param[out] none
    \retval     none
*/
void pc9685_motor_control(uint32_t i2c_periph,uint8_t i2c_addr,uint8_t num)
{
		i2c_byte_write(i2c_periph,i2c_addr,PCA9685_MODE1,0x0);
		switch(num)
		{
			case	0:
				setPWM(i2c_periph,i2c_addr,0x0,0x0199,0x1000);	
			break;
			case 	1:
				setPWM(i2c_periph,i2c_addr,0x0,0x0199,0x0665);
			break;
			case	2:
				setPWM(i2c_periph,i2c_addr,0x0,0x0199,0x0B32);
			break;
			case	3:
				setPWM(i2c_periph,i2c_addr,0x0,0x0199,0x0FFF);
			break;
			default:
				setPWM(i2c_periph,i2c_addr,0x0,0x0199,0x1000);	
			break;
		}

}

/*!
		\brief      curtain init
		\param[in]  i2c_periph,I2C0 or I2C1
		\param[in]  i2c_addr, e3 curtain i2c address
    \param[out] none
    \retval     none
*/

void i2c_test_e3_curtain_init(uint32_t i2c_periph,uint8_t i2c_addr)
{

	//read photo switch
	i2c_read(e3_curtain_addr.periph,e3_curtain_addr.addr,0x00,&photo_sw_sts,1);
	//PHOTO SW2
	if(!(photo_sw_sts & 0x08))
	{
		//control set to 0,shutdown set to 0
		i2c_byte_write(e3_curtain_addr.periph,e3_curtain_addr.addr,PCA9557_OUTPUT_PORT_REG,0x00);
		vTaskDelay(100);
		//control on
		curtain_ctl = 0x01;
		i2c_byte_write(e3_curtain_addr.periph,e3_curtain_addr.addr,PCA9557_OUTPUT_PORT_REG,curtain_ctl);
		while(1)
		{
			//read photo switch
			i2c_read(e3_curtain_addr.periph,e3_curtain_addr.addr,0x00,&photo_sw_sts,1);
			if(!(photo_sw_sts & 0x08))
			{
				vTaskDelay(500);
			}
			else
			{
				//curtain open
				curtain_sts = 1;
				//control set to 0,shutdown set to 0
				i2c_byte_write(e3_curtain_addr.periph,e3_curtain_addr.addr,PCA9557_OUTPUT_PORT_REG,0x10);
				break;
			}
		}
	}
	else
	{
		//curtain open
		curtain_sts = 1;
	}
}

/*!
    \brief      init i2c address
    \param[in]  none
    \param[out] none
    \retval     none
*/
void i2c_addr_init(void)
{
	uint8_t i;
#if	E1
	//E1 RGB LED I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,PCA9685_ADDRESS_E1+i*2))
		{
			e1_rgb_led_addr.periph = I2C0;
			e1_rgb_led_addr.addr = PCA9685_ADDRESS_E1+i*2;
			e1_rgb_led_addr.flag = 1;			
			break;
		}	
	}
	//address not read
	if(e1_rgb_led_addr.flag != 1)
	{			
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,PCA9685_ADDRESS_E1+i*2))
			{
				e1_rgb_led_addr.periph = I2C1;
				e1_rgb_led_addr.addr = PCA9685_ADDRESS_E1+i*2;
				e1_rgb_led_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("E1-RGB-LED", &e1_rgb_led_addr);
	//read successful
	if(e1_rgb_led_addr.flag)
	{
		//init E1 rgb led
		pc9685_init(e1_rgb_led_addr.periph,e1_rgb_led_addr.addr);
	}
	//E1 NIXIE TUBE I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,HT16K33_ADDRESS_E1+i*2))
		{
			e1_nixie_tube_addr.periph = I2C0;
			e1_nixie_tube_addr.addr = HT16K33_ADDRESS_E1+i*2;
			e1_nixie_tube_addr.flag = 1;
			break;
		}	
	}
	//address not read
	if(e1_nixie_tube_addr.flag != 1)
	{	
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,HT16K33_ADDRESS_E1+i*2))
			{
				e1_nixie_tube_addr.periph = I2C1;
				e1_nixie_tube_addr.addr = HT16K33_ADDRESS_E1+i*2;
				e1_nixie_tube_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("E1-NIXIE-TUBE", &e1_nixie_tube_addr);
	//read successful
	if(e1_nixie_tube_addr.flag)
	{
		// init E1 nixie tube
		ht16k33_init(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr);
	}
#endif

#if	E2	
	//E2 I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,PCA9685_ADDRESS_E2+i*2))
		{
			e2_fan_addr.periph = I2C0;
			e2_fan_addr.addr = PCA9685_ADDRESS_E2+i*2;
			e2_fan_addr.flag = 1;
			break;
		}	
	}
	//address not read
	if(e2_fan_addr.flag != 1)
	{			
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,PCA9685_ADDRESS_E2+i*2))
			{
				e2_fan_addr.periph = I2C1;
				e2_fan_addr.addr = PCA9685_ADDRESS_E2+i*2;
				e2_fan_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("E2-FAN", &e2_fan_addr);
	//read successful
	if(e2_fan_addr.flag)
	{
		// init E2 fan
		pc9685_init(e2_fan_addr.periph,e2_fan_addr.addr);
	}
#endif

#if	E3	
	//E3 CURTAIN I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,PCA9557_ADDRESS_E3+i*2))
		{
			e3_curtain_addr.periph = I2C0;
			e3_curtain_addr.addr = PCA9557_ADDRESS_E3+i*2;
			e3_curtain_addr.flag = 1;
			break;
		}	
	}
	//address not read
	if(e3_curtain_addr.flag != 1)
	{			
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,PCA9557_ADDRESS_E3+i*2))
			{
				e3_curtain_addr.periph = I2C1;
				e3_curtain_addr.addr = PCA9557_ADDRESS_E3+i*2;
				e3_curtain_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("E3-CURTAIN", &e3_curtain_addr);
	//read successful
	if(e3_curtain_addr.flag)
	{
		pca9557_control_init(e3_curtain_addr.periph,e3_curtain_addr.addr);
		i2c_test_e3_curtain_init(e3_curtain_addr.periph,e3_curtain_addr.addr);
	}
#endif

#if	S1	
	//S1 KEY I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,HT16K33_ADDRESS_S1+i*2))
		{
			s1_key_addr.periph = I2C0;
			s1_key_addr.addr = HT16K33_ADDRESS_S1+i*2;	
			s1_key_addr.flag = 1;
			break;
		}	
	}
	//address not read
	if(s1_key_addr.flag != 1)
	{			
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,HT16K33_ADDRESS_S1+i*2))
			{
				s1_key_addr.periph = I2C1;
				s1_key_addr.addr = HT16K33_ADDRESS_S1+i*2;	
				s1_key_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("S1-KEY", &s1_key_addr);
	//read successful
	if(s1_key_addr.flag)
	{
		ht16k33_init(s1_key_addr.periph,s1_key_addr.addr);
	}
		
#endif

#if	S5
	//S5 NFC I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,MS523_ADDRESS_S5+i*2))
		{
			s5_nfc_addr.periph = I2C0;
			s5_nfc_addr.addr = MS523_ADDRESS_S5+i*2;
			s5_nfc_addr.flag = 1;
			break;
		}	
	}
	//address not read
	if(s5_nfc_addr.flag != 1)
	{			
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,MS523_ADDRESS_S5+i*2))
			{
				s5_nfc_addr.periph = I2C1;
				s5_nfc_addr.addr = MS523_ADDRESS_S5+i*2;
				s5_nfc_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("S5-NFC", &s5_nfc_addr);
	//read successful
	if(s5_nfc_addr.flag)
	{
		MFRC522_Init(s5_nfc_addr.periph,s5_nfc_addr.addr);
	}
#endif

#if	S6	
	//S6 ULT I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,GD32F330_ADDRESS_S6+i*2))
		{
			s6_ult_addr.periph = I2C0;
			s6_ult_addr.addr = GD32F330_ADDRESS_S6+i*2;
			s6_ult_addr.flag = 1;
			break;
		}	
	}
	//address not read
	if(s6_ult_addr.flag != 1)
	{			
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,GD32F330_ADDRESS_S6+i*2))
			{
				s6_ult_addr.periph = I2C1;
				s6_ult_addr.addr = GD32F330_ADDRESS_S6+i*2;
				s6_ult_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("S6-ULT", &s6_ult_addr);
#endif

#if	S7	
	//S7 IR I2C address init
	//poll I2C0,Horizontal
	for(i=0;i<4;i++)
	{
		if(i2c_addr_poll(I2C0,PCA9557_ADDRESS_S7+i*2))
		{
			s7_ir_addr.periph = I2C0;
			s7_ir_addr.addr = PCA9557_ADDRESS_S7+i*2;
			s7_ir_addr.flag = 1;
			break;
		}	
	}
	//address not read
	if(s7_ir_addr.flag != 1)
	{			
		//poll I2C1,Verti1
		for(i=0;i<4;i++)
		{
			if(i2c_addr_poll(I2C1,PCA9557_ADDRESS_S7+i*2))
			{
				s7_ir_addr.periph = I2C1;
				s7_ir_addr.addr = PCA9557_ADDRESS_S7+i*2;
				s7_ir_addr.flag = 1;
				break;
			}	
		}
	}
	//print initialization status
	print_i2c_device_status("S7-IR", &s7_ir_addr);
	//read successful
	if(s7_ir_addr.flag)
	{
		pca9557_ir_init(s7_ir_addr.periph,s7_ir_addr.addr);
	}
#endif
}

/*!
		\brief      i2c_test,Combination:S1+S5+S7+E1+E3
		\param[in]  none
    \param[out] none
    \retval     none
*/

void i2c_test(void)
{	
	Ultra_Data_test();
	/*******************S1,KEY Control*******************************************/
	//KEY scan
	ht16k33_key_scan(s1_key_addr.periph,s1_key_addr.addr);
	//SW1   RGB LED control
	if(keyvalue[0]&0x01)
	{
		/*color ++;
		if(color >=4 )
		{
			color = 0;
		}
		pc9685_rgb_led_control(e1_rgb_led_addr.periph,e1_rgb_led_addr.addr,color);
		*/
	}
	//SW2
	else if(keyvalue[2]&0x01)
	{
	/*	if(mode == 0)
		{
			speed ++;
			if(speed >=4 )
			{
				speed = 0;
			}
			pc9685_motor_control(e2_fan_addr.periph,e2_fan_addr.addr,speed);		
		}
		*/
	}
	//SW3
	else if(keyvalue[4]&0x01)
	{
		/*if(mode)
		{
			mode = 0;
		}
		else
		{
			mode = 1;
		}*/
	}
	//SW4
	else if(keyvalue[0]&0x02)
	{
		color++;
		if(color >=4 )
		{
			color = 0;
		}
		printf("SW4, E1-RGB-LED color: %d\n", color);
		pc9685_rgb_led_control(e1_rgb_led_addr.periph,e1_rgb_led_addr.addr,color);
	}
	//SW5
	else if(keyvalue[2]&0x02)
	{
		if(mode == 0)
		{
			speed ++;
			if(speed >=4 )
			{
				speed = 0;
			}
			printf("SW5, E2-FAN speed: %d\n", speed);
			pc9685_motor_control(e2_fan_addr.periph,e2_fan_addr.addr,speed);		
		}
	}
	//SW6
	else if(keyvalue[4]&0x02)
	{
		if(mode)
		{
			mode = 0;
			ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,1,0);
		}
		else
		{
			mode = 1;
			ht16k33_display_data(e1_nixie_tube_addr.periph,e1_nixie_tube_addr.addr,1,1);
		}
		printf("SW6, E1-NIXIE-TUBE mode: %d\n", mode);
	}
	//SW7
	else if(keyvalue[0]&0x04)
	{

	}
	//SW8
	else if(keyvalue[2]&0x04)
	{

	}
	//SW9
	else if(keyvalue[4]&0x04)
	{

	}
	//SW10
	else if(keyvalue[0]&0x08)
	{
		
	}
	//SW11
	else if(keyvalue[2]&0x08)
	{
		
	}
	//SW12
	else if(keyvalue[4]&0x08)
	{

	}

}