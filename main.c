/*!
    \file    main.c
    \brief   main routine - 修复版 (禁用i2c_test_task)

    \version 2021-08, V0.1
*/

#include "gd32f4xx.h"
#include "netconf.h"
#include "main.h"
#include "tcpip.h"
#include "gd32f450z_eval.h"
#include "hello_gigadevice.h"

#include "drv_usb_hw.h"
#include "drv_usb_core.h"
#include "usbh_usr.h"
#include "usbh_hid_core.h"

#include "standard_hid_core.h"


#include "pca9685.h"
#include "i2c.h"
#include "ht16k33.h"
#include "pca9557.h"
#include "ms523.h"
#include "i2c_test.h"
#include "user_app.h"

extern hid_fop_handler fop_handler;
usb_core_driver hid_keyboard;

usbh_host usb_host;
usb_core_driver usbh_core;

#define INIT_TASK_PRIO   ( tskIDLE_PRIORITY + 1 )
#define LED_TASK_PRIO    ( tskIDLE_PRIORITY + 1 )
#define USBD_TASK_PRIO   ( tskIDLE_PRIORITY + 2 )
#define USBH_TASK_PRIO   ( tskIDLE_PRIORITY + 2 )

TaskHandle_t InitTask_Handler;
extern struct netif g_mynetif; 

void led_task(void * pvParameters); 
void init_task(void * pvParameters);
void usbh_task(void * pvParameters);
void usbd_task(void * pvParameters);


#define I2C_TEST_TASK_PRIO   ( tskIDLE_PRIORITY + 2 )
void i2c_test_task(void * pvParameters);

#define USER_APP_TASK_PRIO   ( tskIDLE_PRIORITY + 2 )



/*!
    \brief      main function
    \param[in]  none
    \param[out] none
    \retval     none
*/
int main(void)
{
		
    /* configure 4 bits pre-emption priority */
    nvic_priority_group_set(NVIC_PRIGROUP_PRE4_SUB0);		
		
		//taskENTER_CRITICAL();		

    /* init task */
    xTaskCreate(init_task, "INIT", configMINIMAL_STACK_SIZE * 8, NULL, INIT_TASK_PRIO, &InitTask_Handler);
	
		//taskEXIT_CRITICAL();
    
    /* start scheduler */
    vTaskStartScheduler();

    while(1){			
    }
}


	
/*!
    \brief      init task
    \param[in]  pvParameters not used
    \param[out] none
    \retval     none
*/
void init_task(void * pvParameters)
{
	
    gd_eval_com_init(EVAL_COM0);
    gd_eval_led_init(LED3);   	
    /* start toogle LED task every 250ms */
    xTaskCreate(led_task, "LED", configMINIMAL_STACK_SIZE, NULL, LED_TASK_PRIO, NULL);
		vTaskDelay(500);
	
#if	ETH	
		/* configure ethernet (GPIOs, clocks, MAC, DMA) */ 
    enet_system_setup();

    /* initilaize the LwIP stack */
    lwip_stack_init();

    /* initilaize the tcp server: telnet 8000 */
    hello_gigadevice_init();	
#endif
	
#if USB	
		usb_gpio_config();
    usb_rcu_config();
    usb_timer_init();

    /* configure GPIO pin used for switching VBUS power and charge pump I/O */
    usb_vbus_config();

    /* register device class */
    usbh_class_register(&usb_host, &usbh_hid);

    usbh_init(&usb_host,
              &usbh_core,
              USB_CORE_ENUM_HS,
              &usr_cb);
		
		hid_itfop_register (&hid_keyboard, &fop_handler);

    usbd_init (&hid_keyboard,
              USB_CORE_ENUM_FS,
              &hid_desc,
              &usbd_hid_cb);

    usb_intr_config();

		#ifdef USE_IRC48M
    /* CTC peripheral clock enable */
    rcu_periph_clock_enable(RCU_CTC);

    /* CTC configure */
    ctc_config();

    while (ctc_flag_get(CTC_FLAG_CKOK) == RESET) {
    }
		#endif

    /* check if USB device is enumerated successfully */
    while (USBD_CONFIGURED != hid_keyboard.dev.cur_status) {
    }		
		vTaskDelay(500);
		xTaskCreate(usbd_task, "USBD", configMINIMAL_STACK_SIZE * 2, NULL, USBD_TASK_PRIO, NULL);
		xTaskCreate(usbh_task, "USBH", configMINIMAL_STACK_SIZE * 2, NULL, USBH_TASK_PRIO, NULL);		
		vTaskDelay(500);
#endif
		
		/* configure I2C GPIO */
    i2c0_gpio_config();
		/* configure I2C */
    i2c0_config(); 			
		
		/* configure I2C GPIO */
    i2c1_gpio_config();
		/* configure I2C */
    i2c1_config(); 	
		
		i2c_addr_init();		
	
		// ★★★ 注释掉 i2c_test_task，避免与 user_app_task 冲突 ★★★
		// xTaskCreate(i2c_test_task, "I2C TEST", configMINIMAL_STACK_SIZE, NULL, I2C_TEST_TASK_PRIO, NULL);
		
		// 创建用户应用任务
		xTaskCreate(user_app_task, "USER APP", configMINIMAL_STACK_SIZE * 4, NULL, USER_APP_TASK_PRIO, NULL);
		
		/* delete INIT task */
    for( ;; ){
        vTaskDelete(InitTask_Handler);                                                                                                                                                                      
    }
		
}

/*!
    \brief      led task
    \param[in]  pvParameters not used
    \param[out] none
    \retval     none
*/
void led_task(void * pvParameters)
{  
    for( ;; ){
        /* toggle LED3 each 250ms */
        gd_eval_led_toggle(LED3);
        vTaskDelay(250);
    }
}
/*!
    \brief      usbh task
    \param[in]  pvParameters not used
    \param[out] none
    \retval     none
*/
void usbh_task(void * pvParameters)
{ 	
    for( ;; ){
        usbh_core_task(&usb_host);
				vTaskDelay(100);
    }
}
/*!
    \brief      usbd task
    \param[in]  pvParameters not used
    \param[out] none
    \retval     none
*/
void usbd_task(void * pvParameters)
{ 	
    for( ;; ){
        fop_handler.hid_itf_data_process(&hid_keyboard);
				vTaskDelay(100);
    }
}

/*!
    \brief      i2c_test_task (已禁用)
    \param[in]  pvParameters not used
    \param[out] none
    \retval     none
*/
void i2c_test_task(void * pvParameters)
{ 	
    for( ;; ){
        i2c_test();
				vTaskDelay(1500);
    }
}

/*!
    \brief      fputc
    \param[in]  pvParameters not used
    \param[out] none
    \retval     none
*/
// int fputc(int ch, FILE *f)
// {
// 		/* USART2  for printf */
//     usart_data_transmit(EVAL_COM0, (uint8_t) ch);
//     while (RESET == usart_flag_get(EVAL_COM0, USART_FLAG_TBE));
//     return ch;
// }

//-----------Debug----------//
typedef struct print_buffer
{
    char buf[4096];
    int idx;
} print_buffer;

print_buffer stdio_print_buf;

void print_buf_putchar(struct print_buffer *buffer, char ch)
{
    if (buffer == NULL)
    {
        buffer = &stdio_print_buf;
    }
    if (buffer->idx >= sizeof(buffer->buf))
    {
        buffer->idx = 0;
    }
    buffer->buf[buffer->idx++] = ch;
}

int fputc(int ch, FILE *f)
{
    print_buf_putchar(NULL, ch);
    if(ch == '\n') {
      print_buf_putchar(NULL, '^');
    }
    return ch;
}