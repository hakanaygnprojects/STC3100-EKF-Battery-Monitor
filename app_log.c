/******************************************************************************
 * @file    app_log.c
 * @brief   Taşınabilir ve basit uygulama log arayüzü.
 * @details APP_LOG_USE_STM32_USB_CDC 1 yapılmadığı sürece bu dosya herhangi bir
 *          STM32 veya USB başlığına ihtiyaç duymaz.
 *
 *
 * @author  Hakan Aygün
 * @date    2026
 * @version 1.0
 ******************************************************************************/

//===============================================================================
//                                  INCLUDES
//===============================================================================
#include "app_log.h"

#ifndef APP_LOG_USE_STM32_USB_CDC
#define APP_LOG_USE_STM32_USB_CDC  0
#endif

#if APP_LOG_USE_STM32_USB_CDC
#include "usbd_cdc_if.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
#endif

//===============================================================================
//                               GLOBAL VARIABLES
//===============================================================================
volatile bool g_log_runtime_enabled = false;

//===============================================================================
//                              GLOBAL FUNCTIONS
//===============================================================================
void App_Log_Init(void) {
	g_log_runtime_enabled = false;
}

void App_Log_Set_Enabled(bool enabled) {
	g_log_runtime_enabled = enabled;
}

bool App_Log_Is_Enabled(void) {
	return g_log_runtime_enabled;
}

#if APP_LOG_USE_STM32_USB_CDC
/*
 * printf çıktısını STM32 USB CDC hattına yönlendirir.
 *
 * Bu bölüm yalnızca APP_LOG_USE_STM32_USB_CDC 1 iken derlenir. Başka platforma
 * taşırken bu makro kapalı bırakılabilir veya proje kendi printf retarget
 * fonksiyonunu kullanabilir.
 */
int _write(int file, char *ptr, int len) {
	(void)file;

	if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
		return len;
	}

	uint8_t retries = 5U;

	while ((CDC_Transmit_FS((uint8_t *)ptr, len) == USBD_BUSY) && (retries > 0U)) {
		HAL_Delay(1U);
		retries--;
	}

	return len;
}
#endif
