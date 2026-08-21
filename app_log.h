/******************************************************************************
 * @file    app_log.h
 * @brief   Taşınabilir ve basit uygulama log arayüzü.
 * @details Varsayılan kullanımda printf üzerinden log basar. STM32 USB CDC
 *          retarget istenirse APP_LOG_USE_STM32_USB_CDC makrosu 1 yapılabilir.
 *
 *
 * @author  Hakan Aygün
 * @date    2026
 * @version 1.0
 ******************************************************************************/

#ifndef INC_APP_LOG_H_
#define INC_APP_LOG_H_

//===============================================================================
//                                  INCLUDES
//===============================================================================
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

//===============================================================================
//                                 DEFINITIONS
//===============================================================================
#ifndef APP_LOG_ENABLE_COLORS
#define APP_LOG_ENABLE_COLORS  1
#endif

//===============================================================================
//                              EXTERNAL VARIABLES
//===============================================================================
extern volatile bool g_log_runtime_enabled;

//===============================================================================
//                             FUNCTION PROTOTYPES
//===============================================================================
void App_Log_Init(void);
void App_Log_Set_Enabled(bool enabled);
bool App_Log_Is_Enabled(void);

//===============================================================================
//                               MACROS
//===============================================================================
#if APP_LOG_ENABLE_COLORS
#define LOG_COLOR_RESET   "\033[0m"
#define LOG_COLOR_RED     "\033[31m"
#define LOG_COLOR_GREEN   "\033[32m"
#define LOG_COLOR_YELLOW  "\033[33m"
#define LOG_COLOR_CYAN    "\033[36m"
#else
#define LOG_COLOR_RESET   ""
#define LOG_COLOR_RED     ""
#define LOG_COLOR_GREEN   ""
#define LOG_COLOR_YELLOW  ""
#define LOG_COLOR_CYAN    ""
#endif

#define LOG_INFO(...)  do { if (g_log_runtime_enabled) { \
	printf(LOG_COLOR_GREEN "[BİLGİ] " __VA_ARGS__); \
	printf(LOG_COLOR_RESET "\r\n"); }} while (0)

#define LOG_WARN(...)  do { if (g_log_runtime_enabled) { \
	printf(LOG_COLOR_YELLOW "[UYARI] " __VA_ARGS__); \
	printf(LOG_COLOR_RESET "\r\n"); }} while (0)

#define LOG_ERROR(...) do { if (g_log_runtime_enabled) { \
	printf(LOG_COLOR_RED "[HATA] " __VA_ARGS__); \
	printf(LOG_COLOR_RESET "\r\n"); }} while (0)

#define LOG_DEBUG(...) do { if (g_log_runtime_enabled) { \
	printf(LOG_COLOR_CYAN "[DETAY] " __VA_ARGS__); \
	printf(LOG_COLOR_RESET "\r\n"); }} while (0)

#endif /* INC_APP_LOG_H_ */
