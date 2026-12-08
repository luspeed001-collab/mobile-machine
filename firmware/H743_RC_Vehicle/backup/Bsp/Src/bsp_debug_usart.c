/**
  ******************************************************************************
  * 文件名程: main.c 
  * 作    者: 硬石嵌入式开发团队
  * 版    本: V1.0
  * 编写日期: 2018-09-01
  * 功    能: 串口通信功能实现
  ******************************************************************************
  * 说明：
  * 本例程配套硬石stm32开发板YS-H7Multi使用。
  * 
  * 淘宝：
  * 论坛：http://www.ing10bbs.com
  * 版权归硬石嵌入式开发团队所有，请勿商用。
  ******************************************************************************
  */

/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_debug_usart.h"
#include "rc_vehicle.h"
#include "steer_calibration.h"
#include <stdio.h>
#include <string.h>

/* 私有类型定义 --------------------------------------------------------------*/

/* 私有宏定义 ----------------------------------------------------------------*/

/* 私有变量 ------------------------------------------------------------------*/
UART_HandleTypeDef husart_debug;
static char command[48];
static uint32_t command_length;
static int32_t staged_zero[STEER_AXES];
static uint32_t staged_valid;

/* 扩展变量 ------------------------------------------------------------------*/

/* 私有函数原形 --------------------------------------------------------------*/

/* 函数体 --------------------------------------------------------------------*/

/**
  * 函数功能: 板载串口引脚初始化
  * 输入参数: 无
  * 返 回 值: 无
  * 说    明: 初始化串口引脚，本函数有HAL库调用
  */
static void YS_UARTx_MspInit(void)
{

  GPIO_InitTypeDef GPIO_InitStruct={0};

  /* USART 时钟使能 */
  DEBUG_USART_RCC_CLK_ENABLE();
  /* 引脚 时钟使能 */
  DEBUG_USARTx_GPIO_ClK_ENABLE();
  
  GPIO_InitStruct.Pin = DEBUG_USARTx_Tx_GPIO_PIN |\
                        DEBUG_USARTx_Rx_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = DEBUG_USARTx_AFx;
  HAL_GPIO_Init(DEBUG_USARTx_TxRx_GPIO, &GPIO_InitStruct);

  /* USART 中断优先级配置*/
  HAL_NVIC_SetPriority(DEBUG_USART_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DEBUG_USART_IRQn);

}

/**
  * 函数功能: 板载串口通信初始化
  * 输入参数: 无
  * 返 回 值: 无
  * 说    明: 初始化串口通信功能
  */
void MX_DEBUG_UART_Init(void)
{
  /* 串口通信GPIO初始化 */
  YS_UARTx_MspInit();
  /* 串口通信功能配置 */
  husart_debug.Instance = DEBUG_USARTx;
  husart_debug.Init.BaudRate   = DEBUG_USARTx_BAUDRATE;
  husart_debug.Init.WordLength = UART_WORDLENGTH_8B;
  husart_debug.Init.StopBits   = UART_STOPBITS_1;
  husart_debug.Init.Parity     = UART_PARITY_NONE;
  husart_debug.Init.Mode       = UART_MODE_TX_RX;
  husart_debug.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
  husart_debug.Init.OverSampling    = UART_OVERSAMPLING_16;
  husart_debug.Init.OneBitSampling  = UART_ONE_BIT_SAMPLE_DISABLE;
  husart_debug.Init.Prescaler       = UART_PRESCALER_DIV1;
  husart_debug.Init.FIFOMode        = UART_FIFOMODE_DISABLE;
  husart_debug.Init.TXFIFOThreshold = UART_TXFIFO_THRESHOLD_1_8;
  husart_debug.Init.RXFIFOThreshold = UART_RXFIFO_THRESHOLD_1_8;
  husart_debug.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  HAL_UART_Init(&husart_debug);

}

static void print_positions(const char *label, const int32_t value[STEER_AXES])
{
  printf("%s N1=%ld N2=%ld N3=%ld N4=%ld\r\n", label,
         (long)value[0], (long)value[1], (long)value[2], (long)value[3]);
}

static void execute_command(void)
{
  const SteerCalibrationStatus *saved = SteerCalibration_Status();
  int32_t live[STEER_AXES];
  uint32_t result, i;
  if (strcmp(command, "STEER READ") == 0) {
    for (i = 0; i < STEER_AXES; ++i) live[i] = g_axis[i].position;
    print_positions("LIVE", live);
  } else if (strcmp(command, "STEER CALIBRATE") == 0) {
    result = RC_CalibrationCapture(staged_zero);
    staged_valid = result == 0U;
    if (staged_valid) print_positions("STAGED", staged_zero);
    else printf("ERR CALIBRATE %lu\r\n", (unsigned long)result);
  } else if (strcmp(command, "STEER SAVE") == 0) {
    if (!staged_valid) printf("ERR NO_STAGED_CALIBRATION\r\n");
    else if (SteerCalibration_Save(staged_zero) != HAL_OK) printf("ERR FLASH_SAVE\r\n");
    else { staged_valid = 0U; printf("OK SAVED\r\n"); }
  } else if (strcmp(command, "STEER SHOW") == 0) {
    printf("CAL valid=%lu sequence=%lu\r\n", (unsigned long)saved->valid,
           (unsigned long)saved->sequence);
    print_positions("ZERO", saved->zero);
  } else if (strcmp(command, "STEER CLEAR") == 0) {
    if (RC_CalibrationCapture(live) != 0U) printf("ERR NOT_SAFE\r\n");
    else if (SteerCalibration_Clear() != HAL_OK) printf("ERR FLASH_CLEAR\r\n");
    else { staged_valid = 0U; printf("OK CLEARED\r\n"); }
  } else if (strcmp(command, "STEER JOG3 +") == 0) {
    result = RC_Jog3(1);
    if (result) printf("ERR JOG3 %lu\r\n", (unsigned long)result);
    else printf("OK JOG3 +\r\n");
  } else if (strcmp(command, "STEER JOG3 -") == 0) {
    result = RC_Jog3(-1);
    if (result) printf("ERR JOG3 %lu\r\n", (unsigned long)result);
    else printf("OK JOG3 -\r\n");
  } else if (strcmp(command, "STEER JOG3 STOP") == 0) {
    result = RC_Jog3(0);
    if (result) printf("ERR JOG3 %lu\r\n", (unsigned long)result);
    else printf("OK JOG3 STOP\r\n");
  } else if (strcmp(command, "STEER JOG3 STATUS") == 0) {
    printf("JOG3 active=%lu state=%lu position=%ld velocity=%ld\r\n",
           (unsigned long)RC_Jog3Active(), (unsigned long)g_steer.state,
           (long)g_axis[2].position, (long)g_axis[2].velocity);
  } else if (strcmp(command, "STEER HELP") == 0) {
    printf("STEER READ|CALIBRATE|SAVE|SHOW|CLEAR|JOG3 +/-/STOP/STATUS\r\n");
  } else if (command_length != 0U) printf("ERR UNKNOWN_COMMAND\r\n");
}

void DebugConsole_Poll(void)
{
  uint8_t ch;
  while (HAL_UART_Receive(&husart_debug, &ch, 1U, 0U) == HAL_OK) {
    if (ch == '\r' || ch == '\n') {
      if (command_length != 0U) {
        command[command_length] = '\0';
        execute_command();
        command_length = 0U;
      }
    } else if (ch == 8U || ch == 127U) {
      if (command_length != 0U) --command_length;
    } else if (ch >= 32U && ch < 127U) {
      if (command_length + 1U < sizeof(command)) command[command_length++] = (char)ch;
      else { command_length = 0U; printf("ERR COMMAND_TOO_LONG\r\n"); }
    }
  }
}

/**
  * 函数功能: 重定向c库函数printf到DEBUG_USARTx
  * 输入参数: 无
  * 返 回 值: 无
  * 说    明：无
  */
int fputc(int ch, FILE *f)
{
  HAL_UART_Transmit(&husart_debug, (uint8_t *)&ch, 1, 0xffff);
  return ch;
}

/**
  * 函数功能: 重定向c库函数getchar,scanf到DEBUG_USARTx
  * 输入参数: 无
  * 返 回 值: 无
  * 说    明：无
  */
int fgetc(FILE * f)
{
  uint8_t ch = 0;
  HAL_UART_Receive(&husart_debug,&ch, 1, 0xffff);
  return ch;
}


/********** (C) COPYRIGHT 2015-2020 硬石嵌入式开发团队 *******END OF FILE******/
