#include "stm32h7xx_hal.h"
#include "bsp_CAN.h"
#include "rc_vehicle.h"
#include "bsp_debug_usart.h"
#include "steer_calibration.h"
static void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    /* Leave caches disabled for transparent debugger access during bring-up. */
    MX_CAN_Init();
    MX_DEBUG_UART_Init();
    SteerCalibration_Init();
    RC_Init();
    while (1) {
        RC_SwdJog3Poll();
        RC_AbsOriginPoll();
        Probe_Poll();
        DebugConsole_Poll();
        HAL_Delay(1);
    }
}
static void SystemClock_Config(void)
{

  RCC_OscInitTypeDef RCC_OscInitStruct={0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct={0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct={0};

  /* 使能PWR配置更新 */
  MODIFY_REG(PWR->CR3, PWR_CR3_SCUEN, 0);

  /* 设置调压器输出电压级别1 */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /* 等待D3区域VOS 输出准备就绪 */
  while ((PWR->D3CR & (PWR_D3CR_VOSRDY)) != PWR_D3CR_VOSRDY) // 等待内核电源就绪
  {
    
  }
  __HAL_RCC_PLL_PLLSOURCE_CONFIG(RCC_PLLSOURCE_HSE);
  
  /* RCC 内部/外部晶振配置 ,用于CPU，AHB，APH总线时钟 */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;// 外部晶振
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;//选择外部时钟晶振 HSE 25MHz
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;//使能PLL
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;//PLL时钟源选择HSE
  RCC_OscInitStruct.PLL.PLLM = 5;  // 外部时钟2分频,得到5MHz 作为PLL时钟源
  RCC_OscInitStruct.PLL.PLLN = 160; // PLL 160倍频,得到800MHz PLLCLK
  RCC_OscInitStruct.PLL.PLLP = 2;  // PLLCLK 2分频 得到400MHz SYSCLK
  RCC_OscInitStruct.PLL.PLLQ = 20; // PLLCLK 20分频 得到40MHz用于部分外设的时钟
  RCC_OscInitStruct.PLL.PLLR = 2;  // PLLCLK 2分频 得到400MHz用于部分外设的时钟
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;// PLL时钟输入范围4-8MHz
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;// PLL时钟输出范围192-836MHz
  RCC_OscInitStruct.PLL.PLLFRACN = 0;  // 此参数用于微调 PLL1 VCO 范围0~2^13-1
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { g_probe.init_error = 1; while (1) {} }
  
  /* RCC CPU，AHB，APH总线时钟配置*/
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;//SYSCLK 时钟源400MHz
  RCC_ClkInitStruct.SYSCLKDivider  = RCC_SYSCLK_DIV1;// SYSCLK 1分频 HCLK=400MHz
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_HCLK_DIV2;  // HCLK 2分频，AHB = 200Mhz
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2; // APB3 2分频，APB3 = 100MHz
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2; // APB1 2分频，APB1 = 100MHz
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2; // APB2 2分频，APB2 = 100MHz
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2; // APB4 2分频，APB4 = 100MHz
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) { g_probe.init_error = 1; while (1) {} }
  
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) { g_probe.init_error = 1; while (1) {} }
  
  /* 使能时钟安全机制 */
  HAL_RCC_EnableCSS();

  /* 滴答定时器配置1ms */
  // SystemCoreClock/1000    1ms中断一次
	// SystemCoreClock/100000	 10us中断一次
	// SystemCoreClock/1000000 1us中断一次
  HAL_SYSTICK_Config(SystemCoreClock/(1000));

  /* 系统滴答定时器时钟源 */
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

  /* 系统滴答定时器中断优先级配置 */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
}

/**
  * 函数功能: 使能CPU L1-Cache
  * 输入参数: 无
  * 返 回 值: 无
  * 说    明: 无
  */
/********** (C) COPYRIGHT 2019-2030 硬石嵌入式开发团队 *******END OF FILE******/

