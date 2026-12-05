#include "tx_api.h"
#include "main.h"
#include "adc.h"
#include "crc.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_otg.h"
#include "gpio.h"

extern "C" void SystemClock_Config(void);
extern "C" void PeriphCommonClock_Config(void);

#if ENABLE_ACQUISITION
namespace
{
void configure_acquisition_mpu()
{
    HAL_MPU_Disable();

    MPU_Region_InitTypeDef region{};
    region.Enable = MPU_REGION_ENABLE;
    region.Number = MPU_REGION_NUMBER7;
    region.BaseAddress = 0x24040000U;
    region.Size = MPU_REGION_SIZE_64KB;
    region.SubRegionDisable = 0x00U;
    region.TypeExtField = MPU_TEX_LEVEL1;
    region.AccessPermission = MPU_REGION_FULL_ACCESS;
    region.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    region.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
    region.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    region.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&region);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}
} // namespace
#endif

int main(void)
{
#if ENABLE_ACQUISITION
    configure_acquisition_mpu();
#endif
    SCB_EnableICache();
    SCB_EnableDCache();
    HAL_Init();
    SystemClock_Config();
    PeriphCommonClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    MX_FDCAN3_Init();
    MX_USART1_UART_Init();
    MX_ADC1_Init();
    MX_SPI6_Init();
    MX_SPI1_Init();
    MX_TIM12_Init();
    MX_UART5_Init();
    MX_UART7_Init();
    MX_SPI2_Init();
    MX_TIM3_Init();
    MX_CRC_Init();
    MX_USB_OTG_HS_PCD_Init();
    MX_USART10_UART_Init();
    MX_TIM6_Init();
    tx_kernel_enter();
    return 1;
}
