/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)


#define CPUCLK_FREQ                                                     32000000



/* Defines for PWM_0 */
#define PWM_0_INST                                                         TIMG7
#define PWM_0_INST_IRQHandler                                   TIMG7_IRQHandler
#define PWM_0_INST_INT_IRQN                                     (TIMG7_INT_IRQn)
#define PWM_0_INST_CLK_FREQ                                             32000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_0_C0_PORT                                                 GPIOA
#define GPIO_PWM_0_C0_PIN                                         DL_GPIO_PIN_26
#define GPIO_PWM_0_C0_IOMUX                                      (IOMUX_PINCM59)
#define GPIO_PWM_0_C0_IOMUX_FUNC                     IOMUX_PINCM59_PF_TIMG7_CCP0
#define GPIO_PWM_0_C0_IDX                                    DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWM_0_C1_PORT                                                 GPIOA
#define GPIO_PWM_0_C1_PIN                                         DL_GPIO_PIN_27
#define GPIO_PWM_0_C1_IOMUX                                      (IOMUX_PINCM60)
#define GPIO_PWM_0_C1_IOMUX_FUNC                     IOMUX_PINCM60_PF_TIMG7_CCP1
#define GPIO_PWM_0_C1_IDX                                    DL_TIMER_CC_1_INDEX

/* Defines for PWM_1 */
#define PWM_1_INST                                                         TIMA1
#define PWM_1_INST_IRQHandler                                   TIMA1_IRQHandler
#define PWM_1_INST_INT_IRQN                                     (TIMA1_INT_IRQn)
#define PWM_1_INST_CLK_FREQ                                             32000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_1_C0_PORT                                                 GPIOB
#define GPIO_PWM_1_C0_PIN                                         DL_GPIO_PIN_17
#define GPIO_PWM_1_C0_IOMUX                                      (IOMUX_PINCM43)
#define GPIO_PWM_1_C0_IOMUX_FUNC                     IOMUX_PINCM43_PF_TIMA1_CCP0
#define GPIO_PWM_1_C0_IDX                                    DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWM_1_C1_PORT                                                 GPIOB
#define GPIO_PWM_1_C1_PIN                                         DL_GPIO_PIN_18
#define GPIO_PWM_1_C1_IOMUX                                      (IOMUX_PINCM44)
#define GPIO_PWM_1_C1_IOMUX_FUNC                     IOMUX_PINCM44_PF_TIMA1_CCP1
#define GPIO_PWM_1_C1_IDX                                    DL_TIMER_CC_1_INDEX



/* Defines for SPEED_TICK */
#define SPEED_TICK_INST                                                  (TIMG0)
#define SPEED_TICK_INST_IRQHandler                              TIMG0_IRQHandler
#define SPEED_TICK_INST_INT_IRQN                                (TIMG0_INT_IRQn)
#define SPEED_TICK_INST_LOAD_VALUE                                        (399U)



/* Defines for UART_1 */
#define UART_1_INST                                                        UART1
#define UART_1_INST_FREQUENCY                                           32000000
#define UART_1_INST_IRQHandler                                  UART1_IRQHandler
#define UART_1_INST_INT_IRQN                                      UART1_INT_IRQn
#define GPIO_UART_1_RX_PORT                                                GPIOA
#define GPIO_UART_1_TX_PORT                                                GPIOA
#define GPIO_UART_1_RX_PIN                                         DL_GPIO_PIN_9
#define GPIO_UART_1_TX_PIN                                         DL_GPIO_PIN_8
#define GPIO_UART_1_IOMUX_RX                                     (IOMUX_PINCM20)
#define GPIO_UART_1_IOMUX_TX                                     (IOMUX_PINCM19)
#define GPIO_UART_1_IOMUX_RX_FUNC                      IOMUX_PINCM20_PF_UART1_RX
#define GPIO_UART_1_IOMUX_TX_FUNC                      IOMUX_PINCM19_PF_UART1_TX
#define UART_1_BAUD_RATE                                                (115200)
#define UART_1_IBRD_32_MHZ_115200_BAUD                                      (17)
#define UART_1_FBRD_32_MHZ_115200_BAUD                                      (23)
/* Defines for orangepi_bridge_uart */
#define orangepi_bridge_uart_INST                                          UART2
#define orangepi_bridge_uart_INST_FREQUENCY                                32000000
#define orangepi_bridge_uart_INST_IRQHandler                        UART2_IRQHandler
#define orangepi_bridge_uart_INST_INT_IRQN                          UART2_INT_IRQn
#define GPIO_orangepi_bridge_uart_RX_PORT                                   GPIOB
#define GPIO_orangepi_bridge_uart_TX_PORT                                   GPIOB
#define GPIO_orangepi_bridge_uart_RX_PIN                          DL_GPIO_PIN_16
#define GPIO_orangepi_bridge_uart_TX_PIN                          DL_GPIO_PIN_15
#define GPIO_orangepi_bridge_uart_IOMUX_RX                         (IOMUX_PINCM33)
#define GPIO_orangepi_bridge_uart_IOMUX_TX                         (IOMUX_PINCM32)
#define GPIO_orangepi_bridge_uart_IOMUX_RX_FUNC               IOMUX_PINCM33_PF_UART2_RX
#define GPIO_orangepi_bridge_uart_IOMUX_TX_FUNC               IOMUX_PINCM32_PF_UART2_TX
#define orangepi_bridge_uart_BAUD_RATE                                  (115200)
#define orangepi_bridge_uart_IBRD_32_MHZ_115200_BAUD                        (17)
#define orangepi_bridge_uart_FBRD_32_MHZ_115200_BAUD                        (23)
/* Defines for UART_3 */
#define UART_3_INST                                                        UART3
#define UART_3_INST_FREQUENCY                                           32000000
#define UART_3_INST_IRQHandler                                  UART3_IRQHandler
#define UART_3_INST_INT_IRQN                                      UART3_INT_IRQn
#define GPIO_UART_3_RX_PORT                                                GPIOB
#define GPIO_UART_3_TX_PORT                                                GPIOB
#define GPIO_UART_3_RX_PIN                                        DL_GPIO_PIN_13
#define GPIO_UART_3_TX_PIN                                        DL_GPIO_PIN_12
#define GPIO_UART_3_IOMUX_RX                                     (IOMUX_PINCM30)
#define GPIO_UART_3_IOMUX_TX                                     (IOMUX_PINCM29)
#define GPIO_UART_3_IOMUX_RX_FUNC                      IOMUX_PINCM30_PF_UART3_RX
#define GPIO_UART_3_IOMUX_TX_FUNC                      IOMUX_PINCM29_PF_UART3_TX
#define UART_3_BAUD_RATE                                                (115200)
#define UART_3_IBRD_32_MHZ_115200_BAUD                                      (17)
#define UART_3_FBRD_32_MHZ_115200_BAUD                                      (23)




/* Defines for IMU_SPI */
#define IMU_SPI_INST                                                       SPI1
#define IMU_SPI_INST_IRQHandler                                 SPI1_IRQHandler
#define IMU_SPI_INST_INT_IRQN                                     SPI1_INT_IRQn
#define GPIO_IMU_SPI_PICO_PORT                                            GPIOB
#define GPIO_IMU_SPI_PICO_PIN                                     DL_GPIO_PIN_8
#define GPIO_IMU_SPI_IOMUX_PICO                                 (IOMUX_PINCM25)
#define GPIO_IMU_SPI_IOMUX_PICO_FUNC                 IOMUX_PINCM25_PF_SPI1_PICO
#define GPIO_IMU_SPI_POCI_PORT                                            GPIOB
#define GPIO_IMU_SPI_POCI_PIN                                     DL_GPIO_PIN_7
#define GPIO_IMU_SPI_IOMUX_POCI                                 (IOMUX_PINCM24)
#define GPIO_IMU_SPI_IOMUX_POCI_FUNC                 IOMUX_PINCM24_PF_SPI1_POCI
/* GPIO configuration for IMU_SPI */
#define GPIO_IMU_SPI_SCLK_PORT                                            GPIOB
#define GPIO_IMU_SPI_SCLK_PIN                                     DL_GPIO_PIN_9
#define GPIO_IMU_SPI_IOMUX_SCLK                                 (IOMUX_PINCM26)
#define GPIO_IMU_SPI_IOMUX_SCLK_FUNC                 IOMUX_PINCM26_PF_SPI1_SCLK



/* Port definition for Pin Group GPIO */
#define GPIO_PORT                                                        (GPIOA)

/* Defines for BUZZER: GPIOA.7 with pinCMx 14 on package pin 49 */
#define GPIO_BUZZER_PIN                                          (DL_GPIO_PIN_7)
#define GPIO_BUZZER_IOMUX                                        (IOMUX_PINCM14)
/* Port definition for Pin Group GPIO_IMU */
#define GPIO_IMU_PORT                                                    (GPIOB)

/* Defines for CS: GPIOB.6 with pinCMx 23 on package pin 58 */
#define GPIO_IMU_CS_PIN                                          (DL_GPIO_PIN_6)
#define GPIO_IMU_CS_IOMUX                                        (IOMUX_PINCM23)
/* Port definition for Pin Group ENCODER */
#define ENCODER_PORT                                                     (GPIOB)

/* Defines for ENCODER_RA: GPIOB.4 with pinCMx 17 on package pin 52 */
// pins affected by this interrupt request:["ENCODER_RA","ENCODER_RB","ENCODER_LA","ENCODER_LB"]
#define ENCODER_INT_IRQN                                        (GPIOB_INT_IRQn)
#define ENCODER_INT_IIDX                        (DL_INTERRUPT_GROUP1_IIDX_GPIOB)
#define ENCODER_ENCODER_RA_IIDX                              (DL_GPIO_IIDX_DIO4)
#define ENCODER_ENCODER_RA_PIN                                   (DL_GPIO_PIN_4)
#define ENCODER_ENCODER_RA_IOMUX                                 (IOMUX_PINCM17)
/* Defines for ENCODER_RB: GPIOB.5 with pinCMx 18 on package pin 53 */
#define ENCODER_ENCODER_RB_IIDX                              (DL_GPIO_IIDX_DIO5)
#define ENCODER_ENCODER_RB_PIN                                   (DL_GPIO_PIN_5)
#define ENCODER_ENCODER_RB_IOMUX                                 (IOMUX_PINCM18)
/* Defines for ENCODER_LA: GPIOB.10 with pinCMx 27 on package pin 62 */
#define ENCODER_ENCODER_LA_IIDX                             (DL_GPIO_IIDX_DIO10)
#define ENCODER_ENCODER_LA_PIN                                  (DL_GPIO_PIN_10)
#define ENCODER_ENCODER_LA_IOMUX                                 (IOMUX_PINCM27)
/* Defines for ENCODER_LB: GPIOB.11 with pinCMx 28 on package pin 63 */
#define ENCODER_ENCODER_LB_IIDX                             (DL_GPIO_IIDX_DIO11)
#define ENCODER_ENCODER_LB_PIN                                  (DL_GPIO_PIN_11)
#define ENCODER_ENCODER_LB_IOMUX                                 (IOMUX_PINCM28)
/* Port definition for Pin Group GPIO_LED */
#define GPIO_LED_PORT                                                    (GPIOB)

/* Defines for R: GPIOB.26 with pinCMx 57 on package pin 28 */
#define GPIO_LED_R_PIN                                          (DL_GPIO_PIN_26)
#define GPIO_LED_R_IOMUX                                         (IOMUX_PINCM57)
/* Defines for G: GPIOB.22 with pinCMx 50 on package pin 21 */
#define GPIO_LED_G_PIN                                          (DL_GPIO_PIN_22)
#define GPIO_LED_G_IOMUX                                         (IOMUX_PINCM50)
/* Defines for B: GPIOB.27 with pinCMx 58 on package pin 29 */
#define GPIO_LED_B_PIN                                          (DL_GPIO_PIN_27)
#define GPIO_LED_B_IOMUX                                         (IOMUX_PINCM58)


/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_PWM_0_init(void);
void SYSCFG_DL_PWM_1_init(void);
void SYSCFG_DL_SPEED_TICK_init(void);
void SYSCFG_DL_UART_1_init(void);
void SYSCFG_DL_orangepi_bridge_uart_init(void);
void SYSCFG_DL_UART_3_init(void);
void SYSCFG_DL_IMU_SPI_init(void);


bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
