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



/* Defines for PWM_LEFT */
#define PWM_LEFT_INST                                                      TIMG0
#define PWM_LEFT_INST_IRQHandler                                TIMG0_IRQHandler
#define PWM_LEFT_INST_INT_IRQN                                  (TIMG0_INT_IRQn)
#define PWM_LEFT_INST_CLK_FREQ                                          32000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_LEFT_C0_PORT                                              GPIOA
#define GPIO_PWM_LEFT_C0_PIN                                      DL_GPIO_PIN_12
#define GPIO_PWM_LEFT_C0_IOMUX                                   (IOMUX_PINCM34)
#define GPIO_PWM_LEFT_C0_IOMUX_FUNC                  IOMUX_PINCM34_PF_TIMG0_CCP0
#define GPIO_PWM_LEFT_C0_IDX                                 DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWM_LEFT_C1_PORT                                              GPIOA
#define GPIO_PWM_LEFT_C1_PIN                                      DL_GPIO_PIN_13
#define GPIO_PWM_LEFT_C1_IOMUX                                   (IOMUX_PINCM35)
#define GPIO_PWM_LEFT_C1_IOMUX_FUNC                  IOMUX_PINCM35_PF_TIMG0_CCP1
#define GPIO_PWM_LEFT_C1_IDX                                 DL_TIMER_CC_1_INDEX

/* Defines for PWM_RIGHT */
#define PWM_RIGHT_INST                                                    TIMG12
#define PWM_RIGHT_INST_IRQHandler                              TIMG12_IRQHandler
#define PWM_RIGHT_INST_INT_IRQN                                (TIMG12_INT_IRQn)
#define PWM_RIGHT_INST_CLK_FREQ                                         32000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_RIGHT_C0_PORT                                             GPIOA
#define GPIO_PWM_RIGHT_C0_PIN                                     DL_GPIO_PIN_14
#define GPIO_PWM_RIGHT_C0_IOMUX                                  (IOMUX_PINCM36)
#define GPIO_PWM_RIGHT_C0_IOMUX_FUNC                IOMUX_PINCM36_PF_TIMG12_CCP0
#define GPIO_PWM_RIGHT_C0_IDX                                DL_TIMER_CC_0_INDEX

/* Defines for PWM_RIGHT_IN1 */
#define PWM_RIGHT_IN1_INST                                                 TIMA1
#define PWM_RIGHT_IN1_INST_IRQHandler                           TIMA1_IRQHandler
#define PWM_RIGHT_IN1_INST_INT_IRQN                             (TIMA1_INT_IRQn)
#define PWM_RIGHT_IN1_INST_CLK_FREQ                                     32000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_RIGHT_IN1_C0_PORT                                         GPIOA
#define GPIO_PWM_RIGHT_IN1_C0_PIN                                 DL_GPIO_PIN_15
#define GPIO_PWM_RIGHT_IN1_C0_IOMUX                              (IOMUX_PINCM37)
#define GPIO_PWM_RIGHT_IN1_C0_IOMUX_FUNC             IOMUX_PINCM37_PF_TIMA1_CCP0
#define GPIO_PWM_RIGHT_IN1_C0_IDX                            DL_TIMER_CC_0_INDEX



/* Defines for UART_BOARD */
#define UART_BOARD_INST                                                    UART0
#define UART_BOARD_INST_FREQUENCY                                       32000000
#define UART_BOARD_INST_IRQHandler                              UART0_IRQHandler
#define UART_BOARD_INST_INT_IRQN                                  UART0_INT_IRQn
#define GPIO_UART_BOARD_RX_PORT                                            GPIOA
#define GPIO_UART_BOARD_TX_PORT                                            GPIOA
#define GPIO_UART_BOARD_RX_PIN                                    DL_GPIO_PIN_11
#define GPIO_UART_BOARD_TX_PIN                                    DL_GPIO_PIN_10
#define GPIO_UART_BOARD_IOMUX_RX                                 (IOMUX_PINCM22)
#define GPIO_UART_BOARD_IOMUX_TX                                 (IOMUX_PINCM21)
#define GPIO_UART_BOARD_IOMUX_RX_FUNC                  IOMUX_PINCM22_PF_UART0_RX
#define GPIO_UART_BOARD_IOMUX_TX_FUNC                  IOMUX_PINCM21_PF_UART0_TX
#define UART_BOARD_BAUD_RATE                                            (115200)
#define UART_BOARD_IBRD_32_MHZ_115200_BAUD                                  (17)
#define UART_BOARD_FBRD_32_MHZ_115200_BAUD                                  (23)
/* Defines for UART_IR */
#define UART_IR_INST                                                       UART3
#define UART_IR_INST_FREQUENCY                                          32000000
#define UART_IR_INST_IRQHandler                                 UART3_IRQHandler
#define UART_IR_INST_INT_IRQN                                     UART3_INT_IRQn
#define GPIO_UART_IR_RX_PORT                                               GPIOA
#define GPIO_UART_IR_TX_PORT                                               GPIOB
#define GPIO_UART_IR_RX_PIN                                       DL_GPIO_PIN_25
#define GPIO_UART_IR_TX_PIN                                       DL_GPIO_PIN_12
#define GPIO_UART_IR_IOMUX_RX                                    (IOMUX_PINCM55)
#define GPIO_UART_IR_IOMUX_TX                                    (IOMUX_PINCM29)
#define GPIO_UART_IR_IOMUX_RX_FUNC                     IOMUX_PINCM55_PF_UART3_RX
#define GPIO_UART_IR_IOMUX_TX_FUNC                     IOMUX_PINCM29_PF_UART3_TX
#define UART_IR_BAUD_RATE                                               (115200)
#define UART_IR_IBRD_32_MHZ_115200_BAUD                                     (17)
#define UART_IR_FBRD_32_MHZ_115200_BAUD                                     (23)





/* Defines for OLED_CS: GPIOB.10 with pinCMx 27 on package pin 62 */
#define GPIO_OLED_OLED_CS_PORT                                           (GPIOB)
#define GPIO_OLED_OLED_CS_PIN                                   (DL_GPIO_PIN_10)
#define GPIO_OLED_OLED_CS_IOMUX                                  (IOMUX_PINCM27)
/* Defines for OLED_DC: GPIOA.7 with pinCMx 14 on package pin 49 */
#define GPIO_OLED_OLED_DC_PORT                                           (GPIOA)
#define GPIO_OLED_OLED_DC_PIN                                    (DL_GPIO_PIN_7)
#define GPIO_OLED_OLED_DC_IOMUX                                  (IOMUX_PINCM14)
/* Defines for OLED_SCLK: GPIOB.9 with pinCMx 26 on package pin 61 */
#define GPIO_OLED_OLED_SCLK_PORT                                         (GPIOB)
#define GPIO_OLED_OLED_SCLK_PIN                                  (DL_GPIO_PIN_9)
#define GPIO_OLED_OLED_SCLK_IOMUX                                (IOMUX_PINCM26)
/* Defines for OLED_MOSI: GPIOB.8 with pinCMx 25 on package pin 60 */
#define GPIO_OLED_OLED_MOSI_PORT                                         (GPIOB)
#define GPIO_OLED_OLED_MOSI_PIN                                  (DL_GPIO_PIN_8)
#define GPIO_OLED_OLED_MOSI_IOMUX                                (IOMUX_PINCM25)
/* Port definition for Pin Group GPIO_IMU */
#define GPIO_IMU_PORT                                                    (GPIOB)

/* Defines for IMU_SCL: GPIOB.6 with pinCMx 23 on package pin 58 */
#define GPIO_IMU_IMU_SCL_PIN                                     (DL_GPIO_PIN_6)
#define GPIO_IMU_IMU_SCL_IOMUX                                   (IOMUX_PINCM23)
/* Defines for IMU_SDA: GPIOB.7 with pinCMx 24 on package pin 59 */
#define GPIO_IMU_IMU_SDA_PIN                                     (DL_GPIO_PIN_7)
#define GPIO_IMU_IMU_SDA_IOMUX                                   (IOMUX_PINCM24)
/* Port definition for Pin Group GPIO_ENCODERS */
#define GPIO_ENCODERS_PORT                                               (GPIOB)

/* Defines for ENC_LEFT_A: GPIOB.0 with pinCMx 12 on package pin 47 */
// pins affected by this interrupt request:["ENC_LEFT_A","ENC_LEFT_B","ENC_RIGHT_A","ENC_RIGHT_B"]
#define GPIO_ENCODERS_INT_IRQN                                  (GPIOB_INT_IRQn)
#define GPIO_ENCODERS_INT_IIDX                  (DL_INTERRUPT_GROUP1_IIDX_GPIOB)
#define GPIO_ENCODERS_ENC_LEFT_A_IIDX                        (DL_GPIO_IIDX_DIO0)
#define GPIO_ENCODERS_ENC_LEFT_A_PIN                             (DL_GPIO_PIN_0)
#define GPIO_ENCODERS_ENC_LEFT_A_IOMUX                           (IOMUX_PINCM12)
/* Defines for ENC_LEFT_B: GPIOB.1 with pinCMx 13 on package pin 48 */
#define GPIO_ENCODERS_ENC_LEFT_B_IIDX                        (DL_GPIO_IIDX_DIO1)
#define GPIO_ENCODERS_ENC_LEFT_B_PIN                             (DL_GPIO_PIN_1)
#define GPIO_ENCODERS_ENC_LEFT_B_IOMUX                           (IOMUX_PINCM13)
/* Defines for ENC_RIGHT_A: GPIOB.2 with pinCMx 15 on package pin 50 */
#define GPIO_ENCODERS_ENC_RIGHT_A_IIDX                       (DL_GPIO_IIDX_DIO2)
#define GPIO_ENCODERS_ENC_RIGHT_A_PIN                            (DL_GPIO_PIN_2)
#define GPIO_ENCODERS_ENC_RIGHT_A_IOMUX                          (IOMUX_PINCM15)
/* Defines for ENC_RIGHT_B: GPIOB.3 with pinCMx 16 on package pin 51 */
#define GPIO_ENCODERS_ENC_RIGHT_B_IIDX                       (DL_GPIO_IIDX_DIO3)
#define GPIO_ENCODERS_ENC_RIGHT_B_PIN                            (DL_GPIO_PIN_3)
#define GPIO_ENCODERS_ENC_RIGHT_B_IOMUX                          (IOMUX_PINCM16)
/* Port definition for Pin Group GPIO_BOARD_IN */
#define GPIO_BOARD_IN_PORT                                               (GPIOA)

/* Defines for MOTOR_ENABLE: GPIOA.16 with pinCMx 38 on package pin 9 */
#define GPIO_BOARD_IN_MOTOR_ENABLE_PIN                          (DL_GPIO_PIN_16)
#define GPIO_BOARD_IN_MOTOR_ENABLE_IOMUX                         (IOMUX_PINCM38)
/* Defines for IMU_INT: GPIOA.17 with pinCMx 39 on package pin 10 */
#define GPIO_BOARD_IN_IMU_INT_PIN                               (DL_GPIO_PIN_17)
#define GPIO_BOARD_IN_IMU_INT_IOMUX                              (IOMUX_PINCM39)


/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_PWM_LEFT_init(void);
void SYSCFG_DL_PWM_RIGHT_init(void);
void SYSCFG_DL_PWM_RIGHT_IN1_init(void);
void SYSCFG_DL_UART_BOARD_init(void);
void SYSCFG_DL_UART_IR_init(void);


bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
