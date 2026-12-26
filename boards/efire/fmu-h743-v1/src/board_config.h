/****************************************************************************
 *
 *   Copyright (c) 2016-2022 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file board_config.h
 *
 * efire FMU-H743-v1 internal definitions
 */

#pragma once

/****************************************************************************************************
 * Included Files
 ****************************************************************************************************/

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>


#include <stm32_gpio.h>

/****************************************************************************************************
 * Definitions
 ****************************************************************************************************/

/* LEDs are driven push-pull, active low (N_ prefix) */

#  define GPIO_nLED_RED         /* PD10 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_50MHz|GPIO_OUTPUT_SET|GPIO_PORTD|GPIO_PIN10)
#  define GPIO_nLED_BLUE        /* PD11 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_50MHz|GPIO_OUTPUT_SET|GPIO_PORTD|GPIO_PIN11)

#  define BOARD_HAS_CONTROL_STATUS_LEDS      1
#  define BOARD_OVERLOAD_LED     LED_RED
#  define BOARD_ARMED_LED        LED_BLUE
#  define BOARD_ARMED_STATE_LED  LED_BLUE

/*
 * ADC channels
 *
 * These are the channel numbers of the ADCs of the microcontroller that
 * can be used by the Px4 Firmware in the adc driver
 */

/* ADC defines to be used in sensors.cpp to read from a particular channel */

#define ADC1_CH(n)                  (n)

/* Define GPIO pins used as ADC N.B. Channel numbers must match below  */

#define PX4_ADC_GPIO  \
	/* PA2  */  GPIO_ADC12_INP14,  \
	/* PA4  */  GPIO_ADC12_INP18,  \
	/* PB1  */  GPIO_ADC12_INP5,   \
	/* PC4  */  GPIO_ADC12_INP4,   \
	/* PC5  */  GPIO_ADC12_INP8

/* Define Channel numbers must match above GPIO pin IN(n) */

#define ADC_BATTERY1_VOLTAGE_CHANNEL  /* PC5 */  ADC1_CH(8)    /* BAT1_V, 10k/1k divider */
#define ADC_BATTERY1_CURRENT_CHANNEL  /* PC4 */  ADC1_CH(4)    /* BAT1_I, INA199A1 (50 V/V) */
#define ADC_BATTERY2_VOLTAGE_CHANNEL  /* PB1 */  ADC1_CH(5)    /* BAT2_V, 10k/1k divider */
#define ADC_BATTERY2_CURRENT_CHANNEL  /* PA2 */  ADC1_CH(14)   /* BAT2_I, INA199A1 (50 V/V) */
#define ADC_SCALED_V5_CHANNEL         /* PA4 */  ADC1_CH(18)   /* 5V rail, 10k/10k divider */
/* PC1 is an unused airspeed divider pad (floating, not converted) */

#define ADC_CHANNELS \
	((1 << ADC_BATTERY1_VOLTAGE_CHANNEL) | \
	 (1 << ADC_BATTERY1_CURRENT_CHANNEL) | \
	 (1 << ADC_BATTERY2_VOLTAGE_CHANNEL) | \
	 (1 << ADC_BATTERY2_CURRENT_CHANNEL) | \
	 (1 << ADC_SCALED_V5_CHANNEL))

#define SYSTEM_ADC_BASE STM32_ADC1_BASE

#define BOARD_ADC_OPEN_CIRCUIT_V     (5.6f)

/* Battery voltage dividers: 10k top / 1k bottom -> ratio 11 */

#define BOARD_BATTERY1_V_DIV     (11.0f)
#define BOARD_BATTERY2_V_DIV     (11.0f)

/* Battery current: INA199A1 (50 V/V) on a 0.5 mOhm shunt, direct to ADC
 * A/V = 1 / (0.0005 Ohm * 50) = 40
 */

#define BOARD_BATTERY1_A_PER_V   (40.0f)
#define BOARD_BATTERY2_A_PER_V   (40.0f)

#define UAVCAN_NUM_IFACES_RUNTIME  1

/* PWM
 */
#define DIRECT_PWM_OUTPUT_CHANNELS   10


/* Power supply control and monitoring GPIOs */

#define BOARD_NUMBER_BRICKS             2

/* Sensor 3.3V rail enable (PB2, active high) */

#define GPIO_VDD_3V3_SENSORS_EN  /* PB2 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTB|GPIO_PIN2)


/* Define True logic Power Control in arch agnostic form */

#define VDD_3V3_SENSORS_EN(on_true)       px4_arch_gpiowrite(GPIO_VDD_3V3_SENSORS_EN, (on_true))


/* Tone alarm output */

#define TONE_ALARM_TIMER        3  /* Timer 3 */
#define TONE_ALARM_CHANNEL      3  /* PB0 TIM3_CH3 */

#define GPIO_BUZZER_1           /* PB0 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTB|GPIO_PIN0)

#define GPIO_TONE_ALARM_IDLE    GPIO_BUZZER_1
#define GPIO_TONE_ALARM         GPIO_TIM3_CH3OUT_1

/* High-resolution timer */
#define HRT_TIMER               8  /* use timer8 for the HRT */
#define HRT_TIMER_CHANNEL       3  /* use capture/compare channel 3 */

/* Safety Switch (PC0, active low) */

#define GPIO_SAFETY_SWITCH_IN              /* PC0 */ (GPIO_INPUT|GPIO_PULLUP|GPIO_PORTC|GPIO_PIN0)
/* Enable the FMU to use the switch */
#define GPIO_BTN_SAFETY GPIO_SAFETY_SWITCH_IN

#define SDIO_SLOTNO                    0  /* Only one slot */
#define SDIO_MINOR                     0

/* SD card bringup does not work if performed on the IDLE thread because it
 * will cause waiting.  Use either:
 *
 *  CONFIG_BOARDCTL=y, OR
 *  CONFIG_BOARD_INITIALIZE=y && CONFIG_BOARD_INITTHREAD=y
 */

#if defined(CONFIG_BOARD_INITIALIZE) && !defined(CONFIG_BOARDCTL) && \
   !defined(CONFIG_BOARD_INITTHREAD)
#  warning SDIO initialization cannot be perfomed on the IDLE thread
#endif

/* No USB VBUS or brick valid signals on this board */

/* Servo rail is always powered */

#define BOARD_ADC_SERVO_VALID     (1)

/* Two batteries monitored on ADC, no power path valid signals */

#define BOARD_ADC_BRICK1_VALID    (1)
#define BOARD_ADC_BRICK2_VALID    (1)


/* This board provides a DMA pool and APIs */
#define BOARD_DMA_ALLOC_POOL_SIZE 5120

/* This board provides the board_on_reset interface */

#define BOARD_HAS_ON_RESET 1

#define PX4_GPIO_INIT_LIST { \
		PX4_ADC_GPIO,                     \
		GPIO_VDD_3V3_SENSORS_EN,          \
		GPIO_CAN2_TX,                     \
		GPIO_CAN2_RX,                     \
		GPIO_TONE_ALARM_IDLE,             \
		GPIO_SAFETY_SWITCH_IN,            \
		GPIO_nLED_RED,                    \
		GPIO_nLED_BLUE                    \
	}

#define BOARD_ENABLE_CONSOLE_BUFFER

#define BOARD_NUM_IO_TIMERS 4

__BEGIN_DECLS

/****************************************************************************************************
 * Public Types
 ****************************************************************************************************/

/****************************************************************************************************
 * Public data
 ****************************************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************************************
 * Public Functions
 ****************************************************************************************************/

/****************************************************************************
 * Name: stm32_sdio_initialize
 *
 * Description:
 *   Initialize SDIO-based MMC/SD card support
 *
 ****************************************************************************/

int stm32_sdio_initialize(void);

/****************************************************************************************************
 * Name: stm32_spiinitialize
 *
 * Description:
 *   Called to configure SPI chip select GPIO pins for the PX4FMU board.
 *
 ****************************************************************************************************/

extern void stm32_spiinitialize(void);

extern void stm32_usbinitialize(void);

extern void board_peripheral_reset(int ms);

#include <px4_platform_common/board_common.h>

#endif /* __ASSEMBLY__ */

__END_DECLS
