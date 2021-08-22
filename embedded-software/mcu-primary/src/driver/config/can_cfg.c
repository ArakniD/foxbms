/**
 *
 * @copyright &copy; 2010 - 2019, Fraunhofer-Gesellschaft zur Foerderung der
 *  angewandten Forschung e.V. All rights reserved.
 *
 * BSD 3-Clause License
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1.  Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 * 2.  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 * 3.  Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * We kindly request you to use one or more of the following phrases to refer
 * to foxBMS in your hardware, software, documentation or advertising
 * materials:
 *
 * &Prime;This product uses parts of foxBMS&reg;&Prime;
 *
 * &Prime;This product includes parts of foxBMS&reg;&Prime;
 *
 * &Prime;This product is derived from foxBMS&reg;&Prime;
 *
 */

/**
 * @file    can_cfg.c
 * @author  foxBMS Team
 * @date    12.07.2015 (date of creation)
 * @ingroup DRIVERS_CONF
 * @prefix  CAN
 *
 * @brief   Configuration for the CAN module
 *
 * The CAN bus settings and the received messages and their
 * reception handling are to be specified here.
 *
 */

/*================== Includes =============================================*/
#include "can_cfg.h"
//#include "cansignal_cfg.h"
#include "batterysystem_cfg.h"
#include "mcu.h"
#include "rcc_cfg.h"

/*================== Macros and Definitions ===============================*/

/*================== Constant and Variable Definitions ====================*/

/*================== Function Prototypes ==================================*/

/*================== Function Implementations =============================*/

/* ***************************************
 *  Set CAN settings here
 ****************************************/

CAN_HandleTypeDef hcan0 = {
        .Instance = CAN1,
        .State = HAL_CAN_STATE_RESET,
        .ErrorCode = HAL_CAN_ERROR_NONE,
#if (CAN0_BAUDRATE == 1000000)
#if (RCC_APB1_CLOCK == 45000000)
        .Init.Prescaler = 3,        /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/3/15 = 1.0MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif(RCC_APB1_CLOCK == 42000000)
        .Init.Prescaler = 3,        /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/3/14 = 1.0MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif (RCC_APB1_CLOCK == 32000000)
        .Init.Prescaler = 4,        /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_5TQ,    /* --> CAN = 32MHz/4/8 = 1.0MHz */
        .Init.TimeSeg2 = CAN_BS2_2TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#elif (CAN0_BAUDRATE == 500000)
#if (RCC_APB1_CLOCK == 45000000)
        .Init.Prescaler = 6,        /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/6/15 = 0.5MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif (RCC_APB1_CLOCK == 42000000)
        .Init.Prescaler = 6,        /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/6/14 = 0.5MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif (RCC_APB1_CLOCK == 32000000)
        .Init.Prescaler = 8,        /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_5TQ,    /* --> CAN = 32MHz/8/8 = 0.5MHz */
        .Init.TimeSeg2 = CAN_BS2_2TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#elif (CAN0_BAUDRATE == 250000)
#if (RCC_APB1_CLOCK == 45000000)
        .Init.Prescaler = 12,       /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/12/15 = 0.25MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif(RCC_APB1_CLOCK == 42000000)
        .Init.Prescaler = 12,       /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/12/14 = 0.25MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif (RCC_APB1_CLOCK == 32000000)
        .Init.Prescaler = 16,       /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_2TQ,    /* --> CAN = 32MHz/16/8 = 0.25MHz */
        .Init.TimeSeg2 = CAN_BS2_5TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#elif(CAN0_BAUDRATE == 125000)
#if (RCC_APB1_CLOCK == 45000000)
        .Init.Prescaler = 24,       /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/12/14 = 0.125MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif(RCC_APB1_CLOCK == 42000000)
        .Init.Prescaler = 24,       /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/12/14 = 0.125MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif (RCC_APB1_CLOCK == 32000000)
        .Init.Prescaler = 32,       /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_2TQ,    /* --> CAN = 32MHz/16/8 = 0.125MHz */
        .Init.TimeSeg2 = CAN_BS2_5TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#endif
        .Init.Mode = CAN_MODE_NORMAL,  /* for test purpose, without connected can-bus use LOOPBACK mode */
        .Init.SyncJumpWidth = CAN_SJW_1TQ,
        .Init.TimeTriggeredMode = DISABLE,   /* time triggerd communication mode */
                            /* DISABLE: no influence */
                            /* ENABLE: saves timestamps for received and transmitted messages. See reference manual for more information. */
                            /* DISABLE: Manually re-initialize CAN and wait for 128 * 11 recessive bits */
        .Init.AutoBusOff = ENABLE,    /* automatic bus-off management */
                            /* ENABLE: automatically leave bus-off mode after 128 * 11 recessive bits */
        .Init.AutoWakeUp = ENABLE,    /* automatic wake-up mode */
                            /* ENABLE: automatically leave sleep mode on message receiving */
                            /* DISABLE: SLEEP bit needs to be deleted by software */
        .Init.AutoRetransmission = DISABLE,   /* automatic retransition mode; */
                            /* DISABLE: retransmit the message until it has been successfully transmitted */
                            /* ENABLE: transmit only once, independently of transmission result */
        .Init.ReceiveFifoLocked = ENABLE,    /* Receive FIFO locked against overrun. */
                            /* DISABLE: A new incoming message overwrites the last received message. */
                            /* ENABLE: Once a receive FIFO is full the next incoming message will be discarded. */
        .Init.TransmitFifoPriority = ENABLE,   /* Transmit FIFO priority */
                            /* DISABLE: driven by identifier of message. Lower identifier equals higher priority */
                            /* ENABLE: driven chronologically */
};



CAN_HandleTypeDef hcan1 = {
        .Instance = CAN2,
        .State = HAL_CAN_STATE_RESET,
        .ErrorCode = HAL_CAN_ERROR_NONE,
#if (CAN1_BAUDRATE == 1000000)
#if (RCC_APB1_CLOCK  ==  45000000)
        .Init.Prescaler = 3,        /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/3/15 = 1.0MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif(RCC_APB1_CLOCK  ==  42000000)
        .Init.Prescaler = 3,        /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/3/14 = 1.0MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif RCC_APB1_CLOCK  ==  32000000
        .Init.Prescaler = 4,        /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_5TQ,    /* --> CAN = 32MHz/4/8 = 1.0MHz */
        .Init.TimeSeg2 = CAN_BS2_2TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#elif (CAN1_BAUDRATE == 500000)
#if (RCC_APB1_CLOCK == 45000000)
        .Init.Prescaler = 6,        /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/6/15 = 0.5MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif(RCC_APB1_CLOCK == 42000000)
        .Init.Prescaler = 6,        /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/6/14 = 0.5MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif (RCC_APB1_CLOCK == 32000000)
        .Init.Prescaler = 8,        /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_5TQ,    /* --> CAN = 32MHz/8/8 = 0.5MHz */
        .Init.TimeSeg2 = CAN_BS2_2TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#elif (CAN1_BAUDRATE == 250000)
#if (RCC_APB1_CLOCK == 45000000)
        .Init.Prescaler = 12,       /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/12/15 = 0.25MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif (RCC_APB1_CLOCK == 42000000)
        .Init.Prescaler = 12,       /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/12/14 = 0.25MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif (RCC_APB1_CLOCK == 32000000)
        .Init.Prescaler = 16,       /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_5TQ,    /* --> CAN = 32MHz/16/8 = 0.25MHz */
        .Init.TimeSeg2 = CAN_BS2_2TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#elif (CAN1_BAUDRATE == 125000)
#if (RCC_APB1_CLOCK == 45000000)
        .Init.Prescaler = 24,       /* CAN_CLOCK = APB1 = 45MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 45MHz/12/14 = 0.125MHz */
        .Init.TimeSeg2 = CAN_BS2_8TQ,
#elif (RCC_APB1_CLOCK == 42000000)
        .Init.Prescaler = 24,       /* CAN_CLOCK = APB1 = 42MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_6TQ,    /* --> CAN = 42MHz/12/14 = 0.125MHz */
        .Init.TimeSeg2 = CAN_BS2_7TQ,
#elif (RCC_APB1_CLOCK == 32000000)
        .Init.Prescaler = 32,       /* CAN_CLOCK = APB1 = 32MHz */
                                    /* resulting CAN speed: APB1/prescaler/sumOfTimequants */
                                    /* sum: 1tq for sync + TimeSeg1 + TimeSeg2 */
        .Init.TimeSeg1 = CAN_BS1_5TQ,    /* --> CAN = 32MHz/16/8 = 0.125MHz */
        .Init.TimeSeg2 = CAN_BS2_2TQ,
#else
#error "Please configure CAN Baudrate according to your clock configuration "
#endif
#endif
        .Init.Mode = CAN_MODE_NORMAL,    /* for test purpose, without connected can-bus use LOOPBACK mode */
        .Init.SyncJumpWidth = CAN_SJW_1TQ,
        .Init.TimeTriggeredMode = DISABLE,    /* time triggerd communication mode */
                            /* DISABLE: no influence */
                            /* ENABLE: saves timestamps for received and transmitted messages. See reference manual for more information. */
        .Init.AutoBusOff = ENABLE,    /* automatic bus-off management */
                            /* DISABLE: Manually re-initialize CAN and wait for 128 * 11 recessive bits */
                            /* ENABLE: automatically leave bus-off mode after 128 * 11 recessive bits */
        .Init.AutoWakeUp = ENABLE,     /* automatic wake-up mode */
                            /* ENABLE: automatically leave sleep mode on message receiving */
                            /* DISABLE: SLEEP bit needs to be deleted by software */
        .Init.AutoRetransmission = DISABLE,     /* automatic retransition mode; */
                            /* DISABLE: retransmit the message until it has been successfully transmitted */
                            /* ENABLE: transmit only once, independently of transmission result */
        .Init.ReceiveFifoLocked = ENABLE,    /* Receive FIFO locked against overrun. */
                            /* DISABLE: A new incoming message overwrites the last received message. */
                            /* ENABLE: Once a receive FIFO is full the next incoming message will be discarded. */
        .Init.TransmitFifoPriority = ENABLE,     /* Transmit FIFO priority */
                            /* DISABLE: driven by identifier of message. Lower identifier equals higher priority */
                            /* ENABLE: driven chronologically */
};



