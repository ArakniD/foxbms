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
 * @file    sim100.c
 * @author  github@ArakniD
 * @date    14.01.2020
 * @ingroup DRIVERS
 * @prefix  SIM100
 *
 * @brief   Driver for the isolation monitoring
 *
 * main file of Sendyne SIM100 driver
 *
 */

#ifndef SIM100_H_
#define SIM100_H_

/*================== Includes ===============================================*/
#include "general.h"

#include "io.h"
#include "timer.h"
/*================== Macros and Definitions =================================*/

/**
 * symbolic names for the different operating states Bender Isometer.
 * Defined through the duty cycle of the measurement signal.
 * @ingroup ISO
 */
typedef enum {
    SIM100_RESIST_MEAS_GOOD      = 0,        /* valid normal measurement available and ok*/
    SIM100_RESIST_ESTIM_GOOD     = 1,        /* SPEEDSTART estimation ok */
    SIM100_RESIST_MEAS_BAD       = 2,        /* valid normal measurement available and nok*/
    SIM100_RESIST_ESTIM_BAD      = 3,        /* SPEEDSTART estimation nok */
    SIM100_RESIST_ESTIM_UNKNOWN  = 4,        /* SPEEDSTART estimation unknown */
    SIM100_RESIST_MEAS_UNKNOWN   = 5,        /* valid normal measurement available but unknown */
    SIM100_GROUND_ERROR          = 6,        /* */
    SIM100_IMD_ERROR             = 7,        /* */
    SIM100_STATE_UNDEFINED       = 8,        /* */
    SIM100_TODO_9                = 9,        /* */
    SIM100_TODO_10		         = 10,       /* */
    SIM100_MEAS_NOT_VALID        = 11,       /* Measurement results are not valid*/
    SIM100_TODO_12               = 12,       /* */
    SIM100_TODO_13               = 13,       /* */
    SIM100_TODO_14               = 14,       /* */
    SIM100_UNINITIALIZED         = 15,       /* */
} SIM100_STATE_e;

#define SIM100_ISO_ST_HardwareError	   (1<<7)
#define SIM100_ISO_ST_NoNewEstimates   (1<<6)
#define SIM100_ISO_ST_HighUncertanity  (1<<5)
#define SIM100_ISO_ST_Undefined        (1<<4)
#define SIM100_ISO_ST_HighBatVoltage   (1<<3)
#define SIM100_ISO_ST_LowBatVoltage    (1<<2)
#define SIM100_ISO_ST_ISO_OK           (0b00)
#define SIM100_ISO_ST_ISO_WARN         (0b10)
#define SIM100_ISO_ST_ISO_FAULT        (0b11)

#define SIM100_HW_ERR_VX2               (1<<7)
#define SIM100_HW_ERR_VX1               (1<<6)
#define SIM100_HW_ERR_CH                (1<<5)
#define SIM100_HW_ERR_VXR               (1<<4)
#define SIM100_HW_ERR_VEXI              (1<<3)
#define SIM100_HW_ERR_VPWR              (1<<2)
#define SIM100_HW_ERR_Undefined		    (0b11)

/*================== Extern Constant and Variable Declarations ==============*/

/*================== Extern Function Prototypes =============================*/
/**
 * @brief Software initialization of Timer-module
 * @param cycleTime     cyclic call time of SIM100_MeasureResistance function
 */
extern void SIM100_Init(uint8_t cycleTime);

/**
 * @brief Software DeInitalization of Timer-module
 */
extern void SIM100_DeInit(void);

/**
 * @brief Interface function which delivers the actual signal measurement (duty cyle) and evaluation.
 *        Use of intervals because of measuring and signal inaccuracy. The evaluated results are
 *        finally written in the database.
 * @param state             pointer to write measurement state into
 * @param resistance        pointer to write measured resistance into
 *
 * @return E_OK if no error occurred, otherwise E_NOT_OK
 */
extern STD_RETURN_TYPE_e SIM100_MeasureResistance(STD_RETURN_TYPE_e *state, uint32_t* resistance);

#endif /* SIM100_H_ */
