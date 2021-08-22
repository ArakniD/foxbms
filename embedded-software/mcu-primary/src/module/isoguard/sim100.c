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

/*================== Includes ===============================================*/
#include "isoguard.h"

#include "database.h"
#include "diag.h"
#include "sim100.h"

/*================== Macros and Definitions =================================*/

/*================== Static Constant and Variable Definitions ===============*/

/*================== Extern Constant and Variable Definitions ===============*/

/*================== Static Function Prototypes =============================*/

/*================== Static Function Implementations ========================*/

/*================== Extern Function Implementations ========================*/
void SIM100_Init(uint8_t cycleTime)
{
#warning "SIM100_Init() needs work"
}

void SIM100_DeInit(void)
{
#warning "SIM100_DeInit() needs work"

}

STD_RETURN_TYPE_e SIM100_MeasureResistance(STD_RETURN_TYPE_e *state, uint32_t* resistance)
{
	STD_RETURN_TYPE_e retVal = E_NOT_OK;
	static DATA_BLOCK_ISOM_SIM100_s sim100_tab = {0};
	static DATA_BLOCK_CELLVOLTAGE_s volt_tab;
	uint32_t timenow = OS_getOSSysTick();

	/* Read out measurement data */
	DB_ReadBlock(&sim100_tab, DATA_BLOCK_ID_ISO_SIM100);
	DB_ReadBlock(&volt_tab, DATA_BLOCK_ID_CELLVOLTAGE);

	/* Verify that the sample is valid and it's within a sane amount of time */
	if (sim100_tab.valid == 0 && (timenow - sim100_tab.timestamp) < 10000) {
		/* Check error states of hardware are ok */
		/* Check all status bits are ok */
		if (sim100_tab.error_bits == 0
		&& (sim100_tab.isolation_bits & SIM100_ISO_ST_ISO_FAULT) != SIM100_ISO_ST_ISO_FAULT) {
			/* Check voltage is within known values */
			if ( volt_tab.packVoltage_mV > ( sim100_tab.voltage_battery * 1.1)
			||   volt_tab.packVoltage_mV < ( sim100_tab.voltage_battery * 0.9) )
			{
				/* Voltage is out too much! */
				*state = 1;
			} else {
				*state = 0;
				/* Use the average resistance of both Rp and Rn */
				*resistance = (sim100_tab.resistance_negative_kOhm
						     + sim100_tab.resistance_positive_kOhm) / 2;
			}
		} else {
			/* Error bits are set, voltages, isolation etc out of range */
			*state = 1;
		}
	} else {
		/* No data available at all */
		*state = 1;
	}

	return retVal;
}
