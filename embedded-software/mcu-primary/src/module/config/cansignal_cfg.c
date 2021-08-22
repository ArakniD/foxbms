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
 * @file    cansignal_cfg.c
 * @author  foxBMS Team
 * @date    16.09.2015 (date of creation)
 * @ingroup DRIVERS_CONF
 * @prefix  CANS
 *
 * @brief   Configuration of the messages and signal settings for the CAN driver
 *
 */

/*================== Includes ===============================================*/
#include <string.h>

#include "cansignal_cfg.h"
#include "batterysystem_cfg.h"
#include "batterycell_cfg.h"

#include "bal.h"
#include "database.h"
#include "diag.h"
#include "sox.h"
#include "sys.h"


/*================== Macros and Definitions =================================*/
static DATA_BLOCK_CURRENT_SENSOR_s cans_current_tab;

#define CANS_MODULSIGNALS_VOLT      (CAN1_SIG_Mod0_temp_valid_0_2 - CAN1_SIG_Mod0_volt_valid_0_2)
#define CANS_MODULSIGNALS_TEMP      (CAN1_SIG_Mod1_volt_valid_0_2 - CAN1_SIG_Mod0_temp_valid_0_2)


/*================== Static Function Prototypes =============================*/

static float cans_checkLimits(float value, uint32_t sigIdx);

/* TX/Getter functions */
static uint32_t cans_getvolt(uint32_t, void *);
static uint32_t cans_gettempering(uint32_t, void *);
static uint32_t cans_getcanerr(uint32_t, void *);
static uint32_t cans_gettemp(uint32_t, void *);
static uint32_t cans_getsoc(uint32_t, void *);
static uint32_t cans_getRecommendedOperatingCurrent(uint32_t, void *);
static uint32_t cans_getMaxAllowedPower(uint32_t, void *);
static uint32_t cans_getpower(uint32_t, void *);
static uint32_t cans_getcurr(uint32_t, void *);
static uint32_t cans_getPackVoltage(uint32_t, void *);
static uint32_t cans_getminmaxvolt(uint32_t, void *);
static uint32_t cans_getminmaxtemp(uint32_t, void *);
static uint32_t cans_getisoguard(uint32_t, void *);


/* RX/Setter functions */
static uint32_t cans_setcurr(uint32_t, void *);
static uint32_t cans_setstaterequest(uint32_t, void *);
static uint32_t cans_setdebug(uint32_t, void *);
static uint32_t cans_setSWversion(uint32_t, void *);


#ifdef CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED
static uint32_t cans_gettriggercurrent(uint32_t sigIdx, void *value);
#endif /* CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED */
static uint32_t cans_getsimrestart(uint32_t sigIdx, void *value);
static uint32_t cans_getturnexcitationoff(uint32_t sigIdx, void *value);
static uint32_t cans_getmaxworkingvoltage(uint32_t sigIdx, void *value);

/*================== Static Constant and Variable Definitions ===============*/

/*================== Extern Constant and Variable Definitions ===============*/

/* ***************************************
 *  Configure TX messages here
 ****************************************/

const CAN_MSG_TX_TYPE_s can_CAN0_messages_tx[] = {
#ifdef CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED
        { CAN0_MSG_BMS_CurrentTrigger,	0x35B, 8, 100, 20, NULL_PTR }    /*!< Current Sensor Trigger */
#endif /* CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED */
        { CON0_MSG_SIM_Excitation_Signal_Off		,0x110, 8, 100, 0, NULL_PTR },  /*!< SIM Disable Excitation Signal */
		{ CON0_MSG_SIM_Max_Battery_Working_Voltage	,0x111, 6, 100, 0, NULL_PTR },  /*!< SIM Set MAX Working Voltage */
		{ CON0_MSG_SIM_Restart						,0x112, 8, 100, 0, NULL_PTR },  /*!< SIM Request Restart */
		{ CON0_MSG_SIM_RequestMux					,0x115, 4, 100, 0, NULL_PTR },  /*!< SIM Request Data */
};

const CAN_MSG_TX_TYPE_s can_CAN1_messages_tx[] = {
        { CAN1_MSG_SystemState_0	,0x110, 8, 100, 0, NULL_PTR },  /*!< BMS system state 0 */
        { CAN1_MSG_SystemState_1	,0x111, 8, 100, 0, NULL_PTR },  /*!< BMS system state 1 */
        { CAN1_MSG_SystemState_2	,0x112, 8, 100, 0, NULL_PTR },  /*!< BMS system state 2 */

        { CAN1_MSG_SlaveState_0		,0x115, 8, 100, 0, NULL_PTR },  /*!< BMS slave state 0 */
        { CAN1_MSG_SlaveState_1		,0x116, 8, 100, 0, NULL_PTR },  /*!< BMS slave state 1 */

        { CAN1_MSG_RecOperatingCurrent,0x130, 8, 100, 30, NULL_PTR }, /*!< Maximum allowed current */
        { CAN1_MSG_SOP				,0x131, 8, 100, 30, NULL_PTR },   /*!< SOP */
        { CAN1_MSG_SOC				,0x140, 8, 1000, 30, NULL_PTR },  /*!< SOC */
        { CAN1_MSG_SOH				,0x150, 8, 5000, 30, NULL_PTR },  /*!< SOH */
        { CAN1_MSG_SOE				,0x160, 8, 1000, 30, NULL_PTR },  /*!< SOE */
        { CAN1_MSG_MinMaxCellVolt	,0x170, 8, 100, 30, NULL_PTR },   /*!< Cell voltages Min Max Average */
        { CAN1_MSG_SOV				,0x171, 8, 100, 30, NULL_PTR },   /*!< SOV */
        { CAN1_MSG_MinMaxCellTemp	,0x180, 8, 100, 30, NULL_PTR },   /*!< Cell temperatures Min Max Average */
        { CAN1_MSG_Tempering		,0x190, 8, 1000, 30, NULL_PTR },  /*!< Tempering */
        { CAN1_MSG_Insulation		,0x1A0, 8, 1000, 30, NULL_PTR },  /*!< Insulation */

        { CAN1_MSG_Power_0			,0x1D0, 8, 1000, 40, NULL_PTR },  /*!< Running average power 0 */
        { CAN1_MSG_Power_1			,0x1D1, 8, 1000, 40, NULL_PTR },  /*!< Running average power 1 */
        { CAN1_MSG_Power_2			,0x1D2, 8, 1000, 40, NULL_PTR },  /*!< Running average power 2 */
        { CAN1_MSG_Current_0		,0x1E0, 8, 1000, 40, NULL_PTR },  /*!< Running average current 0 */
        { CAN1_MSG_Current_1		,0x1E1, 8, 1000, 40, NULL_PTR },  /*!< Running average current 1 */
        { CAN1_MSG_Current_2		,0x1E2, 8, 1000, 40, NULL_PTR },  /*!< Running average current 2 */

        { CAN1_MSG_PackVoltage		,0x1F0, 8, 1000, 40, NULL_PTR },  /*!< Pack voltage */

        { CAN1_MSG_Mod0_Cellvolt_0	,0x200, 8, 200, 20, NULL_PTR },  /*!< Cell voltages module 0 cells 0 1 2 */
        { CAN1_MSG_Mod0_Cellvolt_1	,0x201, 8, 200, 20, NULL_PTR },  /*!< Cell voltages module 0 cells 3 4 5 */
        { CAN1_MSG_Mod0_Cellvolt_2	,0x202, 8, 200, 20, NULL_PTR },  /*!< Cell voltages module 0 cells 6 7 8 */
        { CAN1_MSG_Mod0_Cellvolt_3	,0x203, 8, 200, 20, NULL_PTR },  /*!< Cell voltages module 0 cells 9 10 11 */
        { CAN1_MSG_Mod0_Cellvolt_4	,0x204, 8, 200, 20, NULL_PTR },  /*!< Cell voltages module 0 cells 12 13 14 */
        { CAN1_MSG_Mod0_Cellvolt_5	,0x205, 8, 200, 20, NULL_PTR },  /*!< Cell voltages module 0 cells 15 16 17 */

        { CAN1_MSG_Mod0_Celltemp_0	,0x210, 8, 200, 30, NULL_PTR },  /*!< Cell temperatures module 0 cells 0 1 2 */
        { CAN1_MSG_Mod0_Celltemp_1	,0x211, 8, 200, 30, NULL_PTR },  /*!< Cell temperatures module 0 cells 3 4 5 */
        { CAN1_MSG_Mod0_Celltemp_2	,0x212, 8, 200, 30, NULL_PTR },  /*!< Cell temperatures module 0 cells 6 7 8 */
        { CAN1_MSG_Mod0_Celltemp_3	,0x213, 8, 200, 30, NULL_PTR },  /*!< Cell temperatures module 0 cells 9 10 11 */

        { CAN1_MSG_Mod1_Cellvolt_0	,0x220, 8, 200, 40, NULL_PTR },  /*!< Cell voltages module 1 cells 0 1 2 */
        { CAN1_MSG_Mod1_Cellvolt_1	,0x221, 8, 200, 40, NULL_PTR },  /*!< Cell voltages module 1 cells 3 4 5 */
        { CAN1_MSG_Mod1_Cellvolt_2	,0x222, 8, 200, 40, NULL_PTR },  /*!< Cell voltages module 1 cells 6 7 8 */
        { CAN1_MSG_Mod1_Cellvolt_3	,0x223, 8, 200, 40, NULL_PTR },  /*!< Cell voltages module 1 cells 9 10 11 */
        { CAN1_MSG_Mod1_Cellvolt_4	,0x224, 8, 200, 40, NULL_PTR },  /*!< Cell voltages module 1 cells 12 13 14 */
        { CAN1_MSG_Mod1_Cellvolt_5	,0x225, 8, 200, 40, NULL_PTR },  /*!< Cell voltages module 1 cells 15 16 17 */

        { CAN1_MSG_Mod1_Celltemp_0	,0x230, 8, 200, 50, NULL_PTR },  /*!< Cell temperatures module 1 cells 0 1 2 */
        { CAN1_MSG_Mod1_Celltemp_1	,0x231, 8, 200, 50, NULL_PTR },  /*!< Cell temperatures module 1 cells 3 4 5 */
        { CAN1_MSG_Mod1_Celltemp_2	,0x232, 8, 200, 50, NULL_PTR },  /*!< Cell temperatures module 1 cells 6 7 8 */
        { CAN1_MSG_Mod1_Celltemp_3	,0x233, 8, 200, 50, NULL_PTR },  /*!< Cell temperatures module 1 cells 9 10 11 */

        { CAN1_MSG_Mod2_Cellvolt_0	,0x240, 8, 200, 60, NULL_PTR },  /*!< Cell voltages module 2 cells 0 1 2 */
        { CAN1_MSG_Mod2_Cellvolt_1	,0x241, 8, 200, 60, NULL_PTR },  /*!< Cell voltages module 2 cells 3 4 5 */
        { CAN1_MSG_Mod2_Cellvolt_2	,0x242, 8, 200, 60, NULL_PTR },  /*!< Cell voltages module 2 cells 6 7 8 */
        { CAN1_MSG_Mod2_Cellvolt_3	,0x243, 8, 200, 60, NULL_PTR },  /*!< Cell voltages module 2 cells 9 10 11 */
        { CAN1_MSG_Mod2_Cellvolt_4	,0x244, 8, 200, 60, NULL_PTR },  /*!< Cell voltages module 2 cells 12 13 14 */
        { CAN1_MSG_Mod2_Cellvolt_5	,0x245, 8, 200, 60, NULL_PTR },  /*!< Cell voltages module 2 cells 15 16 17 */

        { CAN1_MSG_Mod2_Celltemp_0	,0x250, 8, 200, 70, NULL_PTR },  /*!< Cell temperatures module 2 cells 0 1 2 */
        { CAN1_MSG_Mod2_Celltemp_1	,0x251, 8, 200, 70, NULL_PTR },  /*!< Cell temperatures module 2 cells 3 4 5 */
        { CAN1_MSG_Mod2_Celltemp_2	,0x252, 8, 200, 70, NULL_PTR },  /*!< Cell temperatures module 2 cells 6 7 8 */
        { CAN1_MSG_Mod2_Celltemp_3	,0x253, 8, 200, 70, NULL_PTR },  /*!< Cell temperatures module 2 cells 9 10 11 */

        { CAN1_MSG_Mod3_Cellvolt_0	,0x260, 8, 200, 80, NULL_PTR },  /*!< Cell voltages module 3 cells 0 1 2 */
        { CAN1_MSG_Mod3_Cellvolt_1	,0x261, 8, 200, 80, NULL_PTR },  /*!< Cell voltages module 3 cells 3 4 5 */
        { CAN1_MSG_Mod3_Cellvolt_2	,0x262, 8, 200, 80, NULL_PTR },  /*!< Cell voltages module 3 cells 6 7 8 */
        { CAN1_MSG_Mod3_Cellvolt_3	,0x263, 8, 200, 80, NULL_PTR },  /*!< Cell voltages module 3 cells 9 10 11 */
        { CAN1_MSG_Mod3_Cellvolt_4	,0x264, 8, 200, 80, NULL_PTR },  /*!< Cell voltages module 3 cells 12 13 14 */
        { CAN1_MSG_Mod3_Cellvolt_5	,0x265, 8, 200, 80, NULL_PTR },  /*!< Cell voltages module 3 cells 15 16 17 */

        { CAN1_MSG_Mod3_Celltemp_0	,0x270, 8, 200, 90, NULL_PTR },  /*!< Cell temperatures module 3 cells 0 1 2 */
        { CAN1_MSG_Mod3_Celltemp_1	,0x271, 8, 200, 90, NULL_PTR },  /*!< Cell temperatures module 3 cells 3 4 5 */
        { CAN1_MSG_Mod3_Celltemp_2	,0x272, 8, 200, 90, NULL_PTR },  /*!< Cell temperatures module 3 cells 6 7 8 */
        { CAN1_MSG_Mod3_Celltemp_3	,0x273, 8, 200, 90, NULL_PTR },  /*!< Cell temperatures module 3 cells 9 10 11 */

        { CAN1_MSG_Mod4_Cellvolt_0	,0x280, 8, 200, 100, NULL_PTR },  /*!< Cell voltages module 4 cells 0 1 2 */
        { CAN1_MSG_Mod4_Cellvolt_1	,0x281, 8, 200, 100, NULL_PTR },  /*!< Cell voltages module 4 cells 3 4 5 */
        { CAN1_MSG_Mod4_Cellvolt_2	,0x282, 8, 200, 100, NULL_PTR },  /*!< Cell voltages module 4 cells 6 7 8 */
        { CAN1_MSG_Mod4_Cellvolt_3	,0x283, 8, 200, 100, NULL_PTR },  /*!< Cell voltages module 4 cells 9 10 11 */
        { CAN1_MSG_Mod4_Cellvolt_4	,0x284, 8, 200, 100, NULL_PTR },  /*!< Cell voltages module 4 cells 12 13 14 */
        { CAN1_MSG_Mod4_Cellvolt_5	,0x285, 8, 200, 100, NULL_PTR },  /*!< Cell voltages module 4 cells 15 16 17 */

        { CAN1_MSG_Mod4_Celltemp_0	,0x290, 8, 200, 110, NULL_PTR },  /*!< Cell temperatures module 4 cells 0 1 2 */
        { CAN1_MSG_Mod4_Celltemp_1	,0x291, 8, 200, 110, NULL_PTR },  /*!< Cell temperatures module 4 cells 3 4 5 */
        { CAN1_MSG_Mod4_Celltemp_2	,0x292, 8, 200, 110, NULL_PTR },  /*!< Cell temperatures module 4 cells 6 7 8 */
        { CAN1_MSG_Mod4_Celltemp_3	,0x293, 8, 200, 110, NULL_PTR },  /*!< Cell temperatures module 4 cells 9 10 11 */

        { CAN1_MSG_Mod5_Cellvolt_0	,0x2A0, 8, 200, 120, NULL_PTR },  /*!< Cell voltages module 5 cells 0 1 2 */
        { CAN1_MSG_Mod5_Cellvolt_1	,0x2A1, 8, 200, 120, NULL_PTR },  /*!< Cell voltages module 5 cells 3 4 5 */
        { CAN1_MSG_Mod5_Cellvolt_2	,0x2A2, 8, 200, 120, NULL_PTR },  /*!< Cell voltages module 5 cells 6 7 8 */
        { CAN1_MSG_Mod5_Cellvolt_3	,0x2A3, 8, 200, 120, NULL_PTR },  /*!< Cell voltages module 5 cells 9 10 11 */
        { CAN1_MSG_Mod5_Cellvolt_4	,0x2A4, 8, 200, 120, NULL_PTR },  /*!< Cell voltages module 5 cells 12 13 14 */
        { CAN1_MSG_Mod5_Cellvolt_5	,0x2A5, 8, 200, 120, NULL_PTR },  /*!< Cell voltages module 5 cells 15 16 17 */

        { CAN1_MSG_Mod5_Celltemp_0	,0x2B0, 8, 200, 130, NULL_PTR },  /*!< Cell temperatures module 5 cells 0 1 2 */
        { CAN1_MSG_Mod5_Celltemp_1	,0x2B1, 8, 200, 130, NULL_PTR },  /*!< Cell temperatures module 5 cells 3 4 5 */
        { CAN1_MSG_Mod5_Celltemp_2	,0x2B2, 8, 200, 130, NULL_PTR },  /*!< Cell temperatures module 5 cells 6 7 8 */
        { CAN1_MSG_Mod5_Celltemp_3	,0x2B3, 8, 200, 130, NULL_PTR },  /*!< Cell temperatures module 5 cells 9 10 11 */

        { CAN1_MSG_Mod6_Cellvolt_0	,0x2C0, 8, 200, 140, NULL_PTR },  /*!< Cell voltages module 6 cells 0 1 2 */
        { CAN1_MSG_Mod6_Cellvolt_1	,0x2C1, 8, 200, 140, NULL_PTR },  /*!< Cell voltages module 6 cells 3 4 5 */
        { CAN1_MSG_Mod6_Cellvolt_2	,0x2C2, 8, 200, 140, NULL_PTR },  /*!< Cell voltages module 6 cells 6 7 8 */
        { CAN1_MSG_Mod6_Cellvolt_3	,0x2C3, 8, 200, 140, NULL_PTR },  /*!< Cell voltages module 6 cells 9 10 11 */
        { CAN1_MSG_Mod6_Cellvolt_4	,0x2C4, 8, 200, 140, NULL_PTR },  /*!< Cell voltages module 6 cells 12 13 14 */
        { CAN1_MSG_Mod6_Cellvolt_5	,0x2C5, 8, 200, 140, NULL_PTR },  /*!< Cell voltages module 6 cells 15 16 17 */

        { CAN1_MSG_Mod6_Celltemp_0	,0x2D0, 8, 200, 150, NULL_PTR },  /*!< Cell temperatures module 6 cells 0 1 2 */
        { CAN1_MSG_Mod6_Celltemp_1	,0x2D1, 8, 200, 150, NULL_PTR },  /*!< Cell temperatures module 6 cells 3 4 5 */
        { CAN1_MSG_Mod6_Celltemp_2	,0x2D2, 8, 200, 150, NULL_PTR },  /*!< Cell temperatures module 6 cells 6 7 8 */
        { CAN1_MSG_Mod6_Celltemp_3	,0x2D3, 8, 200, 150, NULL_PTR },  /*!< Cell temperatures module 6 cells 9 10 11 */

        { CAN1_MSG_Mod7_Cellvolt_0	,0x2E0, 8, 200, 160, NULL_PTR },  /*!< Cell voltages module 7 cells 0 1 2 */
        { CAN1_MSG_Mod7_Cellvolt_1	,0x2E1, 8, 200, 160, NULL_PTR },  /*!< Cell voltages module 7 cells 3 4 5 */
        { CAN1_MSG_Mod7_Cellvolt_2	,0x2E2, 8, 200, 160, NULL_PTR },  /*!< Cell voltages module 7 cells 6 7 8 */
        { CAN1_MSG_Mod7_Cellvolt_3	,0x2E3, 8, 200, 160, NULL_PTR },  /*!< Cell voltages module 7 cells 9 10 11 */
        { CAN1_MSG_Mod7_Cellvolt_4	,0x2E4, 8, 200, 160, NULL_PTR },  /*!< Cell voltages module 7 cells 12 13 14 */
        { CAN1_MSG_Mod7_Cellvolt_5	,0x2E5, 8, 200, 160, NULL_PTR },  /*!< Cell voltages module 7 cells 15 16 17 */

        { CAN1_MSG_Mod7_Celltemp_0	,0x2F0, 8, 200, 170, NULL_PTR },  /*!< Cell temperatures module 7 cells 0 1 2 */
        { CAN1_MSG_Mod7_Celltemp_1	,0x2F1, 8, 200, 170, NULL_PTR },  /*!< Cell temperatures module 7 cells 3 4 5 */
        { CAN1_MSG_Mod7_Celltemp_2	,0x2F2, 8, 200, 170, NULL_PTR },  /*!< Cell temperatures module 7 cells 6 7 8 */
        { CAN1_MSG_Mod7_Celltemp_3	,0x2F3, 8, 200, 170, NULL_PTR },  /*!< Cell temperatures module 7 cells 9 10 11 */


};

const uint8_t can_CAN0_tx_length = sizeof(can_CAN0_messages_tx)/sizeof(can_CAN0_messages_tx[0]);
const uint8_t can_CAN1_tx_length = sizeof(can_CAN1_messages_tx)/sizeof(can_CAN1_messages_tx[0]);

/* ***************************************
 *  Configure RX messages here
 ****************************************/

/* Bypassed messages are --- ALSO --- to be configured here. See further down for bypass ID setting!  */
CAN_MSG_RX_TYPE_s can0_RxMsgs[] = {
#ifdef CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED
        { CAN0_MSG_IVT_Current,     		CAN_MSG_RX_NO_SHARED	,0x35C, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },   /*!< current sensor I   */
        { CAN0_MSG_IVT_Voltage_1,   		CAN_MSG_RX_NO_SHARED	,0x35D, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },   /*!< current sensor U1  */
        { CAN0_MSG_IVT_Voltage_2,   		CAN_MSG_RX_NO_SHARED	,0x35E, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },   /*!< current sensor U2  */
        { CAN0_MSG_IVT_Voltage_3,   		CAN_MSG_RX_NO_SHARED	,0x35F, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },   /*!< current sensor U3  */
        { CAN0_MSG_IVT_Temperature, 		CAN_MSG_RX_NO_SHARED	,0x525, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor T in cyclic mode  */
        { CAN0_MSG_IVT_Power,       		CAN_MSG_RX_NO_SHARED	,0x526, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor Power in cyclic mode  */
        { CAN0_MSG_IVT_CoulombCount,		CAN_MSG_RX_NO_SHARED	,0x527, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor C-C in cyclic mode  */
        { CAN0_MSG_IVT_EnergyCount, 		CAN_MSG_RX_NO_SHARED	,0x528, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor E-C in cyclic mode  */
#else /* CURRENT_SENSOR_ISABELLENHUETTE_CYCLIC */
        { CAN0_MSG_IVT_Current,     		CAN_MSG_RX_NO_SHARED	,0x521, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor I in cyclic mode   */
		{ CAN0_MSG_IVT_Voltage_1,   		CAN_MSG_RX_NO_SHARED	,0x522, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor U1 in cyclic mode  */
        { CAN0_MSG_IVT_Voltage_2,   		CAN_MSG_RX_NO_SHARED	,0x523, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor U2 in cyclic mode  */
        { CAN0_MSG_IVT_Voltage_3,   		CAN_MSG_RX_NO_SHARED	,0x524, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor U3 in cyclic mode  */
        { CAN0_MSG_IVT_Temperature, 		CAN_MSG_RX_NO_SHARED	,0x525, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor T in cyclic mode  */
        { CAN0_MSG_IVT_Power,       		CAN_MSG_RX_NO_SHARED	,0x526, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor Power in cyclic mode  */
        { CAN0_MSG_IVT_CoulombCount,		CAN_MSG_RX_NO_SHARED	,0x527, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor C-C in cyclic mode  */
        { CAN0_MSG_IVT_EnergyCount, 		CAN_MSG_RX_NO_SHARED	,0x528, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< current sensor E-C in cyclic mode  */
#endif /* CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED */
		/* SIM 100 RX Messages */
		{ CAN0_MSG_SIM_PART_NAME_0,        CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_PART_NAME_0        , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Part Name 0 */
		{ CAN0_MSG_SIM_PART_NAME_1,        CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_PART_NAME_1        , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Part Name 1 */
		{ CAN0_MSG_SIM_PART_NAME_2,        CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_PART_NAME_2        , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Part Name 2 */
		{ CAN0_MSG_SIM_PART_NAME_3,        CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_PART_NAME_3        , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Part Name 3 */
		{ CAN0_MSG_SIM_VERSION_0,          CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_VERSION_0          , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Version 0 */
		{ CAN0_MSG_SIM_VERSION_1,          CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_VERSION_1          , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Version 1 */
		{ CAN0_MSG_SIM_VERSION_2,          CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_VERSION_2          , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Version 2 */
		{ CAN0_MSG_SIM_SERIAL_NUMBER_0,    CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_SERIAL_NUMBER_0    , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Serial Num 0 */
		{ CAN0_MSG_SIM_SERIAL_NUMBER_1,    CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_SERIAL_NUMBER_1    , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Serial Num 1 */
		{ CAN0_MSG_SIM_SERIAL_NUMBER_2,    CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_SERIAL_NUMBER_2    , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Serial Num 2 */
		{ CAN0_MSG_SIM_SERIAL_NUMBER_3,    CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_SERIAL_NUMBER_3    , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Serial Num 3 */
		{ CAN0_MSG_SIM_TEMPERATURE,        CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_TEMPERATURE        , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Temperature */
		{ CAN0_MSG_SIM_VN_HI_RES,          CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_VN_HI_RES          , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Voltage Neg Hi Res*/
		{ CAN0_MSG_SIM_VP_HI_RES,          CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_VP_HI_RES          , 0xFFFF, 5, 0, CAN_FILTER_FIFO0, NULL },    /*!< Voltage Pos Hi Res */
		{ CAN0_MSG_SIM_ISOLATION_STATE,    CAN0_MSG_SIM_STATUS_BITS , 0xA100100, SIM_MUX_ISOLATION_STATE    , 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< Status + Isolation State */
		{ CAN0_MSG_SIM_ISOLATION_RES,      CAN0_MSG_SIM_STATUS_BITS , 0xA100100, SIM_MUX_ISOLATION_RES      , 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< Status + Isolation Resistance */
		{ CAN0_MSG_SIM_ISOLATION_CAP,      CAN0_MSG_SIM_STATUS_BITS , 0xA100100, SIM_MUX_ISOLATION_CAP      , 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< Status + Isolation Capacitances */
		{ CAN0_MSG_SIM_VOLTAGE_VP_VN,      CAN0_MSG_SIM_STATUS_BITS , 0xA100100, SIM_MUX_VOLTAGE_VP_VN      , 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< Status + Voltage Pos and Neg */
		{ CAN0_MSG_SIM_BATTERY_VOLTAGE_VB, CAN0_MSG_SIM_STATUS_BITS , 0xA100100, SIM_MUX_BATTERY_VOLTAGE_VB , 0xFFFF, 8, 0, CAN_FILTER_FIFO0, NULL },    /*!< Status + Battery Voltage */
		{ CAN0_MSG_SIM_ERROR_FLAGS,        CAN0_MSG_SIM_STATUS_BITS , 0xA100100, SIM_MUX_ERROR_FLAGS        , 0xFFFF, 3, 0, CAN_FILTER_FIFO0, NULL },    /*!< Status + Error Flags */
		{ CAN0_MSG_SIM_MAX_BAT_WORK_VOLT,  CAN_MSG_RX_NO_SHARED		, 0xA100100, SIM_MUX_MAX_BAT_WORK_VOLT  , 0xFFFF, 3, 0, CAN_FILTER_FIFO0, NULL },    /*!< Max Design voltage */
};


CAN_MSG_RX_TYPE_s can1_RxMsgs[] = {
		{ CAN1_MSG_StateRequest, 	  CAN_MSG_RX_NO_SHARED, 0x120, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO1, NULL },   					/*!< state request      */
        { CAN1_MSG_SW_RESET, 		  CAN_MSG_RX_NO_SHARED, CAN_ID_SOFTWARE_RESET_MSG, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO1, NULL },  /*!< software reset     */
        { CAN1_MSG_DEBUG, 			  CAN_MSG_RX_NO_SHARED, 0x100, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO1, NULL },    					/*!< debug message      */
        { CAN1_MSG_GetReleaseVersion, CAN_MSG_RX_NO_SHARED, 0x777, 0x00, 0xFFFF, 8, 0, CAN_FILTER_FIFO1, NULL },    					/*!< request SW version */
};


const uint8_t can_CAN0_rx_length = sizeof(can0_RxMsgs)/sizeof(can0_RxMsgs[0]);
const uint8_t can_CAN1_rx_length = sizeof(can1_RxMsgs)/sizeof(can1_RxMsgs[0]);

/* ***************************************
 *  Set bypass message IDs here
 ****************************************/

/* These IDs have to be included in the configuration for the filters in can_RxMsgs[]! */
uint32_t can0_bufferBypass_RxMsgs[CAN0_BUFFER_BYPASS_NUMBER_OF_IDs] = { CAN_ID_SOFTWARE_RESET_MSG };

uint32_t can1_bufferBypass_RxMsgs[CAN1_BUFFER_BYPASS_NUMBER_OF_IDs] = {};

const CANS_signal_s cans_CAN0_signals_tx[] = {
#ifdef CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED
    { {CAN0_SIG_ISA_Trigger}					,{CAN0_MSG_BMS_CurrentTrigger}, 0, 32, 0, 0, 1, 0, NULL_PTR, &cans_gettriggercurrent }  /*!< CAN0_SIG_ISA_Trigger */
#endif /* CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED */
    { {CAN0_SIG_SIM_Exciting_Pulse_Off}, 			{CON0_MSG_SIM_Excitation_Signal_Off}, 		0, 40, 0, 0, 1, 0, NULL_PTR, &cans_getturnexcitationoff },
    { {CAN0_SIG_SIM_Max_Battery_Working_Voltage}, 	{CON0_MSG_SIM_Max_Battery_Working_Voltage}, 0, 24, 0, 0, 1, 0, NULL_PTR, &cans_getmaxworkingvoltage },
    { {CAN0_SIG_SIM_Restart}, 						{CON0_MSG_SIM_Restart}, 					0, 40, 0, 0, 1, 0, NULL_PTR, &cans_getsimrestart},
	{ {CAN0_SIG_SIM_RequestMux}, 					{CON0_MSG_SIM_RequestMux},					0, 8,  0,255,1, 0, NULL_PTR, NULL_PTR },
};

const CANS_signal_s cans_CAN1_signals_tx[] = {
	{ {CAN1_SIG_GS0_general_error}              ,{CAN1_MSG_SystemState_0}, 0, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS0_current_state}              ,{CAN1_MSG_SystemState_0}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS0_error_overtemp_charge}      ,{CAN1_MSG_SystemState_0}, 16, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS0_error_undertemp_charge}     ,{CAN1_MSG_SystemState_0}, 24, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS0_error_overtemp_discharge}   ,{CAN1_MSG_SystemState_0}, 32, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS0_error_undertemp_discharge}  ,{CAN1_MSG_SystemState_0}, 40, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS0_error_overcurrent_charge}   ,{CAN1_MSG_SystemState_0}, 48, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS0_error_overcurrent_discharge},{CAN1_MSG_SystemState_0}, 56, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_error_overvoltage}          ,{CAN1_MSG_SystemState_1}, 0, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_error_undervoltage}         ,{CAN1_MSG_SystemState_1}, 8, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_error_deep_discharge}       ,{CAN1_MSG_SystemState_1}, 11, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_error_temperature_MCU0}     ,{CAN1_MSG_SystemState_1}, 16, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_error_contactor}            ,{CAN1_MSG_SystemState_1}, 24, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_error_selftest}             ,{CAN1_MSG_SystemState_1}, 32, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_error_cantiming}            ,{CAN1_MSG_SystemState_1}, 40, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_current_sensor}             ,{CAN1_MSG_SystemState_1}, 48, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS1_balancing_active}           ,{CAN1_MSG_SystemState_1}, 56, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS2_state_cont_interlock}       ,{CAN1_MSG_SystemState_2}, 0, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS2_error_insulation}           ,{CAN1_MSG_SystemState_2}, 16, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS2_fuse_state}                 ,{CAN1_MSG_SystemState_2}, 24, 4, 0, 15, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS2_lowCoinCellVolt}            ,{CAN1_MSG_SystemState_2}, 32, 2, 0, 3, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS2_error_openWire}             ,{CAN1_MSG_SystemState_2}, 40, 1, 0, 1, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS2_daisyChain}                 ,{CAN1_MSG_SystemState_2}, 48, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_GS2_plausibilityCheck}          ,{CAN1_MSG_SystemState_2}, 56, 3, 0, 7, 1, 0, NULL_PTR, &cans_getcanerr },
	{ {CAN1_SIG_SS0_states}                     ,{CAN1_MSG_SlaveState_0}, 0, 64, 0, UINT64_MAX, 1, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_SS1_states}                     ,{CAN1_MSG_SlaveState_1}, 0, 64, 0, UINT64_MAX, 1, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_RecChargeCurrent}               ,{CAN1_MSG_RecOperatingCurrent}, 0, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getRecommendedOperatingCurrent },
	{ {CAN1_SIG_RecChargeCurrent_Peak}          ,{CAN1_MSG_RecOperatingCurrent}, 16, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getRecommendedOperatingCurrent },
	{ {CAN1_SIG_RecDischargeCurrent}            ,{CAN1_MSG_RecOperatingCurrent}, 32, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getRecommendedOperatingCurrent },
	{ {CAN1_SIG_RecDischargeCurrent_Peak}       ,{CAN1_MSG_RecOperatingCurrent}, 48, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getRecommendedOperatingCurrent },
	{ {CAN1_SIG_MaxChargePower}                 ,{CAN1_MSG_SOP}, 0, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getMaxAllowedPower },
	{ {CAN1_SIG_MaxChargePower_Peak}            ,{CAN1_MSG_SOP}, 16, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getMaxAllowedPower },
	{ {CAN1_SIG_MaxDischargePower}              ,{CAN1_MSG_SOP}, 32, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getMaxAllowedPower },
	{ {CAN1_SIG_MaxDischargePower_Peak}         ,{CAN1_MSG_SOP}, 48, 16, 0, 6553.5, 10, 0, NULL_PTR, &cans_getMaxAllowedPower },
	{ {CAN1_SIG_SOC_mean}                       ,{CAN1_MSG_SOC}, 0, 16, 0, 100, 100, 0, NULL_PTR, &cans_getsoc },
	{ {CAN1_SIG_SOC_min}                        ,{CAN1_MSG_SOC}, 16, 16, 0, 100, 100, 0, NULL_PTR, &cans_getsoc },
	{ {CAN1_SIG_SOC_max}                        ,{CAN1_MSG_SOC}, 32, 16, 0, 100, 100, 0, NULL_PTR, &cans_getsoc },
	{ {CAN1_SIG_SOH_mean}                       ,{CAN1_MSG_SOH}, 0, 16, 0, 0, 100, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_SOH_min}                        ,{CAN1_MSG_SOH}, 16, 16, 0, 0, 100, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_SOH_max}                        ,{CAN1_MSG_SOH}, 32, 16, 0, 0, 100, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_SOE}                            ,{CAN1_MSG_SOE}, 0, 16, 0, 0, 100, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_RemainingEnergy}                ,{CAN1_MSG_SOE}, 16, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_Cellvolt_mean}                  ,{CAN1_MSG_MinMaxCellVolt}, 0, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getminmaxvolt },
	{ {CAN1_SIG_Cellvolt_min}                   ,{CAN1_MSG_MinMaxCellVolt}, 16, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getminmaxvolt },
	{ {CAN1_SIG_Cellvolt_max}                   ,{CAN1_MSG_MinMaxCellVolt}, 32, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getminmaxvolt },
	{ {CAN1_SIG_ModNumber_volt_min}             ,{CAN1_MSG_MinMaxCellVolt}, 48, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getminmaxvolt },
	{ {CAN1_SIG_ModNumber_volt_max}             ,{CAN1_MSG_MinMaxCellVolt}, 56, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getminmaxvolt },
	{ {CAN1_SIG_SOV}                            ,{CAN1_MSG_SOV}, 0, 16, 0, 100, 100, 0, NULL_PTR, NULL_PTR },
	{ {CAN1_SIG_Celltemp_mean}                  ,{CAN1_MSG_MinMaxCellTemp}, 0, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_getminmaxtemp },
	{ {CAN1_SIG_Celltemp_min}                   ,{CAN1_MSG_MinMaxCellTemp}, 16, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_getminmaxtemp },
	{ {CAN1_SIG_Celltemp_max}                   ,{CAN1_MSG_MinMaxCellTemp}, 32, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_getminmaxtemp },
	{ {CAN1_SIG_ModNumber_temp_min}             ,{CAN1_MSG_MinMaxCellTemp}, 48, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getminmaxtemp },
	{ {CAN1_SIG_ModNumber_temp_max}             ,{CAN1_MSG_MinMaxCellTemp}, 56, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getminmaxtemp },
	{ {CAN1_SIG_CoolingNeeded}                  ,{CAN1_MSG_Tempering}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettempering },
	{ {CAN1_SIG_HeatingNeeded}                  ,{CAN1_MSG_Tempering}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettempering },
	{ {CAN1_SIG_TemperingDemand}                ,{CAN1_MSG_Tempering}, 16, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, &cans_gettempering },
	{ {CAN1_SIG_InsulationStatus}               ,{CAN1_MSG_Insulation}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getisoguard },
	{ {CAN1_SIG_InsulationValue}                ,{CAN1_MSG_Insulation}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getisoguard },
	{ {CAN1_SIG_MovAverage_Power_1s}            ,{CAN1_MSG_Power_0}, 0, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getpower },
	{ {CAN1_SIG_MovAverage_Power_5s}            ,{CAN1_MSG_Power_0}, 32, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getpower },
	{ {CAN1_SIG_MovAverage_Power_10s}           ,{CAN1_MSG_Power_1}, 0, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getpower },
	{ {CAN1_SIG_MovAverage_Power_30s}           ,{CAN1_MSG_Power_1}, 32, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getpower },
	{ {CAN1_SIG_MovAverage_Power_60s}           ,{CAN1_MSG_Power_2}, 0, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getpower },
	{ {CAN1_SIG_MovAverage_Power_config}        ,{CAN1_MSG_Power_2}, 32, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getpower },
	{ {CAN1_SIG_MovAverage_Current_1s}          ,{CAN1_MSG_Current_0}, 0, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getcurr },
	{ {CAN1_SIG_MovAverage_Current_5s}          ,{CAN1_MSG_Current_0}, 32, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getcurr },
	{ {CAN1_SIG_MovAverage_Current_10s}         ,{CAN1_MSG_Current_1}, 0, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getcurr },
	{ {CAN1_SIG_MovAverage_Current_30s}         ,{CAN1_MSG_Current_1}, 32, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getcurr },
	{ {CAN1_SIG_MovAverage_Current_60s}         ,{CAN1_MSG_Current_2}, 0, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getcurr },
	{ {CAN1_SIG_MovAverage_Current_config}      ,{CAN1_MSG_Current_2}, 32, 32, -2500000, 4292467295, 1, 2500000, NULL_PTR, &cans_getcurr },
	{ {CAN1_SIG_PackVolt_Battery}               ,{CAN1_MSG_PackVoltage}, 0, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, &cans_getPackVoltage },
	{ {CAN1_SIG_PackVolt_PowerNet}              ,{CAN1_MSG_PackVoltage}, 32, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, &cans_getPackVoltage },
	{ {CAN1_SIG_Mod0_volt_valid_0_2}            ,{CAN1_MSG_Mod0_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_0}                    ,{CAN1_MSG_Mod0_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_1}                    ,{CAN1_MSG_Mod0_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_2}                    ,{CAN1_MSG_Mod0_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_valid_3_5}            ,{CAN1_MSG_Mod0_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_3}                    ,{CAN1_MSG_Mod0_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_4}                    ,{CAN1_MSG_Mod0_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_5}                    ,{CAN1_MSG_Mod0_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_valid_6_8}            ,{CAN1_MSG_Mod0_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_6}                    ,{CAN1_MSG_Mod0_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_7}                    ,{CAN1_MSG_Mod0_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_8}                    ,{CAN1_MSG_Mod0_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_valid_9_11}           ,{CAN1_MSG_Mod0_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_9}                    ,{CAN1_MSG_Mod0_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_10}                   ,{CAN1_MSG_Mod0_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_11}                   ,{CAN1_MSG_Mod0_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_valid_12_14}          ,{CAN1_MSG_Mod0_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_12}                   ,{CAN1_MSG_Mod0_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_13}                   ,{CAN1_MSG_Mod0_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_14}                   ,{CAN1_MSG_Mod0_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_valid_15_17}          ,{CAN1_MSG_Mod0_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_15}                   ,{CAN1_MSG_Mod0_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_16}                   ,{CAN1_MSG_Mod0_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_volt_17}                   ,{CAN1_MSG_Mod0_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod0_temp_valid_0_2}            ,{CAN1_MSG_Mod0_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_0}                    ,{CAN1_MSG_Mod0_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_1}                    ,{CAN1_MSG_Mod0_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_2}                    ,{CAN1_MSG_Mod0_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_valid_3_5}            ,{CAN1_MSG_Mod0_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_3}                    ,{CAN1_MSG_Mod0_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_4}                    ,{CAN1_MSG_Mod0_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_5}                    ,{CAN1_MSG_Mod0_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_valid_6_8}            ,{CAN1_MSG_Mod0_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_6}                    ,{CAN1_MSG_Mod0_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_7}                    ,{CAN1_MSG_Mod0_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_8}                    ,{CAN1_MSG_Mod0_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_valid_9_11}           ,{CAN1_MSG_Mod0_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_9}                    ,{CAN1_MSG_Mod0_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_10}                   ,{CAN1_MSG_Mod0_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod0_temp_11}                   ,{CAN1_MSG_Mod0_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_volt_valid_0_2}            ,{CAN1_MSG_Mod1_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_0}                    ,{CAN1_MSG_Mod1_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_1}                    ,{CAN1_MSG_Mod1_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_2}                    ,{CAN1_MSG_Mod1_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_valid_3_5}            ,{CAN1_MSG_Mod1_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_3}                    ,{CAN1_MSG_Mod1_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_4}                    ,{CAN1_MSG_Mod1_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_5}                    ,{CAN1_MSG_Mod1_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_valid_6_8}            ,{CAN1_MSG_Mod1_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_6}                    ,{CAN1_MSG_Mod1_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_7}                    ,{CAN1_MSG_Mod1_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_8}                    ,{CAN1_MSG_Mod1_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_valid_9_11}           ,{CAN1_MSG_Mod1_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_9}                    ,{CAN1_MSG_Mod1_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_10}                   ,{CAN1_MSG_Mod1_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_11}                   ,{CAN1_MSG_Mod1_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_valid_12_14}          ,{CAN1_MSG_Mod1_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_12}                   ,{CAN1_MSG_Mod1_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_13}                   ,{CAN1_MSG_Mod1_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_14}                   ,{CAN1_MSG_Mod1_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_valid_15_17}          ,{CAN1_MSG_Mod1_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_15}                   ,{CAN1_MSG_Mod1_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_16}                   ,{CAN1_MSG_Mod1_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_volt_17}                   ,{CAN1_MSG_Mod1_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod1_temp_valid_0_2}            ,{CAN1_MSG_Mod1_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_0}                    ,{CAN1_MSG_Mod1_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_1}                    ,{CAN1_MSG_Mod1_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_2}                    ,{CAN1_MSG_Mod1_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_valid_3_5}            ,{CAN1_MSG_Mod1_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_3}                    ,{CAN1_MSG_Mod1_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_4}                    ,{CAN1_MSG_Mod1_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_5}                    ,{CAN1_MSG_Mod1_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_valid_6_8}            ,{CAN1_MSG_Mod1_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_6}                    ,{CAN1_MSG_Mod1_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_7}                    ,{CAN1_MSG_Mod1_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_8}                    ,{CAN1_MSG_Mod1_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_valid_9_11}           ,{CAN1_MSG_Mod1_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_9}                    ,{CAN1_MSG_Mod1_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_10}                   ,{CAN1_MSG_Mod1_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod1_temp_11}                   ,{CAN1_MSG_Mod1_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_volt_valid_0_2}            ,{CAN1_MSG_Mod2_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_0}                    ,{CAN1_MSG_Mod2_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_1}                    ,{CAN1_MSG_Mod2_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_2}                    ,{CAN1_MSG_Mod2_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_valid_3_5}            ,{CAN1_MSG_Mod2_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_3}                    ,{CAN1_MSG_Mod2_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_4}                    ,{CAN1_MSG_Mod2_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_5}                    ,{CAN1_MSG_Mod2_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_valid_6_8}            ,{CAN1_MSG_Mod2_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_6}                    ,{CAN1_MSG_Mod2_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_7}                    ,{CAN1_MSG_Mod2_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_8}                    ,{CAN1_MSG_Mod2_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_valid_9_11}           ,{CAN1_MSG_Mod2_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_9}                    ,{CAN1_MSG_Mod2_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_10}                   ,{CAN1_MSG_Mod2_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_11}                   ,{CAN1_MSG_Mod2_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_valid_12_14}          ,{CAN1_MSG_Mod2_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_12}                   ,{CAN1_MSG_Mod2_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_13}                   ,{CAN1_MSG_Mod2_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_14}                   ,{CAN1_MSG_Mod2_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_valid_15_17}          ,{CAN1_MSG_Mod2_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_15}                   ,{CAN1_MSG_Mod2_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_16}                   ,{CAN1_MSG_Mod2_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_volt_17}                   ,{CAN1_MSG_Mod2_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod2_temp_valid_0_2}            ,{CAN1_MSG_Mod2_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_0}                    ,{CAN1_MSG_Mod2_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_1}                    ,{CAN1_MSG_Mod2_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_2}                    ,{CAN1_MSG_Mod2_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_valid_3_5}            ,{CAN1_MSG_Mod2_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_3}                    ,{CAN1_MSG_Mod2_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_4}                    ,{CAN1_MSG_Mod2_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_5}                    ,{CAN1_MSG_Mod2_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_valid_6_8}            ,{CAN1_MSG_Mod2_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_6}                    ,{CAN1_MSG_Mod2_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_7}                    ,{CAN1_MSG_Mod2_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_8}                    ,{CAN1_MSG_Mod2_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_valid_9_11}           ,{CAN1_MSG_Mod2_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_9}                    ,{CAN1_MSG_Mod2_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_10}                   ,{CAN1_MSG_Mod2_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod2_temp_11}                   ,{CAN1_MSG_Mod2_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_volt_valid_0_2}            ,{CAN1_MSG_Mod3_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_0}                    ,{CAN1_MSG_Mod3_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_1}                    ,{CAN1_MSG_Mod3_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_2}                    ,{CAN1_MSG_Mod3_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_valid_3_5}            ,{CAN1_MSG_Mod3_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_3}                    ,{CAN1_MSG_Mod3_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_4}                    ,{CAN1_MSG_Mod3_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_5}                    ,{CAN1_MSG_Mod3_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_valid_6_8}            ,{CAN1_MSG_Mod3_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_6}                    ,{CAN1_MSG_Mod3_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_7}                    ,{CAN1_MSG_Mod3_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_8}                    ,{CAN1_MSG_Mod3_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_valid_9_11}           ,{CAN1_MSG_Mod3_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_9}                    ,{CAN1_MSG_Mod3_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_10}                   ,{CAN1_MSG_Mod3_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_11}                   ,{CAN1_MSG_Mod3_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_valid_12_14}          ,{CAN1_MSG_Mod3_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_12}                   ,{CAN1_MSG_Mod3_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_13}                   ,{CAN1_MSG_Mod3_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_14}                   ,{CAN1_MSG_Mod3_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_valid_15_17}          ,{CAN1_MSG_Mod3_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_15}                   ,{CAN1_MSG_Mod3_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_16}                   ,{CAN1_MSG_Mod3_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_volt_17}                   ,{CAN1_MSG_Mod3_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod3_temp_valid_0_2}            ,{CAN1_MSG_Mod3_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_0}                    ,{CAN1_MSG_Mod3_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_1}                    ,{CAN1_MSG_Mod3_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_2}                    ,{CAN1_MSG_Mod3_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_valid_3_5}            ,{CAN1_MSG_Mod3_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_3}                    ,{CAN1_MSG_Mod3_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_4}                    ,{CAN1_MSG_Mod3_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_5}                    ,{CAN1_MSG_Mod3_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_valid_6_8}            ,{CAN1_MSG_Mod3_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_6}                    ,{CAN1_MSG_Mod3_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_7}                    ,{CAN1_MSG_Mod3_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_8}                    ,{CAN1_MSG_Mod3_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_valid_9_11}           ,{CAN1_MSG_Mod3_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_9}                    ,{CAN1_MSG_Mod3_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_10}                   ,{CAN1_MSG_Mod3_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod3_temp_11}                   ,{CAN1_MSG_Mod3_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_volt_valid_0_2}            ,{CAN1_MSG_Mod4_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_0}                    ,{CAN1_MSG_Mod4_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_1}                    ,{CAN1_MSG_Mod4_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_2}                    ,{CAN1_MSG_Mod4_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_valid_3_5}            ,{CAN1_MSG_Mod4_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_3}                    ,{CAN1_MSG_Mod4_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_4}                    ,{CAN1_MSG_Mod4_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_5}                    ,{CAN1_MSG_Mod4_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_valid_6_8}            ,{CAN1_MSG_Mod4_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_6}                    ,{CAN1_MSG_Mod4_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_7}                    ,{CAN1_MSG_Mod4_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_8}                    ,{CAN1_MSG_Mod4_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_valid_9_11}           ,{CAN1_MSG_Mod4_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_9}                    ,{CAN1_MSG_Mod4_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_10}                   ,{CAN1_MSG_Mod4_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_11}                   ,{CAN1_MSG_Mod4_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_valid_12_14}          ,{CAN1_MSG_Mod4_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_12}                   ,{CAN1_MSG_Mod4_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_13}                   ,{CAN1_MSG_Mod4_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_14}                   ,{CAN1_MSG_Mod4_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_valid_15_17}          ,{CAN1_MSG_Mod4_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_15}                   ,{CAN1_MSG_Mod4_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_16}                   ,{CAN1_MSG_Mod4_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_volt_17}                   ,{CAN1_MSG_Mod4_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod4_temp_valid_0_2}            ,{CAN1_MSG_Mod4_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_0}                    ,{CAN1_MSG_Mod4_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_1}                    ,{CAN1_MSG_Mod4_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_2}                    ,{CAN1_MSG_Mod4_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_valid_3_5}            ,{CAN1_MSG_Mod4_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_3}                    ,{CAN1_MSG_Mod4_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_4}                    ,{CAN1_MSG_Mod4_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_5}                    ,{CAN1_MSG_Mod4_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_valid_6_8}            ,{CAN1_MSG_Mod4_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_6}                    ,{CAN1_MSG_Mod4_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_7}                    ,{CAN1_MSG_Mod4_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_8}                    ,{CAN1_MSG_Mod4_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_valid_9_11}           ,{CAN1_MSG_Mod4_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_9}                    ,{CAN1_MSG_Mod4_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_10}                   ,{CAN1_MSG_Mod4_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod4_temp_11}                   ,{CAN1_MSG_Mod4_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_volt_valid_0_2}            ,{CAN1_MSG_Mod5_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_0}                    ,{CAN1_MSG_Mod5_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_1}                    ,{CAN1_MSG_Mod5_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_2}                    ,{CAN1_MSG_Mod5_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_valid_3_5}            ,{CAN1_MSG_Mod5_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_3}                    ,{CAN1_MSG_Mod5_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_4}                    ,{CAN1_MSG_Mod5_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_5}                    ,{CAN1_MSG_Mod5_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_valid_6_8}            ,{CAN1_MSG_Mod5_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_6}                    ,{CAN1_MSG_Mod5_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_7}                    ,{CAN1_MSG_Mod5_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_8}                    ,{CAN1_MSG_Mod5_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_valid_9_11}           ,{CAN1_MSG_Mod5_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_9}                    ,{CAN1_MSG_Mod5_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_10}                   ,{CAN1_MSG_Mod5_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_11}                   ,{CAN1_MSG_Mod5_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_valid_12_14}          ,{CAN1_MSG_Mod5_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_12}                   ,{CAN1_MSG_Mod5_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_13}                   ,{CAN1_MSG_Mod5_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_14}                   ,{CAN1_MSG_Mod5_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_valid_15_17}          ,{CAN1_MSG_Mod5_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_15}                   ,{CAN1_MSG_Mod5_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_16}                   ,{CAN1_MSG_Mod5_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_volt_17}                   ,{CAN1_MSG_Mod5_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod5_temp_valid_0_2}            ,{CAN1_MSG_Mod5_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_0}                    ,{CAN1_MSG_Mod5_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_1}                    ,{CAN1_MSG_Mod5_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_2}                    ,{CAN1_MSG_Mod5_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_valid_3_5}            ,{CAN1_MSG_Mod5_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_3}                    ,{CAN1_MSG_Mod5_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_4}                    ,{CAN1_MSG_Mod5_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_5}                    ,{CAN1_MSG_Mod5_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_valid_6_8}            ,{CAN1_MSG_Mod5_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_6}                    ,{CAN1_MSG_Mod5_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_7}                    ,{CAN1_MSG_Mod5_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_8}                    ,{CAN1_MSG_Mod5_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_valid_9_11}           ,{CAN1_MSG_Mod5_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_9}                    ,{CAN1_MSG_Mod5_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_10}                   ,{CAN1_MSG_Mod5_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod5_temp_11}                   ,{CAN1_MSG_Mod5_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_volt_valid_0_2}            ,{CAN1_MSG_Mod6_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_0}                    ,{CAN1_MSG_Mod6_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_1}                    ,{CAN1_MSG_Mod6_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_2}                    ,{CAN1_MSG_Mod6_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_valid_3_5}            ,{CAN1_MSG_Mod6_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_3}                    ,{CAN1_MSG_Mod6_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_4}                    ,{CAN1_MSG_Mod6_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_5}                    ,{CAN1_MSG_Mod6_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_valid_6_8}            ,{CAN1_MSG_Mod6_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_6}                    ,{CAN1_MSG_Mod6_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_7}                    ,{CAN1_MSG_Mod6_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_8}                    ,{CAN1_MSG_Mod6_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_valid_9_11}           ,{CAN1_MSG_Mod6_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_9}                    ,{CAN1_MSG_Mod6_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_10}                   ,{CAN1_MSG_Mod6_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_11}                   ,{CAN1_MSG_Mod6_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_valid_12_14}          ,{CAN1_MSG_Mod6_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_12}                   ,{CAN1_MSG_Mod6_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_13}                   ,{CAN1_MSG_Mod6_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_14}                   ,{CAN1_MSG_Mod6_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_valid_15_17}          ,{CAN1_MSG_Mod6_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_15}                   ,{CAN1_MSG_Mod6_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_16}                   ,{CAN1_MSG_Mod6_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_volt_17}                   ,{CAN1_MSG_Mod6_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod6_temp_valid_0_2}            ,{CAN1_MSG_Mod6_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_0}                    ,{CAN1_MSG_Mod6_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_1}                    ,{CAN1_MSG_Mod6_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_2}                    ,{CAN1_MSG_Mod6_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_valid_3_5}            ,{CAN1_MSG_Mod6_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_3}                    ,{CAN1_MSG_Mod6_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_4}                    ,{CAN1_MSG_Mod6_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_5}                    ,{CAN1_MSG_Mod6_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_valid_6_8}            ,{CAN1_MSG_Mod6_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_6}                    ,{CAN1_MSG_Mod6_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_7}                    ,{CAN1_MSG_Mod6_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_8}                    ,{CAN1_MSG_Mod6_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_valid_9_11}           ,{CAN1_MSG_Mod6_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_9}                    ,{CAN1_MSG_Mod6_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_10}                   ,{CAN1_MSG_Mod6_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod6_temp_11}                   ,{CAN1_MSG_Mod6_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_volt_valid_0_2}            ,{CAN1_MSG_Mod7_Cellvolt_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_0}                    ,{CAN1_MSG_Mod7_Cellvolt_0}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_1}                    ,{CAN1_MSG_Mod7_Cellvolt_0}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_2}                    ,{CAN1_MSG_Mod7_Cellvolt_0}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_valid_3_5}            ,{CAN1_MSG_Mod7_Cellvolt_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_3}                    ,{CAN1_MSG_Mod7_Cellvolt_1}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_4}                    ,{CAN1_MSG_Mod7_Cellvolt_1}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_5}                    ,{CAN1_MSG_Mod7_Cellvolt_1}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_valid_6_8}            ,{CAN1_MSG_Mod7_Cellvolt_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_6}                    ,{CAN1_MSG_Mod7_Cellvolt_2}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_7}                    ,{CAN1_MSG_Mod7_Cellvolt_2}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_8}                    ,{CAN1_MSG_Mod7_Cellvolt_2}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_valid_9_11}           ,{CAN1_MSG_Mod7_Cellvolt_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_9}                    ,{CAN1_MSG_Mod7_Cellvolt_3}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_10}                   ,{CAN1_MSG_Mod7_Cellvolt_3}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_11}                   ,{CAN1_MSG_Mod7_Cellvolt_3}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_valid_12_14}          ,{CAN1_MSG_Mod7_Cellvolt_4}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_12}                   ,{CAN1_MSG_Mod7_Cellvolt_4}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_13}                   ,{CAN1_MSG_Mod7_Cellvolt_4}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_14}                   ,{CAN1_MSG_Mod7_Cellvolt_4}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_valid_15_17}          ,{CAN1_MSG_Mod7_Cellvolt_5}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_15}                   ,{CAN1_MSG_Mod7_Cellvolt_5}, 8, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_16}                   ,{CAN1_MSG_Mod7_Cellvolt_5}, 24, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_volt_17}                   ,{CAN1_MSG_Mod7_Cellvolt_5}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, &cans_getvolt },
	{ {CAN1_SIG_Mod7_temp_valid_0_2}            ,{CAN1_MSG_Mod7_Celltemp_0}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_0}                    ,{CAN1_MSG_Mod7_Celltemp_0}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_1}                    ,{CAN1_MSG_Mod7_Celltemp_0}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_2}                    ,{CAN1_MSG_Mod7_Celltemp_0}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_valid_3_5}            ,{CAN1_MSG_Mod7_Celltemp_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_3}                    ,{CAN1_MSG_Mod7_Celltemp_1}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_4}                    ,{CAN1_MSG_Mod7_Celltemp_1}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_5}                    ,{CAN1_MSG_Mod7_Celltemp_1}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_valid_6_8}            ,{CAN1_MSG_Mod7_Celltemp_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_6}                    ,{CAN1_MSG_Mod7_Celltemp_2}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_7}                    ,{CAN1_MSG_Mod7_Celltemp_2}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_8}                    ,{CAN1_MSG_Mod7_Celltemp_2}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_valid_9_11}           ,{CAN1_MSG_Mod7_Celltemp_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_9}                    ,{CAN1_MSG_Mod7_Celltemp_3}, 8, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_10}                   ,{CAN1_MSG_Mod7_Celltemp_3}, 24, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
	{ {CAN1_SIG_Mod7_temp_11}                   ,{CAN1_MSG_Mod7_Celltemp_3}, 40, 16, -128, 527.35, 100, 128, NULL_PTR, &cans_gettemp },
};

/* The addition of SIGNAL <==> MSG may add text space, but the link does allow
 * better cross referencing, than relying upon direct one to one links and "offsets"
 * between SIGNAL and MSG for MUX purposes
 */
const CANS_signal_s cans_CAN0_signals_rx[] = {
	{ {CAN0_SIG_IVT_Current_MuxID},          {CAN0_MSG_IVT_Current}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS0_I_MuxID */
	{ {CAN0_SIG_IVT_Current_Status},         {CAN0_MSG_IVT_Current}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS0_I_Status */
	{ {CAN0_SIG_IVT_Current_Measurement},    {CAN0_MSG_IVT_Current}, 16, 32, INT32_MIN, INT32_MAX, 1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS0_I_Measurement */
	{ {CAN0_SIG_IVT_Voltage_1_MuxID},        {CAN0_MSG_IVT_Voltage_1}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS1_U1_MuxID */
	{ {CAN0_SIG_IVT_Voltage_1_Status},       {CAN0_MSG_IVT_Voltage_1}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS1_U1_Status */
	{ {CAN0_SIG_IVT_Voltage_1_Measurement},  {CAN0_MSG_IVT_Voltage_1}, 16, 32, 0, INT32_MAX, 1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS1_U1_Measurement */
	{ {CAN0_SIG_IVT_Voltage_2_MuxID},        {CAN0_MSG_IVT_Voltage_2}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS2_U2_MuxID */
	{ {CAN0_SIG_IVT_Voltage_2_Status},       {CAN0_MSG_IVT_Voltage_2}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS2_U2_Status */
	{ {CAN0_SIG_IVT_Voltage_2_Measurement},  {CAN0_MSG_IVT_Voltage_2}, 16, 32, 0, INT32_MAX, 1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS2_U2_Measurement */
	{ {CAN0_SIG_IVT_Voltage_3_MuxID},        {CAN0_MSG_IVT_Voltage_3}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS3_U3_MuxID */
	{ {CAN0_SIG_IVT_Voltage_3_Status},       {CAN0_MSG_IVT_Voltage_3}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS3_U3_Status */
	{ {CAN0_SIG_IVT_Voltage_3_Measurement},  {CAN0_MSG_IVT_Voltage_3}, 16, 32, 0, INT32_MAX, 1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS3_U3_Measurement */
	{ {CAN0_SIG_IVT_Temperature_MuxID},      {CAN0_MSG_IVT_Temperature}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS4_T_MuxID */
	{ {CAN0_SIG_IVT_Temperature_Status},     {CAN0_MSG_IVT_Temperature}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS4_T_Status */
	{ {CAN0_SIG_IVT_Temperature_Measurement},{CAN0_MSG_IVT_Temperature}, 16, 32, INT32_MIN, INT32_MAX, 0.1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS4_T_Measurement */
	{ {CAN0_SIG_IVT_Power_MuxID},            {CAN0_MSG_IVT_Power}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS5_P_MuxID */
	{ {CAN0_SIG_IVT_Power_Status},           {CAN0_MSG_IVT_Power}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS5_P_Status */
	{ {CAN0_SIG_IVT_Power_Measurement},      {CAN0_MSG_IVT_Power}, 16, 32, INT32_MIN, INT32_MAX, 1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS5_P_Measurement */
	{ {CAN0_SIG_IVT_CC_MuxID},               {CAN0_MSG_IVT_CoulombCount}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS6_CC_MuxID */
	{ {CAN0_SIG_IVT_CC_Status},              {CAN0_MSG_IVT_CoulombCount}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS6_CC_Status */
	{ {CAN0_SIG_IVT_CC_Measurement},         {CAN0_MSG_IVT_CoulombCount}, 16, 32, INT32_MIN, INT32_MAX, 1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS6_CC_Measurement */
	{ {CAN0_SIG_IVT_EC_MuxID},               {CAN0_MSG_IVT_EnergyCount}, 0, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS7_EC_MuxID */
	{ {CAN0_SIG_IVT_EC_Status},              {CAN0_MSG_IVT_EnergyCount}, 8, 8, 0, UINT8_MAX, 1, 0, NULL_PTR, NULL_PTR },  /* CAN0_SIG_ISENS7_EC_Status */
	{ {CAN0_SIG_IVT_EC_Measurement},         {CAN0_MSG_IVT_EnergyCount}, 16, 32, INT32_MIN, INT32_MAX, 1, 0, &cans_setcurr, NULL_PTR },  /* CAN0_SIG_ISENS7_EC_Measurement */

	{{CAN0_SIG_SIM_Vp_hi_res}, 				{CAN0_MSG_SIM_VP_HI_RES}, 15, 32, INT32_MIN, INT32_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Vn_hi_res}, 				{CAN0_MSG_SIM_VN_HI_RES}, 15, 32, INT32_MIN, INT32_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Max_battery_working_voltage}, {CAN0_MSG_SIM_MAX_BAT_WORK_VOLT}, 15, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Temperature}, 			{CAN0_MSG_SIM_TEMPERATURE}, 15, 32, INT32_MIN, INT32_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Serial_number_3}, 		{CAN0_MSG_SIM_SERIAL_NUMBER_3}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Serial_number_2}, 		{CAN0_MSG_SIM_SERIAL_NUMBER_2}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Serial_number_1}, 		{CAN0_MSG_SIM_SERIAL_NUMBER_1}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Serial_number_0}, 		{CAN0_MSG_SIM_SERIAL_NUMBER_0}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Version_2}, 				{CAN0_MSG_SIM_VERSION_2}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Version_1}, 				{CAN0_MSG_SIM_VERSION_1}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Version_0}, 				{CAN0_MSG_SIM_VERSION_0}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Part_name_3}, 			{CAN0_MSG_SIM_PART_NAME_3}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Part_name_2}, 			{CAN0_MSG_SIM_PART_NAME_2}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Part_name_1}, 			{CAN0_MSG_SIM_PART_NAME_1}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Part_name_0}, 			{CAN0_MSG_SIM_PART_NAME_0}, 8, 32, 0, UINT32_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Hardware_Error}, 		{CAN0_MSG_SIM_STATUS_BITS}, 15, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_No_New_Estimates}, 		{CAN0_MSG_SIM_STATUS_BITS}, 14, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_High_Uncertaintly}, 		{CAN0_MSG_SIM_STATUS_BITS}, 13, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_High_Battery_Voltage}, 	{CAN0_MSG_SIM_STATUS_BITS}, 11, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Low_Battery_Voltage}, 	{CAN0_MSG_SIM_STATUS_BITS}, 10, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Isolation_status_bits}, 	{CAN0_MSG_SIM_STATUS_BITS}, 8,  2, 0, 3, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Err_Vpwr}, 				{CAN0_MSG_SIM_ERROR_FLAGS}, 10, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Err_Vexi}, 				{CAN0_MSG_SIM_ERROR_FLAGS}, 11, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Err_VxR}, 				{CAN0_MSG_SIM_ERROR_FLAGS}, 12, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Err_CH}, 				{CAN0_MSG_SIM_ERROR_FLAGS}, 13, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Err_Vx1}, 				{CAN0_MSG_SIM_ERROR_FLAGS}, 14, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Err_Vx2}, 				{CAN0_MSG_SIM_ERROR_FLAGS}, 15, 1, 0, 1, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Vb_max_uncertainty},		{CAN0_MSG_SIM_BATTERY_VOLTAGE_VB}, 56,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Vb_max}, 				{CAN0_MSG_SIM_BATTERY_VOLTAGE_VB}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Vb_uncertainty}, 		{CAN0_MSG_SIM_BATTERY_VOLTAGE_VB}, 32,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Vb}, 					{CAN0_MSG_SIM_BATTERY_VOLTAGE_VB}, 16, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Vn_uncertainty}, 		{CAN0_MSG_SIM_VOLTAGE_VP_VN}, 56,  8, INT8_MIN,  INT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Vn}, 					{CAN0_MSG_SIM_VOLTAGE_VP_VN}, 40, 16, INT16_MIN, INT16_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Vp_uncertainty}, 		{CAN0_MSG_SIM_VOLTAGE_VP_VN}, 32,  8, INT8_MIN,  INT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Vp}, 					{CAN0_MSG_SIM_VOLTAGE_VP_VN}, 16, 16, INT16_MIN, INT16_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Cn_uncertainty}, 		{CAN0_MSG_SIM_ISOLATION_CAP}, 56,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Cn}, 					{CAN0_MSG_SIM_ISOLATION_CAP}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Cp_uncertainty}, 		{CAN0_MSG_SIM_ISOLATION_CAP}, 32,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Cp}, 					{CAN0_MSG_SIM_ISOLATION_CAP}, 16, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Rn_uncertainty}, 		{CAN0_MSG_SIM_ISOLATION_RES}, 56,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Rn}, 					{CAN0_MSG_SIM_ISOLATION_RES}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Rp_uncertainty}, 		{CAN0_MSG_SIM_ISOLATION_RES}, 32,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Rp}, 					{CAN0_MSG_SIM_ISOLATION_RES}, 16, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},

	{{CAN0_SIG_SIM_Energy_stored_uncertainty}, 			{CAN0_MSG_SIM_ISOLATION_STATE}, 57,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Energy_stored}, 						{CAN0_MSG_SIM_ISOLATION_STATE}, 40, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Electrical_isolation_uncertainty}, 	{CAN0_MSG_SIM_ISOLATION_STATE}, 32,  8, 0, UINT8_MAX,  1, 0, NULL_PTR, NULL_PTR},
	{{CAN0_SIG_SIM_Electrical_isolation}, 				{CAN0_MSG_SIM_ISOLATION_STATE}, 16, 16, 0, UINT16_MAX, 1, 0, NULL_PTR, NULL_PTR},
};

const CANS_signal_s cans_CAN1_signals_rx[] = {
	{ {CAN1_SIG_ReceiveStateRequest}, 		{CAN1_MSG_StateRequest}, 		8,  8, 0, UINT8_MAX,  1, 0, &cans_setstaterequest, NULL_PTR },
	{ {CAN1_SIG_DEBUG_Data}, 				{CAN1_MSG_DEBUG}, 				0, 64, 0, UINT64_MAX, 1, 0, &cans_setdebug, NULL_PTR },       /* CAN1_SIG_DEBUG_Data */
	{ {CAN1_SIG_GetReleaseVersion}, 		{CAN1_MSG_GetReleaseVersion}, 	0, 64, 0, UINT64_MAX, 1, 0, &cans_setSWversion, NULL_PTR }    /* CAN1_SIG_DEBUG_Data */
};

const uint16_t cans_CAN0_signals_tx_length = sizeof(cans_CAN0_signals_tx)/sizeof(cans_CAN0_signals_tx[0]);
const uint16_t cans_CAN1_signals_tx_length = sizeof(cans_CAN1_signals_tx)/sizeof(cans_CAN1_signals_tx[0]);

const uint16_t cans_CAN0_signals_rx_length = sizeof(cans_CAN0_signals_rx)/sizeof(cans_CAN0_signals_rx[0]);
const uint16_t cans_CAN1_signals_rx_length = sizeof(cans_CAN1_signals_rx)/sizeof(cans_CAN1_signals_rx[0]);

/*================== Static Function Implementations ========================*/

static uint32_t cans_getvolt(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_CELLVOLTAGE_s volt_tab;
    uint16_t modIdx = 0;
    uint32_t cellIdx = 0;
    uint32_t tmp = 0;
    uint32_t tmpVal = 0;
    float canData = 0;

    /* first signal to transmit cell voltages */
    if (sigIdx == CAN1_SIG_Mod0_volt_valid_0_2) {
        DB_ReadBlock(&volt_tab, DATA_BLOCK_ID_CELLVOLTAGE);
    }

    /* Determine module and cell number */
    if (sigIdx - CAN1_SIG_Mod0_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 0;
        cellIdx = sigIdx - CAN1_SIG_Mod0_volt_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod1_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 1;
        cellIdx = sigIdx - CAN1_SIG_Mod1_volt_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod2_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 2;
        cellIdx = sigIdx - CAN1_SIG_Mod2_volt_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod3_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 3;
        cellIdx = sigIdx - CAN1_SIG_Mod3_volt_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod4_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 4;
        cellIdx = sigIdx - CAN1_SIG_Mod4_volt_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod5_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 5;
        cellIdx = sigIdx - CAN1_SIG_Mod5_volt_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod6_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 6;
        cellIdx = sigIdx - CAN1_SIG_Mod6_volt_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod7_volt_valid_0_2 < CANS_MODULSIGNALS_VOLT) {
        modIdx = 7;
        cellIdx = sigIdx - CAN1_SIG_Mod7_volt_valid_0_2;
    }

    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN1_SIG_Mod0_volt_valid_0_2:
            case CAN1_SIG_Mod1_volt_valid_0_2:
            case CAN1_SIG_Mod2_volt_valid_0_2:
            case CAN1_SIG_Mod3_volt_valid_0_2:
            case CAN1_SIG_Mod4_volt_valid_0_2:  /* Valid flags for cell voltages 0 - 2 */
            case CAN1_SIG_Mod5_volt_valid_0_2:
            case CAN1_SIG_Mod6_volt_valid_0_2:
            case CAN1_SIG_Mod7_volt_valid_0_2:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = volt_tab.valid_volt[modIdx];
                }
                *(uint32_t *)value = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_volt_valid_3_5:
            case CAN1_SIG_Mod1_volt_valid_3_5:
            case CAN1_SIG_Mod2_volt_valid_3_5:
            case CAN1_SIG_Mod3_volt_valid_3_5:
            case CAN1_SIG_Mod4_volt_valid_3_5:  /* Valid flags for cell voltages 3 - 5 */
            case CAN1_SIG_Mod5_volt_valid_3_5:
            case CAN1_SIG_Mod6_volt_valid_3_5:
            case CAN1_SIG_Mod7_volt_valid_3_5:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = volt_tab.valid_volt[modIdx] >> 3;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_volt_valid_6_8:
            case CAN1_SIG_Mod1_volt_valid_6_8:
            case CAN1_SIG_Mod2_volt_valid_6_8:
            case CAN1_SIG_Mod3_volt_valid_6_8:
            case CAN1_SIG_Mod4_volt_valid_6_8:  /* Valid flags for cell voltages 6 - 8 */
            case CAN1_SIG_Mod5_volt_valid_6_8:
            case CAN1_SIG_Mod6_volt_valid_6_8:
            case CAN1_SIG_Mod7_volt_valid_6_8:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = volt_tab.valid_volt[modIdx] >> 6;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_volt_valid_9_11:
            case CAN1_SIG_Mod1_volt_valid_9_11:
            case CAN1_SIG_Mod2_volt_valid_9_11:
            case CAN1_SIG_Mod3_volt_valid_9_11:
            case CAN1_SIG_Mod4_volt_valid_9_11:  /* Valid flags for cell voltages 9 - 11 */
            case CAN1_SIG_Mod5_volt_valid_9_11:
            case CAN1_SIG_Mod6_volt_valid_9_11:
            case CAN1_SIG_Mod7_volt_valid_9_11:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = volt_tab.valid_volt[modIdx] >> 9;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_volt_valid_12_14:
            case CAN1_SIG_Mod1_volt_valid_12_14:
            case CAN1_SIG_Mod2_volt_valid_12_14:
            case CAN1_SIG_Mod3_volt_valid_12_14:
            case CAN1_SIG_Mod4_volt_valid_12_14:  /* Valid flags for cell voltages 12 - 14 */
            case CAN1_SIG_Mod5_volt_valid_12_14:
            case CAN1_SIG_Mod6_volt_valid_12_14:
            case CAN1_SIG_Mod7_volt_valid_12_14:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = volt_tab.valid_volt[modIdx] >> 12;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_volt_valid_15_17:
            case CAN1_SIG_Mod1_volt_valid_15_17:
            case CAN1_SIG_Mod2_volt_valid_15_17:
            case CAN1_SIG_Mod3_volt_valid_15_17:
            case CAN1_SIG_Mod4_volt_valid_15_17:  /* Valid flags for cell voltages 15 - 17 */
            case CAN1_SIG_Mod5_volt_valid_15_17:
            case CAN1_SIG_Mod6_volt_valid_15_17:
            case CAN1_SIG_Mod7_volt_valid_15_17:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = volt_tab.valid_volt[modIdx] >> 15;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_volt_0:
            case CAN1_SIG_Mod0_volt_1:
            case CAN1_SIG_Mod0_volt_2:
            case CAN1_SIG_Mod1_volt_0:
            case CAN1_SIG_Mod1_volt_1:
            case CAN1_SIG_Mod1_volt_2:
            case CAN1_SIG_Mod2_volt_0:
            case CAN1_SIG_Mod2_volt_1:
            case CAN1_SIG_Mod2_volt_2:
            case CAN1_SIG_Mod3_volt_0:
            case CAN1_SIG_Mod3_volt_1:
            case CAN1_SIG_Mod3_volt_2:
            case CAN1_SIG_Mod4_volt_0:
            case CAN1_SIG_Mod4_volt_1:
            case CAN1_SIG_Mod4_volt_2:
            case CAN1_SIG_Mod5_volt_0:
            case CAN1_SIG_Mod5_volt_1:
            case CAN1_SIG_Mod5_volt_2:
            case CAN1_SIG_Mod6_volt_0:
            case CAN1_SIG_Mod6_volt_1:
            case CAN1_SIG_Mod6_volt_2:
            case CAN1_SIG_Mod7_volt_0:
            case CAN1_SIG_Mod7_volt_1:
            case CAN1_SIG_Mod7_volt_2:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                if ((modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx >= BS_NR_OF_BAT_CELLS) {
                    tmpVal = CAN_DEFAULT_VOLTAGE;
                } else {
                    tmpVal = volt_tab.voltage[(modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_volt_3:
            case CAN1_SIG_Mod0_volt_4:
            case CAN1_SIG_Mod0_volt_5:
            case CAN1_SIG_Mod1_volt_3:
            case CAN1_SIG_Mod1_volt_4:
            case CAN1_SIG_Mod1_volt_5:
            case CAN1_SIG_Mod2_volt_3:
            case CAN1_SIG_Mod2_volt_4:
            case CAN1_SIG_Mod2_volt_5:
            case CAN1_SIG_Mod3_volt_3:
            case CAN1_SIG_Mod3_volt_4:
            case CAN1_SIG_Mod3_volt_5:
            case CAN1_SIG_Mod4_volt_3:
            case CAN1_SIG_Mod4_volt_4:
            case CAN1_SIG_Mod4_volt_5:
            case CAN1_SIG_Mod5_volt_3:
            case CAN1_SIG_Mod5_volt_4:
            case CAN1_SIG_Mod5_volt_5:
            case CAN1_SIG_Mod6_volt_3:
            case CAN1_SIG_Mod6_volt_4:
            case CAN1_SIG_Mod6_volt_5:
            case CAN1_SIG_Mod7_volt_3:
            case CAN1_SIG_Mod7_volt_4:
            case CAN1_SIG_Mod7_volt_5:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_3_5 */
                if ((modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx >= BS_NR_OF_BAT_CELLS) {
                    tmpVal = CAN_DEFAULT_VOLTAGE;
                } else {
                    tmpVal = volt_tab.voltage[(modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_volt_6:
            case CAN1_SIG_Mod0_volt_7:
            case CAN1_SIG_Mod0_volt_8:
            case CAN1_SIG_Mod1_volt_6:
            case CAN1_SIG_Mod1_volt_7:
            case CAN1_SIG_Mod1_volt_8:
            case CAN1_SIG_Mod2_volt_6:
            case CAN1_SIG_Mod2_volt_7:
            case CAN1_SIG_Mod2_volt_8:
            case CAN1_SIG_Mod3_volt_6:
            case CAN1_SIG_Mod3_volt_7:
            case CAN1_SIG_Mod3_volt_8:
            case CAN1_SIG_Mod4_volt_6:
            case CAN1_SIG_Mod4_volt_7:
            case CAN1_SIG_Mod4_volt_8:
            case CAN1_SIG_Mod5_volt_6:
            case CAN1_SIG_Mod5_volt_7:
            case CAN1_SIG_Mod5_volt_8:
            case CAN1_SIG_Mod6_volt_6:
            case CAN1_SIG_Mod6_volt_7:
            case CAN1_SIG_Mod6_volt_8:
            case CAN1_SIG_Mod7_volt_6:
            case CAN1_SIG_Mod7_volt_7:
            case CAN1_SIG_Mod7_volt_8:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_3_5 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_6_8 */
                if ((modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx >= BS_NR_OF_BAT_CELLS) {
                    tmpVal = CAN_DEFAULT_VOLTAGE;
                } else {
                    tmpVal = volt_tab.voltage[(modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_volt_9:
            case CAN1_SIG_Mod0_volt_10:
            case CAN1_SIG_Mod0_volt_11:
            case CAN1_SIG_Mod1_volt_9:
            case CAN1_SIG_Mod1_volt_10:
            case CAN1_SIG_Mod1_volt_11:
            case CAN1_SIG_Mod2_volt_9:
            case CAN1_SIG_Mod2_volt_10:
            case CAN1_SIG_Mod2_volt_11:
            case CAN1_SIG_Mod3_volt_9:
            case CAN1_SIG_Mod3_volt_10:
            case CAN1_SIG_Mod3_volt_11:
            case CAN1_SIG_Mod4_volt_9:
            case CAN1_SIG_Mod4_volt_10:
            case CAN1_SIG_Mod4_volt_11:
            case CAN1_SIG_Mod5_volt_9:
            case CAN1_SIG_Mod5_volt_10:
            case CAN1_SIG_Mod5_volt_11:
            case CAN1_SIG_Mod6_volt_9:
            case CAN1_SIG_Mod6_volt_10:
            case CAN1_SIG_Mod6_volt_11:
            case CAN1_SIG_Mod7_volt_9:
            case CAN1_SIG_Mod7_volt_10:
            case CAN1_SIG_Mod7_volt_11:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_3_5 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_6_8 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_9_11 */
                if ((modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx >= BS_NR_OF_BAT_CELLS) {
                    tmpVal = CAN_DEFAULT_VOLTAGE;
                } else {
                    tmpVal = volt_tab.voltage[(modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_volt_12:
            case CAN1_SIG_Mod0_volt_13:
            case CAN1_SIG_Mod0_volt_14:
            case CAN1_SIG_Mod1_volt_12:
            case CAN1_SIG_Mod1_volt_13:
            case CAN1_SIG_Mod1_volt_14:
            case CAN1_SIG_Mod2_volt_12:
            case CAN1_SIG_Mod2_volt_13:
            case CAN1_SIG_Mod2_volt_14:
            case CAN1_SIG_Mod3_volt_12:
            case CAN1_SIG_Mod3_volt_13:
            case CAN1_SIG_Mod3_volt_14:
            case CAN1_SIG_Mod4_volt_12:
            case CAN1_SIG_Mod4_volt_13:
            case CAN1_SIG_Mod4_volt_14:
            case CAN1_SIG_Mod5_volt_12:
            case CAN1_SIG_Mod5_volt_13:
            case CAN1_SIG_Mod5_volt_14:
            case CAN1_SIG_Mod6_volt_12:
            case CAN1_SIG_Mod6_volt_13:
            case CAN1_SIG_Mod6_volt_14:
            case CAN1_SIG_Mod7_volt_12:
            case CAN1_SIG_Mod7_volt_13:
            case CAN1_SIG_Mod7_volt_14:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_3_5 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_6_8 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_9_11 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_12_14 */
                if ((modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx >= BS_NR_OF_BAT_CELLS) {
                    tmpVal = CAN_DEFAULT_VOLTAGE;
                } else {
                    tmpVal = volt_tab.voltage[(modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_volt_15:
            case CAN1_SIG_Mod0_volt_16:
            case CAN1_SIG_Mod0_volt_17:
            case CAN1_SIG_Mod1_volt_15:
            case CAN1_SIG_Mod1_volt_16:
            case CAN1_SIG_Mod1_volt_17:
            case CAN1_SIG_Mod2_volt_15:
            case CAN1_SIG_Mod2_volt_16:
            case CAN1_SIG_Mod2_volt_17:
            case CAN1_SIG_Mod3_volt_15:
            case CAN1_SIG_Mod3_volt_16:
            case CAN1_SIG_Mod3_volt_17:
            case CAN1_SIG_Mod4_volt_15:
            case CAN1_SIG_Mod4_volt_16:
            case CAN1_SIG_Mod4_volt_17:
            case CAN1_SIG_Mod5_volt_15:
            case CAN1_SIG_Mod5_volt_16:
            case CAN1_SIG_Mod5_volt_17:
            case CAN1_SIG_Mod6_volt_15:
            case CAN1_SIG_Mod6_volt_16:
            case CAN1_SIG_Mod6_volt_17:
            case CAN1_SIG_Mod7_volt_15:
            case CAN1_SIG_Mod7_volt_16:
            case CAN1_SIG_Mod7_volt_17:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_3_5 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_6_8 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_9_11 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_12_14 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_volt_valid_15_17 */
                if ((modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx >= BS_NR_OF_BAT_CELLS) {
                    tmpVal = CAN_DEFAULT_VOLTAGE;
                } else {
                    tmpVal = volt_tab.voltage[(modIdx * BS_NR_OF_BAT_CELLS_PER_MODULE) + cellIdx];
                }
                break;

            default:
                break;
        }
        /* Check limits */
        canData = cans_checkLimits((float)tmpVal, sigIdx);
        /* Apply offset and factor */
        *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
    }

    return 0;
}

uint32_t cans_gettemp(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_CELLTEMPERATURE_s temp_tab;
    uint16_t modIdx = 0;
    uint32_t cellIdx = 0;
    uint32_t tmp = 0;
    float tmpVal = 0;
    float canData = 0;

    /* first signal to transmit cell temperatures */
    if (sigIdx == CAN1_SIG_Mod0_temp_valid_0_2) {
        DB_ReadBlock(&temp_tab, DATA_BLOCK_ID_CELLTEMPERATURE);
    }

    /* Determine module and cell number */
    if (sigIdx - CAN1_SIG_Mod0_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 0;
        cellIdx = sigIdx - CAN1_SIG_Mod0_temp_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod1_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 1;
        cellIdx = sigIdx - CAN1_SIG_Mod1_temp_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod2_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 2;
        cellIdx = sigIdx - CAN1_SIG_Mod2_temp_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod3_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 3;
        cellIdx = sigIdx - CAN1_SIG_Mod3_temp_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod4_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 4;
        cellIdx = sigIdx - CAN1_SIG_Mod4_temp_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod5_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 5;
        cellIdx = sigIdx - CAN1_SIG_Mod5_temp_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod6_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 6;
        cellIdx = sigIdx - CAN1_SIG_Mod6_temp_valid_0_2;
    } else if (sigIdx - CAN1_SIG_Mod7_temp_valid_0_2 < CANS_MODULSIGNALS_TEMP) {
        modIdx = 7;
        cellIdx = sigIdx - CAN1_SIG_Mod7_temp_valid_0_2;
    }

    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN1_SIG_Mod0_temp_valid_0_2:
            case CAN1_SIG_Mod1_temp_valid_0_2:
            case CAN1_SIG_Mod2_temp_valid_0_2:
            case CAN1_SIG_Mod3_temp_valid_0_2:
            case CAN1_SIG_Mod4_temp_valid_0_2:
            case CAN1_SIG_Mod5_temp_valid_0_2:
            case CAN1_SIG_Mod6_temp_valid_0_2:
            case CAN1_SIG_Mod7_temp_valid_0_2:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = temp_tab.valid_temperature[modIdx];
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_temp_valid_3_5:
            case CAN1_SIG_Mod1_temp_valid_3_5:
            case CAN1_SIG_Mod2_temp_valid_3_5:
            case CAN1_SIG_Mod3_temp_valid_3_5:
            case CAN1_SIG_Mod4_temp_valid_3_5:
            case CAN1_SIG_Mod5_temp_valid_3_5:
            case CAN1_SIG_Mod6_temp_valid_3_5:
            case CAN1_SIG_Mod7_temp_valid_3_5:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = temp_tab.valid_temperature[modIdx] >> 3;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_temp_valid_6_8:
            case CAN1_SIG_Mod1_temp_valid_6_8:
            case CAN1_SIG_Mod2_temp_valid_6_8:
            case CAN1_SIG_Mod3_temp_valid_6_8:
            case CAN1_SIG_Mod4_temp_valid_6_8:
            case CAN1_SIG_Mod5_temp_valid_6_8:
            case CAN1_SIG_Mod6_temp_valid_6_8:
            case CAN1_SIG_Mod7_temp_valid_6_8:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = temp_tab.valid_temperature[modIdx] >> 6;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_temp_valid_9_11:
            case CAN1_SIG_Mod1_temp_valid_9_11:
            case CAN1_SIG_Mod2_temp_valid_9_11:
            case CAN1_SIG_Mod3_temp_valid_9_11:
            case CAN1_SIG_Mod4_temp_valid_9_11:
            case CAN1_SIG_Mod5_temp_valid_9_11:
            case CAN1_SIG_Mod6_temp_valid_9_11:
            case CAN1_SIG_Mod7_temp_valid_9_11:
                if (modIdx >= BS_NR_OF_MODULES) {
                    tmpVal = CAN_DEFAULT_VALID_FLAG;
                } else {
                    tmp = temp_tab.valid_temperature[modIdx] >> 9;
                }
                tmpVal = 0x07 & tmp;
                break;

            case CAN1_SIG_Mod0_temp_0:
            case CAN1_SIG_Mod0_temp_1:
            case CAN1_SIG_Mod0_temp_2:
            case CAN1_SIG_Mod1_temp_0:
            case CAN1_SIG_Mod1_temp_1:
            case CAN1_SIG_Mod1_temp_2:
            case CAN1_SIG_Mod2_temp_0:
            case CAN1_SIG_Mod2_temp_1:
            case CAN1_SIG_Mod2_temp_2:
            case CAN1_SIG_Mod3_temp_0:
            case CAN1_SIG_Mod3_temp_1:
            case CAN1_SIG_Mod3_temp_2:
            case CAN1_SIG_Mod4_temp_0:
            case CAN1_SIG_Mod4_temp_1:
            case CAN1_SIG_Mod4_temp_2:
            case CAN1_SIG_Mod5_temp_0:
            case CAN1_SIG_Mod5_temp_1:
            case CAN1_SIG_Mod5_temp_2:
            case CAN1_SIG_Mod6_temp_0:
            case CAN1_SIG_Mod6_temp_1:
            case CAN1_SIG_Mod6_temp_2:
            case CAN1_SIG_Mod7_temp_0:
            case CAN1_SIG_Mod7_temp_1:
            case CAN1_SIG_Mod7_temp_2:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                if ((modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx >= BS_NR_OF_TEMP_SENSORS) {
                    tmpVal = CAN_DEFAULT_TEMPERATURE;
                } else {
                    tmpVal = temp_tab.temperature[(modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_temp_3:
            case CAN1_SIG_Mod0_temp_4:
            case CAN1_SIG_Mod0_temp_5:
            case CAN1_SIG_Mod1_temp_3:
            case CAN1_SIG_Mod1_temp_4:
            case CAN1_SIG_Mod1_temp_5:
            case CAN1_SIG_Mod2_temp_3:
            case CAN1_SIG_Mod2_temp_4:
            case CAN1_SIG_Mod2_temp_5:
            case CAN1_SIG_Mod3_temp_3:
            case CAN1_SIG_Mod3_temp_4:
            case CAN1_SIG_Mod3_temp_5:
            case CAN1_SIG_Mod4_temp_3:
            case CAN1_SIG_Mod4_temp_4:
            case CAN1_SIG_Mod4_temp_5:
            case CAN1_SIG_Mod5_temp_3:
            case CAN1_SIG_Mod5_temp_4:
            case CAN1_SIG_Mod5_temp_5:
            case CAN1_SIG_Mod6_temp_3:
            case CAN1_SIG_Mod6_temp_4:
            case CAN1_SIG_Mod6_temp_5:
            case CAN1_SIG_Mod7_temp_3:
            case CAN1_SIG_Mod7_temp_4:
            case CAN1_SIG_Mod7_temp_5:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_temp_valid_3_5 */
                if ((modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx >= BS_NR_OF_TEMP_SENSORS) {
                    tmpVal = CAN_DEFAULT_TEMPERATURE;
                } else {
                    tmpVal = temp_tab.temperature[(modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_temp_6:
            case CAN1_SIG_Mod0_temp_7:
            case CAN1_SIG_Mod0_temp_8:
            case CAN1_SIG_Mod1_temp_6:
            case CAN1_SIG_Mod1_temp_7:
            case CAN1_SIG_Mod1_temp_8:
            case CAN1_SIG_Mod2_temp_6:
            case CAN1_SIG_Mod2_temp_7:
            case CAN1_SIG_Mod2_temp_8:
            case CAN1_SIG_Mod3_temp_6:
            case CAN1_SIG_Mod3_temp_7:
            case CAN1_SIG_Mod3_temp_8:
            case CAN1_SIG_Mod4_temp_6:
            case CAN1_SIG_Mod4_temp_7:
            case CAN1_SIG_Mod4_temp_8:
            case CAN1_SIG_Mod5_temp_6:
            case CAN1_SIG_Mod5_temp_7:
            case CAN1_SIG_Mod5_temp_8:
            case CAN1_SIG_Mod6_temp_6:
            case CAN1_SIG_Mod6_temp_7:
            case CAN1_SIG_Mod6_temp_8:
            case CAN1_SIG_Mod7_temp_6:
            case CAN1_SIG_Mod7_temp_7:
            case CAN1_SIG_Mod7_temp_8:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_temp_valid_3_5 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_temp_valid_6_8 */
                if ((modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx >= BS_NR_OF_TEMP_SENSORS) {
                    tmpVal = CAN_DEFAULT_TEMPERATURE;
                } else {
                    tmpVal = temp_tab.temperature[(modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx];
                }
                break;

            case CAN1_SIG_Mod0_temp_9:
            case CAN1_SIG_Mod0_temp_10:
            case CAN1_SIG_Mod0_temp_11:
            case CAN1_SIG_Mod1_temp_9:
            case CAN1_SIG_Mod1_temp_10:
            case CAN1_SIG_Mod1_temp_11:
            case CAN1_SIG_Mod2_temp_9:
            case CAN1_SIG_Mod2_temp_10:
            case CAN1_SIG_Mod2_temp_11:
            case CAN1_SIG_Mod3_temp_9:
            case CAN1_SIG_Mod3_temp_10:
            case CAN1_SIG_Mod3_temp_11:
            case CAN1_SIG_Mod4_temp_9:
            case CAN1_SIG_Mod4_temp_10:
            case CAN1_SIG_Mod4_temp_11:
            case CAN1_SIG_Mod5_temp_9:
            case CAN1_SIG_Mod5_temp_10:
            case CAN1_SIG_Mod5_temp_11:
            case CAN1_SIG_Mod6_temp_9:
            case CAN1_SIG_Mod6_temp_10:
            case CAN1_SIG_Mod6_temp_11:
            case CAN1_SIG_Mod7_temp_9:
            case CAN1_SIG_Mod7_temp_10:
            case CAN1_SIG_Mod7_temp_11:
                cellIdx--;  /* Because cell 0 - valid flag = 1, decrement by one to get the right index */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_temp_valid_3_5 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_temp_valid_6_8 */
                cellIdx--;  /* Because of signal: CAN1_SIG_Modx_temp_valid_9_11 */
                if ((modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx >= BS_NR_OF_TEMP_SENSORS) {
                    tmpVal = CAN_DEFAULT_TEMPERATURE;
                } else {
                    tmpVal = temp_tab.temperature[(modIdx * BS_NR_OF_TEMP_SENSORS_PER_MODULE) + cellIdx];
                }
                break;

            default:
                break;
        }
        /* Check limits */
        canData = cans_checkLimits((float)tmpVal, sigIdx);
        /* Apply offset and factor */
        *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
    }

    return 0;
}


uint32_t cans_gettempering(uint32_t sigIdx, void *value) {
    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN1_SIG_CoolingNeeded:
                *(uint32_t *)value = 0;
                break;

            case CAN1_SIG_HeatingNeeded:
                *(uint32_t *)value = 0;
                break;

            case CAN1_SIG_TemperingDemand:
                *(uint32_t *)value = 0;
                break;

            default:
                *(uint32_t *)value = 0;
                break;
        }
    }
    return 0;
}


uint32_t cans_getcanerr(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_ERRORSTATE_s canerr_tab;
    static DATA_BLOCK_MSL_FLAG_s canMSL_tab;
    static DATA_BLOCK_RSL_FLAG_s canRSL_tab;
    static DATA_BLOCK_MOL_FLAG_s canMOL_tab;
    static DATA_BLOCK_CONTFEEDBACK_s cancontfeedback_tab;
    static DATA_BLOCK_ILCKFEEDBACK_s canilckfeedback_tab;
    static DATA_BLOCK_BALANCING_CONTROL_s balancing_tab;
    static DATA_BLOCK_SYSTEMSTATE_s systemstate_tab;

    static uint8_t tmp = 0;

    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN1_SIG_GS0_general_error:

                /* First signal in CAN_MSG_GeneralState messages -> get database entry */
                DB_ReadBlock(&canerr_tab, DATA_BLOCK_ID_ERRORSTATE);
                DB_ReadBlock(&canMSL_tab, DATA_BLOCK_ID_MSL);
                DB_ReadBlock(&canRSL_tab, DATA_BLOCK_ID_RSL);
                DB_ReadBlock(&canMOL_tab, DATA_BLOCK_ID_MOL);
                tmp = 0;

                /* Check maximum safety limit flags */
                if (canMSL_tab.over_current_charge_cell    == 1 ||
                    canMSL_tab.over_current_discharge_cell == 1 ||
                    canMSL_tab.over_current_charge_pl0     == 1 ||
                    canMSL_tab.over_current_discharge_pl0  == 1 ||
                    canMSL_tab.over_current_charge_pl1     == 1 ||
                    canMSL_tab.over_current_discharge_pl1  == 1 ||
                    canMSL_tab.over_voltage                == 1 ||
                    canMSL_tab.under_voltage               == 1 ||
                    canMSL_tab.over_temperature_charge     == 1 ||
                    canMSL_tab.over_temperature_discharge  == 1 ||
                    canMSL_tab.under_temperature_charge    == 1 ||
                    canMSL_tab.under_temperature_discharge == 1 ||
					/* Check system error flags */
                    canerr_tab.deepDischargeDetected     == 1 ||
                    canerr_tab.main_plus                 == 1 ||
                    canerr_tab.main_minus                == 1 ||
                    canerr_tab.precharge                 == 1 ||
                    canerr_tab.charge_main_plus          == 1 ||
                    canerr_tab.charge_main_minus         == 1 ||
                    canerr_tab.charge_precharge          == 1 ||
                    canerr_tab.fuse_state_normal         == 1 ||
                    canerr_tab.fuse_state_charge         == 1 ||
					canerr_tab.fuse_state_contactors     == 1 ||
                    canerr_tab.interlock                 == 1 ||
                    canerr_tab.crc_error                 == 1 ||
                    canerr_tab.mux_error                 == 1 ||
                    canerr_tab.spi_error                 == 1 ||
                    canerr_tab.currentsensorresponding   == 1 ||
                    canerr_tab.open_wire                 == 1 ||
            #if BMS_OPEN_CONTACTORS_ON_INSULATION_ERROR == TRUE
                    canerr_tab.insulation_error          == 1 ||
            #endif /* BMS_OPEN_CONTACTORS_ON_INSULATION_ERROR */
                    canerr_tab.can_timing_cc             == 1 ||
                    canerr_tab.can_timing                == 1) {
                    /* set flag if error detected */
                    tmp |= 0x01 << 0;
                }
                /* Check recommended safety limit flags */
                if (canRSL_tab.over_current_charge_cell    == 1 ||
                    canRSL_tab.over_current_discharge_cell == 1 ||
                    canRSL_tab.over_current_charge_pl0     == 1 ||
                    canRSL_tab.over_current_discharge_pl0  == 1 ||
                    canRSL_tab.over_current_charge_pl1     == 1 ||
                    canRSL_tab.over_current_discharge_pl1  == 1 ||
                    canRSL_tab.over_voltage                == 1 ||
                    canRSL_tab.under_voltage               == 1 ||
                    canRSL_tab.over_temperature_charge     == 1 ||
                    canRSL_tab.over_temperature_discharge  == 1 ||
                    canRSL_tab.under_temperature_charge    == 1 ||
                    canRSL_tab.under_temperature_discharge == 1) {
                    /* set flag if error detected */
                    tmp |= 0x01 << 1;
                }
                /* Check maximum operating limit flags */
                if (canMOL_tab.over_current_charge_cell    == 1 ||
                    canMOL_tab.over_current_discharge_cell == 1 ||
                    canMOL_tab.over_current_charge_pl0     == 1 ||
                    canMOL_tab.over_current_discharge_pl0  == 1 ||
                    canMOL_tab.over_current_charge_pl1     == 1 ||
                    canMOL_tab.over_current_discharge_pl1  == 1 ||
                    canMOL_tab.over_voltage                == 1 ||
                    canMOL_tab.under_voltage               == 1 ||
                    canMOL_tab.over_temperature_charge     == 1 ||
                    canMOL_tab.over_temperature_discharge  == 1 ||
                    canMOL_tab.under_temperature_charge    == 1 ||
                    canMOL_tab.under_temperature_discharge == 1) {
                    /* set flag if error detected */
                    tmp |= 0x01 << 2;
                }
                *(uint32_t *)value = tmp;
                break;

            case CAN1_SIG_GS0_current_state:
                DB_ReadBlock(&systemstate_tab, DATA_BLOCK_ID_SYSTEMSTATE);
                *(uint32_t *)value = systemstate_tab.bms_state;
                break;
            case CAN1_SIG_GS0_error_overtemp_charge:
                tmp = 0;
                tmp |= canMOL_tab.over_temperature_charge << 2;
                tmp |= canRSL_tab.over_temperature_charge << 1;
                tmp |= canMSL_tab.over_temperature_charge;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS0_error_undertemp_charge:
                tmp = 0;
                tmp |= canMOL_tab.under_temperature_charge << 2;
                tmp |= canRSL_tab.under_temperature_charge << 1;
                tmp |= canMSL_tab.under_temperature_charge;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS0_error_overtemp_discharge:
                tmp = 0;
                tmp |= canMOL_tab.over_temperature_discharge << 2;
                tmp |= canRSL_tab.over_temperature_discharge << 1;
                tmp |= canMSL_tab.over_temperature_discharge;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS0_error_undertemp_discharge:
                tmp = 0;
                tmp |= canMOL_tab.under_temperature_discharge << 2;
                tmp |= canRSL_tab.under_temperature_discharge << 1;
                tmp |= canMSL_tab.under_temperature_discharge;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS0_error_overcurrent_charge:
                tmp = 0;
                tmp |= canMOL_tab.over_current_charge_cell << 2;
                tmp |= canMOL_tab.over_current_charge_pl0 << 2;
                tmp |= canMOL_tab.over_current_charge_pl1 << 2;
                tmp |= canRSL_tab.over_current_charge_cell << 1;
                tmp |= canRSL_tab.over_current_charge_pl0 << 1;
                tmp |= canRSL_tab.over_current_charge_pl1 << 1;
                tmp |= canMSL_tab.over_current_charge_cell;
                tmp |= canMSL_tab.over_current_charge_pl0;
                tmp |= canMSL_tab.over_current_charge_pl1;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS0_error_overcurrent_discharge:
                tmp = 0;
                tmp |= canMOL_tab.over_current_discharge_cell << 2;
                tmp |= canMOL_tab.over_current_discharge_pl0 << 2;
                tmp |= canMOL_tab.over_current_discharge_pl1 << 2;
                tmp |= canRSL_tab.over_current_discharge_cell << 1;
                tmp |= canRSL_tab.over_current_discharge_pl0 << 1;
                tmp |= canRSL_tab.over_current_discharge_pl1 << 1;
                tmp |= canMSL_tab.over_current_discharge_cell;
                tmp |= canMSL_tab.over_current_discharge_pl0;
                tmp |= canMSL_tab.over_current_discharge_pl1;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS1_error_overvoltage:
                tmp = 0;
                tmp |= canMOL_tab.over_voltage << 2;
                tmp |= canRSL_tab.over_voltage << 1;
                tmp |= canMSL_tab.over_voltage;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS1_error_undervoltage:
                tmp = 0;
                tmp |= canMOL_tab.under_voltage << 2;
                tmp |= canRSL_tab.under_voltage << 1;
                tmp |= canMSL_tab.under_voltage;
                *(uint32_t *)value = tmp;
                break;
            case CAN1_SIG_GS1_error_deep_discharge:
                *(uint32_t *)value = canerr_tab.deepDischargeDetected;
                break;
            case CAN1_SIG_GS1_error_temperature_MCU0:
                *(uint32_t *)value = canerr_tab.mcuDieTemperature;
                break;
            case CAN1_SIG_GS1_error_contactor:
                *(uint32_t *)value = canerr_tab.main_plus | canerr_tab.main_minus | canerr_tab.precharge
					| canerr_tab.charge_main_plus | canerr_tab.charge_main_minus | canerr_tab.charge_precharge
					| canerr_tab.fuse_state_contactors;
                break;
            case CAN1_SIG_GS1_error_selftest:
                *(uint32_t *)value = 0;
                break;
            case CAN1_SIG_GS1_error_cantiming:
                *(uint32_t *)value = canerr_tab.can_timing;
                break;
            case CAN1_SIG_GS1_current_sensor:
                *(uint32_t *)value = canerr_tab.currentsensorresponding | canerr_tab.can_timing_cc;
                break;
            case CAN1_SIG_GS1_balancing_active:

                /* only signal to use the balancing database entry */
                DB_ReadBlock(&balancing_tab, DATA_BLOCK_ID_BALANCING_CONTROL_VALUES);
                *(uint32_t *)value = balancing_tab.enable_balancing;
                break;

            case CAN1_SIG_GS2_state_cont_interlock:
                DB_ReadBlock(&cancontfeedback_tab, DATA_BLOCK_ID_CONTFEEDBACK);
                DB_ReadBlock(&canilckfeedback_tab, DATA_BLOCK_ID_ILCKFEEDBACK);
                cancontfeedback_tab.contactor_feedback &= ~(1 << 9);
                cancontfeedback_tab.contactor_feedback |= canilckfeedback_tab.interlock_feedback << 9;
                *(uint32_t *)value = cancontfeedback_tab.contactor_feedback;
                break;

            case CAN1_SIG_GS2_error_insulation:
                *(uint32_t *)value = canerr_tab.insulation_error;
                break;

            case CAN1_SIG_GS2_fuse_state:
                tmp = 0;
                if (canerr_tab.fuse_state_normal != 0) {
#if BS_CHECK_FUSE_PLACED_IN_NORMAL_PATH == TRUE
                    tmp |= 0x01;
#else /* BS_CHECK_FUSE_PLACED_IN_NORMAL_PATH == FALSE */
                    tmp |= 0x02;
#endif
                }
                if (canerr_tab.fuse_state_charge != 0) {
#if BS_CHECK_FUSE_PLACED_IN_CHARGE_PATH == TRUE
                    tmp |= 0x04;
#else /* BS_CHECK_FUSE_PLACED_IN_CHARGE_PATH == FALSE */
                    tmp |= 0x08;
#endif
                }
                *(uint32_t *)value = tmp;
                break;

            case CAN1_SIG_GS2_lowCoinCellVolt:
                *(uint32_t *)value = canerr_tab.coinCellVoltage;
                break;

            case CAN1_SIG_GS2_error_openWire:
                *(uint32_t *)value = canerr_tab.open_wire;
                break;

            case CAN1_SIG_GS2_daisyChain:
                tmp = 0;
                tmp |= canerr_tab.spi_error;
                tmp |= canerr_tab.crc_error << 1;
                tmp |= canerr_tab.mux_error << 2;
                *(uint32_t *)value = tmp;
                break;

            case CAN1_SIG_GS2_plausibilityCheck:
                *(uint32_t *)value = canerr_tab.plausibilityCheck;
                break;

            default:
                *(uint32_t *)value = 0;
                break;
        }
    }
    return 0;
}


uint32_t cans_getsoc(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_SOX_s sox_tab;
    DB_ReadBlock(&sox_tab, DATA_BLOCK_ID_SOX);
    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN1_SIG_SOC_mean:
                /* CAN signal resolution 0.01%, --> factor 100 */
                *(uint32_t *)value = (uint32_t)(sox_tab.soc_mean * cans_CAN1_signals_tx[sigIdx].factor);
                break;
            case CAN1_SIG_SOC_min:
                /* CAN signal resolution 0.01%, --> factor 100 */
                *(uint32_t *)value = (uint32_t)(sox_tab.soc_min * cans_CAN1_signals_tx[sigIdx].factor);
                break;
            case CAN1_SIG_SOC_max:
                /* CAN signal resolution 0.01%, --> factor 100 */
                *(uint32_t *)value = (uint32_t)(sox_tab.soc_max * cans_CAN1_signals_tx[sigIdx].factor);
                break;
            default:
                *(uint32_t *)value = 50.0;
                break;
        }
    }
    return 0;
}


static uint32_t cans_getRecommendedOperatingCurrent(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_SOF_s sof_tab;
    float canData = 0;

    if (value != NULL_PTR) {
        /* values transmitted in resolution of 10mA (16bit means 0A-655.35A) */
        switch (sigIdx) {
            case CAN1_SIG_RecChargeCurrent:
                /* first signal */
                DB_ReadBlock(&sof_tab, DATA_BLOCK_ID_SOF);

                /* Check limits */
                canData = cans_checkLimits((float)sof_tab.recommended_continuous_charge, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            case CAN1_SIG_RecChargeCurrent_Peak:
                /* Check limits */
                canData = cans_checkLimits((float)sof_tab.recommended_peak_charge, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            case CAN1_SIG_RecDischargeCurrent:
                /* Check limits */
                canData = cans_checkLimits((float)sof_tab.recommended_continuous_discharge, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            case CAN1_SIG_RecDischargeCurrent_Peak:
                /* Check limits */
                canData = cans_checkLimits((float)sof_tab.recommended_peak_discharge, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            default:
                break;
        }
    }
    return 0;
}


static uint32_t cans_getMaxAllowedPower(uint32_t sigIdx, void *value) {
    if (value != NULL_PTR) {
        switch (sigIdx) {
            default:
                *(uint32_t *)value = 0;
                break;
        }
    }
    return 0;
}


static uint32_t cans_getminmaxvolt(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_MINMAX_s minmax_volt_tab;
    float canData = 0;

    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN1_SIG_Cellvolt_mean:
                /* First signal that is called */
                DB_ReadBlock(&minmax_volt_tab, DATA_BLOCK_ID_MINMAX);

                /* Check limits */
                canData = cans_checkLimits((float)minmax_volt_tab.voltage_mean, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            case CAN1_SIG_Cellvolt_min:
                /* Check limits */
                canData = cans_checkLimits((float)minmax_volt_tab.voltage_min, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            case CAN1_SIG_Cellvolt_max:
                /* Check limits */
                canData = cans_checkLimits((float)minmax_volt_tab.voltage_max, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            case CAN1_SIG_ModNumber_volt_min:
                /* Check limits */
                canData = cans_checkLimits((float)minmax_volt_tab.voltage_module_number_min, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            case CAN1_SIG_ModNumber_volt_max:
                /* Check limits */
                canData = cans_checkLimits((float)minmax_volt_tab.voltage_module_number_max, sigIdx);
                /* Apply offset and factor */
                *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
                break;

            default:
                *(uint32_t *)value = 0;
                break;
        }
    }
    return 0;
}

uint32_t cans_getminmaxtemp(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_MINMAX_s minmax_temp_tab;
    float canData = 0;

    if (value != NULL_PTR) {
        switch (sigIdx) {
        case CAN1_SIG_Celltemp_mean:
            /* First signal that is called */
            DB_ReadBlock(&minmax_temp_tab, DATA_BLOCK_ID_MINMAX);

            /*  Check limits */
            canData = cans_checkLimits((float)minmax_temp_tab.temperature_mean, sigIdx);
            /* Apply offset and factor */
            *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
            break;

        case CAN1_SIG_Celltemp_min:
            /* Check limits */
            canData = cans_checkLimits((float)minmax_temp_tab.temperature_min, sigIdx);
            /* Apply offset and factor */
            *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
            break;

        case CAN1_SIG_Celltemp_max:
            /* Check limits */
            canData = cans_checkLimits((float)minmax_temp_tab.temperature_max, sigIdx);
            /* Apply offset and factor */
            *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
            break;

        case CAN1_SIG_ModNumber_temp_min:
            /* Check limits */
            canData = cans_checkLimits((float)minmax_temp_tab.temperature_module_number_min, sigIdx);
            /* Apply offset and factor */
            *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
            break;

        case CAN1_SIG_ModNumber_temp_max:
            /* Check limits */
            canData = cans_checkLimits((float)minmax_temp_tab.temperature_module_number_max, sigIdx);
            /* Apply offset and factor */
            *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
            break;

        default:
            *(uint32_t *)value = 0;
            break;
        }
    }
    return 0;
}


#ifdef CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED
uint32_t cans_gettriggercurrent(uint32_t sigIdx, void *value) {
    *(uint32_t *)value = 0x00FFFF31;
    return 0;
}
#endif /* CURRENT_SENSOR_ISABELLENHUETTE_TRIGGERED */

uint32_t cans_getsimrestart(uint32_t sigIdx, void *value) {
	*(uint8_t*)(value) = 0xC1;
    *(uint32_t *)((uint32_t)value+1) = 0x01234567;
    return 0;
}

uint32_t cans_getturnexcitationoff(uint32_t sigIdx, void *value) {
	*(uint8_t*)(value) = 0x62;
    *(uint32_t *)((uint32_t)value+1) = 0xDEADBE1F;
    return 0;
}

uint32_t cans_getmaxworkingvoltage(uint32_t sigIdx, void *value) {
	uint32_t canData = (BC_VOLTMAX_MSL * BS_NR_OF_BAT_CELLS_PER_MODULE * BS_NR_OF_MODULES);
	(uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
	*(uint8_t*)value = 0xF0;
    *(uint16_t*)((uint32_t)value+1) = canData;
    return 0;
}

static uint32_t cans_getpower(uint32_t sigIdx, void *value) {
    uint32_t retVal = 0;
    float canData = 0;
    static DATA_BLOCK_MOVING_AVERAGE_s powMovMean_tab;

    if (value != NULL_PTR) {
       switch (sigIdx) {
           case CAN1_SIG_MovAverage_Power_1s:
               /* first signal to call function */
               DB_ReadBlock(&powMovMean_tab, DATA_BLOCK_ID_MOV_AVERAGE);
               /* Check limits */
               canData = cans_checkLimits((float)powMovMean_tab.movAverage_power_1s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Power_5s:
               /* Check limits */
               canData = cans_checkLimits((float)powMovMean_tab.movAverage_power_5s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Power_10s:
               /* Check limits */
               canData = cans_checkLimits((float)powMovMean_tab.movAverage_power_10s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Power_30s:
               /* Check limits */
               canData = cans_checkLimits((float)powMovMean_tab.movAverage_power_30s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Power_60s:
               /* Check limits */
               canData = cans_checkLimits((float)powMovMean_tab.movAverage_power_60s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Power_config:
               /* Check limits */
               canData = cans_checkLimits((float)powMovMean_tab.movAverage_power_config, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           default:
               *(uint32_t *)value = 0;
               break;
       }
    }
    return retVal;
}

static uint32_t cans_getcurr(uint32_t sigIdx, void *value) {
    uint32_t retVal = 0;
    float canData = 0;
    static DATA_BLOCK_MOVING_AVERAGE_s curMovMean_tab;

    if (value != NULL_PTR) {
       switch (sigIdx) {
           case CAN1_SIG_MovAverage_Current_1s:
               /* first signal to call function */
               DB_ReadBlock(&curMovMean_tab, DATA_BLOCK_ID_MOV_AVERAGE);
               /* Check limits */
               canData = cans_checkLimits((float)curMovMean_tab.movAverage_current_1s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Current_5s:
               /* Check limits */
               canData = cans_checkLimits((float)curMovMean_tab.movAverage_current_5s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Current_10s:
               /* Check limits */
               canData = cans_checkLimits((float)curMovMean_tab.movAverage_current_10s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Current_30s:
               /* Check limits */
               canData = cans_checkLimits((float)curMovMean_tab.movAverage_current_30s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Current_60s:
               /* Check limits */
               canData = cans_checkLimits((float)curMovMean_tab.movAverage_current_60s, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_MovAverage_Current_config:
               /* Check limits */
               canData = cans_checkLimits((float)curMovMean_tab.movAverage_current_config, sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           default:
               *(uint32_t *)value = 0;
               break;
       }
    }
    return retVal;
}


static uint32_t cans_getPackVoltage(uint32_t sigIdx, void *value) {
    uint32_t retVal = 0;
    float canData = 0;
    static DATA_BLOCK_CURRENT_SENSOR_s packVolt_tab;

    if (value != NULL_PTR) {
       switch (sigIdx) {
           case CAN1_SIG_PackVolt_Battery:
               /* first signal to call function */
               DB_ReadBlock(&packVolt_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
               /* Check limits */
               canData = cans_checkLimits((float)packVolt_tab.voltage[0], sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           case CAN1_SIG_PackVolt_PowerNet:
               /* first signal to call function */
               DB_ReadBlock(&packVolt_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
               /* Check limits */
               canData = cans_checkLimits((float)packVolt_tab.voltage[2], sigIdx);
               /* Apply offset and factor */
               *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
               break;

           default:
               break;
       }
    }
    return retVal;
}

static uint32_t cans_setiso(uint32_t sigIdx, void *value) {
	uint8_t strOffset = 0;
	uint8_t dummy[4] = {0, 0, 0, 0};
	static DATA_BLOCK_ISOM_SIM100_s sim100_tab = {0};
	dummy[0] = *(uint32_t *)value & 0x000000FF;
	dummy[1] = (*(uint32_t *)value & 0x0000FF00) >> 8;
	dummy[2] = (*(uint32_t *)value & 0x00FF0000) >> 16;
	dummy[3] = (*(uint32_t *)value & 0xFF000000) >> 24;

	 if (value != NULL_PTR) {
		switch (sigIdx) {
		/* Strings come in 4 sections of four bytes. Use this offset increment to workout where to put them */
		case CAN0_SIG_SIM_Serial_number_3:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Serial_number_2:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Serial_number_1:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Serial_number_0:
			memcpy(&sim100_tab.serial_number[strOffset],value, (cans_CAN0_signals_rx[sigIdx].bit_length / 8));
			break;

		case CAN0_SIG_SIM_Version_2:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Version_1:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Version_0:
			memcpy(&sim100_tab.version[strOffset],value, (cans_CAN0_signals_rx[sigIdx].bit_length / 8));
			break;

		case CAN0_SIG_SIM_Part_name_3:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Part_name_2:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Part_name_1:
			strOffset+=4; // @suppress("No break at end of case")
		case CAN0_SIG_SIM_Part_name_0:
			memcpy(&sim100_tab.part_name[strOffset],value, (cans_CAN0_signals_rx[sigIdx].bit_length / 8));
			break;

		case CAN0_SIG_SIM_Vp_hi_res:
			sim100_tab.voltage_positive_hr = (*(int32_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vn_hi_res:
			sim100_tab.voltage_negative_hr = (*(int32_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Max_battery_working_voltage:
			sim100_tab.voltage_max_working = (*(int32_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Temperature:
			sim100_tab.temperature = (*(int32_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Hardware_Error:
		case CAN0_SIG_SIM_No_New_Estimates:
		case CAN0_SIG_SIM_High_Uncertaintly:
		case CAN0_SIG_SIM_High_Battery_Voltage:
		case CAN0_SIG_SIM_Low_Battery_Voltage:
		case CAN0_SIG_SIM_Isolation_status_bits:
			sim100_tab.isolation_bits= *(uint8_t *)value;
			break;

		case CAN0_SIG_SIM_Err_Vpwr:
		case CAN0_SIG_SIM_Err_Vexi:
		case CAN0_SIG_SIM_Err_VxR:
		case CAN0_SIG_SIM_Err_CH:
		case CAN0_SIG_SIM_Err_Vx1:
		case CAN0_SIG_SIM_Err_Vx2:
			sim100_tab.error_bits = *(uint8_t *)value;
			break;

		case CAN0_SIG_SIM_Vb_max_uncertainty:
			sim100_tab.voltage_battery_max_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vb_max:
			sim100_tab.voltage_battery_max = (*(uint16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vb_uncertainty:
			sim100_tab.voltage_battery_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vb:
			sim100_tab.voltage_battery = (*(uint16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vn_uncertainty:
			sim100_tab.voltage_negative_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vn:
			sim100_tab.voltage_negative = (*(int16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vp_uncertainty:
			sim100_tab.voltage_positive_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Vp:
			sim100_tab.voltage_positive = (*(int16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Cn_uncertainty:
			sim100_tab.capacitance_negative_nF_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Cn:
			sim100_tab.capacitance_negative_nF = (*(uint16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Cp_uncertainty:
			sim100_tab.capacitance_positive_nF_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Cp:
			sim100_tab.capacitance_positive_nF = (*(uint16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Rn_uncertainty:
			sim100_tab.resistance_negative_kOhm_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Rn:
			sim100_tab.resistance_negative_kOhm = (*(uint16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Rp_uncertainty:
			sim100_tab.resistance_positive_kOhm_un = (*(uint8_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Rp:
			sim100_tab.resistance_positive_kOhm = (*(uint16_t *)value + cans_CAN0_signals_rx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor;
			break;

		case CAN0_SIG_SIM_Energy_stored_uncertainty:
		case CAN0_SIG_SIM_Energy_stored:
		case CAN0_SIG_SIM_Electrical_isolation_uncertainty:
		case CAN0_SIG_SIM_Electrical_isolation:

			break;
		}
	}

	/* Write the measurement block */
	DB_WriteBlock(&sim100_tab, DATA_BLOCK_ID_ISO_SIM100);

	return 0;
}

static uint32_t cans_setcurr(uint32_t sigIdx, void *value) {
    int32_t currentValue;
    int32_t temperatureValue;
    int32_t powerValue;
    int32_t currentcounterValue;
    int32_t energycounterValue;
    int32_t voltageValue[3];
    uint32_t idx = 0;
    uint8_t dummy[4] = {0, 0, 0, 0};
    dummy[0] = *(uint32_t *)value & 0x000000FF;
    dummy[1] = (*(uint32_t *)value & 0x0000FF00) >> 8;
    dummy[2] = (*(uint32_t *)value & 0x00FF0000) >> 16;
    dummy[3] = (*(uint32_t *)value & 0xFF000000) >> 24;

    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN0_SIG_IVT_Current_Status:
            case CAN0_SIG_IVT_Voltage_1_Status:
            case CAN0_SIG_IVT_Voltage_2_Status:
            case CAN0_SIG_IVT_Voltage_3_Status:
            case CAN0_SIG_IVT_Temperature_Status:
            case CAN0_SIG_IVT_Power_Status:
            case CAN0_SIG_IVT_CC_Status:
            case CAN0_SIG_IVT_EC_Status:
                dummy[0] &= 0xF0;   /* only high nibble contains diag info */
                if ((dummy[0] & 0x10) == TRUE) {
                    /* Overcurrent detected. This feature is currently not supported. */
                }
                if ((dummy[0] & 0x20) == TRUE) {
                    if (sigIdx == CAN0_SIG_IVT_Current_Status) {
                        cans_current_tab.state_current = 1;
                    } else if (sigIdx == CAN0_SIG_IVT_Voltage_1_Status || sigIdx == CAN0_SIG_IVT_Voltage_2_Status || sigIdx == CAN0_SIG_IVT_Voltage_3_Status) {
                        cans_current_tab.state_voltage = 1;
                    } else if (sigIdx == CAN0_SIG_IVT_Temperature_Status) {
                        cans_current_tab.state_temperature = 1;
                    } else if (sigIdx == CAN0_SIG_IVT_Power_Status) {
                        cans_current_tab.state_power = 1;
                    } else if (sigIdx == CAN0_SIG_IVT_CC_Status) {
                        cans_current_tab.state_cc = 1;
                    } else {
                        cans_current_tab.state_ec = 1;
                    }
                } else {
                    cans_current_tab.state_current = 0;
                    cans_current_tab.state_voltage = 0;
                    cans_current_tab.state_temperature = 0;
                    cans_current_tab.state_power = 0;
                    cans_current_tab.state_cc = 0;
                    cans_current_tab.state_ec = 0;
                }
                if ((dummy[0] & 0x40) == TRUE || (dummy[0] & 0x80) == TRUE) {
                    cans_current_tab.state_current = 1;
                    cans_current_tab.state_voltage = 1;
                    cans_current_tab.state_temperature = 1;
                    cans_current_tab.state_power = 1;
                    cans_current_tab.state_cc = 1;
                    cans_current_tab.state_ec = 1;
                }

                break;

                case CAN0_SIG_IVT_Current_Measurement:
                /* case CAN1_SIG_ISENS0_I_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    currentValue = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.current = (currentValue);
                    cans_current_tab.newCurrent++;
                    cans_current_tab.previous_timestamp_cur = cans_current_tab.timestamp_cur;
                    cans_current_tab.timestamp_cur = OS_getOSSysTick();
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
                case CAN0_SIG_IVT_Voltage_1_Measurement:
                /* case CAN1_SIG_ISENS1_U1_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    idx = 0;
                    voltageValue[idx] = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.voltage[idx] = (float)(voltageValue[idx])*cans_CAN0_signals_rx[sigIdx].factor;
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
                case CAN0_SIG_IVT_Voltage_2_Measurement:
                /* case CAN1_SIG_ISENS2_U2_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    idx = 1;
                    voltageValue[idx] = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.voltage[idx] = (float)(voltageValue[idx])*cans_CAN0_signals_rx[sigIdx].factor;
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
                case CAN0_SIG_IVT_Voltage_3_Measurement:
                /* case CAN1_SIG_ISENS3_U3_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    idx = 2;
                    voltageValue[idx] = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.voltage[idx]=(float)(voltageValue[idx])*cans_CAN0_signals_rx[sigIdx].factor;
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
                case CAN0_SIG_IVT_Temperature_Measurement:
                /* case CAN1_SIG_ISENS4_T_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    temperatureValue = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.temperature = (float)(temperatureValue)*cans_CAN0_signals_rx[sigIdx].factor;
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
                case CAN0_SIG_IVT_Power_Measurement:
                /* case CAN1_SIG_ISENS5_P_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    powerValue = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.power = (float)(powerValue);
                    cans_current_tab.newPower++;
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
                case CAN0_SIG_IVT_CC_Measurement:
                /* case CAN1_SIG_ISENS6_CC_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    currentcounterValue = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.previous_timestamp_cc = cans_current_tab.timestamp_cc;
                    cans_current_tab.timestamp_cc = OS_getOSSysTick();
                    cans_current_tab.current_counter = (float)(currentcounterValue);
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
                case CAN0_SIG_IVT_EC_Measurement:
                /* case CAN1_SIG_ISENS7_EC_Measurement:  uncommented because identical position in CAN0 and CAN1 rx signal struct */
                    energycounterValue = (int32_t)(dummy[3] | dummy[2] << 8
                            | dummy[1] << 16 | dummy[0] << 24);
                    cans_current_tab.energy_counter = (float)(energycounterValue);
                    DB_WriteBlock(&cans_current_tab, DATA_BLOCK_ID_CURRENT_SENSOR);
                    break;
        }
    }
    return 0;
}


uint32_t cans_setstaterequest(uint32_t sigIdx, void *value) {
    DATA_BLOCK_STATEREQUEST_s staterequest_tab;
    uint8_t staterequest;

    DB_ReadBlock(&staterequest_tab, DATA_BLOCK_ID_STATEREQUEST);

    if (value != NULL_PTR) {
        if (sigIdx == CAN1_SIG_ReceiveStateRequest) {
            staterequest = *(uint8_t *)value;
            staterequest_tab.previous_state_request = staterequest_tab.state_request;
            staterequest_tab.state_request = staterequest;
            if ((staterequest_tab.state_request != staterequest_tab.previous_state_request)|| \
                    (OS_getOSSysTick()- staterequest_tab.timestamp) > 3000) {
                staterequest_tab.state_request_pending = staterequest;
            }
            staterequest_tab.state++;
            DB_WriteBlock(&staterequest_tab, DATA_BLOCK_ID_STATEREQUEST);
        }
    }
    return 0;
}


uint32_t cans_getisoguard(uint32_t sigIdx, void *value) {
    static DATA_BLOCK_ISOMETER_s isoguard_tab;
    float canData = 0;

    if (value != NULL_PTR) {
        switch (sigIdx) {
            case CAN1_SIG_InsulationStatus:
            /* First signal call */
            DB_ReadBlock(&isoguard_tab, DATA_BLOCK_ID_ISOGUARD);

            /* Check limits */
            canData = cans_checkLimits((float)isoguard_tab.state, sigIdx);
            /* Apply offset and factor */
            *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
            break;

            case CAN1_SIG_InsulationValue:
            /* Check limits */
            canData = cans_checkLimits((float)isoguard_tab.resistance_kOhm, sigIdx);
            /* Apply offset and factor */
            *(uint32_t *)value = (uint32_t)((canData + cans_CAN1_signals_tx[sigIdx].offset) * cans_CAN1_signals_tx[sigIdx].factor);
            break;

            default:
                *(uint32_t *)value = 0;
                break;
        }
    }
    return 0;
}


uint32_t cans_setdebug(uint32_t sigIdx, void *value) {
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};

    data[0] = *(uint64_t *)value & 0x00000000000000FF;
    data[1] = (*(uint64_t *)value & 0x000000000000FF00) >> 8;
    data[2] = (*(uint64_t *)value & 0x0000000000FF0000) >> 16;
    data[3] = (*(uint64_t *)value & 0x00000000FF000000) >> 24;
    data[4] = (*(uint64_t *)value & 0x000000FF00000000) >> 32;
    data[5] = (*(uint64_t *)value & 0x0000FF0000000000) >> 40;
    data[6] = (*(uint64_t *)value & 0x00FF000000000000) >> 48;
    data[7] = (*(uint64_t *)value & 0xFF00000000000000) >> 56;


    if (value != NULL_PTR) {
        switch (data[0]) {
            case 0x0B:  /* Set Soc directly with value. Unit in CAN message: 0.01 percent --> range 0...10000 means 0%Soc...100%Soc */
                SOC_SetValue(((float)((data[1]) << 8 | (data[2])))/100.0f, ((float)((data[1]) << 8 | (data[2])))/100.0f, ((float)((data[1]) << 8 | (data[2])))/100.0f); /* divide by 100 to get SOC between 0 and 100 */
                break;
            case 0x0E:  /* debug Message for Balancing on pack level */
                if (data[1] == 0) {
                    BAL_SetStateRequest(BAL_STATE_GLOBAL_DISABLE_REQUEST);
                } else {
                    BAL_SetStateRequest(BAL_STATE_GLOBAL_ENABLE_REQUEST);
                }
                break;
            case 0xAA:
                DIAG_Handler(DIAG_CH_DEEP_DISCHARGE_DETECTED, DIAG_EVENT_OK, 0);
                break;

            default:
                break;
        }
    }
    return 0;
}


uint32_t cans_setSWversion(uint32_t sigIdx, void *value) {
    SYS_SendBootMessage(0);
    return 0;
}


float cans_checkLimits(float value, uint32_t sigIdx) {
    float retVal = value;

    if (value < cans_CAN1_signals_tx[sigIdx].min)
        retVal = cans_CAN1_signals_tx[sigIdx].min;

    if (value > cans_CAN1_signals_tx[sigIdx].max)
        retVal = cans_CAN1_signals_tx[sigIdx].max;

    return retVal;
}

/*================== Extern Function Implementations ========================*/
