/*
 * Copyright (c) 2026 Pierre Haessig
 *
 *   This program is free software: you can redistribute it and/or modify
 *   it under the terms of the GNU Lesser General Public License as published by
 *   the Free Software Foundation, either version 2.1 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU Lesser General Public License for more details.
 *
 *   You should have received a copy of the GNU Lesser General Public License
 *   along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @brief  Application for inverter driving a brushless motor,
 *         with a Six-Step Commutation,
 *         using the three-phase OwnVerter board.
 *
 * @author Pierre Haessig <pierre.haessig@centralesupelec.fr>
 */

/* --------------OWNTECH APIs---------------------------------- */
#include "TaskAPI.h"
#include "ShieldAPI.h"
#include "SpinAPI.h"

/* OWNTECH CONTROL LIBRARY (including trigonometric functions) */
#include "control_factory.h"
#include "transform.h"

#include "zephyr/console/console.h"

/* --------------SETUP AND LOOP FUNCTIONS DECLARATION------------------- */

/* Set up of hardware and software at board startup */
void setup_routine();

/* Interaction with the user on the serial monitor (slow background task) */
void user_interface_task();
/* Displaying board status messages on the serial monitor (slow background task) */
void status_display_task();
/* Power converter control (critical periodic task) */
void control_task();
/* Compute duty cycles (subroutine of control task)*/
void compute_duties();
/* Read analog measurements (subroutine of control task)*/
void read_measurements();
/* Read motor's position sensors (Hall effect) */
void read_motor_position();

/* -------------- VARIABLES DECLARATIONS------------------- */

static const float32_t T_control = 100e-6F; // Control task period (s)
static const uint32_t T_control_micro = (uint32_t)(T_control * 1.e6F); // Control task period (integer number of µs)

/* BOARD POWER CONVERSION STATE VARIABLES */
static bool power_enable = false; // Power conversion state of the legs (PWM activation state)
static bool power_a = false, power_b = false, power_c = false; // Power conversion state of each leg (for "120° supply")
static float32_t duty_a, duty_b, duty_c; // three-phase PWM duty cycle (phases a, b, c)

float32_t Vi_ref = 0.0; // Inverter voltage amplitude reference (V)
const float32_t VI_STEP = 0.5; // Inverter voltage increment/decrement step (V)

/* Possible modes for the OwnTech board */
enum serial_interface_menu_mode
{
	IDLE_MODE = 0, // Idle mode: PWM disabled
	POWER_MODE     // Power mode: PWM enabled
};

uint8_t mode = IDLE_MODE; // Currently user-requested mode

/* INVERTER SIX-STEP SUPPLY VARIABLES */
static int8_t supply_a = 1; // supply state of leg a (should be -1, 0 or 1)
static int8_t supply_b = 1; // supply state of leg b (should be -1, 0 or 1)
static int8_t supply_c = 1; // supply state of leg c (should be -1, 0 or 1)

static bool auto_commute = false; // Automatically commute leg states based on Hall sensor sectors

// Auto commute supply mapping: [🏗️ TO BE MODIFIED!]
// (only needed for the *2nd part of the lab*, when using the mode "auto_commute=true")
// used to set supply_x = supply_map_x[motor_angle_sector], with motor_angle_sector = 0...5
const int8_t SUPPLY_MAP_A[] = {+1, +1, +1, +1, +1, +1}; // supply state of leg a, function of motor_angle_sector
const int8_t SUPPLY_MAP_B[] = { 0,  0,  0,  0,  0,  0}; // supply state of leg b, function of motor_angle_sector
const int8_t SUPPLY_MAP_C[] = {-1, -1, -1, -1, -1, -1}; // supply state of leg c, function of motor_angle_sector

/* COMMUNICATION AND MEASUREMENT VARIABLES */

/* Motor rotor position (Hall effect sensor) */

// Raw sensor measurements
#define HALL1 PC6 // Hall sensor 1 pin
#define HALL2 PC7 // Hall sensor 2 pin
#define HALL3 PD2 // Hall sensor 3 pin
static uint8_t Hall1_value; // Hall sensor 1 value
static uint8_t Hall2_value; // Hall sensor 2 value
static uint8_t Hall3_value; // Hall sensor 3 value

static uint8_t motor_angle_index; // Hall sensors index value (bitwise concatenation H1*2^0 + H2*2^1 + H3*2^2)

// Sector mapping: angle_index → angle_sector [🏗️ TO BE MODIFIED!]
const int8_t HALL_SECTOR[] = {-1, 0, 1, 2, 3, 4, 5, -1}; // index to sector conversion look-up-table (1st and last value illegal)
static int8_t motor_angle_sector = HALL_SECTOR[motor_angle_index]; // motor angle, expressed as a 60° sector in 0,...,5
const char* SECTOR_STRING[] = {"→","↗","↖","←","↙","↘"}; // visual display of sectors

/* Other measurement variables */

// DC side variables
static float32_t V_dc; // DC bus voltage (V)
static float32_t I_dc; // Current drawn from the DC bus (A)

// static float32_t Va, Vb, Vc; // AC-side phase voltages
static float32_t Ia, Ib, Ic; // AC-side phase currents

static float meas_data; // Temporary storage for measured value

// Vdc lowpass filter (5 ms time constant)
static LowPassFirstOrderFilter vdc_filter = controlLibFactory.lowpassfilter(T_control, 5.0e-3F);
static float32_t V_dc_filt; // DC bus voltage, lowpass filtered (V)
static float32_t inv_V_dc_filt; // 1/Vdc, with a 1/V_DC_MIN bound

/* Communication variables */

uint8_t received_serial_char; // Temporary storage for serial monitor character reception

const uint8_t PGPIO=41; // Pin used as GPIO (e.g. for external scope trigger, Pin 41=PB10)


/* -------------- SETUP FUNCTION -------------------------------*/

/**
 * Setup routine, called at board startup.
 * It is used to initialize the board (spin microcontroller and power shield)
 * and the application (set tasks).
 */
void setup_routine()
{
	spin.led.turnOn(); // Blink LED at board startup

	/* Set the high switch convention for all legs */
	shield.power.initBuck(ALL);
	shield.power.setDutyCycleMin(ALL, 0.05);
	shield.power.setDutyCycleMax(ALL, 0.95);

	/* GPIO pin (e.g. for external scope trigger) */
	spin.gpio.configurePin(PGPIO, OUTPUT);
	spin.gpio.resetPin(PGPIO);

	/* Setup all the measurements */
	shield.sensors.enableDefaultOwnverterSensors();
	// Hall effect sensors
	spin.gpio.configurePin(HALL1, INPUT);
	spin.gpio.configurePin(HALL2, INPUT);
	spin.gpio.configurePin(HALL3, INPUT);

	/* Declare tasks */
	uint32_t app_task_number = task.createBackground(status_display_task);
	uint32_t com_task_number = task.createBackground(user_interface_task);
	task.createCritical(control_task, T_control_micro);

	/* Start tasks */
	task.startBackground(app_task_number);
	task.startBackground(com_task_number);
	task.startCritical();
}

/* --------------LOOP FUNCTIONS (TASKS) ------------------------------- */

/**
 * User interface task, running in a loop in the background.
 * It allows controlling the application through the serial monitor.
 *
 * It waits for the user to press a key to select an action.
 * In particular, 'h' displays the help menu.
 */
void user_interface_task()
{
	received_serial_char = console_getchar();
	switch (received_serial_char) {
	case 'h':
		/* ----------SERIAL INTERFACE MENU----------------------- */

		printk( " ______________________________________________ \n"
				"|     ------- MENU ---------                   |\n"
				"|     press i   : idle mode                    |\n"
				"|     press p   : power mode                   |\n"
				"|     press a   : toggle auto commutation      |\n"
				"|     press u   : voltage amplitude UP         |\n"
				"|     press j   : voltage amplitude DOWN       |\n"
				"|     press 1   : toggle supply of phase a     |\n"
				"|     press 2   : toggle supply of phase b     |\n"
				"|     press 3   : toggle supply of phase c     |\n"
				"|______________________________________________|\n\n");

		/* ------------------------------------------------------ */
		break;
	case 'i':
		printk("Idle mode request\n");
		mode = IDLE_MODE;
		break;
	case 'p':
		printk("Power mode request\n");
		mode = POWER_MODE;
		break;
	case 'a':
		auto_commute = !auto_commute;
		printk("Toggle auto_commute %s\n", auto_commute ? "ON" : "OFF");
		break;
	case 'u':
		Vi_ref += VI_STEP;
		printk("Amplitude UP (%.1f V) \n", (double) Vi_ref);
		break;
	case 'j':
		Vi_ref -= VI_STEP;
		printk("Amplitude DOWN (%.1f V) \n", (double) Vi_ref);
		break;
	case '1':
		supply_a = -supply_a;
		printk("Toggle phase a supply state to %d) \n", supply_a);
		break;
	case '2':
		supply_b = -supply_b;
		printk("Toggle phase b supply state to %d) \n", supply_b);
		break;
	case '3':
		supply_c = -supply_c;
		printk("Toggle phase c supply state to %d) \n", supply_c);
		break;
	default:
		break;
	}
}

/**
 * Board status display task, called pseudo-periodically.
 * It displays board measurements on the serial monitor
 *
 * It also sets the board LED (blinking when POWER_MODE).
 */
void status_display_task()
{
	if (mode == IDLE_MODE) {
		spin.led.turnOn(); // Constantly ON led when IDLE
		// Display state:
		printk("IDL: ");

	} else if (mode == POWER_MODE) {
		spin.led.toggle(); // Blinking LED when POWER
		// Display state:
		printk("POW: ");
	}
	printk("spin %s, ", auto_commute ? "Aut" : "Man");
	// Display duty cycle reference and frequency:
	printk("Vref=%4.1fV, ", (double) Vi_ref);
	printk("s_abc=(%+d,%+d,%+d)", supply_a, supply_b, supply_c);
	printk("| ");
	// Display measurements
	printk("Vdc %4.1f V, ", (double) V_dc);
	printk("Idc %+3.1f A, ", (double) I_dc);
	printk("| ");
	// Hall effect sensor:
	printk("M∠ H321=%d%d%d, idx=%d, ", Hall3_value, Hall2_value, Hall1_value, motor_angle_index);
	printk("sec=%d %s", motor_angle_sector,
		   motor_angle_sector>=0 ? SECTOR_STRING[motor_angle_sector] : "X");
	printk("\n");
	task.suspendBackgroundMs(200);
}

/* Read measurements from analog sensors, possibly applying some filters,
   through microcontroller ADCs (Analog to Digital Converters).

   Measured signals:
   - currents: Ia, Ib, Ic, I_dc
   - voltages: V_high (with smoothed lowpass filtered version)
 */
inline void read_measurements()
{
	meas_data = shield.sensors.getLatestValue(I1_LOW);
	if (meas_data != NO_VALUE) {
		Ia = meas_data;
	}

	meas_data = shield.sensors.getLatestValue(I2_LOW);
	if (meas_data != NO_VALUE) {
		Ib = meas_data;
	}

	meas_data = shield.sensors.getLatestValue(I3_LOW);
	if (meas_data != NO_VALUE) {
		Ic = meas_data;
	}

	meas_data = shield.sensors.getLatestValue(I_HIGH);
	if (meas_data != NO_VALUE) {
		I_dc = meas_data;
	}

	meas_data = shield.sensors.getLatestValue(V_HIGH);
	if (meas_data != NO_VALUE) {
		V_dc = meas_data;
	}

	/* Apply filters */
	// Smooth V_high (lowpass)
	V_dc_filt = vdc_filter.calculateWithReturn(V_dc);
}

/* Read motor's position sensors

Measure the rotor position within 60° sectors  (Hall effect sensors)
*/
inline void read_motor_position()
{
	/* Individual Hall sensors */
	Hall1_value = spin.gpio.readPin(HALL1);
	Hall2_value = spin.gpio.readPin(HALL2);
	Hall3_value = spin.gpio.readPin(HALL3);
	/* Angle index (bitwise concatenation) */
	motor_angle_index = Hall1_value * 1 + Hall2_value * 2 + Hall3_value * 4;
	/* Index to sector conversion */
	motor_angle_sector = HALL_SECTOR[motor_angle_index];
}


/* Convert inverter leg voltage to duty cycle, including saturation

Leg voltage in the [-Vdc/2, +Vdc/2] interval is mapped to [0,1],
meaning that the duty cycle offset is added automatically.
*/
inline float32_t voltage_to_duty(float32_t Vleg, float32_t inverse_Vdc)
{
	static float32_t duty_raw;
	const float32_t duty_offset = 0.50F;
	duty_raw = Vleg * inverse_Vdc + duty_offset;
	if (duty_raw > 1.0F) {
		return 1.0F;
	}
	else if (duty_raw < 0.0F) {
		return 0.0F;
	}
	else {
		return duty_raw;
	}
}

/* Compute from leg supply state * Vi_ref and V_dc_filt

Optionally commutes leg states based on Hall sensor sectors
*/
inline void compute_duties()
{
	const float32_t V_DC_MIN = 10; // min DC voltage
	// Invert Vdc with a bound
	if (V_dc_filt > V_DC_MIN ) {
		inv_V_dc_filt = 1.0F / V_dc_filt;
	}
	else {
		inv_V_dc_filt = 1.0F / V_DC_MIN;
	}

	if (auto_commute) { // Automatically commute leg states based on Hall sensor sectors
		supply_a = SUPPLY_MAP_A[motor_angle_sector];
		supply_b = SUPPLY_MAP_B[motor_angle_sector];
		supply_c = SUPPLY_MAP_C[motor_angle_sector];
	} // (else supply_x variables manually set from terminal in user_interface_task())

	duty_a = voltage_to_duty(Vi_ref * supply_a, inv_V_dc_filt);
	duty_b = voltage_to_duty(Vi_ref * supply_b, inv_V_dc_filt);
	duty_c = voltage_to_duty(Vi_ref * supply_c, inv_V_dc_filt);
}

/* Apply legs duty cycles to the PWM generators */
inline void apply_duties()
{
	shield.power.setDutyCycle(LEG1, duty_a);
	shield.power.setDutyCycle(LEG2, duty_b);
	shield.power.setDutyCycle(LEG3, duty_c);

	/* Turn on/off specific legs for 120° motor phase supply */
	if (supply_a == 0 && power_a) {
		power_a = false;
		shield.power.stop(LEG1);
	} else if (supply_a != 0 && !power_a)  {
		power_a = true;
		shield.power.start(LEG1);
	}
	if (supply_b == 0 && power_b) {
		power_b = false;
		shield.power.stop(LEG2);
	} else if (supply_b != 0 && !power_b)  {
		power_b = true;
		shield.power.start(LEG2);
	}
	if (supply_c == 0 && power_c) {
		power_c = false;
		shield.power.stop(LEG3);
	} else if (supply_c != 0 && !power_c)  {
		power_c = true;
		shield.power.start(LEG3);
	}

}

/**
 * This is the code loop of the critical task.
 * It is executed every T_control seconds (100 µs by default).
 *
 * Actions:
 * - measure voltage and currents (in subfunction)
 * - compute duty cycle (in subfunction)
 * - control the power converter leg (ON/OFF state and duty cycle)
 */
void control_task()
{
	/* Retrieve sensor values */
	read_measurements();
	read_motor_position();

	/* Compute sinusoidal duty cycles*/
	compute_duties();

	/* Manage POWER/IDLE modes */
	if (mode == IDLE_MODE) {
		if (power_enable == true) {
			shield.power.stop(ALL);
			spin.gpio.resetPin(PGPIO); // externally signal Power OFF
		}
		power_enable = false;
	} else if (mode == POWER_MODE) {
		/* Set duty cycles of all three legs */
		apply_duties();
		/* Set POWER ON */
		if (!power_enable) {
			power_enable = true;
			shield.power.start(ALL);
			spin.gpio.setPin(PGPIO); // externally signal Power ON
		}
	}
}

/**
 * Main function of the application.
 * This function is generic and does not need editing.
 */
int main(void)
{
	setup_routine();
	return 0;
}