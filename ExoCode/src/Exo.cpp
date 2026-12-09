/*
 * 
 * P. Stegall Jan. 2022
*/

#include "Exo.h"
#include "Time_Helper.h"
#include "UARTHandler.h"
#include "UART_msg_t.h"
#include "uart_commands.h"
#include "Logger.h"
#include "PelvisImu.h"
#include "DataLoggerSD.h"
#include "SdDownload.h"

#if defined(ARDUINO_TEENSY41)
/* FSR-free: once the standing calibration window has ended on every used side,
 * send the result to the GUI (through the Nano). If one side never finishes,
 * send what is available 2 s after the first one. */
static void _send_cal_result(ExoData* data)
{
    SideData& L = data->left_side;
    SideData& R = data->right_side;
    static uint32_t first_ready_ms = 0;
    const bool any = L.cal_result_ready || R.cal_result_ready;
    if (!any) { first_ready_ms = 0; return; }
    if (first_ready_ms == 0) first_ready_ms = millis();
    const bool all = (!L.is_used || L.cal_result_ready) && (!R.is_used || R.cal_result_ready);
    if (!all && (millis() - first_ready_ms) < 2000) return;

    float msg[cal_result_msg::LENGTH];
    SideData* sides[2] = {&L, &R};
    for (int k = 0; k < 2; k++)
    {
        SideData& S = *sides[k];
        const bool have = S.is_used && S.cal_result_ready;
        msg[4 * k + 0] = have ? (S.heel_cal_ok ? 1.0f : 0.0f) : -1.0f;
        msg[4 * k + 1] = have ? (S.toe_cal_ok ? 1.0f : 0.0f) : -1.0f;
        msg[4 * k + 2] = have ? (S.stand_ok ? 1.0f : 0.0f) : -1.0f;
        msg[4 * k + 3] = have ? (S.hip_stand_std_deg > 300.0f ? 300.0f : S.hip_stand_std_deg) : -1.0f;
        S.cal_result_ready = false;
    }
    first_ready_ms = 0;
    UARTHandler::get_instance()->UART_msg(UART_command_names::update_cal_result,
                                          cal_result_msg::LENGTH, 0, msg);
}
#endif

//#define EXO_DEBUG  //Uncomment if you want the debug statements to print to serial monitor

//Arduino compiles everything in the src folder even if not included so it causes and error for the nano if this is not included.
#if defined(ARDUINO_TEENSY36)  || defined(ARDUINO_TEENSY41) 
/*
 * Constructor for the Exo
 * Takes the exo_data
 * Uses initializer list for sides.
 * Only stores these objects, and exo_data pointer.
 */
Exo::Exo(ExoData* exo_data)
: left_side(true, exo_data)      //Constructor: uses initializer list for the sides
, right_side(false, exo_data)    //Constructor: uses initializer list for the sides
, sync_led(logic_micro_pins::sync_led_pin, sync_time::SYNC_START_STOP_HALF_PERIOD_US, sync_time::SYNC_HALF_PERIOD_US, logic_micro_pins::sync_led_on_state, logic_micro_pins::sync_default_pin)  //Create a sync LED object, the first and last arguments (pin) are found in Board.h, and the rest are in Config.h. If you do not have a digital input for the default state you can remove SYNC_DEFAULT_STATE_PIN.
, status_led(logic_micro_pins::status_led_r_pin, logic_micro_pins::status_led_g_pin, logic_micro_pins::status_led_b_pin)  //Create the status LED object.

#ifdef USE_SPEED_CHECK
    ,speed_check(logic_micro_pins::speed_check_pin)
#endif

{
    this->data = exo_data;
    data->set_default_parameters();
    
    #ifdef EXO_DEBUG
        logger::println("Exo :: Constructor : _data set");
    #endif

    pinMode(logic_micro_pins::motor_stop_pin,INPUT_PULLUP);
    
    #ifdef EXO_DEBUG
        logger::println("Exo :: Constructor : motor_stop_pin Mode set");
    #endif
};

/* 
 * Run the exo 
 */
bool Exo::run()
{
    //Check if we are within the system frequency we want.
    static UARTHandler* handler = UARTHandler::get_instance();
    static Time_Helper* t_helper = Time_Helper::get_instance();
    static float context = t_helper->generate_new_context();

    static float delta_t = 0;
    static uint16_t prev_status = data->get_status();
    delta_t += t_helper->tick(context);

    //Check if the real time data is ready to be sent.
    static float rt_context = t_helper->generate_new_context();
    static float rt_delta_t = 0;

    static const float lower_bound = (float) 1/LOOP_FREQ_HZ * 1000000 * (1 - LOOP_TIME_TOLERANCE);
    
    if (delta_t >= (lower_bound))
    {    
        #if USE_SPEED_CHECK
            logger::print(String(delta_t) + "\n");
            speed_check.toggle();
        #endif

        //Check if we should update the sync LED and record the LED on/off state.
        data->sync_led_state = sync_led.handler();
        bool trial_running = sync_led.get_is_blinking();

        //Check the estop
        data->estop = 0;    // By default, the estop functionality is disabled. To enable it, comment this line out and uncomment the line below.
        //data->estop = digitalRead(logic_micro_pins::motor_stop_pin);

        //If the estop is low, disable all of the motors
        if (data->estop)
        {
            data->for_each_joint([](JointData* j_data, float* args){j_data->motor.enabled = false;});
        }
		
        //Record the side data and send new commands to the motors.
        //FSR-free: update the pelvis tilt before the sides use it
        pelvis_imu::update();

        left_side.run_side();
        right_side.run_side();
		
        //Update status LED
        status_led.update(data->get_status());
        #ifdef EXO_DEBUG
            logger::println("Exo::Run:Time_OK");
            logger::println(delta_t);
            logger::println(((float)1 / LOOP_FREQ_HZ * 1000000 * (1 + LOOP_TIME_TOLERANCE)));
        #endif

        //Check for incoming UART messages
        UART_msg_t msg = handler->poll(UART_times::CONT_MCU_TIMEOUT);       //UART_times::CONT_MCU_TIMEOUT is in Config.h
        UART_command_utils::handle_msg(handler, data, msg);

        //Send the coms mcu the real time data every _real_time_msg_delay microseconds
        rt_delta_t += t_helper->tick(rt_context);
        uint16_t exo_status = data->get_status();
        const bool correct_status = (exo_status == status_defs::messages::trial_on) || (exo_status == status_defs::messages::fsr_calibration) || (exo_status == status_defs::messages::fsr_refinement) || (exo_status == status_defs::messages::error);
        
        // FSR-free: the GUI can pause the stream (real_time_i2c::stream_enabled); the SD logger is not affected
        if ((rt_delta_t >= BLE_times::_real_time_msg_delay) && (correct_status) && real_time_i2c::stream_enabled)
        {
            #ifdef EXO_DEBUG
                logger::print("Exo::run->Sending Real Time Message: ");
                logger::println(rt_delta_t);
            #endif
            
            UART_msg_t msg;
            UART_command_handlers::get_real_time_data(handler, data, msg, data->config);
            rt_delta_t = 0;
        }

        //SD-card data logger (only active during a trial)
        #if defined(ARDUINO_TEENSY41)
            datalogger::run(data, (uint32_t)delta_t);
            sd_download::poll(data);   //USB download of the logs (only with the trial stopped)
            _send_cal_result(data);
        #endif

        delta_t = 0;
        return true;
    }

    return false;
};



#endif
