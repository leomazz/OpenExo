/**
 * @file SideData.h
 *
 * @brief Declares a class used to store data for side to access 
 * 
 * @author P. Stegall 
 * @date Jan. 2022
*/


#ifndef SideData_h
#define SideData_h

#include "Arduino.h"

#include "JointData.h"
#include "ParseIni.h"
#include "Board.h"
#include "InclinationDetector.h"

#include <stdint.h>

//Forward declaration
class ExoData;

/**
 * @brief class to store information related to the side.
 * 
 */
class SideData {
	   
    public:
        SideData(bool is_left, uint8_t* config_to_send);
        
        /**
         * @brief Reconfigures the side data if the configuration changes after constructor called.
         * 
         * @param configuration array
         */
        void reconfigure(uint8_t* config_to_send);
        
        JointData hip;      /**< Data for the hip joint */
        JointData knee;     /**< Data for the knee joint */
        JointData ankle;    /**< Data for the ankle joint */
        JointData elbow;    /**< Data for the elbow joint */
        JointData arm_1;    /**< Data for the arm 1 joint */
        JointData arm_2;    /**< Data for the arm 2 joint */
        
        float percent_gait;             /**< Estimate of the percent gait based on heel strike */
        float expected_step_duration;   /**< Estimate of how long the next step will take based on the most recent step times */

        float percent_stance;           /**< Estimate of the percent stance based on heel strike and toe off */
        float expected_stance_duration; /**< Estimate of how long the next stance will take based on the most recent stance times */

        float percent_swing;            /**< Estimate of the percent swing based on toe off and heel strike */
        float expected_swing_duration;  /**< Estimate of how long the next swing will take based on the most recent swing times */
        
        float heel_fsr;                 /**< Calibrated FSR reading for the heel */
        float heel_fsr_upper_threshold; /**< Upper threshold for the heel */
        float heel_fsr_lower_threshold; /**< Lower threshold for the heel */
        float toe_fsr;                  /**< Calibrated FSR reading for the toe */
        float toe_fsr_upper_threshold;  /**< Upper threshold for the toe */
        float toe_fsr_lower_threshold;  /**< Lower threshold for the toe */
        
        bool ground_strike;             /**< Trigger when we go from swing to one FSR making contact. */
        bool toe_strike;                /**< Trigger when we detect toe strike after the last detcted toe off */
        bool toe_off;                   /**< Trigger when we go from toe FSR making contact to swing. */
        bool toe_on;                    /**< Trigger when we go from toe FSR not making contact to making contact */
        bool heel_stance;               /**< High when the heel FSR is in ground contact */
        bool toe_stance;                /**< High when the toe FSR is in ground contact */
        bool prev_heel_stance;          /**< High when the heel FSR was in ground contact on the previous iteration */
        bool prev_toe_stance;           /**< High when the toe FSR was in ground contact on the previous iteration */
        
        bool is_left;                               /**< 1 if the side is on the left, 0 otherwise */
        bool is_used;                               /**< 1 if the side is used, 0 otherwise */
        bool do_calibration_toe_fsr;                /**< Flag for if the toe calibration should be done */
        bool do_calibration_refinement_toe_fsr;     /**< Flag for if the toe calibration refinement should be done */
        bool do_calibration_heel_fsr;               /**< Flag for if the heel calibration should be done */
        bool do_calibration_refinement_heel_fsr;    /**< Flag for if the heel calibration refinement should be done */
        bool reset_fsr_calibration;                 /**< One-shot request to clear FSR calibration state before recalibrating */

        float ankle_angle_at_ground_strike;         /**< Estimated angle of the ankle when at ground strike */
        float expected_duration_window_upper_coeff; /**< Factor to multiply by the expected duration to get the upper limit of the window to determine if a ground strike is considered a new step. */
        float expected_duration_window_lower_coeff; /**< Factor to multiply by the expected duration to get the lower limit of the window to determine if a ground strike is considered a new step. */

        Inclination inclination;        /**< Data for inclination */

        /* ---- FSR-free gait phase (see FsrFreeConfig.h) ---- */
        // Outputs of the original FSR pipeline, saved before any override.
        float fsr_percent_gait = -1;
        float fsr_percent_stance = -1;
        float fsr_expected_step_duration = -1;
        bool  fsr_ground_strike = false;
        bool  fsr_toe_off = false;
        // Phase-portrait estimator on the hip encoder angle.
        float pp_enc_input_deg = 0;
        float pp_enc_phase = -1;
        float pp_enc_stride_ms = -1;
        bool  pp_enc_valid = false;
        bool  pp_enc_hs = false;
        // Phase-portrait estimator on the thigh angle (encoder + pelvis IMU).
        float pp_imu_input_deg = 0;
        float pp_imu_phase = -1;
        float pp_imu_stride_ms = -1;
        bool  pp_imu_valid = false;
        bool  pp_imu_hs = false;
        // Which source drives the controllers, safeguard flag, cost.
        uint8_t phase_source = 0;
        bool  phase_inhibit = false;
        float estimator_exec_us = 0;
        // Static FSR calibration and standing posture (FsrFreeConfig.h, section 6).
        float toe_fsr_raw = 0;          // raw ADC
        float heel_fsr_raw = 0;
        float toe_fsr_loaded = 0;       // mean raw ADC while standing (calibration)
        float heel_fsr_loaded = 0;
        bool  fsr_cal_ok = false;       // both FSRs of this side accepted
        float hip_abs_deg = 0;          // encoder hip angle, motor zero (flexion +)
        float hip_stand_deg = 0;        // mean hip angle while standing (zero of pp_enc_input_deg)
        float hip_stand_std_deg = 0;    // its standard deviation
        float pelvis_stand_deg = 0;     // mean pelvis tilt while standing
        bool  stand_ok = false;         // standing posture captured and person was still
        bool  heel_cal_ok = false;      // heel FSR static calibration accepted
        bool  toe_cal_ok = false;       // toe FSR static calibration accepted
        bool  cal_result_ready = false; // calibration window just ended; result not yet sent to the GUI
};

#endif
