/***************************************
 ,        .       .           .       ,. 
 |        |       |           |      / | 
 |    ,-: |-. ,-. |-. ,-. ,-. |-    '--| 
 |    | | | | `-. | | |-' |-' |        | 
 `--' `-` `-' `-' ' ' `-' `-' `-'      ' 
****************************************/

// this #ifndef stops this file
// from being included mored than
// once by the compiler. 
#ifndef _KINEMATICS_H
#define _KINEMATICS_H

#include <math.h>

// These two commands mean that this header file
// will attempt to use some global variables of
// the same name found in another header file.
// From encoders.h
extern volatile long count_e0;
extern volatile long count_e1;

// Some global definitions concerning
// the robot dimensions.  You will need
// to calibrate these to get the best
// performance. (see Labsheet 4)
const float count_per_rev = 358.3;   // From documentation - correct.
const float wheel_radius  = 15.0 / 0.901585298;  // mm, calibration implemented
const float wheel_sep     = 42.5 * 1.005703704;  // mm, from centre of robot to wheel centre (calibrated)

// Take the circumference of the wheel and divide by the 
// number of counts per revolution. This provides the mm
// travelled per encoder count.
const float mm_per_count  = ( 2.0 * wheel_radius * PI ) / count_per_rev;

// Class to track robot position.
class Kinematics_c {
  public:

    // Pose
    float x,y,theta;

    // To calculate the difference
    // in encoder counts for each
    // call to update()
    long last_e1;
    long last_e0;

    float speed_e0, speed_e1, left_vel, right_vel, alpha = 0.25, robot_vel, robot_omega;
  
    // Constructor, must exist.
    Kinematics_c() {

    } 

    // Used to setup kinematics, and to set a start position
    void initialise( float start_x, float start_y, float start_th, 
                     float start_lv, float start_rv, float start_vel, float start_omega) {
      last_e0 = count_e0; // Initisalise last count to current count
      last_e1 = count_e1; // Initisalise last count to current count
      x = start_x;
      y = start_y;
      theta = start_th;
      left_vel = start_lv;
      right_vel = start_rv;
      robot_vel = start_vel;
      robot_omega = start_omega;
    }
    
    // Here I have opted to use encoder counts rather than 
    // wheel velocity.  Either way will work.  
    // With velocity, the difference in time between updates 
    // is required (distance = speed / time ).
    // If we use the velocity, it means we have to do
    // extra computation just to get back to distance, which
    // we had in the first place (as change of encoder counts)
    void update_pose( ) {
      
        long delta_e1;  // change in counts
        long delta_e0;  // change in counts
        float mean_delta;
         
        float x_contribution;   // linear translation
        float th_contribution;  // rotation

        // How many counts since last update()?
        delta_e1 = count_e1 - last_e1;
        delta_e0 = count_e0 - last_e0;

        // Used last encoder values, so now update to
        // current for next iteration
        last_e1 = count_e1;
        last_e0 = count_e0;
        
        // Work out x contribution in local frame.
        mean_delta = (float)delta_e1;
        mean_delta += (float)delta_e0;
        mean_delta /= 2.0;

        x_contribution = mean_delta * mm_per_count;

        // Work out rotation in local frame
        th_contribution = (float)delta_e0;
        th_contribution -= (float)delta_e1;
        th_contribution *= mm_per_count;
        th_contribution /= (wheel_sep *2.0);


        // Update global frame by taking these
        // local contributions, projecting a point
        // and adding to global pose.
        x = x + x_contribution * cos( theta );
        y = y + x_contribution * sin( theta );
        theta = theta + th_contribution;

        // Done!
    } // End of update_pose()

    void update_velocity(unsigned long enc_ts){
      // Right Motor Calculations
      long right_count_diff = last_e0 - count_e0;
      // Corrected: calling millis() correctly with parentheses
      speed_e0 = (float)right_count_diff / (float)(millis() - enc_ts); 
      // Low pass filter in the form of moving average
      speed_e0 = (alpha * speed_e0) + ((1 - alpha) * speed_e0); 
      // Ensure pwm_factor is declared and initialized
      right_vel = speed_e0 * mm_per_count; // m/s

      // Left Motor Calculations
      long left_count_diff = last_e1 - count_e1;
      // Corrected: calling millis() correctly with parentheses
      speed_e1 = (float)left_count_diff / (float)(millis() - enc_ts); 
      // Low pass filter in the form of moving average
      speed_e1 = (alpha * speed_e1) + ((1 - alpha) * speed_e1); 
      // Ensure pwm_factor is declared and initialized
      left_vel = speed_e1 * mm_per_count; // gets speed in m/s

      // Robot Twist Value.
      robot_vel = (right_vel + left_vel) / 2; // m/s
      robot_omega = (right_vel - left_vel) / wheel_sep; // anticlockwise is considered positive.

      // Update count values
      last_e0 = count_e0;
      last_e1 = count_e1;
      enc_ts = millis();      
    } // End of update_velocity()

}; // End of Kinematics_c class defintion

#endif