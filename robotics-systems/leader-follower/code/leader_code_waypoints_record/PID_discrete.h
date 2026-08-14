/***************************************
   ,        .       .           .      , 
   |        |       |           |     '| 
   |    ,-: |-. ,-. |-. ,-. ,-. |-     | 
   |    | | | | `-. | | |-' |-' |      | 
   `--' `-` `-' `-' ' ' `-' `-' `-'    ' 
 A D V A N C E D   E X E R C I S E S
****************************************/

// this #ifndef stops this file
// from being included mored than
// once by the compiler. 
#ifndef _PID_H
#define _PID_H

// Class to contain generic PID algorithm.
class PID_d {
  public:

    // PID update variables.
    float control, prev_control;

    // [0] -> t-2, [1] -> t-1, [2] -> t
    float error[3]; // last 3 instance errors are stored in this list. 

    // To store gains.
    float p_gain, i_gain, d_gain;

    // To determine time elapsed.
    unsigned long ms_last_t;
  
    // Constructor, must exist.
    PID_d() {
      // leaving this empty.
      // ensure initialise() is called instead.
    } 

    // To setup PID.
    // Pass in gain values for kp, ki, kd.
    void initialise( float p, float i, float d ) {
       control = 0;
       prev_control = 0;

       for (int i = 0; i < 3; i++){
         error[i] = 0.0;
       }

       p_gain = p;
       i_gain = i;
       d_gain = d;

       ms_last_t = millis();
    }

    // If PID hasn't been called in a long time,
    // the time elapsed will be huge and cause a
    // massive overshoot.  It is best to reset if
    // we know the robot has been delayed or motors
    // disabled.
    void reset() {
      control = 0;
      prev_control = 0;

      for (int i = 0; i < 3; i++){
         error[i] = 0.0;
       }

      ms_last_t = millis();
    }

    // To imlpement this on a microcontroller, this is a good
    // referenece:
    // https://en.wikipedia.org/wiki/PID_controller#Discrete_implementation
    float update( float demand, float measurement ) {
      unsigned long ms_now_t;
      unsigned long ms_dt;
      float float_dt;

      // Grab time to calc elapsed time.
      ms_now_t = millis();
      ms_dt = ms_now_t - ms_last_t;
      
      // typecasting the different of two
      // unsigned longs is safer.
      float_dt = (float)ms_dt;

      // NOTE: A serious error can occur
      // here if dt is 0, this causes divide
      // by zero errors.  This can happen if
      // PID.update() is called faster than 1ms.
      // Here, we catch the error by returning the last control value.
      if( float_dt == 0.0 ) return control;

      float A = p_gain + (i_gain * float_dt) + (d_gain / float_dt);
      float B = - p_gain - (2 * (d_gain / float_dt));
      float C = d_gain / float_dt;

      // Calculate error signal.
      error[2] = demand - measurement; // most recent error (e(t)).

      control = prev_control + (A * error[2]) + (B * error[1]) + (C * error[0]);

      error[1] = error[2]; // move e(t) into e(t - 1).
      error[0] = error[1]; // move e(t - 1) into e(t - 2);

      // ms_last_t has been used, so update
      // it for the next call of this update.
      ms_last_t = millis();

      prev_control = control;

      // done
      return control;
    }

}; // End of PID_c class definition



#endif