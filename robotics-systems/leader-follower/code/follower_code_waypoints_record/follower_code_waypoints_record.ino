#include "BumpSensors.h"
#include "Motors.h"
#include "Encoders.h"
#include "kinematics.h"

Motors_c motors;
BumpSensors_c bs;
Kinematics_c follower;

int max_bump = 2;
bool calibrating_bs, calibrated, facing = true, started_waiting;
unsigned long prev_time, wait_time, stop_time = 5000, elapsed_time, update_ts = 500;
float b0, b1, br0, br1, d, q, prox, proxr, e, pwm = 25;
float x, y;

// Moving average variables
const int numReadings = 10;     // Taking last 10 readings for moving average
float b0Readings[numReadings];  // Array to store last 10 readings of b0
float b1Readings[numReadings];  // Array to store last 10 readings of b1
int b0Index = 0;                // Current index for b0 readings
int b1Index = 0;                // Current index for b1 readings
float b0Sum = 0;                // Sum of the last 10 readings of b0
float b1Sum = 0;                // Sum of the last 10 readings of b1
float b0Average = 0;            // Moving average for b0
float b1Average = 0;            // Moving average for b1

// Dynamic storage for positions
struct Position {
  int index;   // Position index
  float x;     // X-coordinate
  float y;     // Y-coordinate
};

Position positions[100];    // Array to store up to 100 positions
int position_count = 0;     // Number of positions recorded
bool odometry_active = true; // Flag to stop updating odometry after stop state

void setup() {
  Serial.begin(9600);
  // delay(1500);
  Serial.println("**RESET**");

  motors.initialise();
  setupEncoder0();
  setupEncoder1();
  follower.initialise(-100, 0, 0, 0, 0, 0, 0);
}

void loop() {
  if (odometry_active) {
    update_odometry();
    bs.calcCalibratedDigital(facing);
    br0 = bs.readings[0]/100;
    br1 = bs.readings[1]/100;
    leader_direction();
    // Serial.print(br0);
    // Serial.print(",");
    // Serial.println(q);    
  }

  if (millis() - wait_time >= stop_time){
    odometry_active = false;
    motors.setPWM(0, 0);
    print_positions();
  }

  print_positions();

}

void leader_direction() {
  // 0 represents close | 1 and above represents open
  proxr = sqrt((br0*br0) + (br1*br1));
  float q = br0 / br1;

  if (proxr >= 75){
    started_waiting = false;
    wait_time = millis();
    if (q > 1.0){
      motors.setPWM(pwm, -pwm); // right
      // Serial.print(proxr);
      // Serial.print(",");
      // Serial.println("left");
    }
    else if(q < 1.0){
      motors.setPWM(-pwm, pwm); // left
      // Serial.print(proxr);
      // Serial.print(",");
      // Serial.println("right"); 
    }
    else{
      motors.setPWM(pwm, pwm);
      // Serial.print(proxr);
      // Serial.print(",");
      // Serial.println("fwd");
    }
  }
  else{
    motors.setPWM(0, 0);
    // Serial.print(proxr);
    // Serial.print(",");
    // Serial.println("stop");
    if (!started_waiting)
      wait_time = millis();
      started_waiting = true;
    }
}

void update_odometry() {
  if (!odometry_active || position_count >= 100) {
    return; // Stop updating odometry if inactive or 100 positions are recorded
  }

  elapsed_time = millis();
  if (elapsed_time - prev_time >= update_ts) {
    follower.update_pose();
    follower.update_velocity(prev_time);
    prev_time = millis();

    x = follower.x;
    y = follower.y;

    // Store position if within limit
    if (position_count < 100) {
      positions[position_count].index = position_count; // Assign index
      positions[position_count].x = x;
      positions[position_count].y = y;
      position_count++;
    }
  }
}

void print_positions() {
  // Print all recorded positions in CSV format for Python compatibility
  for (int i = 0; i < position_count; i++) {
    Serial.print(positions[i].index);
    Serial.print(",");
    Serial.print(positions[i].x);
    Serial.print(",");
    Serial.println(positions[i].y);
  }
  delay(100); // Optional delay to control printing frequency
}