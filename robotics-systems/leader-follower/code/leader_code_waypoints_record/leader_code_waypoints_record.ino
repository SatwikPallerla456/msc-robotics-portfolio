#include "Motors.h"
#include "Kinematics.h"
#include "Encoders.h"

Motors_c motors;
Kinematics_c leader;

#define EMIT_PIN 11
float x, y, theta, pi = 3.14153, fpwm = 17, tpwm = 25;
float x_target = -350, y_target = 350, theta_target = -pi / 6;
unsigned long elapsed_time, prev_time, update_ts = 500;

#define state_straight_1 0
#define state_turn_left 1
#define state_turn_right 2
#define stop 3
#define state_straight_2 4
int state;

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
  motors.initialise();
  setupEncoder0();
  setupEncoder1();
  leader.initialise(0, 0, 0, 0, 0, 0, 0);
  state = state_straight_1;
  prev_time = millis();
}

void loop() {
  if (odometry_active) {
    update_odometry();
  }

  float start_time = millis();

  if (state == state_straight_1) {
    if (x <= x_target) {
      state = state_turn_left;
      delay(50);
    } 
    else {
      motors.setPWM(fpwm, fpwm);
    }
  } else if (state == state_turn_left) {
    if (theta <= theta_target) {
      state = state_straight_2;
      delay(50);
    } 
    else {
      motors.setPWM(fpwm, tpwm);
    }
  }

  if (state == state_straight_2) {
    if (y >= y_target) {
      state = stop;
    } 
    else {
      motors.setPWM(fpwm, fpwm);
    }
  }

  if (state == stop) {
    motors.setPWM(0, 0);
    odometry_active = false; // Stop odometry updates
    print_positions();       // Print recorded positions continuously
  }

  pinMode(EMIT_PIN, OUTPUT);
  digitalWrite(EMIT_PIN, LOW);
  delayMicroseconds(100);
  pinMode(EMIT_PIN, INPUT);
  delay(4);

  float loop_time = millis() - start_time;
}

void update_odometry() {
  if (!odometry_active || position_count >= 100) {
    return; // Stop updating odometry if inactive or 100 positions are recorded
  }

  elapsed_time = millis();
  if (elapsed_time - prev_time >= update_ts) {
    leader.update_pose();
    leader.update_velocity(prev_time);
    prev_time = millis();

    x = leader.x;
    y = leader.y;
    theta = leader.theta;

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
