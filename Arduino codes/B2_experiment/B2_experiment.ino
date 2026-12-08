// Include the encoder library for ESP32, which uses built-in hardware counters
#include <ESP32Encoder.h>

// Pin for the onboard ESP32 LED (blue LED on GPIO 2)
#define INTERNAL_LED 2

// Encoder pins for the pendulum rod
#define RCHA 32  // Rod encoder channel A
#define RCHB 33  // Rod encoder channel B

// Encoder object
ESP32Encoder ROD_ENC;    // Encoder for the pendulum rod

// Counts per radian (used to convert counts → radians)
const float CNT_PER_RAD_ROD = 1440 / (2.0 * PI);      // ≈ 229.18

// Variables to store encoder readings, PWM output, and accumulated states
float rod_position = -PI;    // Current angular position of the pendulum rod (incremental encoder counts)
float rod_speed = 0;
int ROD_count = 0;    // Raw encoder count for pendulum rod in the current sample

// Sampling time variables
float Ts = 0.01, currentT = 0.0, previousT = 0.0;

void setup() {
  pinMode(INTERNAL_LED, OUTPUT);
  digitalWrite(INTERNAL_LED, HIGH);

  Serial.begin(115200);  // Start Serial Monitor for debugging

  ENCsetup();
  ROD_ENC.clearCount();

  previousT = millis()/1000.0;
  digitalWrite(INTERNAL_LED, LOW);
}

void loop() {

  currentT = millis()/1000.0;  // Current time in ms
  if (currentT-previousT >= Ts) { // Run control loop every Ts seconds
    previousT = currentT;

    readEncoder();

    Serial.print(currentT, 2);
    Serial.print(" ");
    Serial.println(rod_speed, 5);
  }

}

// ROD ENCODER SETUP
void ENCsetup() {
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  ROD_ENC.attachFullQuad(RCHA, RCHB);
  ROD_ENC.clearCount();
}

void readEncoder() {
  ROD_count = ROD_ENC.getCount();
  rod_speed = ROD_count / (Ts * CNT_PER_RAD_ROD);
  rod_position += rod_speed * Ts;
  rod_position = remainder(rod_position, 2.0*PI);
  ROD_ENC.clearCount();
}
