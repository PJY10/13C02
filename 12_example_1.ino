#include <Servo.h>

// Arduino pin assignment
#define PIN_TRIG  12  // sonar sensor TRIGGER
#define PIN_ECHO  13  // sonar sensor ECHO
#define PIN_SERVO 10

// configurable parameters for sonar
#define SND_VEL 346.0     // sound velocity at 24 celsius degree (unit: m/sec)
#define PULSE_DURATION 10 // ultra-sound Pulse Duration (unit: usec)
#define _DIST_MIN 180.0   // minimum distance to be measured (unit: mm)
#define _DIST_MAX 360.0   // maximum distance to be measured (unit: mm)

#define TIMEOUT ((INTERVAL / 2) * 1000.0) // maximum echo waiting time (unit: usec)
#define SCALE (0.001 * 0.5 * SND_VEL) // coefficent to convert duration to distance

// configurable parameters for Servo
#define _DUTY_MIN 1000 // servo full clock-wise position (0 degree)
#define _DUTY_NEU 1500 // servo neutral position (90 degree)
#define _DUTY_MAX 2000 // servo full counter-clockwise position (180 degree)

#define _POS_START (_DUTY_MIN + 100)    // servo start position
#define _POS_END   (_DUTY_MAX - 100)    // servo end position

#define _SERVO_SPEED 0.3 // servo angular speed (unit: degree/sec)
#define _MOVE_DEG 90

// Loop Interval
#define INTERVAL 20     // servo update interval (unit: msec)

// global variables
unsigned long last_sampling_time; // unit: msec

Servo myservo;

float duty_change_per_interval; // maximum duty difference per interval
int duty_target;    // Target duty time
int duty_curr;      // Current duty time
float duty_curr_f;

int toggle_interval, toggle_interval_cnt;

unsigned long phase_start_ms;
unsigned long phase_total_ms;
int start_angle, end_angle;
int angle_curr;

float USS_measure(int TRIG, int ECHO)
{
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(PULSE_DURATION);
  digitalWrite(TRIG, LOW);
  return pulseIn(ECHO, HIGH, TIMEOUT) * SCALE; // unit: mm
}

void setup() {
  // initialize GPIO pins
  pinMode(PIN_TRIG, OUTPUT);  // sonar TRIGGER
  pinMode(PIN_ECHO, INPUT);   // sonar ECHO
  digitalWrite(PIN_TRIG, LOW);  // turn-off Sonar 

  myservo.attach(PIN_SERVO); 
  
  duty_target = duty_curr = _POS_START;
  duty_curr_f = duty_curr;
  myservo.write(0);
  
  // initialize serial port
  Serial.begin(57600);  // <----- baud rate

  // convert angular velocity into duty change per interval.
  // duty_change_per_interval = 
  //  (_DUTY_MAX - _DUTY_MIN) * (_SERVO_SPEED / 180) * (INTERVAL / 1000);
  duty_change_per_interval = 
    (float)(_DUTY_MAX - _DUTY_MIN) * (_SERVO_SPEED / 180.0) * (INTERVAL / 1000.0);
  
  // remove next three lines after finding answers
  Serial.print("duty_change_per_interval:");
  Serial.println(duty_change_per_interval);
  //  while (1) { }

  // initialize variables for servo update.
  toggle_interval = (_MOVE_DEG / _SERVO_SPEED) * 1000 / INTERVAL;
  toggle_interval_cnt = toggle_interval;
  
  // initialize last sampling time
  last_sampling_time = 0;

  phase_total_ms = (unsigned long)((_MOVE_DEG / _SERVO_SPEED) * 1000.0);
  phase_start_ms = millis();
  start_angle = 0;
  end_angle = _MOVE_DEG;
}

void loop() {
  float  dist_raw;

  // wait until next sampling time. 
  if (millis() < (last_sampling_time + INTERVAL))
    return;

  dist_raw = USS_measure(PIN_TRIG, PIN_ECHO); // read distance

  unsigned long now = millis();
  unsigned long elapsed = now - phase_start_ms;
  if (elapsed > phase_total_ms) elapsed = phase_total_ms;

  float t = (phase_total_ms == 0) ? 1.0f : (float)elapsed / (float)phase_total_ms;
  int angle = (int)((1.0f - t) * start_angle + t * end_angle);
  angle_curr = angle;
  myservo.write(angle_curr);

  // output the read value to the serial port
  Serial.print("Min:1000");
  Serial.print(",duty_target:"); Serial.print(duty_target);
  Serial.print(",duty_curr:");   Serial.print(duty_curr);
  Serial.print(",dist_raw:");   Serial.print(dist_raw);
  Serial.print(",duty_change_per_interval:");   Serial.print(duty_change_per_interval);
  Serial.println(",Max:2000");

  if (elapsed >= phase_total_ms) {
    int tmp = start_angle; start_angle = end_angle; end_angle = tmp;
    phase_start_ms = now;
  }

  // update last sampling time
  last_sampling_time += INTERVAL;
}
