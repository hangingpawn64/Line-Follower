#include <Arduino.h>
// ================= DEBUG CONFIG =================
#define DEBUG_MONITOR 1     // 1 = Enable Serial Monitor debug
#define DEBUG_PLOTTER 0     // 1 = Enable Serial Plotter output

// ================= PINS =================
const int ir[8] = {A7, A6, A5, A4, A3, A2, A1, A0};

#define PWMA 11
#define AIN1 9
#define AIN2 10

#define PWMB 5
#define BIN1 7
#define BIN2 6

#define IR_EN1 12
#define IR_EN2 13
#define IR_EN3 8

// ===== SOME SPEEDS FOR SPECIFIC CASES =====
#define MAX_ADJUSTMENT 120
#define RECOVERY_SPEED 160
#define MIN_SPEED 60

// ================= PARAMETERS =================

// Base speeds
int baseSpeedLeft  = 150;
int baseSpeedRight = 150;

// Hardware compensation
#define LEFT_COMPENSATION 0.86
#define RIGHT_COMPENSATION 1.00

// PD constants
float kp = 0.025;
float kd = 0.20;

// Line center
#define CENTER_POSITION 3500

// Sensor threshold
#define THRESHOLD 250

// ================= VARIABLES =================

float error = 0;
float prev_error = 0;
float last_known_error = 0;

float adjustment = 0;

int sensorValue[8];

int actualLeftPWM = 0;
int actualRightPWM = 0;

int position = 0;
int lineCount = 0;

// ================= SETUP =================

void setup()
{
  Serial.begin(115200);

  pinMode(IR_EN1, OUTPUT);
  pinMode(IR_EN2, OUTPUT);
  pinMode(IR_EN3, OUTPUT);

  digitalWrite(IR_EN1, HIGH);
  digitalWrite(IR_EN2, HIGH);
  digitalWrite(IR_EN3, HIGH);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);

  prev_error = 0;


  #if DEBUG_MONITOR
    Serial.println("System Ready");
  #endif
}

// ================= READ LINE =================

int readLinePosition(int &count)
{
  long weightedSum = 0;
  long sum = 0;

  count = 0;

  for (int i = 0; i < 8; i++)
  {
    sensorValue[i] = analogRead(ir[i]);

    if (sensorValue[i] > THRESHOLD)
    {
      weightedSum += (long)sensorValue[i] * i * 1000;
      sum += sensorValue[i];
      count++;
    }
  }

  if (sum == 0)
    return -1;

  return weightedSum / sum;
}

// ================= MOTOR CONTROL =================

void setMotorSpeed(int leftSpeed, int rightSpeed)
{
  leftSpeed  = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);

  if(leftSpeed > 0 && leftSpeed < MIN_SPEED) leftSpeed = MIN_SPEED;
  if(rightSpeed > 0 && rightSpeed < MIN_SPEED) rightSpeed = MIN_SPEED;

  actualLeftPWM  = constrain(leftSpeed * LEFT_COMPENSATION, 0, 255);
  actualRightPWM = constrain(rightSpeed * RIGHT_COMPENSATION, 0, 255);


  analogWrite(PWMA, actualLeftPWM);
  analogWrite(PWMB, actualRightPWM);
}

// ================= RECOVERY =================

void recoverLine()
{
  if (last_known_error > 0)
    setMotorSpeed(0, RECOVERY_SPEED);
  else
    setMotorSpeed(RECOVERY_SPEED, 0);
}


// ================= DEBUG FUNCTIONS =================

void debugMonitor()
{
#if DEBUG_MONITOR
  Serial.print("Pos:");
  Serial.print(position);

  Serial.print("\tErr:");
  Serial.print(error);

  Serial.print("\tAdj:");
  Serial.print(adjustment);

  Serial.print("\tCnt:");
  Serial.print(lineCount);

  Serial.print("\tL_PWM:");
  Serial.print(actualLeftPWM);

  Serial.print("\tR_PWM:");
  Serial.print(actualRightPWM);

  Serial.println();
#endif
}

void debugPlotter()
{
#if DEBUG_PLOTTER
  Serial.print(position);
  Serial.print(" ");
  Serial.print(error);
  Serial.print(" ");
  Serial.print(actualLeftPWM);
  Serial.print(" ");
  Serial.print(actualRightPWM);
  Serial.println();
#endif
}

// ================= MAIN LOOP =================

void loop()
{
  position = readLinePosition(lineCount);

  // ===== LINE LOST =====
  if (position == -1)
  {
    prev_error = last_known_error;   // prevent derivative spike
    recoverLine();
    debugMonitor();
    debugPlotter();
    return;
  }

  // ===== ALL BLACK =====
  if (lineCount == 8)
  {
    setMotorSpeed(0, baseSpeedRight);
    debugMonitor();
    debugPlotter();
    return;
  }

  // ===== SHARP TURN =====
  if(lineCount == 1)
{
    if(position < CENTER_POSITION)
        setMotorSpeed(0, baseSpeedRight);
    else
        setMotorSpeed(baseSpeedLeft, 0);

    debugMonitor();
    debugPlotter();
    return;
}


  // ===== PD CONTROL =====
  error = CENTER_POSITION - position;

  if(prev_error == 0)
    prev_error = error;

  adjustment = kp * error + kd * (error - prev_error);

  adjustment = constrain(adjustment, -MAX_ADJUSTMENT, MAX_ADJUSTMENT);


  prev_error = error;
  last_known_error = error;

  int leftSpeed  = baseSpeedLeft  - adjustment;
  int rightSpeed = baseSpeedRight + adjustment;

  setMotorSpeed(leftSpeed, rightSpeed);

  // ===== DEBUG =====

  debugMonitor();
  debugPlotter();
}
