#include <PID_v1.h>

// ======= PINS / CONFIG =======
#define HEATER_PIN   5     // Heater PWM
#define PIROMETR_PIN A1    // Analog signal from pyrometer
#define H2sensor_PIN A2    // Analog signal from H2 sensor
#define MFC_1_PWM_PIN 9    // MFC 1
#define MFC_2_PWM_PIN 10   // MFC 2
#define ALARM_PIN 8        // Alarm PIN 


// ======= ALARM (NON-BLOCKING) =======
unsigned long startTime = 0;
bool startupAlarmDone = false;

bool alarmState = false;
unsigned long lastAlarmToggle = 0;
int alarmInterval = 100; // default interval

// Alarm start sequence
int startupStep = 0;
unsigned long startupTimer = 0;


// ======= PID variables =======
double Setpoint;   // set temperature [°C]
double Input;      // measured temperature [°C]
double PWM_min = 8.0; // Min PWM to keep induction heater running

// ======= PID settings (for tuning) =======
double Kp = 8.0;
double Ki = 0.15;
double Kd = 120.0;

double pidOutput;
double Output = PWM_min; 

double PWM_RAMP = 1.0;    // Max PWM increase per cycle (for tuning) 

int H2sensorValue = 0; 

// ======= PID ramp =======
double targetSetpoint = 0;   // target temperature
double rampStartTemp = 0;    // 
unsigned long rampStartTime = 0; // [ms]
unsigned long rampDuration = 0; // [ms]
bool rampActive = false;



PID myPID(&Input, &pidOutput, &Setpoint, Kp, Ki, Kd, DIRECT);

// ======= Terminal output buffer =======
String inputBuffer = "";

// ======= VOLTAGE → TEMPERATURE CONVERSION FUNCTION =======
double voltageToTemperature(double voltage)
{
  // 0V  -> 150°C
  // 5V  -> 1000°C
  return 150.0 + (voltage / 5.0) * (1000.0 - 150.0);
}

void setup()
{
  startTime = millis();

  pinMode(HEATER_PIN, OUTPUT);
  analogWrite(HEATER_PIN, PWM_min);

  Serial.begin(115200);

  // Target temperature (example)
  Setpoint = 0.0; // °C

  // PID Configuration
  myPID.SetOutputLimits(PWM_min, 255); // PWM range
  myPID.SetMode(AUTOMATIC);
  // DEBUG
  // Serial.println("Heater PID started");

  pinMode(MFC_1_PWM_PIN, OUTPUT);
  analogWrite(MFC_1_PWM_PIN, 0);

  pinMode(MFC_2_PWM_PIN, OUTPUT);
  analogWrite(MFC_2_PWM_PIN, 0);

  pinMode(8, OUTPUT); // alarm pin
  digitalWrite(8, LOW); // set high state on pin 8
  
}

// ================================================================
// RECEIVING USER COMMANDS
// ================================================================
void handleSerialInput() {

  while (Serial.available()) {

    char c = Serial.read();

    if (c == '\n' || c == '\r') {

      if (inputBuffer.length() > 0) {

        // ===== MFC (e.g., 1m10 or 2m5.5) =====
        if (inputBuffer.length() >= 3 && isDigit(inputBuffer.charAt(0)) && inputBuffer.charAt(1) == 'm') {

          int mfcNumber = inputBuffer.charAt(0) - '0'; // 1 or 2
          String valueStr = inputBuffer.substring(2);
          double mValue = valueStr.toFloat();

          if (mValue >= 0 && mValue <= 10) {

            int pwm = (int)(mValue / 10.0 * 255.0);

            if (mfcNumber == 1) {
              analogWrite(MFC_1_PWM_PIN, pwm);

              Serial.print("MFC1 = ");
              Serial.print(mValue);
              Serial.print(" sccm; ");

              Serial.print("MFC1_PWM = ");
              Serial.println(pwm);
            }
            else if (mfcNumber == 2) {
              analogWrite(MFC_2_PWM_PIN, pwm);

              Serial.print("MFC2 = ");
              Serial.print(mValue);
              Serial.print(" sccm; ");

              Serial.print("MFC2_PWM = ");
              Serial.println(pwm);
            }
            else {
              Serial.println("Error: MFC must be 1 or 2");
            }
          }
          else {
            Serial.println("Error: range 0-10");
          }
        }

        // ===== KP =====
        else if (inputBuffer.startsWith("Kp")) {

          double value = inputBuffer.substring(2).toFloat();
          Kp = value;
          myPID.SetTunings(Kp, Ki, Kd);

          Serial.print("Kp=");
          Serial.println(Kp);
        }

        // ===== KI =====
        else if (inputBuffer.startsWith("Ki")) {

          double value = inputBuffer.substring(2).toFloat();
          Ki = value;
          myPID.SetTunings(Kp, Ki, Kd);

          Serial.print("Ki=");
          Serial.println(Ki);
        }

        // ===== KD =====
        else if (inputBuffer.startsWith("Kd")) {

          double value = inputBuffer.substring(2).toFloat();
          Kd = value;
          myPID.SetTunings(Kp, Ki, Kd);

          Serial.print("Kd=");
          Serial.println(Kd);
        }

        // ===== TEMPERATURE + TIME =====
        else {

          int spaceIndex = inputBuffer.indexOf(' ');

          double newTemp;
          double minutes = 0;

          if (spaceIndex > 0) {
            // format: "500 10"
            newTemp = inputBuffer.substring(0, spaceIndex).toFloat();
            minutes = inputBuffer.substring(spaceIndex + 1).toFloat();
          } else {
            // temperature only
            newTemp = inputBuffer.toFloat();
          }

          if (newTemp >= 140 && newTemp <= 1000) {

            targetSetpoint = newTemp;

            if (minutes > 0) {
              rampDuration = (unsigned long)(minutes * 60000.0);
              rampStartTime = millis();
              rampStartTemp = Input;
              rampActive = true;

              Serial.print("Ramp to ");
              Serial.print(targetSetpoint);
              Serial.print(" in ");
              Serial.print(minutes);
              Serial.println(" min");
            } 
            else {
              // no ramp
              Setpoint = targetSetpoint;
              rampActive = false;

              Serial.print("Setpoint=");
              Serial.println(Setpoint);
            }
          }
        }

        inputBuffer = "";
      }

    } 
    else {
      inputBuffer += c;
    }
  }
}

void updateAlarm()
{
  unsigned long now = millis();

  // ===== 0–8s no alarm =====
  if (now - startTime < 8000) {
    digitalWrite(ALARM_PIN, LOW);
    return;
  }

  // ===== STARTUP SEQUENCE =====
  if (!startupAlarmDone) {

    switch (startupStep) {

      case 0: // long ON
        digitalWrite(ALARM_PIN, HIGH);
        startupTimer = now;
        startupStep = 1;
        break;

      case 1:
        if (now - startupTimer > 300) {
          digitalWrite(ALARM_PIN, LOW);
          startupTimer = now;
          startupStep = 2;
        }
        break;

      case 2: // short ON
        if (now - startupTimer > 100) {
          digitalWrite(ALARM_PIN, HIGH);
          startupTimer = now;
          startupStep = 3;
        }
        break;

      case 3:
        if (now - startupTimer > 100) {
          digitalWrite(ALARM_PIN, LOW);
          startupTimer = now;
          startupStep = 4;
        }
        break;

      case 4: // long ON
        if (now - startupTimer > 100) {
          digitalWrite(ALARM_PIN, HIGH);
          startupTimer = now;
          startupStep = 5;
        }
        break;

      case 5:
        if (now - startupTimer > 300) {
          digitalWrite(ALARM_PIN, LOW);
          startupAlarmDone = true;
        }
        break;
    }

    return;
  }

  // ===== NORMAL ALARM =====
  H2sensorValue = analogRead(H2sensor_PIN);

  if (H2sensorValue > 310) {// it was 310

    if (H2sensorValue > 300) {
      alarmInterval = 30;   // fast alarm
    } else {
      alarmInterval = 100;  // slower alarm
    }

    if (now - lastAlarmToggle >= alarmInterval) {
      alarmState = !alarmState;
      digitalWrite(ALARM_PIN, alarmState);
      lastAlarmToggle = now;
    }

    Serial.println(H2sensorValue);
  }
  else {
    digitalWrite(ALARM_PIN, LOW);
    alarmState = false;
  }
}

void loop()
{
  // Alarm - elevated hydrogen content detected in the air
  updateAlarm();

  

  // ========== 0) Receive commands from terminal ==========
  handleSerialInput();

  // ======= PYROMETER READING =======
  int raw = analogRead(PIROMETR_PIN);
  double voltage = (raw * 5.0) / 1023.0;
  Input = voltageToTemperature(voltage);


  // ===== TEMPERATURE RAMP =====
  if (rampActive) {

    unsigned long now = millis();
    unsigned long elapsed = now - rampStartTime;

    if (elapsed >= rampDuration) {
      Setpoint = targetSetpoint;
      rampActive = false;

      Serial.println("Ramp finished");
    } 
    else {
      double progress = (double)elapsed / (double)rampDuration;
      Setpoint = rampStartTemp + progress * (targetSetpoint - rampStartTemp);
    }
  }


  // ======= PID CALCULATION =======
  static bool nearSetpoint = false;

  if (!nearSetpoint && fabs(Setpoint - Input) < 20) {
    myPID.SetTunings(Kp * 0.5, Ki, Kd * 2.0);
    nearSetpoint = true;
  }
  else if (nearSetpoint && fabs(Setpoint - Input) >= 25) {
    myPID.SetTunings(Kp, Ki, Kd);
    nearSetpoint = false;
  }
  myPID.Compute();

  // // ======= HEATER CONTROL =======
  analogWrite(HEATER_PIN, (int)Output);

  // --- PWM RATE OF CHANGE LIMITATION ---
  if (pidOutput > Output + PWM_RAMP) {
    Output += PWM_RAMP;
  }
  else if (pidOutput < Output - PWM_RAMP) {
    Output -= PWM_RAMP;
  }
  else {
    Output = pidOutput;
  }

  // protection
  Output = constrain(Output, PWM_min, 255);

  analogWrite(HEATER_PIN, (int)Output);//!!!!!!!!
  // analogWrite(HEATER_PIN, 255);


  // // ======= DEBUG =======
  // Serial.print("Temp: ");
  // Serial.print(Input);
  // Serial.print(" C | PWM: ");
  // Serial.print(Output);
  // Serial.print(" | Setpoint: ");
  // Serial.println(Setpoint);

  // ======= SERIAL PLOTTER =======
  Serial.print(Input);      // temperature
  Serial.print(" ");        // separator
  Serial.print(Output);     // PWM
  Serial.print(" ");
  Serial.println(Setpoint); // setpoint


  delay(100);
}