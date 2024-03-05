/*
  This program takes in an RPM signal from a distributor and applies a PID controller
  to modulate the idle speed of the vehicle through an electronic valve. The valve is
  controlled by the output PWM signal.

  Frequency meter source:
  Measures the frequency of a square wave applied to a digital input
  Uses a free running timer/counter for the period measurement
  by: rodmcm
  date: 25/7/2018
  Modified by Gustavo Murta
  date : 17/jun/2020
  https://www.esp32.com/viewtopic.php?f=19&t=6533
  OBS: connect input pin only after reset, or ESP32 will enter in a loop...

  PID source:
  PID_v1 library from the Arduino library manager
  By: Brett Beauregard
  Version: 1.2.0
  Documentation: https://playground.arduino.cc/Code/PIDLibrary/
*/

#include <PID_v1.h>
#include <MovingAveragePlus.h>

#define PWM1_Ch    0
#define PWM1_Res   8
#define PWM1_Freq  1000

#define WARM_SP 35
#define COLD_SP 38

//==============Variables================
// Frequency Counter
const byte        interruptPin = 22;              // Assign the interrupt pin
volatile uint64_t StartValue = 0;                 // First interrupt value
volatile uint64_t PeriodCount = 0;                // period in counts
float             freq = 0;                       // frequency

hw_timer_t * timer = NULL;                        // pointer to a variable of type hw_timer_t

// Input Pins
const int TPS_PIN = 23;                           // TPS
const int TEMP_PIN = 19;                          // Coolant Temperature (HIGH when temperature > 113 degrees F)

// PID Output Pin
const int OUTPUT_PIN = 21;

// moving average
MovingAveragePlus<double> avg(10);

// PID parameters definitions
double input;         // freq is input
double output = 120;  // output is PWM
double kp = 1.9375;
double ki = 0.5;
double kd = 0;
double setpoint = WARM_SP;
//double coldSetpoint;

//==============Functions================
// Interrupt
void IRAM_ATTR handleRPMInterrupt()
{
  uint64_t TempVal = timerRead(timer);            // value of timer at interrupt
  PeriodCount = TempVal - StartValue;             // period count between rising edges
  StartValue = TempVal;                           // puts latest reading as start for next calculation
}

//=========create PID instance===========
PID idlePID(&input, &output, &setpoint, kp, ki, kd, REVERSE);

void setup(){
  Serial.begin(115200);

  // ==Frequency counter interrupt setup==
  pinMode(interruptPin, INPUT_PULLUP);                                // sets pin as input in the pull up configuration


  attachInterrupt(interruptPin, handleRPMInterrupt, FALLING);            // attaches pin to interrupt on Falling Edge
  timer = timerBegin(0, 2, true);                                     // configure timer
  // 0 = first timer
  // 2 is prescaler so 80 MHZ divided by 2 = 40 MHZ signal
  // true - counts up
  timerStart(timer);                                                  // starts the timer

  // =============PID setup===============
  ledcAttachPin(OUTPUT_PIN, PWM1_Ch);                                 // use ledc instead of pinMode so that output frequency is settable on ESP32
  ledcSetup(PWM1_Ch, PWM1_Freq, PWM1_Res);
  

  // Change maximum value of PID output capability
  idlePID.SetOutputLimits(0, 200);

  // set how long in milliseconds the time is between PID outputs
  idlePID.SetSampleTime(300);

  // first working numbers
//  kp = 1.375;
//  ki = 0.23;
//  kd = 0;

  // Turn on PID
  idlePID.SetMode(AUTOMATIC);

  // Set PID values
  //idlePID.SetTunings(kp, ki, kd);

  // Setup for input pins
  pinMode(TPS_PIN, INPUT);
  pinMode(TEMP_PIN, INPUT);
}

void loop(){
// calculate frequency
  freq = 40000000.00 / PeriodCount;

  if(digitalRead(TPS_PIN) == HIGH){
    // PID Loop
    if(freq < 95){
      input = freq;
      if(idlePID.Compute()){ // prevent nan or inf values from being sent to the valve
        if(digitalRead(TEMP_PIN) != HIGH){ // if engine temperature is cold
          setpoint = COLD_SP;
          avg.push(output);
          ledcWrite(PWM1_Ch, avg.get());
        }
        else{
          setpoint = WARM_SP;
          avg.push(output);
          ledcWrite(PWM1_Ch, avg.get());
        }

        // if error is less than set error, change k terms to flatten response
//        if(abs(input - setpoint) / setpoint <= 0.3){
//          idlePID.SetTunings(kp, ki, kd);
//          avg.push(output);
//          ledcWrite(PWM1_Ch, avg.get());
//        }
//        else{
//          idlePID.SetTunings(kp = 1.375, ki = 1, kd);
//          avg.push(output);
//          ledcWrite(PWM1_Ch, avg.get());
//        }
        // Uncomment to view values
        Serial.print("TEMP_PIN: ");
        Serial.print(digitalRead(TEMP_PIN));
        Serial.print(", ");
        Serial.print("inputFreq: ");
        Serial.print(freq);
        Serial.print(", ");
        Serial.print("setpoint: ");
        Serial.print(setpoint);
        Serial.print(", ");
        Serial.print("PWMout: ");
        Serial.println(output);
      }
    }
  }
  else{
    ledcWrite(PWM1_Ch, 120);                                          // set output to fully open the valve when the throttle is pressed

//    Serial.print("inputFreq: ");
//    Serial.print(freq);
//    Serial.print(", ");
//    Serial.print("setpoint: ");
//    Serial.print(setpoint);
//    Serial.print(", ");
//    Serial.print("PWMout: ");
//    Serial.println(output);
  }
}
