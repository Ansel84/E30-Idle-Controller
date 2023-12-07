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
double outputSamples[100];
double avgValvePos = 120;                         // initialize average valve position to half open
int sample = 0;
double averagedValve = 130;
double averagedFreq = 35;

// PID parameters definitions
double input;         // freq is input
double output = 120;  // output is PWM
double kp, ki, kd;
double setpoint;

//==============Functions================
// Interrupt
void IRAM_ATTR handleInterrupt()
{
  uint64_t TempVal = timerRead(timer);            // value of timer at interrupt
  PeriodCount = TempVal - StartValue;             // period count between rising edges
  StartValue = TempVal;                           // puts latest reading as start for next calculation
}

// moving average
double movingAverage(double *outputSamples, int windowSize){
  int i = 0;
  double sum = 0;

  for (i = 0; i < windowSize; i++) {
    sum += outputSamples[i];
  }

  return sum / windowSize;
}

//=========create PID instance===========
PID idlePID(&input, &output, &setpoint, kp, ki, kd, REVERSE);

void setup(){
  Serial.begin(115200);

  // ==Frequency counter interrupt setup==
  pinMode(interruptPin, INPUT_PULLUP);                                // sets pin as input in the pull up configuration


  attachInterrupt(interruptPin, handleInterrupt, FALLING);            // attaches pin to interrupt on Falling Edge
  timer = timerBegin(0, 2, true);                                     // configure timer
  // 0 = first timer
  // 2 is prescaler so 80 MHZ divided by 2 = 40 MHZ signal
  // true - counts up
  timerStart(timer);                                                  // starts the timer

  // =============PID setup===============
  ledcAttachPin(OUTPUT_PIN, PWM1_Ch);                                 // use ledc instead of pinMode so that output frequency is settable on ESP32
  ledcSetup(PWM1_Ch, PWM1_Freq, PWM1_Res);

  // PID parameters
  kp = 1.3;
  ki = 2.65;
  kd = 0;

  // first working numbers
//  kp = 1.375;
//  ki = 0.23;
//  kd = 0;
  setpoint = 37;      // target idle

  // Turn on PID
  idlePID.SetMode(AUTOMATIC);

  // Set PID values
  //idlePID.SetTunings(kp, ki, kd);

  // Setup for tps signal pin
  pinMode(TPS_PIN, INPUT);
}

void loop(){
// calculate frequency
  freq = 40000000.00 / PeriodCount;                                   // calculate frequency

  if(digitalRead(TPS_PIN) == HIGH){
    // PID Loop
    if(freq < 100){
      input = freq;
      if(idlePID.Compute()){
        // if error is less than set error, change k terms to flatten response
        if(abs(input - setpoint) / setpoint <= 0.3){
          //idlePID.SetTunings(kp, ki = 0, kd); // eliminates integral windup
          idlePID.SetTunings(kp, ki, kd);
          averagedValve = movingAverage(&output, 50);                  // change output of valve to moving average to improve valve stability
          ledcWrite(PWM1_Ch, averagedValve);

          // Uncomment to view values
          Serial.print("inputFreq: ");
          Serial.print(freq);
          Serial.print(", ");
          Serial.print("setpoint: ");
          Serial.print(setpoint);
          Serial.print(", ");
          Serial.print("PWMout: ");
          Serial.println(output);
//          delay(800);
        }
        // if error is greater than set error, change k terms to improve response time
        else{
          idlePID.SetTunings(kp = 1.375, ki = 1, kd);
          averagedValve = movingAverage(&output, 50);                  // change output of valve to moving average to improve valve stability
          ledcWrite(PWM1_Ch, averagedValve);

          // Uncomment to view values
          Serial.print("inputFreq: ");
          Serial.print(freq);
          Serial.print(", ");
          Serial.print("setpoint: ");
          Serial.print(setpoint);
          Serial.print(", ");
          Serial.print("PWMout: ");
          Serial.println(output);
//          delay(800);
        }
      }
    }
  }
  else{
    ledcWrite(PWM1_Ch, 130);                                          // set output to fully open the valve when the throttle is pressed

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
