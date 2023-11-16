/*
  This program takes in an RPM signal from a distributor and applies a PID controller
  to modulate the idle speed of the vehicle via avariable solenoid valve. The valve is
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

#define PWM1_Ch    0
#define PWM1_Res   8
#define PWM1_Freq  500

//==============Variables================
// Frequency Counter
const byte        interruptPin = 22;              // Assign the interrupt pin
volatile uint64_t StartValue = 0;                 // First interrupt value
volatile uint64_t PeriodCount = 0;                // period in counts
float             freq = 0;                       // frequency

hw_timer_t * timer = NULL;                        // pointer to a variable of type hw_timer_t

// TPS Input pin
const int TPS_PIN = 23;

// PID output pin
const int OUTPUT_PIN = 21;

// PID parameters definitions
double input;         // freq is input
double output = 100;  // output is PWM
double kp, ki, kd;
double setpoint;

// moving average
double outputSamples[10];
double avgValvePos = 120;                         // initialize average valve position to half open
int sample = 0;

//==============Functions================
// Interrupt
void IRAM_ATTR handleInterrupt()
{
  uint64_t TempVal = timerRead(timer);            // value of timer at interrupt
  PeriodCount = TempVal - StartValue;             // period count between rising edges
  StartValue = TempVal;                           // puts latest reading as start for next calculation
}

// moving average
double movingAverage(double input[], int windowSize){
  int i = 0;
  double sum = 0;

  for (i = 0; i < windowSize; i++) {
    sum += input[i];
  }

  return sum / windowSize;
}

//=========create PID instance===========
PID idlePID(&input, &output, &setpoint, kp, ki, kd, REVERSE);

void setup(){
  Serial.begin(115200);

  // ==Frequency counter interrupt setup==
  pinMode(interruptPin, INPUT);                                       // sets pin as input

  attachInterrupt(interruptPin, handleInterrupt, FALLING);            // attaches pin to interrupt on Falling Edge
  timer = timerBegin(0, 2, true);                                     // configure timer
  // 0 = first timer
  // 2 is prescaler so 80 MHZ divided by 2 = 40 MHZ signal
  // true - counts up
  timerStart(timer);                                                  // starts the timer

  // =============PID setup===============
//  pinMode(OUTPUT_PIN, OUTPUT);

  ledcAttachPin(OUTPUT_PIN, PWM1_Ch);
  ledcSetup(PWM1_Ch, PWM1_Freq, PWM1_Res);

  // PID parameters
  kp = 1.3;
  ki = 2.65;
  kd = 0.1;

  // first working numbers
//  kp = 1.375;
//  ki = 0.23;
//  kd = 0;
  setpoint = 35;                                                    // target idle of 35 Hz

  // Turn on PID
  idlePID.SetMode(AUTOMATIC);

  // Set PID values
  idlePID.SetTunings(kp, ki, kd);

//  analogWrite(OUTPUT_PIN, 21);

// Setup for tps signal pin
  pinMode(TPS_PIN, INPUT);
}

void loop(){
  // calculate frequency
  freq = 40000000.00 / PeriodCount;                                 // calculate frequency

  // moving average calculation
  outputSamples[sample] = output;
  avgValvePos = movingAverage(outputSamples, 10);

  // update sample for next loop
  if(sample < 10){
    sample++;
  }
  else{
    sample = 0;
  }

  if(digitalRead(TPS_PIN) == HIGH){
    // PID Loop
    if(freq < 100){
      input = freq;
      if(idlePID.Compute()){
        ledcWrite(PWM1_Ch, output);                                 // set the output pin to the PWM value determined by the output variable

        // Uncomment to view values
        Serial.print("inputFreq: ");
        Serial.print(input);
        Serial.print(", ");
        Serial.print("setpoint: ");
        Serial.print(setpoint);
        Serial.print(", ");
        Serial.print("PWMout: ");
        Serial.println(output);
      }
    }
  }
  elseif(digitalRead(TPS_PIN) == HIGH && freq > 100){
    ledcWrite(PWM1_Ch, avgValvePos); // this needs to be able to override the if statement above for a short period of time.
    // delay(100); // this might be able to snap it back to idle
  }
  else{
    ledcWrite(PWM1_Ch, 120);                                         // set output to a set value when the throttle is pressed (TPS is off)
  }
}
