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
#include <RotaryEncoder.h>

#define PWM1_Ch    0
#define PWM1_Res   8
#define PWM1_Freq  1000

// rotary encoders
#define stepKP 0.1
#define stepKI 0.1
#define stepKD 0.01

//==============Variables================
// Rotary Encoder pins as interrupts
#define encoderKP_A 15 // change to #define encoderKP_A = 15 bc its better
#define encoderKP_B 2

#define encoderKI_A 16
#define encoderKI_B 17

#define encoderKD_A 5
#define encoderKD_B 18

static int posKP = 0;
static int posKI = 0;
static int posKD = 0;

static int countKP = 0;

// A pointer to the dynamic created rotary encoder instance.
// This will be done in setup()
RotaryEncoder *encoderKP = nullptr;
RotaryEncoder *encoderKI = nullptr;
RotaryEncoder *encoderKD = nullptr;

// Frequency Counter
const byte        RPM_Pin = 22;                   // Assign the interrupt pin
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
double kp, ki, kd;
double setpoint;
double coldSetpoint = 40;

//=========create PID instance===========
PID idlePID(&input, &output, &setpoint, kp, ki, kd, REVERSE);

//==============Functions================
// RPM Interrupt Handler
void IRAM_ATTR handleRPMInterrupt(){
  uint64_t TempVal = timerRead(timer);            // value of timer at interrupt
  PeriodCount = TempVal - StartValue;             // period count between rising edges
  StartValue = TempVal;                           // puts latest reading as start for next calculation
}

// Rotary Encoder Interrupt Handlers
void IRAM_ATTR checkPositionKP(){
  encoderKP->tick();

//  countKP++;
  if (encoderKP->getDirection() == RotaryEncoder::Direction::CLOCKWISE){
    posKP += stepKP;
    countKP++;
  }
  else if(encoderKP->getDirection() == RotaryEncoder::Direction::COUNTERCLOCKWISE){
    posKP -= stepKP;
    countKP++;
  }

 idlePID.SetTunings(posKP, posKI, posKD); // adjust PID values with rotary encoders
}

void IRAM_ATTR checkPositionKI(){
  encoderKI->tick();

  if (encoderKI->getDirection() == RotaryEncoder::Direction::CLOCKWISE){
    posKI += stepKI;
  }
  else if(encoderKI->getDirection() == RotaryEncoder::Direction::COUNTERCLOCKWISE){
    posKI -= stepKI;
  }

 idlePID.SetTunings(posKP, posKI, posKD); // adjust PID values with rotary encoders
}

void IRAM_ATTR checkPositionKD(){
  encoderKD->tick();

  if (encoderKD->getDirection() == RotaryEncoder::Direction::CLOCKWISE){
    posKD += stepKD;
  }
  else if(encoderKD->getDirection() == RotaryEncoder::Direction::COUNTERCLOCKWISE){
    posKD -= stepKD;
  }

 idlePID.SetTunings(posKP, posKI, posKD); // adjust PID values with rotary encoders
}

void setup(){
  Serial.begin(115200);

  // =======Encoder Interrupt Setup=======
  pinMode(encoderKP_A, INPUT);
  pinMode(encoderKP_B, INPUT);
  pinMode(encoderKI_A, INPUT);
  pinMode(encoderKI_B, INPUT);
  pinMode(encoderKD_A, INPUT);
  pinMode(encoderKD_B, INPUT);

  // setup the rotary encoder functionality

  // use FOUR3 mode when A, B signals are always HIGH in latch position.
  // encoder = new RotaryEncoder(A, B, RotaryEncoder::LatchMode::FOUR3);

  // use FOUR0 mode when A, B signals are always LOW in latch position.
  encoderKP = new RotaryEncoder(encoderKP_A, encoderKP_B, RotaryEncoder::LatchMode::FOUR3);
  encoderKI = new RotaryEncoder(encoderKI_A, encoderKI_B, RotaryEncoder::LatchMode::FOUR3);
  encoderKD = new RotaryEncoder(encoderKD_A, encoderKD_B, RotaryEncoder::LatchMode::FOUR3);

  // use TWO03 mode when A, B signals are both LOW or HIGH in latch position.
  // encoder = new RotaryEncoder(encoderKP_A, encoderKP_B, RotaryEncoder::LatchMode::TWO03);

  // register interrupt routine
  attachInterrupt(digitalPinToInterrupt(encoderKP_A), checkPositionKP, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderKP_B), checkPositionKP, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderKI_A), checkPositionKI, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderKI_B), checkPositionKI, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderKD_A), checkPositionKD, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderKD_B), checkPositionKD, CHANGE);

  // ==Frequency counter interrupt setup==
  pinMode(RPM_Pin, INPUT_PULLUP);                                     // sets pin as input in the pull up configuration

  attachInterrupt(RPM_Pin, handleRPMInterrupt, FALLING);              // attaches pin to interrupt on Falling Edge
  timer = timerBegin(0, 2, true);                                     // configure timer

  timerStart(timer);                                                  // starts the timer

  // =============PID setup===============
  ledcAttachPin(OUTPUT_PIN, PWM1_Ch);                                 // use ledc instead of pinMode so that output frequency is settable on ESP32
  ledcSetup(PWM1_Ch, PWM1_Freq, PWM1_Res);

  // Change maximum value of PID output capability
  idlePID.SetOutputLimits(0, 200);

  // set how long in milliseconds the time is between PID outputs
  idlePID.SetSampleTime(100);

  // PID parameters
  kp = 1.3;
  ki = 2.65;
  kd = 0;

  // first working numbers
//  kp = 1.375;
//  ki = 0.23;
//  kd = 0;
  setpoint = 35; // target idle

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

  // Read current position of encoder and change K value when encoder changes

  // encoderKP->tick(); // check the state of encoderKP
  // encoderKI->tick(); // check the state of encoderKI
  // encoderKD->tick(); // check the state of encoderKD

  if(digitalRead(TPS_PIN) == HIGH){
    // PID Loop
    if(freq < 95){
      input = freq;
      if(idlePID.Compute()){ // prevent nan or inf values from being sent to the valve
//        idlePID.SetTunings(posKP, posKI, posKD); // adjust PID values with rotary encoders
        // if error is within tolorance, change k terms to flatten response
        // if(abs(input - setpoint) / setpoint <= 0.3){
        //   idlePID.SetTunings(kp, ki, kd);
        //   avg.push(output);
        //   ledcWrite(PWM1_Ch, avg.get());
        // }
        // else{
        //   idlePID.SetTunings(kp = 1.375, ki = 1, kd);
        //   avg.push(output);
        //   ledcWrite(PWM1_Ch, avg.get());
        // }
        // Uncomment to view values
//        Serial.print("%error: ");
//        Serial.print(abs((input - setpoint) / setpoint) * 100);
//        Serial.print(", ");
//        Serial.print("inputFreq: ");
//        Serial.print(freq);
//        Serial.print(", ");
//        Serial.print("setpoint: ");
//        Serial.print(setpoint);
//        Serial.print(", ");
//        Serial.print("PWMout: ");
//        Serial.println(output);
      }
    }
  }
  else{
    ledcWrite(PWM1_Ch, 130);                                          // set output to partially open the valve when the throttle is pressed

    Serial.print("inputFreq: ");
    Serial.print(freq);
    Serial.print(", ");
    Serial.print("setpoint: ");
    Serial.print(setpoint);
    Serial.print(", ");
    Serial.print("PWMout: ");
    Serial.print(output);
    Serial.print(", ");
    Serial.print("Kp: ");
    Serial.print(posKP);
//    Serial.print(idlePID::PID::GetKp());
    Serial.print(", ");
    Serial.print("Ki: ");
    Serial.print(posKI);
//    Serial.print(idlePID::PID::GetKi());
    Serial.print(", ");
    Serial.print("Kd: ");
    Serial.print(posKD);
//    Serial.print(idlePID::PID::GetKd());
    Serial.print(", ");
    Serial.print("increment: ");
    Serial.println(countKP);
  }
}
