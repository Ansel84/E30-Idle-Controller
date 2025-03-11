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

#include "PID_v1.h"
#include "MovingAveragePlus.h"

#define PWM1_Ch    0
#define PWM1_Res   8
#define PWM1_Freq  1000

// feed forward window size above and below setpoint
#define FFTHRESH_HI_RPM 550
#define FFTHRESH_LO_RPM 450

#define SAMPLE_TIME 100 // sample time of the PID loop calculation in ms

// #define WAIT_TIME 250 //msec

#define channelA 13                              // rotary encoder input a
#define channelB 12                              // rotary encoder input b

// encoder modes
#define KP 0
#define KI 1
#define KD 2

// Uncomment below to enable debug/logging prints
#define CSV_PRINTS
// #define BASE_LOOP_DEBUG_PRINTS
// #define INSIDE_PID_DEBUG_PRINTS
// #define FF_DEBUG_PRINTS

// PID increment values
// #define KP_increment 0.01
// #define KI_increment 0.01
// #define KD_increment 0.01

// Uncomment below to enable live editing of PID parameters
// #define PID_WARM_LIVE_EDIT
// #define PID_COLD_LIVE_EDIT

#define MODE_PIN 14                              // pin used for button to cycle through encoder modes

#define DEBOUNCE_WINDOW 250 // msec

// idle speed setpoints for hot and cold start scenarios
#define WARM_SP_RPM 900 // RPM
#define COLD_SP_RPM 1200 // RPM

// convert setpoint values from RPM to frequency
double WARM_SP = WARM_SP_RPM / 30;
double COLD_SP = COLD_SP_RPM / 30;

// convert feed forward window size values from RPM to frequency
double FFTHRESH_HI = FFTHRESH_HI_RPM / 30;
double FFTHRESH_LO = FFTHRESH_LO_RPM / 30;

// feed forward timer duration
#define FFDURATION 1000
double ffmillis = millis();

// interpolation function variables
bool is_interpolating = false;
bool temp_warm_triggered = false;
double start_time = 0;
#define INTERPOLATION_DURATION_SEC 20
double INTERPOLATION_DURATION = INTERPOLATION_DURATION_SEC * 1000;

// Temperature Change
double lastTempChangeTime = 0;
#define TEMP_DEBOUNCE 5000

// Frequency Counter
const byte        interruptPin = 22;              // Assign the interrupt pin
volatile uint64_t StartValue = 0;                 // First interrupt value
volatile uint64_t PeriodCount = 0;                // period in counts
float             freq = 0;                       // frequency

hw_timer_t * timer = NULL;                        // pointer to a variable of type hw_timer_t

// Input Pins
const int TPS_PIN = 23;                           // TPS
const int TEMP_PIN = 19;                          // Coolant Temperature (LOW when temperature > 113 degrees F)
const int ACBTN_PIN = 34;                         // Air Conditioning Button (LOW when the AC button is pressed on the dash)
const int COMPRESSOR_PIN = 35;                    // Air Conditioning compressor signal (LOW only when compressor clutch is engaged)

// PID Output Pin
const int OUTPUT_PIN = 21;

// moving average
MovingAveragePlus<double> avgInput(5);
MovingAveragePlus<double> avgOutput(5);

// PID parameters definitions
double input;         // freq is input
double output = 120;  // output is PWM duty cycle

double kp_warm = 0;
double ki_warm = 0;
double kd_warm = 0;

double kp_cold = 0;
double ki_cold = 0;
double kd_cold = 0;

double setpoint = WARM_SP;

// encoder function initialization
void initializeEncoder();
void IRAM_ATTR encoder_callback();

uint8_t currentState;
uint8_t previousState;
volatile uint16_t KPcounter4x;
volatile uint16_t KIcounter4x;
volatile uint16_t KDcounter4x;
volatile uint16_t KPcounter;
volatile uint16_t KIcounter;
volatile uint16_t KDcounter;
//uint16_t DRAM_ATTR KPcounter = 2.40; // remove volatile to see if this fixes the initialization problem (it did not)
//uint16_t DRAM_ATTR KIcounter = 0.95;
//uint16_t DRAM_ATTR KDcounter = 0;

// PID coefficients that can be changed by the rotary encoder
double KP_increment;
double KI_increment;
double KD_increment;

// keep track of current encoder mode
// initialized to KP mode for adjusting the P term first
int currentMode = KP;

// mode button debounce
double lastMillis = millis();

//=========create PID instance===========
PID idlePID(&input, &output, &setpoint, kp_warm, ki_warm, kd_warm, REVERSE);

//==============Functions================
// Interrupt
void IRAM_ATTR handleRPMInterrupt(){
  uint64_t TempVal = timerRead(timer);            // value of timer at interrupt
  PeriodCount = TempVal - StartValue;             // period count between rising edges
  StartValue = TempVal;                           // puts latest reading as start for next calculation
}

//Input signal logic

bool TPS_closed(){
  return digitalRead(TPS_PIN) == LOW;
}

bool TEMP_cold(){
  return digitalRead(TEMP_PIN) != LOW;
}

bool ACBTN_pressed(){
  return digitalRead(ACBTN_PIN) == LOW;
}

bool COMPRESSOR_isrunning(){
  return digitalRead(COMPRESSOR_PIN) == LOW;
}

bool FF_Window(){
  if (freq < (double) idlePID.GetSetpoint() + FFTHRESH_HI && freq > (double) idlePID.GetSetpoint() + FFTHRESH_LO){
    return true;
  }
  return false;
}

double interpolate(int cold, int warm, double duration){
  if(!is_interpolating){
    start_time = millis();
    is_interpolating = true;
  }

  double current_time = millis();
  double elapsed_time = current_time - start_time;

  if(elapsed_time < duration){
    double progress = elapsed_time / duration;
    return cold + (warm - cold) * progress;
  }
  else{
    return warm;
  }
}

//================ISR's==================
void IRAM_ATTR Mode_ISR(){
  if (millis() - lastMillis > DEBOUNCE_WINDOW){
    currentMode = (currentMode + 1) % 3;
  }
  lastMillis = millis();
}

void setup(){
  Serial.begin(115200);

  // rotary encoder setup
  initializeEncoder();

  // ==Frequency counter interrupt setup==
  pinMode(interruptPin, INPUT_PULLUP);                                // sets pin as input in the pull up configuration
  
  attachInterrupt(interruptPin, handleRPMInterrupt, FALLING);         // attaches pin to interrupt on Falling Edge
  timer = timerBegin(0, 2, true);                                     // configure timer
  // 0 = first timer
  // 2 is prescaler so 80 MHZ divided by 2 = 40 MHZ signal
  // true - counts up
  timerStart(timer);                                                  // starts the timer

  // =============PID setup===============
  ledcAttachPin(OUTPUT_PIN, PWM1_Ch);                                 // use ledc instead of pinMode so that output frequency is settable on ESP32
  ledcSetup(PWM1_Ch, PWM1_Freq, PWM1_Res);
  

  // Change maximum value of PID output capability
  idlePID.SetOutputLimits(0, 190);

  // set how long in milliseconds the time is between PID outputs
  idlePID.SetSampleTime(SAMPLE_TIME);

  // working PID numbers
  kp_warm = 1.94;
  ki_warm = 0.50;
  kd_warm = 0;

  kp_cold = 0.70;
  ki_cold = 0.50;
  kd_cold = 0;

  // Log File Information Header
  #ifdef CSV_PRINTS
  Serial.println("CSV HEADER:");
  Serial.println();
  Serial.println("FF,KP,KI,KD,TEMP_PIN,Input Frequency,Setpoint,PWMout,");
  #endif

  // Turn on PID
  idlePID.SetMode(AUTOMATIC);

  // Set PID values
  idlePID.SetTunings(kp_cold, ki_cold, kd_cold);

  // Setup for input pins
  pinMode(TPS_PIN, INPUT);
  pinMode(TEMP_PIN, INPUT);
  pinMode(ACBTN_PIN, INPUT);
  pinMode(COMPRESSOR_PIN, INPUT);

  // ==encoder mode switch pin interrupt setup==
  pinMode(MODE_PIN, INPUT_PULLUP);
  attachInterrupt(MODE_PIN, Mode_ISR, RISING);
}

void loop(){
// calculate frequency
  freq = 40000000.00 / PeriodCount;

  #ifdef BASE_LOOP_DEBUG_PRINTS
  Serial.print("Mode: ");
  Serial.print(currentMode);
  Serial.print(", ");
  Serial.print("KP = ");
  Serial.print(idlePID.GetKp());
  Serial.print(", ");
  Serial.print("KI = ");
  Serial.print(idlePID.GetKi());
  Serial.print(", ");
  Serial.print("KD = ");
  Serial.print(idlePID.GetKd());
  Serial.print(", ");
  // Serial.print("ACBTN_PIN: ");
  // Serial.print(digitalRead(ACBTN_PIN));
  // Serial.print(", ");
  // Serial.print("COMPRESSOR_PIN: ");
  // Serial.print(digitalRead(COMPRESSOR_PIN));
  // Serial.print(", ");
  Serial.print("TEMP_PIN: ");
  Serial.print(digitalRead(TEMP_PIN));
  Serial.print(", ");
  Serial.print("inputFreq: ");
  Serial.print(input);
  Serial.print(", ");
  Serial.print("GetsStpoint(): ");
  Serial.print(idlePID.GetSetpoint());
  Serial.print(", ");
  Serial.print("PWMout: ");
  Serial.println(output);
  #endif

  #ifdef CSV_PRINTS
  Serial.print(0);
  Serial.print(",");
  Serial.print(idlePID.GetKp());
  Serial.print(",");
  Serial.print(idlePID.GetKi());
  Serial.print(",");
  Serial.print(idlePID.GetKd());
  Serial.print(",");
  Serial.print(digitalRead(TEMP_PIN));
  Serial.print(",");
  Serial.print(freq);
  Serial.print(",");
  Serial.print(idlePID.GetSetpoint());
  Serial.print(",");
  Serial.print(output);
  Serial.println(",");
  #endif

  #ifdef PID_COLD_LIVE_EDIT
  idlePID.SetTunings(KP_increment, KI_increment, KD_increment, P_ON_M);
  #endif


  if(TPS_closed()){

    // Manual Feed Forward Code
    if(FF_Window()){
      ffmillis = millis();
      while(millis() - ffmillis <= FFDURATION){
        // in ~1000 ms the engine will be at the idle setpoint
        idlePID.SetMode(MANUAL);
        if(TEMP_cold()){
          // enigne temperature is cold
          output = 100; // not a working value, cold start is not stable
        }
        else{
          // enigne temperature is warm
          output = 130;
        }
        
        #ifdef FF_DEBUG_PRINTS
        Serial.print("Catching Idle");
        Serial.print(", ");
        Serial.print("Setpoint: ");
        Serial.print(idlePID.GetSetpoint());
        Serial.print(", ");
        Serial.print("inputFreq: ");
        Serial.print(input);
        Serial.print(", ");
        Serial.print("PWMout: ");
        Serial.println(output);
        #endif

        #ifdef CSV_PRINTS
        Serial.print(1);
        Serial.print(",");
        Serial.print(idlePID.GetKp());
        Serial.print(",");
        Serial.print(idlePID.GetKi());
        Serial.print(",");
        Serial.print(idlePID.GetKd());
        Serial.print(",");
        Serial.print(digitalRead(TEMP_PIN));
        Serial.print(",");
        Serial.print(freq);
        Serial.print(",");
        Serial.print(idlePID.GetSetpoint());
        Serial.print(",");
        Serial.print(output);
        Serial.println(",");
        #endif

        ledcWrite(PWM1_Ch, output);
      }
    }

    // PID Loop
    else if(freq < 85 && freq > 5){
      idlePID.SetMode(AUTOMATIC); // set mode to auto for bumpless transfer (I don't think this works as the documentation describes)
      // moving average applied to input
      avgInput.push(freq);
      input = avgInput.get();
      
      if(idlePID.Compute()){ // prevent nan or inf values from being sent to the valve

        #ifdef PID_WARM_LIVE_EDIT
        idlePID.SetTunings(KP_increment, KI_increment, KD_increment);
        #endif

        if(millis() - lastTempChangeTime > TEMP_DEBOUNCE){
          if(temp_warm_triggered == TEMP_cold()){
            temp_warm_triggered = !TEMP_cold();
            lastTempChangeTime = millis();

            if(TEMP_cold()){
              is_interpolating = false;

              idlePID.SetTunings(kp_cold, ki_cold, kd_cold);
            }
            else{
              idlePID.SetTunings(kp_warm, ki_warm, kd_warm);
            }
          }
        }
        
        if(temp_warm_triggered){
          setpoint = interpolate(COLD_SP, WARM_SP, INTERPOLATION_DURATION);
        }
        else{
          setpoint = COLD_SP;
        }
                
        // movinng average applied to output
        avgOutput.push(output);
        ledcWrite(PWM1_Ch, avgOutput.get());

        // remove moving average from output
        // ledcWrite(PWM1_Ch, output);

        // Uncomment to tune
        #ifdef INSIDE_PID_DEBUG_PRINTS
        Serial.print("Mode: ");
        Serial.print(currentMode);
        Serial.print(", ");
        Serial.print("KP = ");
        Serial.print(idlePID.GetKp());
        Serial.print(", ");
        Serial.print("KI = ");
        Serial.print(idlePID.GetKi());
        Serial.print(", ");
        Serial.print("KD = ");
        Serial.print(idlePID.GetKd());
        Serial.print(", ");
        Serial.print("Setpoint: ");
        Serial.print(idlePID.GetSetpoint());
        Serial.print(", ");
        Serial.print("inputFreq: ");
        Serial.print(input);
        Serial.print(", ");
        Serial.print("PWMout: ");
        Serial.println(output);
        #endif
      }
    }
  }
  else{
    idlePID.SetMode(MANUAL); // set mode to manual so PID stops
    output = 140;
    ledcWrite(PWM1_Ch, output); // set valve position to static value when the throttle is pressed
  }
}

// =================================rotary encoder stuff===========================================
/**
 * Initializes the current and previous state of the encoder upon
 * reseting the system. Also, sets up the interrupt handler for channelA.
 **/
void initializeEncoder() {
    // Initialize the pins
    pinMode(channelA, INPUT_PULLUP); // esp32
    pinMode(channelB, INPUT_PULLUP); // esp32
    
    // Assign the callback function to both rising and falling edges of both channels
    attachInterrupt(digitalPinToInterrupt(channelA), encoder_callback, CHANGE);
    attachInterrupt(digitalPinToInterrupt(channelB), encoder_callback, CHANGE);
    
    // Don't really need to read the initial state for the encoder.  It should be 0x03
    // since both channels of the rotary encoder are an 'open circuit' when 
    // the rotary encoder sits in an detent. This means the value of the pin will be
    // the default values ... the pull ups.
    int chanA_state = digitalRead(channelA);  // read the value of the channelA pin
    int chanB_state = digitalRead(channelB);  // read the value of the channelB pin
    currentState = previousState = (chanA_state << 1) | chanB_state; // store state
    
    // Initialize the counter4x's
    KPcounter4x = 0;
    KIcounter4x = 0;
    KDcounter4x = 0;
    
    #ifdef DEBUG_VERIFY_INIT_STATE
    Serial.printf("Initial State = %x\r\n", currentState);
    #endif
}



// Encoder datasheet squarewave is inverted at mbed. Low in datasheet is open
// circuit so the mbed PullUps go into effect and produce '1' at the pin. 
// High on the datasheet is closed circuit so the encoder grounds the pin down 
// and produces a '0' at the pin.
// Clockwise sequence:         11, 01, 00, 10
//                              3   1   0   2
// Counter clockwise sequence: 11, 10, 00, 01
//                              3   2   0   1
void IRAM_ATTR encoder_callback() {
    uint8_t delta = 0;
    uint8_t chanA_state = digitalRead(channelA);  // read the value of the channelA pin
    uint8_t chanB_state = digitalRead(channelB);  // read the value of the channelB pin
    currentState = (chanA_state << 1) | chanB_state;  // get new state
    
    #ifdef DEBUG_PRINT_STATES
    Serial.printf("states: %i, %i\r\n", previousState, currentState);
    #endif
    
    // first condition verifies that only a single bit has changed (gray code!)
    // second condition verifies that we have a new state
    if (((currentState ^ previousState) != 0x3) && (currentState != previousState)) {
        // (bit_0 of previousState) ^ (bit_1 of currentState) indicates direction
        // delta = 1 if clockwise rotation
        // delta = 0 if counterclockwise rotation
        delta = (previousState & 0x1) ^ ((currentState & 0x2) >> 1);

        // Since this interrupt is called 4x per detent, the counter4x 
        // value will increment by ~4 with each click of the shaft.
        // This secondary counter variable will produce a consecutive count.
        switch(currentMode){
          case KP:
            KPcounter4x += (delta == 0) ? -1 : 1;
            KPcounter = KPcounter4x >> 2;
            break;
          case KI:
            KIcounter4x += (delta == 0) ? -1 : 1;
            KIcounter = KIcounter4x >> 2;
            break;
          case KD:
            KDcounter4x += (delta == 0) ? -1 : 1;
            KDcounter = KDcounter4x >> 2;
            break;
        }
        KP_increment = (double)KPcounter / 100;
        KI_increment = (double)KIcounter / 100;
        KD_increment = (double)KDcounter / 100;
    }
    
    previousState = currentState;

    #ifdef DEBUG_PRINT_DELTA
    Serial.printf("delta = %i\r\n", delta);
    #endif
    #ifdef DEBUG_PRINT_COUNTER4X
    Serial.printf("counter4x = %i\r\n", counter4x);
    #endif
}
