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

#include <PID_Plus.h>
// #include <PID_v1.h>
#include <MovingAveragePlus.h>

#define PWM1_Ch    0
#define PWM1_Res   8
#define PWM1_Freq  1000

// PID stuff
#define SAMPLE_TIME 100

#define WAIT_TIME 250 //msec

#define channelA 13                              // rotary encoder input a
#define channelB 12                              // rotary encoder input b

// encoder modes
#define KP 0
#define KI 1
#define KD 2
#define KFF 3

// PID increment values
#define KP_increment 0.01
#define KI_increment 0.01
#define KD_increment 0.01
#define KFF_increment 0.01

#define MODE_PIN 14                              // pin used for button to cycle through encoder modes

// idle speed setpoints for hot and cold start scenarios
#define WARM_SP_RPM 650
#define COLD_SP_RPM 1000
// #define WARM_SP 26.0 // 600 RPM
// #define COLD_SP 33.35 // 1000 RPM

double WARM_SP = WARM_SP_RPM / 30;
double COLD_SP = COLD_SP_RPM / 30;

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
double input;         // allow for input to 
double output = 120;  // output is PWM
bool inverse = true; // tell if the PID controller should be in forward (false) or reverse (true) mode
double kp = 1.9375;
double ki = 0.5;
double kd = 0;
double kff = 0;
double setpoint = WARM_SP;
double warm_setpoint = WARM_SP;
double cold_setpoint = COLD_SP;

// encoder function initialization
void initializeEncoder();
void IRAM_ATTR encoder_callback();

uint8_t currentState;
uint8_t previousState;
volatile uint16_t KPcounter4x;
volatile uint16_t KIcounter4x;
volatile uint16_t KDcounter4x;
volatile uint16_t KFFcounter4x;
//volatile uint16_t KPcounter;
//volatile uint16_t KIcounter;
//volatile uint16_t KDcounter;
//volatile uint16_t KFFcounter;
uint16_t DRAM_ATTR KPcounter = 2.40; // remove volatile to see if this fixes the initialization problem (it did not)
uint16_t DRAM_ATTR KIcounter = 0.95;
uint16_t DRAM_ATTR KDcounter = 0;
uint16_t DRAM_ATTR KFFcounter = 0;


// PID coefficients that can be changed by the rotary encoder
// double KP_increment;
// double KI_increment;
// double KD_increment;
// double KFF_increment;

// keep track of current encoder mode
// initialized to KP mode for adjusting the P term first
int currentMode = KP;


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
    KPcounter4x = 960;
    KIcounter4x = 380;
    KDcounter4x = 0;
    KFFcounter4x = 0;
    
    #ifdef DEBUG_VERIFY_INIT_STATE
    Serial.printf("Initial State = %x\r\n", currentState);
    #endif
}

//==============Functions================
// Interrupt
void IRAM_ATTR handleRPMInterrupt(){
  uint64_t TempVal = timerRead(timer);            // value of timer at interrupt
  PeriodCount = TempVal - StartValue;             // period count between rising edges
  StartValue = TempVal;                           // puts latest reading as start for next calculation
}

void IRAM_ATTR Mode_ISR(){
  currentMode = (currentMode + 1) % 4;
}

//=========create PID instance===========
//PID idlePID(&input, &output, &setpoint, kp, ki, kd, REVERSE); // old PID library constructor
PID idlePID(&setpoint, &input, &output, inverse);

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
  

  idlePID.setProportional(2.40);
  idlePID.setIntegral(0.95);
  
  // Change maximum value of PID output capability
  idlePID.setOutputLimits(0, 255);

  idlePID.setIntegratorLimits(-200, 200);

  // set how long in milliseconds the time is between PID outputs
  idlePID.setSampleTime(SAMPLE_TIME);

  // Turn on PID
//  idlePID.SetMode(AUTOMATIC); // old setup for turning on PID
  idlePID.enableController();

  // Setup for input pins
  pinMode(TPS_PIN, INPUT);
  pinMode(TEMP_PIN, INPUT);

  // ==encoder mode switch pin interrupt setup==
  pinMode(MODE_PIN, INPUT_PULLUP);
  attachInterrupt(MODE_PIN, Mode_ISR, RISING);
}

void loop(){
// calculate frequency
  freq = 40000000.00 / PeriodCount;

  Serial.print("Mode: ");
  Serial.print(currentMode);
  Serial.print(", ");
  Serial.print("KP = ");
  Serial.print(idlePID.getKp());
  Serial.print(", ");
  Serial.print("KI = ");
  Serial.print(idlePID.getKi());
  Serial.print(", ");
  Serial.print("KD = ");
  Serial.print(idlePID.getKd());
  Serial.print(", ");
  Serial.print("KFF = ");
  Serial.print(idlePID.getKf());
  Serial.print(", ");
  Serial.print("TEMP_PIN: ");
  Serial.print(digitalRead(TEMP_PIN));
  Serial.print(", ");
//  Serial.print("TPS_PIN: ");
//  Serial.print(digitalRead(TPS_PIN));
//  Serial.print("Calculated Ki: ");
//  Serial.print(", ");
  Serial.print("inputFreq: ");
  Serial.print(idlePID.getInput());
  Serial.print(", ");
  Serial.print("setpoint: ");
  Serial.print(idlePID.getSetpoint());
  Serial.print(", ");
  Serial.print("PID Output: ");
  Serial.println(idlePID.getOutput());

  // set the tunings to match the rotary encoder values
  idlePID.setProportional(KPcounter);
  idlePID.setIntegral(KIcounter);
  idlePID.setDerivative(KDcounter);
  idlePID.setFeedForward(KFFcounter);
  
  if(digitalRead(TPS_PIN) == HIGH){
    // PID Loop
//    Serial.print((freq / 2) * 60);
//    Serial.println(" RPM"); // display actual RPM value
    if(freq < 100){
      avg.push(freq);
      input = avg.get();
      
      if(idlePID.compute()){ // prevent nan or inf values from being sent to the valve
        Serial.println("PID has computed");
        
        if(digitalRead(TEMP_PIN) != HIGH){ // if engine temperature is cold, set cold idle value
//          setpoint = COLD_SP;
          idlePID.changeSetpoint(&cold_setpoint);
          ledcWrite(PWM1_Ch, output);
        }
        else{ // if engine temperature is warm/hot, set hot idle value
//          setpoint = WARM_SP;
          idlePID.changeSetpoint(&warm_setpoint);
          ledcWrite(PWM1_Ch, output);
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
//        Serial.print("Mode: ");
//        Serial.print(currentMode);
//        Serial.print(", ");
//        Serial.print("KP = ");
//        Serial.print(KP_increment);
//        Serial.print(", ");
//        Serial.print("KI = ");
//        Serial.print(KI_increment);
//        Serial.print(", ");
//        Serial.print("KD = ");
//        Serial.print(KD_increment);
//        Serial.print(", ");
//        Serial.print("KFF = ");
//        Serial.print(KFF_increment);
//        Serial.print(", ");
//        Serial.print("TEMP_PIN: ");
//        Serial.print(digitalRead(TEMP_PIN));
//        Serial.print(", ");
//        Serial.print("inputFreq: ");
//        Serial.print(freq);
//        Serial.print(", ");
//        Serial.print("setpoint: ");
//        Serial.print(idlePID.getSetpoint());
//        Serial.print(", ");
//        Serial.print("PWMout: ");
//        Serial.println(output);
      }
    }
  }
  else{
    ledcWrite(PWM1_Ch, 120);                                          // set valve position to static value when the throttle is pressed
  }
}

// =================================rotary encoder stuff===========================================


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
            KPcounter4x += (delta == 0) ? -KP_increment : KP_increment;
            KPcounter = KPcounter4x >> 2;
            break;
          case KI:
            KIcounter4x += (delta == 0) ? -KI_increment : KI_increment;
            KIcounter = KIcounter4x >> 2;
            break;
          case KD:
            KDcounter4x += (delta == 0) ? -KD_increment : KD_increment;
            KDcounter = KDcounter4x >> 2;
            break;
          case KFF:
            KFFcounter4x += (delta == 0) ? -KFF_increment : KFF_increment;
            KFFcounter = KFFcounter4x >> 2;
            break;
        }
        // KP_increment = (double)KPcounter / 100;
        // KI_increment = (double)KIcounter / 100;
        // KD_increment = (double)KDcounter / 100;
        // KFF_increment = (double)KFFcounter / 100;
    }
    
    previousState = currentState;

    #ifdef DEBUG_PRINT_DELTA
    Serial.printf("delta = %i\r\n", delta);
    #endif
    #ifdef DEBUG_PRINT_COUNTER4X
    Serial.printf("counter4x = %i\r\n", counter4x);
    #endif
}
