#include <Arduino.h>

#include <SPI.h>
#include <math.h>

// Direction flags
const bool INVERT_ROTATION_DIR = false; 
const bool INVERT_BELT_DIR = false;

// Speed and acceleration limits
const float MIN_BELT_SPEED = 90.0;    
const float MAX_BELT_SPEED = 110.0;
const float MIN_ROT_SPEED = 40.0; 
const float MAX_ROT_SPEED = 60.0;

const float MIN_LIN_ACCEL = 1.5;     
const float MAX_LIN_ACCEL = 2.5;
const float MIN_ROT_ACCEL = 0.8;
const float MAX_ROT_ACCEL = 1.2;

// Pause durations (ms)
const long MIN_PAUSE_AFTER_ROT_MS = 100;  
const long MAX_PAUSE_AFTER_ROT_MS = 200; 
const long MIN_PAUSE_AFTER_MOVE_MS = 100;  
const long MAX_PAUSE_AFTER_MOVE_MS = 20000; 

// Spline movement and workspace boundaries
const float MIN_WAVE_AMP = -0.03; 
const float MAX_WAVE_AMP = 0.03;
const int MIN_WAVE_COUNT = 1;
const int MAX_WAVE_COUNT = 2;

const float MIN_X = 0.0; 
const float MAX_X = 1920.0;
const float MIN_Y = 0.0;
const float MAX_Y = 1080.0;

// Hardware and kinematics properties
const float STEPS_PER_REV = 1600.0; 
const float ROTATION_GEAR_RATIO = 3.0;      
const float PULLEY_TEETH = 26.0;     
const float TOOTH_PITCH = 2.0;        
const float MOUSE_DPI = 1300.0;       

// Calibration intervals
const int MIN_MOVES_BEFORE_CALIB = 5;
const int MAX_MOVES_BEFORE_CALIB = 15;

// Pin definitions for CNC Shield V3
#define MOTOR_ROT_STEP  2  
#define MOTOR_ROT_DIR   5  
#define MOTOR_BELT_STEP 4  
#define MOTOR_BELT_DIR  7  
#define EN_PIN          8  

// Timer interrupt settings
#define TIMER_FREQUENCY 20000 
#define TICKS_PER_FRAME 400   

struct Command {
  int16_t beltSteps;
  int16_t rotSteps;
};

// Command buffer configuration
#define BUFFER_SIZE 100 
Command buffer[BUFFER_SIZE];
volatile uint8_t bufferHead = 0; 
volatile uint8_t bufferTail = 0;  

// Stepper state variables used in ISR
volatile int tickCounter = TICKS_PER_FRAME; 
volatile int currentBeltSteps = 0;
volatile int currentRotSteps = 0;
volatile long beltAccumulator = 0;
volatile long rotAccumulator = 0;
volatile bool isMoving = false; 

// Precalculated kinematics coefficients
const float RAD_PER_ROT_STEP = (2.0 * PI) / (STEPS_PER_REV * ROTATION_GEAR_RATIO);
const float MM_PER_INCH = 25.4;
const float MM_PER_PIXEL = MM_PER_INCH / MOUSE_DPI; 
const float MM_PER_BELT_STEP = (PULLEY_TEETH * TOOTH_PITCH) / STEPS_PER_REV;
const float STEPS_PER_PIXEL = MM_PER_PIXEL / MM_PER_BELT_STEP;
const float MS_PER_FRAME = (1000.0 * TICKS_PER_FRAME) / TIMER_FREQUENCY;

// Current virtual machine state
float currX = 0.0;           
float currY = 0.0;         
float currAngle = -PI / 2.0; 
int movesUntilCalib = 0; 

void setup() {
  randomSeed(analogRead(A0)); 

  pinMode(MOTOR_BELT_STEP, OUTPUT); 
  pinMode(MOTOR_BELT_DIR, OUTPUT);
  pinMode(MOTOR_ROT_STEP, OUTPUT); 
  pinMode(MOTOR_ROT_DIR, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW); 

  // Setup Timer1 for hardware interrupts (CTC mode)
  noInterrupts(); 
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  OCR1A = 799; 
  TCCR1B |= (1 << WGM12) | (1 << CS10);  
  TIMSK1 |= (1 << OCIE1A); 
  interrupts();

  delay(1000);
}

// Push a new motion frame into the ring buffer
void pushFrame(int16_t belt, int16_t rot) {
  uint8_t nextHead = (bufferHead + 1) % BUFFER_SIZE;
  
  while (nextHead == bufferTail) {
    delayMicroseconds(100); 
  }
  
  buffer[bufferHead].beltSteps = belt;
  buffer[bufferHead].rotSteps = rot;
  bufferHead = nextHead;

  // Update virtual coordinates based on movement
  currAngle += rot * RAD_PER_ROT_STEP;
  float pixelDisplacement = (float)belt / STEPS_PER_PIXEL; 
  currX += pixelDisplacement * cos(currAngle);
  currY += pixelDisplacement * sin(currAngle);
}

// Generate empty frames to create a pause
void insertPause(long ms) {
  int frames = round(ms / MS_PER_FRAME);
  for(int i = 0; i < frames; i++) {
    pushFrame(0, 0);
  }
}

float randomFloat(float minVal, float maxVal) {
  return minVal + (float)random(0, 1000) / 1000.0 * (maxVal - minVal);
}

// Generate a rotational profile with acceleration/deceleration
void generateRotation(long stepAngle, float maxVel, float accel) {
  long stepsRemaining = abs(stepAngle);
  if (stepsRemaining == 0) return;
  
  int dirMultiplier = (stepAngle > 0) ? 1 : -1;
  float currentVel = 0;

  while (stepsRemaining > 0) {
    float brakingDist = (currentVel * currentVel) / (2.0 * accel);
    
    if (stepsRemaining <= brakingDist && currentVel > 1.0) {
      currentVel -= accel;
    } else if (currentVel < maxVel) {
      currentVel += accel;
    }

    int steps = round(currentVel);
    if (steps < 1) steps = 1; 
    if (steps > stepsRemaining) steps = stepsRemaining;
    
    pushFrame(0, steps * dirMultiplier);
    stepsRemaining -= steps;
  }
}

// Generate a linear movement combined with a sine wave rotation (spline)
void generateSpline(long stepLength, int distPixels, float maxRotAmp, int waveCount, float maxVel, float accel) {
  long stepsRemaining = abs(stepLength);
  if (stepsRemaining == 0) return;
  
  int dirMultiplier = (stepLength > 0) ? 1 : -1;
  float currentVel = 0;
  long totalSteps = stepsRemaining;

  while (stepsRemaining > 0) {
    float brakingDist = (currentVel * currentVel) / (2.0 * accel);
    
    if (stepsRemaining <= brakingDist && currentVel > 1.0) {
      currentVel -= accel;
    } else if (currentVel < maxVel) {
      currentVel += accel;
    }

    int beltSteps = round(currentVel);
    if (beltSteps < 1) beltSteps = 1; 
    if (beltSteps > stepsRemaining) beltSteps = stepsRemaining;

    // Apply sine wave offset based on movement progress
    float progress = 1.0 - ((float)stepsRemaining / (float)totalSteps);
    int rotSteps = round(maxRotAmp * distPixels * sin(progress * waveCount * PI));

    pushFrame(beltSteps * dirMultiplier, rotSteps);
    stepsRemaining -= beltSteps;
  }
}

// Move to a random corner to reset physical position
void performCalibration() {
  int corner = random(0, 4);
  float targetX, targetY, newX, newY;

  // Determine target coordinates far outside the boundaries to ensure hitting the physical limit
  switch(corner) {
    case 0: 
      targetX = -4000.0; targetY = -4000.0;
      newX = 0.0; newY = 0.0;
      break;
    case 1: 
      targetX = MAX_X + 4000.0; targetY = -4000.0;
      newX = MAX_X; newY = 0.0;
      break;
    case 2: 
      targetX = -4000.0; targetY = MAX_Y + 4000.0;
      newX = 0.0; newY = MAX_Y;
      break;
    case 3: 
      targetX = MAX_X + 4000.0; targetY = MAX_Y + 4000.0;
      newX = MAX_X; newY = MAX_Y;
      break;
  }

  // Calculate trajectory and angles
  float dx = targetX - currX;
  float dy = targetY - currY;
  float targetAngle = atan2(dy, dx);
  float deltaAngle = targetAngle - currAngle;
  
  while (deltaAngle > PI) deltaAngle -= 2.0 * PI;
  while (deltaAngle < -PI) deltaAngle += 2.0 * PI;

  // Execute fast rotation towards corner
  long rotSteps = round(deltaAngle / RAD_PER_ROT_STEP);
  generateRotation(rotSteps, MAX_ROT_SPEED, MAX_ROT_ACCEL);
  insertPause(200);

  // Execute fast linear motion into the corner
  float distPixels = sqrt(dx * dx + dy * dy);
  long beltSteps = round(distPixels * STEPS_PER_PIXEL);
  generateSpline(beltSteps, distPixels, 0.0, 0, MAX_BELT_SPEED, MAX_LIN_ACCEL);
  
  insertPause(1000); 

  // Reset coordinates to match the physical corner
  currX = newX;
  currY = newY;
}

void loop() {
  // Handle periodic calibration
  if (movesUntilCalib <= 0) {
    performCalibration();
    movesUntilCalib = random(MIN_MOVES_BEFORE_CALIB, MAX_MOVES_BEFORE_CALIB + 1); 
  }

  // Generate random target within workspace
  float targetX = random(MIN_X, MAX_X);
  float targetY = random(MIN_Y, MAX_Y);

  float dx = targetX - currX;
  float dy = targetY - currY;
  float targetAngle = atan2(dy, dx);
  float deltaAngle = targetAngle - currAngle;
  
  while (deltaAngle > PI) deltaAngle -= 2.0 * PI;
  while (deltaAngle < -PI) deltaAngle += 2.0 * PI;

  float distPixels = sqrt(dx * dx + dy * dy);

  // Optimize path by allowing backward movement
  if (deltaAngle > PI / 2.0) {
    deltaAngle -= PI;
    distPixels = -distPixels; 
  } else if (deltaAngle < -PI / 2.0) {
    deltaAngle += PI;
    distPixels = -distPixels; 
  }

  // Randomize dynamic parameters for this move
  float currentRotVel = randomFloat(MIN_ROT_SPEED, MAX_ROT_SPEED);
  float currentRotAccel = randomFloat(MIN_ROT_ACCEL, MAX_ROT_ACCEL);
  float currentBeltVel = randomFloat(MIN_BELT_SPEED, MAX_BELT_SPEED);
  float currentLinAccel = randomFloat(MIN_LIN_ACCEL, MAX_LIN_ACCEL);

  // Execute rotation
  long rotSteps = round(deltaAngle / RAD_PER_ROT_STEP);
  generateRotation(rotSteps, currentRotVel, currentRotAccel);
  insertPause(random(MIN_PAUSE_AFTER_ROT_MS, MAX_PAUSE_AFTER_ROT_MS + 1));

  // Execute linear movement
  long beltSteps = round(distPixels * STEPS_PER_PIXEL);
  float waveAmp = randomFloat(MIN_WAVE_AMP, MAX_WAVE_AMP);
  int countAmp = random(MIN_WAVE_COUNT, MAX_WAVE_COUNT + 1);
  generateSpline(beltSteps, distPixels, waveAmp, countAmp, currentBeltVel, currentLinAccel);
  insertPause(random(MIN_PAUSE_AFTER_MOVE_MS, MAX_PAUSE_AFTER_MOVE_MS));

  movesUntilCalib--;
}

// Timer1 Interrupt Service Routine (handles DDA stepping algorithm)
ISR(TIMER1_COMPA_vect) {
  if (tickCounter >= TICKS_PER_FRAME) {
    tickCounter = 0;
    
    // Fetch next command from buffer if available
    if (bufferTail != bufferHead) {
      Command currentCmd = buffer[bufferTail];
      bufferTail = (bufferTail + 1) % BUFFER_SIZE; 
      
      // Setup belt direction
      bool beltDir = (currentCmd.beltSteps >= 0);
      if (INVERT_BELT_DIR) beltDir = !beltDir;
      if (beltDir) PORTD |= (1 << PORTD7);  
      else PORTD &= ~(1 << PORTD7);                        
      currentBeltSteps = abs(currentCmd.beltSteps);
      
      // Setup rotation direction
      bool rotDir = (currentCmd.rotSteps >= 0);
      if (INVERT_ROTATION_DIR) rotDir = !rotDir;
      if (rotDir) PORTD |= (1 << PORTD5);
      else PORTD &= ~(1 << PORTD5);
      currentRotSteps = abs(currentCmd.rotSteps);
      
      if (currentBeltSteps > TICKS_PER_FRAME) currentBeltSteps = TICKS_PER_FRAME;
      if (currentRotSteps > TICKS_PER_FRAME) currentRotSteps = TICKS_PER_FRAME;

      isMoving = true;
    } else {
      isMoving = false;
      currentBeltSteps = 0;
      currentRotSteps = 0;
    }
  }

  // Generate step pulses using Bresenham/DDA style accumulators
  if (isMoving) {
    bool stepBelt = false;
    bool stepRot = false;

    if (currentBeltSteps > 0) {
      beltAccumulator += currentBeltSteps;
      if (beltAccumulator >= TICKS_PER_FRAME) {
        stepBelt = true;
        beltAccumulator -= TICKS_PER_FRAME; 
      }
    }
    
    if (currentRotSteps > 0) {
      rotAccumulator += currentRotSteps;
      if (rotAccumulator >= TICKS_PER_FRAME) {
        stepRot = true;
        rotAccumulator -= TICKS_PER_FRAME;
      }
    }

    // Trigger physical steps
    if (stepBelt) PORTD |= (1 << PORTD4);
    if (stepRot) PORTD |= (1 << PORTD2);
    
    if (stepBelt || stepRot) {
      delayMicroseconds(1); 
      if (stepBelt) PORTD &= ~(1 << PORTD4);
      if (stepRot) PORTD &= ~(1 << PORTD2);
    }
  }

  tickCounter++;
}