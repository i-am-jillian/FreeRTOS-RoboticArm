#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_TCS34725.h>
#include <LiquidCrystal.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <atomic>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

Adafruit_PWMServoDriver pwm(0x40);
Adafruit_TCS34725 colorSensor(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);

constexpr uint8_t LCD_COLUMNS = 16;
constexpr uint8_t LCD_ROWS = 2;

//servos connections on the driver
constexpr uint8_t GRIPPER = 0;
constexpr uint8_t YAW = 1;
constexpr uint8_t PITCH_B = 2;
constexpr uint8_t PITCH_A = 3;

//calibrated values for each servo
constexpr int GRIPPER_PICKUP_CLOSED = 190;
constexpr int GRIPPER_HOME_CLOSED = 150;
constexpr int GRIPPER_OPEN = 250;
constexpr int GRIPPER_TEST_MIN = 150;
constexpr int GRIPPER_TEST_MAX = 250;
constexpr int YAW_HOME = 100;
constexpr int YAW_BASE = 305;
constexpr int YAW_GREEN = 240;
constexpr int YAW_RED = 180;
constexpr int PITCH_B_RETRACTED = 90;
constexpr int PITCH_B_BASE = 290;
constexpr int PITCH_B_GREEN = 300;
constexpr int PITCH_B_RED = 240;
constexpr int PITCH_B_BLUE = 200;
constexpr int PITCH_A_UP = 300;
constexpr int PITCH_A_DOWN = 230;

constexpr uint8_t START_BUTTON = 27;
constexpr uint8_t EMERGENCY_BUTTON = 26;

//color sensor uses the second i2c bus
constexpr uint8_t COLOR_SDA = 25;
constexpr uint8_t COLOR_SCL = 33;

//ultrasonic pins and pickup distance
constexpr bool USE_ULTRASONIC = true;
constexpr uint8_t TRIG_PIN = 5;
constexpr uint8_t ECHO_PIN = 18;
constexpr float PICKUP_MIN_CM = 2.0f;
constexpr float PICKUP_MAX_CM = 10.0f;

//color sensor only checks the color if theres enough light
constexpr uint16_t MIN_CLEAR = 100;

//need 2 matching color readings to confirm a block
//need 2 out of range distance readings to say base is clear
constexpr uint8_t STABLE_SENSOR_SAMPLES = 2;

//calibrating servos for how fast to move, pause and check sensors
constexpr unsigned long FRAME_MS = 20;//update the servo about every 20 ms while moving to make movement smooth
constexpr unsigned long SETTLE_MS = 500; //wait half a sec after finishing another move
constexpr unsigned long BASE_GRIPPER_OPEN_SETTLE_MS = 2000;//wait 2 sec after opening before extending pitch b
constexpr unsigned long BASE_EXTENSION_SETTLE_MS = 2000; //wait 2 sec after extending before grabbing the object
constexpr unsigned long FIRST_COMMAND_SETTLE_MS = 1000; //give 1 sec to reach a position after first time each servo gets a command
constexpr unsigned long RAMP_US_PER_SECOND = 400;//change the servo pulse by 400 microseconds per second
constexpr unsigned long SENSOR_POLL_MS = 100;//check the sensors every 100 ms while watching base
constexpr unsigned long COLOR_CONFIRM_WINDOW_MS = 350;//get two matching color readings within 350 ms

//turning a position number from servo tests into a pulse length
constexpr int pulseUs(int command) {
  return (1000L * (180 + command) + 90) / 180;
}

//structure for every servo move
struct Step {
  uint8_t channel; //driver channel for the servo we want to move
  int command; //what do we want that servo to do
  const char *label; //message of what the servo is doing in plain words
  unsigned long settle = SETTLE_MS;//wait half a sec after sending the servo its final position
};

void startSequence(const Step *steps, size_t count);

//get back home sequence
const Step HOME_STEPS[] = {
    {PITCH_A, PITCH_A_UP, "Raise gripper"},
    {PITCH_B, PITCH_B_RETRACTED, "Retract Pitch B"},
    {YAW, YAW_HOME, "Turn to Home (Blue yaw)"},
    {GRIPPER, GRIPPER_HOME_CLOSED, "Close gripper at Home"},
};

//the first four moves get the arm to base with the gripper open
constexpr size_t BASE_APPROACH_STEP_COUNT = 4;
constexpr size_t TURN_TO_BIN_STEP = 7;
constexpr size_t EXTEND_AT_BIN_STEP = 8;
constexpr size_t RELEASE_AT_BIN_STEP = 9;
constexpr size_t SORT_RETRACT_AFTER_DROP_STEP = 10;
constexpr size_t SORT_RETURN_HOME_STEP = 11;

//only these three moves depend on the color
struct ColorRoute {
  const char *name;
  Step turn;
  Step extend;
  Step release;
};

const ColorRoute RED_ROUTE = {
    "Red",
    {YAW, YAW_RED, "Turn to Red"},
    {PITCH_B, PITCH_B_RED, "Extend Pitch B at Red"},
    {GRIPPER, GRIPPER_OPEN, "Release object at Red"},
};
const ColorRoute GREEN_ROUTE = {
    "Green",
    {YAW, YAW_GREEN, "Turn to Green"},
    {PITCH_B, PITCH_B_GREEN, "Extend Pitch B at Green"},
    {GRIPPER, GRIPPER_OPEN, "Release object at Green"},
};
const ColorRoute BLUE_ROUTE = {
    "Blue",
    {YAW, YAW_HOME, "Turn to Blue"},
    {PITCH_B, PITCH_B_BLUE, "Extend Pitch B at Blue"},
    {GRIPPER, GRIPPER_OPEN, "Release object at Blue"},
};

//sorting fills in the three bin moves before starting a route
Step sortSteps[] = {
    {YAW, YAW_BASE, "Turn to BASE"},
    {PITCH_A, PITCH_A_DOWN, "Lower gripper at BASE"},
    {GRIPPER, GRIPPER_OPEN, "Open gripper at BASE", BASE_GRIPPER_OPEN_SETTLE_MS},
    {PITCH_B, PITCH_B_BASE, "Extend Pitch B to BASE", BASE_EXTENSION_SETTLE_MS},
    {GRIPPER, GRIPPER_PICKUP_CLOSED, "Close gripper on object"},
    {PITCH_A, PITCH_A_UP, "Raise gripper"},
    {PITCH_B, PITCH_B_RETRACTED, "Retract Pitch B for travel"},
    GREEN_ROUTE.turn,
    GREEN_ROUTE.extend,
    GREEN_ROUTE.release,
    {PITCH_B, PITCH_B_RETRACTED, "Retract Pitch B for return"},
    {YAW, YAW_HOME, "Turn to Home (Blue yaw)"},
    {GRIPPER, GRIPPER_HOME_CLOSED, "Close gripper at Home"},
};
constexpr size_t SORT_STEP_COUNT = sizeof(sortSteps) / sizeof(sortSteps[0]);
void startSort(const ColorRoute &route, size_t firstStep);
const ColorRoute *readColor(bool printReading);

//priorities defined. if two tasks are ready, the one with the bigger priority goes first.
constexpr UBaseType_t SAFETY_PRIORITY = 5; //red button stop priority
constexpr UBaseType_t MOTION_PRIORITY = 4; //moving servos priority
constexpr UBaseType_t SENSOR_PRIORITY = 3; //reads the ultrasonic and color sensor
constexpr UBaseType_t SORTING_PRIORITY = 2; //decides what the arm should do next
constexpr UBaseType_t DISPLAY_PRIORITY = 1; //updates the lcd
constexpr unsigned long INPUT_POLL_MS = 10; //checking start button and serial commands ab every 10 ms

//signals sent to the motion task
constexpr uint32_t MOVE_READY = 1 << 0; //a new servo step is in the queue
constexpr uint32_t MOVE_CANCEL = 1 << 1; //cancel the current move and hold position
constexpr uint32_t WAKE_MOTION_FOR_STOP = 1 << 2; //wake motion so it can handle the latched stop

//signals sent to the sorting task
constexpr uint32_t SORT_STARTUP = 1 << 0; //setup is done, so sorting can start
constexpr uint32_t SORT_SENSOR = 1 << 1; //a new sensor reading is in the queue
constexpr uint32_t SORT_MOVE_DONE = 1 << 2; //the servo step finished and settled
constexpr uint32_t SORT_MOVE_CANCELLED = 1 << 3; //motion confirms the move was cancelled
constexpr uint32_t SORT_MOVE_FAILED = 1 << 4; //motion couldnt send the servo command
constexpr uint32_t WAKE_SORTING_FOR_STOP = 1 << 5; //wake sorting so it can show the latched stop

//sensor sends this to the sorting
struct SensorSample {
  float distance; //how far away in cm the block is
  const ColorRoute *color;//matching color route
  unsigned long time;//when the reading started in ms
};

//last pulse sent to each servo for serial show
struct ServoPosition {
  int us[4] = {};
};
//sorting sends this to the lcd task
struct DisplayText {
  char status[LCD_COLUMNS + 1];//top row
  char detail[LCD_COLUMNS + 1];//bottom row
};

//how servo move ended:
enum class MoveResult { Done, //finished the move
  Cancelled, //stopped the move and held the last position command
  Failed, //couldnt send a command to the driver
  Emergency }; //pressed the red button

//why sorting asked motion to cancel
enum class CancelReason { None, //no cancellation
  SerialStop, //typed stop on the monitor
  NextBlock }; //a block is ready so cancel the move toward home

//function declarations for the types above
bool writePulse(uint8_t channel, int pulse, ServoPosition &position);
MoveResult waitDuringMove(unsigned long ms);
MoveResult moveOneStep(const Step &step, ServoPosition &position);
void requestMotionCancel(CancelReason reason);
void applySensorSample(const SensorSample &sample);

//which queue to send or to read from
QueueHandle_t motorQueue = nullptr; //sorting sends a servo step to motion
QueueHandle_t sensorQueue = nullptr; //sensor sends its latest reading to sorting
QueueHandle_t positionQueue = nullptr; //motion shares the last pulse sent to each servo
QueueHandle_t displayQueue = nullptr;//sorting sends screen text to the lcd task
//which task to notify
TaskHandle_t safetyHandle = nullptr;//the stop interrupt wakes safety
TaskHandle_t motionHandle = nullptr;//wake motion for a new step or a stop
TaskHandle_t sensorHandle = nullptr;//request a reading with the serial color command
TaskHandle_t sortingHandle = nullptr;//wake sorting when a sensor reading or motion reply arrives

std::atomic<bool> emergencyRequested{false}; //safety turns this on when stop is latched
std::atomic<bool> stopEdgeSeen{false};//remember a stop press, even during setup
std::atomic<bool> safetyCanWake{false};//true once the interrupt can safely wake safety
std::atomic<bool> watchBase{false};//sorting tells sensor when to check base
bool colorReady = false;//true once setup connects to the color sensor
double pwmTickUs = 0;//how many microseconds one servo driver tick lasts

//sorting keeps track of this state and sends updates to the other tasks.
Step gripperTest = {GRIPPER, GRIPPER_OPEN, "Test gripper"};
const Step *sequence = nullptr; //list of moves we are running, empty when idle
size_t stepIndex = 0;//which move we are on
size_t stepCount = 0;//how many moves are in this list
CancelReason cancelReason = CancelReason::None;//why we asked motion to cancel

//where the arm is when it has no move to run
enum ArmLocation { AWAY, AT_HOME, AT_BASE };
ArmLocation armLocation = AWAY;
bool motionWriteFailed = false;//a command to the servo driver failed
bool automatic = false;//automatic sorting is enabled
bool objectLatched = false;//already accepted a block, so wait for base to clear
bool lastStart = false;//was start pressed the last time we checked?

const ColorRoute *candidate = nullptr;//color we are still checking
const ColorRoute *pendingColor = nullptr;//confirmed color of the next block waiting at base
const ColorRoute *sortingColor = nullptr;//color of the block were sorting now
uint8_t colorSamples = 0;//how many readings matched the candidate color
uint8_t emptySamples = 0;//how many readings in a row said base was clear
unsigned long candidateSeenAt = 0;//when we last saw the candidate color
float lastAutoDistanceCm = 0.0f;//latest distance reading in auto mode
const char *autoStatus = "waiting for sensor readings";

//read one serial monitor command at a time
char line[24]; //room for 23 characters plus the end marker
size_t used = 0; //how many characters we have saved so far
bool overflow = false;//the command was too long

//runs as soon as the red stop button triggers an interrupt
void ARDUINO_ISR_ATTR wakeSafety() {
  stopEdgeSeen.store(true);//remember the press, even during setup
  if (!safetyCanWake.load()) return;//wait until setup has created the tasks

  BaseType_t higherTaskWoken = pdFALSE;
  vTaskNotifyGiveFromISR(safetyHandle, &higherTaskWoken);//wake safety
  if (higherTaskWoken == pdTRUE) portYIELD_FROM_ISR();//let safety run right away
}

void safetyTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);//sleep until stop wakes
    if (emergencyRequested.exchange(true)) continue;//latch stop and skip repeat presses

    xTaskNotify(motionHandle, WAKE_MOTION_FOR_STOP, eSetBits);//tell motion to shut off servo signals
    xTaskNotify(sortingHandle, WAKE_SORTING_FOR_STOP, eSetBits);//tell sorting to stop sending moves
  }
}
//disable all channels on the driver at startup or if emergency stopped is pressed
bool disableOutputs() {
  bool allOff = true;
  for (uint8_t channel = 0; channel < 16; ++channel) {
    if (pwm.setPWM(channel, 0, 4096) != 0) allOff = false;
  }
  return allOff;
}
//send a pulse to one servo if stop is clear, then save it if the write worked
bool writePulse(uint8_t channel, int pulse, ServoPosition &position) {
  if (emergencyRequested.load()) return false; //skip the write if stop is latched

  const uint16_t ticks = static_cast<uint16_t>(pulse / pwmTickUs); //convert microseconds to driver ticks
  if (pwm.setPWM(channel, 0, ticks) != 0) return false; //the driver write failed

  position.us[channel] = pulse;//save the pulse we just sent
  xQueueOverwrite(positionQueue, &position);
  return true;
}

MoveResult waitDuringMove(unsigned long ms) {
  uint32_t signals = 0;

  //sleep for up to ms milliseconds, or wake up early if a notification arrives
  //convert ms to freertos ticks and add one tick for rounding
  //uint32_max clears all the notification bits after we read them
  xTaskNotifyWait(0, UINT32_MAX, &signals, pdMS_TO_TICKS(ms) + 1);

  //check emergency stop first in case both signals came in together
  if (emergencyRequested.load()) return MoveResult::Emergency;
  if (signals & MOVE_CANCEL) return MoveResult::Cancelled;
  return MoveResult::Done; //this wait finished, so the move can continue
}

MoveResult moveOneStep(const Step &step, ServoPosition &position) {
  const int from = position.us[step.channel];//last pulse we sent to this servo
  const int target = pulseUs(step.command);//pulse we want to reach

  //zero if servo hasnt received a command since startup
  //send the target directly and give the servo extra time to get there
  if (from == 0) {
    if (!writePulse(step.channel, target, position)) return MoveResult::Failed;
    return waitDuringMove(FIRST_COMMAND_SETTLE_MS);
  }

  const long change = target - from;
  const unsigned long duration = 1000UL * abs(change)/RAMP_US_PER_SECOND;
  const unsigned long started = millis();
  unsigned long elapsed = 0;

  while (elapsed < duration) {
    //wait until the next update, or just wait out the remaining time
    const unsigned long remaining = duration - elapsed;
    const MoveResult wait = waitDuringMove(remaining < FRAME_MS ? remaining : FRAME_MS);
    if (wait != MoveResult::Done) return wait;

    elapsed = millis() - started;
    if (elapsed >= duration) break; //send the exact target after the loop

    //move the pulse partway from start to target
    //halfway through the time means halfway between the two pulse values
    const int pulse = from + change * static_cast<long>(elapsed) / static_cast<long>(duration);
    if (!writePulse(step.channel, pulse, position)) return MoveResult::Failed;
  }

  //send the exact target if we havent already sent it
  if (position.us[step.channel] != target && !writePulse(step.channel, target, position)) {
    return MoveResult::Failed;
  }

  //give the servo time to settle before telling sorting the step is done
  return waitDuringMove(step.settle);
}

//run servo steps and tell sorting how each one ended
void motionTask(void *) {
  //start with zero saved for each servo pulse
  ServoPosition position;
  xQueueOverwrite(positionQueue, &position);
  for (;;) {
    uint32_t signals = 0;
    //sleep until sorting sends a move or a stop wakes us up
    xTaskNotifyWait(0, UINT32_MAX, &signals, portMAX_DELAY);
    if (emergencyRequested.load()) break;

    Step step;
    MoveResult result;
    //handle a cancel before taking anything out of the queue
    if (signals & MOVE_CANCEL) {
      result = MoveResult::Cancelled;
    } else if ((signals & MOVE_READY) && xQueueReceive(motorQueue, &step, 0) == pdTRUE) {
      result = moveOneStep(step, position);
    } else {
      continue;
    }

    if (emergencyRequested.load()) break;
    //tell sorting whether the step finished, was cancelled, or failed
    uint32_t reply = SORT_MOVE_DONE;
    if (result == MoveResult::Cancelled) {
      xQueueReset(motorQueue);
      reply = SORT_MOVE_CANCELLED;
    } else if (result == MoveResult::Failed) {
      reply = SORT_MOVE_FAILED;
    }
    xTaskNotify(sortingHandle, reply, eSetBits);
  }

  //emergency stop clears waiting moves and shuts off the servo signals
  xQueueReset(motorQueue);
  if (disableOutputs()) {
    Serial.println("Emergency stop latched. Servo signals off. Release Stop and reset.");
  } else {
    Serial.println("Emergency stop latched. I2C error. Cut servo power.");
  }
  //stay stopped until reset and throw away any late move commands
  for (;;) {
    uint32_t signals = 0;
    xTaskNotifyWait(0, UINT32_MAX, &signals, portMAX_DELAY);
    xQueueReset(motorQueue);
  }
}

//put the current step in the motion queue and wake motion up
void sendCurrentStep() {
  if (emergencyRequested.load()) return;
  const Step &step = sequence[stepIndex];
  //a full queue means something went wrong, so stop this route
  if (xQueueSend(motorQueue, &step, 0) != pdTRUE) {
    motionWriteFailed = true;
    sequence = nullptr;
    automatic = false;
    armLocation = AWAY;
    Serial.println("Motion queue busy. Sequence stopped.");
    return;
  }
  xTaskNotify(motionHandle, MOVE_READY, eSetBits);
  Serial.printf("%s (CH%u, %d us)\n", step.label,
                static_cast<unsigned int>(step.channel), pulseUs(step.command));
}

//save the new list of moves and send the first one
void startSequence(const Step *steps, size_t count) {
  motionWriteFailed = false;
  armLocation = AWAY;
  sequence = steps;
  stepIndex = 0;
  stepCount = count;
  sendCurrentStep();
}

//pick the bin moves and start at the right step in the list
void startSort(const ColorRoute &route, size_t firstStep) {
  sortSteps[TURN_TO_BIN_STEP] = route.turn;
  sortSteps[EXTEND_AT_BIN_STEP] = route.extend;
  sortSteps[RELEASE_AT_BIN_STEP] = route.release;
  startSequence(sortSteps + firstStep, SORT_STEP_COUNT - firstStep);
}

bool automaticSortInProgress() {
  return automatic && sequence == sortSteps;
}

//make sure the next color reading is still fresh and stop is clear
bool pendingPickupIsReady() {
  return automatic && pendingColor && millis() - candidateSeenAt <= COLOR_CONFIRM_WINDOW_MS &&
         !emergencyRequested.load();
}

//take the waiting block and start the moves for its color
bool startPendingPickup() {
  if (!pendingPickupIsReady()) return false;

  sortingColor = pendingColor;
  pendingColor = nullptr;
  //wait for base to clear before counting another block
  objectLatched = true;
  colorSamples = 0;
  if (sequence) Serial.println("Next block ready. Skipping the rest of the Home return.");
  Serial.printf("%s object detected.\n", sortingColor->name);
  startSort(*sortingColor, 0);
  return true;
}

//called when motion says a step is done
void finishStep() {
  if (!sequence) return;

  //show when the pitch b command and settle wait finish
  const Step &finished = sequence[stepIndex];
  if (finished.channel == PITCH_B) {
    Serial.printf("Pitch B command complete: %s (%d us)\n",
                  finished.label, pulseUs(finished.command));
  }

  //once pitch b is pulled back at the bin, take a waiting block before going home
  if (automaticSortInProgress() && stepIndex >= SORT_RETRACT_AFTER_DROP_STEP &&
      startPendingPickup()) return;

  //go to the next move if there is one
  if (++stepIndex < stepCount) {
    sendCurrentStep();
    return;
  }

  //save where the arm stopped so we know what moves can come next
  if (sequence == &gripperTest) {
    Serial.println("Gripper test command held. Send home before sorting.");
  } else if (sequence == sortSteps && stepCount == BASE_APPROACH_STEP_COUNT) {
    armLocation = AT_BASE;
    Serial.println("At BASE. Send green, red, or blue to sort, or home to return.");
  } else {
    armLocation = AT_HOME;
    Serial.println("At Home.");
  }
  sequence = nullptr;
}

//remember why we need to stop and only send one cancel request
void requestMotionCancel(CancelReason reason) {
  const bool alreadyCancelling = cancelReason != CancelReason::None;
  cancelReason = reason;
  if (!alreadyCancelling && !emergencyRequested.load()) {
    xTaskNotify(motionHandle, MOVE_CANCEL, eSetBits);
  }
}

//read the reply from motion before deciding what to do next
void handleMotionReply(uint32_t signals) {
  //drop the route and turn auto off if a servo command failed
  if (signals & SORT_MOVE_FAILED) {
    if (sequence) {
      Serial.printf("PCA9685 write failed on CH%u. Sequence stopped.\n",
                    static_cast<unsigned int>(sequence[stepIndex].channel));
    }
    motionWriteFailed = true;
    sequence = nullptr;
    automatic = false;
    armLocation = AWAY;
    colorSamples = 0;
  }

  //wait for motion to confirm the cancel before sending a new step
  if (signals & SORT_MOVE_CANCELLED) {
    const CancelReason reason = cancelReason;
    cancelReason = CancelReason::None;
    if (reason == CancelReason::NextBlock && sequence) {
      //keep going home if the block was removed while the arm was stopping
      if (!startPendingPickup()) sendCurrentStep();
    } else if (reason == CancelReason::SerialStop) {
      Serial.println("Stopped. Servos hold their last command.");
    }
    return;
  }

  if ((signals & SORT_MOVE_DONE) && cancelReason == CancelReason::None) finishStep();
}

//start a waiting pickup from home or cancel the move back to home
void chooseNextPickup() {
  if (cancelReason != CancelReason::None) return;
  if (armLocation == AT_HOME) {
    startPendingPickup();
  } else if (automaticSortInProgress() && stepIndex >= SORT_RETURN_HOME_STEP &&
             pendingPickupIsReady()) {
    //wait for the cancel reply before asking motion to head back to base
    requestMotionCancel(CancelReason::NextBlock);
  }
}

//run the home moves using the number of steps in the list
void goHome() {
  startSequence(HOME_STEPS, sizeof(HOME_STEPS) / sizeof(HOME_STEPS[0]));
}

//turn on auto once the color sensor is ready and stop is clear
void enableAutomatic() {
  if (emergencyRequested.load()) return;
  if (!colorReady) {
    Serial.println("Automatic sorting needs the TCS34725.");
    return;
  }
  if (automatic) {
    Serial.println("Automatic sorting is already enabled. Send show for sensor status.");
    return;
  }
  //clear old readings so auto starts fresh
  automatic = true;
  pendingColor = nullptr;
  colorSamples = emptySamples = 0;
  lastAutoDistanceCm = 0.0f;
  autoStatus = "waiting for sensor readings";
  if (armLocation != AT_HOME) goHome();
  Serial.println("Automatic Red, Green, and Blue sorting enabled.");
}

//send a short trigger pulse to the ultrasonic sensor
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  //wait up to 5 ms for the echo and use its length to get the distance
  const unsigned long duration = pulseIn(ECHO_PIN, HIGH, 5000);
  //divide by 2 because the sound travels to the block and back
  return duration * 0.0343f / 2.0f;
}

//read the light values over i2c and pick a color route
const ColorRoute *readColor(bool printReading) {
  //read all 8 bytes together, 2 bytes for each light value
  constexpr uint8_t AUTO_INCREMENT = 0x20;
  constexpr size_t RGBC_BYTES = 8;
  Wire1.beginTransmission(TCS34725_ADDRESS);
  Wire1.write(TCS34725_COMMAND_BIT | AUTO_INCREMENT | TCS34725_CDATAL);
  if (Wire1.endTransmission(false) != 0 ||
      Wire1.requestFrom(TCS34725_ADDRESS, RGBC_BYTES) != RGBC_BYTES) {
    if (printReading) Serial.println("TCS34725 read failed.");
    return nullptr;
  }
  uint16_t channels[4];
  //put the low and high bytes together to get each full number
  for (uint16_t &value : channels) {
    const uint16_t low = Wire1.read();
    const uint16_t high = Wire1.read();
    value = low | (high << 8);
  }
  const uint16_t clear = channels[0], red = channels[1], green = channels[2], blue = channels[3];

  //try the color sensor again if it keeps reading all zeros
  static uint8_t zeroReadings = 0;
  static unsigned long lastColorRetry = 0;
  const bool allZero = clear == 0 && red == 0 && green == 0 && blue == 0;
  if (!allZero) zeroReadings = 0;
  else if (zeroReadings < 2) ++zeroReadings;
  if (zeroReadings == 2 && millis() - lastColorRetry >= 2000) {
    lastColorRetry = millis();
    Serial.println("Color sensor returned all zeros. Trying to restart it.");
    if (!colorSensor.init()) Serial.println("Color sensor restart failed. Check power and wiring.");
  }
  const ColorRoute *color = nullptr;
  //only compare colors if the sensor sees enough light
  if (clear >= MIN_CLEAR) {
    if (red > 1.5f * green && red > 1.5f * blue) color = &RED_ROUTE;
    else if (green > 1.2f * red && green > 1.2f * blue) color = &GREEN_ROUTE;
    else if (blue > 1.2f * red && blue > 1.2f * green) color = &BLUE_ROUTE;
  }
  //print the raw numbers when we ask for a sensor check in serial
  if (printReading) {
    Serial.printf("R=%d G=%d B=%d clear=%d: %s\n", red, green, blue, clear,
                  color ? color->name : "Unknown");
  }
  return color;
}

//check if the block is between the min and max pickup distances
bool distanceInPickupRange(float cm) {
  return cm >= PICKUP_MIN_CM && cm <= PICKUP_MAX_CM;
}

//watch base in auto while at home or after the gripper closes on a block
bool shouldWatchBase() {
  const bool pastPickup = automaticSortInProgress() && stepIndex > BASE_APPROACH_STEP_COUNT;
  return automatic && (armLocation == AT_HOME || pastPickup);
}

//wait here until setup has created all the tasks
void sensorTask(void *) {
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    const bool watching = watchBase.load();
    //check if the serial color command asked for a reading
    const bool printReading = ulTaskNotifyTake(pdTRUE, 0) != 0;
    if (!emergencyRequested.load() && (watching || printReading)) {
      SensorSample sample = {0.0f, nullptr, millis()};
      if (USE_ULTRASONIC) {
        sample.distance = readDistanceCm();
        if (printReading) {
          if (sample.distance > 0.0f) Serial.printf("Distance: %.1f cm\n", sample.distance);
          else Serial.println("Distance: no echo.");
        }
      }
      //read color when the block is in range or when we ask for a test reading
      if (colorReady && (printReading || !USE_ULTRASONIC || distanceInPickupRange(sample.distance))) {
        sample.color = readColor(printReading);
      } else if (printReading && !colorReady) {
        Serial.println("TCS34725 unavailable.");
      }

      if (watching && watchBase.load() && !emergencyRequested.load()) {
        //share the newest reading with sorting, even if base is empty
        xQueueOverwrite(sensorQueue, &sample);
        xTaskNotify(sortingHandle, SORT_SENSOR, eSetBits);
      }
    }
    //wait for the next 100 ms check
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SENSOR_POLL_MS));
  }
}

//use the new reading to confirm a block or check if base cleared
void applySensorSample(const SensorSample &sample) {
  if (!shouldWatchBase()) return;
  //check the latest reading before keeping a block ready for pickup
  pendingColor = nullptr;
  lastAutoDistanceCm = sample.distance;
  const bool inRange = !USE_ULTRASONIC || distanceInPickupRange(sample.distance);
  const ColorRoute *color = sample.color;
  const bool empty = !inRange || (!USE_ULTRASONIC && !color);
  if (empty) {
    autoStatus = !USE_ULTRASONIC ? "waiting for a recognized color"
                 : sample.distance == 0.0f ? "no ultrasonic echo" : "distance outside pickup range";
    //after a pickup, wait for two empty readings before taking another block
    if (objectLatched && ++emptySamples >= STABLE_SENSOR_SAMPLES) {
      objectLatched = false;
      emptySamples = 0;
      Serial.println("Pickup area cleared.");
    }
    return;
  }
  emptySamples = 0;
  //skip the block we already counted while base is still occupied
  if (objectLatched) return;
  if (!color) {
    autoStatus = "object in range, color unknown";
    return;
  }
  //start counting again if the color changed or too much time passed
  if (color != candidate || sample.time - candidateSeenAt > COLOR_CONFIRM_WINDOW_MS) {
    candidate = color;
    colorSamples = 0;
  }
  candidateSeenAt = sample.time;
  autoStatus = "confirming color";
  if (colorSamples < STABLE_SENSOR_SAMPLES) ++colorSamples;
  //two matching color readings make this block ready for pickup
  if (colorSamples == STABLE_SENSOR_SAMPLES) {
    pendingColor = color;
    autoStatus = "next block ready";
  }
}
//handle the commands typed into the serial monitor
void handleCommand(const char *command) {
  if (emergencyRequested.load()) return;
  //serial stop cancels auto and holds the last servo command
  if (strcmp(command, "stop") == 0) {
    if (sequence || cancelReason != CancelReason::None) {
      armLocation = AWAY;
      sequence = nullptr;
      requestMotionCancel(CancelReason::SerialStop);
    } else {
      Serial.println("Stopped. Servos hold their last command.");
    }
    automatic = false;
    pendingColor = nullptr;
    colorSamples = 0;
  } else if (strcmp(command, "show") == 0) {
    ServoPosition position;
    //read the last servo commands and leave them in the queue
    xQueuePeek(positionQueue, &position, 0);
    Serial.printf("Commanded us: gripper=%d yaw=%d pitchB=%d pitchA=%d\n",
                  position.us[GRIPPER], position.us[YAW], position.us[PITCH_B],
                  position.us[PITCH_A]);
    const char *idleState = "Idle away from Home";
    if (armLocation == AT_HOME) idleState = "Home";
    if (armLocation == AT_BASE) idleState = "BASE";
    Serial.printf("State: %s\n", sequence ? sequence[stepIndex].label : idleState);
    if (!automatic) {
      Serial.println("Auto: off.");
    } else if (objectLatched) {
      Serial.println("Auto: waiting for pickup area to clear.");
    } else {
      Serial.printf("Auto: %s (last distance %.1f cm).\n", autoStatus, lastAutoDistanceCm);
    }
  //wait for the current move or cancel to finish before starting another command
  } else if (cancelReason != CancelReason::None) {
    Serial.println("Stopping. Wait for Motion to hold.");
  } else if (sequence) {
    Serial.println("Moving. Send stop to cancel the sequence.");
  } else if (strcmp(command, "home") == 0) {
    goHome();
  } else if (strcmp(command, "auto") == 0) {
    enableAutomatic();
  } else if (strcmp(command, "color") == 0) {
    //ask the sensor task to print a reading
    xTaskNotifyGive(sensorHandle);
  } else if (strncmp(command, "grip ", 5) == 0) {
    //read the number after grip and check if it is in range
    const char *number = command + 5;
    char *end;
    const long value = strtol(number, &end, 10);
    if (end == number || *end != '\0' ||
        value < GRIPPER_TEST_MIN || value > GRIPPER_TEST_MAX) {
      Serial.printf("Enter grip with a value from %d to %d.\n",
                    GRIPPER_TEST_MIN, GRIPPER_TEST_MAX);
    } else {
      ServoPosition position;
      xQueuePeek(positionQueue, &position, 0);
      //go home first if the gripper has never been sent a pulse
      if (position.us[GRIPPER] == 0) {
        Serial.println("Send home first and wait until it finishes.");
        return;
      }
      automatic = false;
      gripperTest.command = static_cast<int>(value);
      startSequence(&gripperTest, 1);
    }
  } else if (strcmp(command, "base") == 0) {
    if (armLocation != AT_HOME) {
      Serial.println("Send home first and wait until it finishes.");
      return;
    }
    automatic = false;
    //run the first 4 moves and leave the gripper open at base
    startSequence(sortSteps, BASE_APPROACH_STEP_COUNT);
  } else if (strcmp(command, "green") == 0 || strcmp(command, "red") == 0 ||
             strcmp(command, "blue") == 0 || strcmp(command, "run") == 0) {
    if (armLocation == AWAY) {
      Serial.println("Send home first and wait until it finishes.");
      return;
    }
    automatic = false;
    const ColorRoute *route = &GREEN_ROUTE;
    if (strcmp(command, "red") == 0) route = &RED_ROUTE;
    if (strcmp(command, "blue") == 0) route = &BLUE_ROUTE;
    //skip the approach if we are already at base
    const size_t firstStep = armLocation == AT_BASE ? BASE_APPROACH_STEP_COUNT : 0;
    startSort(*route, firstStep);
  } else {
    Serial.println("Commands: auto | home | color | base | green | red | blue | grip <value> | stop | show");
  }
}
void publishDisplay(const char *status, const char *detail) {
  static DisplayText previous = {};
  DisplayText text = {};
  //pad each line so new text covers what was already on the screen
  snprintf(text.status, sizeof(text.status), "%-*.*s", LCD_COLUMNS, LCD_COLUMNS, status);
  snprintf(text.detail, sizeof(text.detail), "%-*.*s", LCD_COLUMNS, LCD_COLUMNS, detail);
  if (strcmp(text.status, previous.status) == 0 &&
      strcmp(text.detail, previous.detail) == 0) return;

  //the queue saves a copy for the lcd task to read later
  xQueueOverwrite(displayQueue, &text);
  previous = text;
}

//set up the lcd and wait for text to come in
void displayTask(void *) {
  //lcd pins in order are rs, e, d4, d5, d6, d7
  LiquidCrystal lcd(13, 14, 16, 17, 19, 23);
  lcd.begin(LCD_COLUMNS, LCD_ROWS);
  for (;;) {
    DisplayText text;
    if (xQueueReceive(displayQueue, &text, portMAX_DELAY) == pdTRUE) {
      lcd.setCursor(0, 0);
      lcd.print(text.status);
      lcd.setCursor(0, 1);
      lcd.print(text.detail);
    }
  }
}

//pick the two lcd lines based on what the arm is doing
void updateDisplayStatus() {
  const char *status = "Ready";
  const char *detail = colorReady ? "Press Start" : "Color sensor off";
  char colorStatus[LCD_COLUMNS + 1];
  //show emergency stop first so it covers the normal status
  if (emergencyRequested.load()) {
    status = "Emergency stop";
    detail = "Release + reset";
  } else if (motionWriteFailed) {
    status = "Servo write fail";
    detail = "Check Serial";
  } else if (cancelReason == CancelReason::SerialStop) {
    status = "Stopping";
    detail = "Holding position";
  } else if (sequence) {
    status = sequence == HOME_STEPS ? "Homing" : "Moving";
    //show the next block color if one is waiting, otherwise show the current color
    if (automaticSortInProgress()) {
      if (pendingColor) snprintf(colorStatus, sizeof(colorStatus), "Next: %s", pendingColor->name);
      else snprintf(colorStatus, sizeof(colorStatus), "Sorting: %s", sortingColor->name);
      status = colorStatus;
    }
    detail = sequence[stepIndex].label;
  } else if (automatic && armLocation == AT_HOME) {
    status = "Auto at Home";
    if (objectLatched) detail = "Clear pickup";
    else if (distanceInPickupRange(lastAutoDistanceCm) || (!USE_ULTRASONIC && colorSamples > 0)) {
      detail = "Checking color";
    } else {
      detail = "Waiting for item";
    }
  } else if (armLocation == AT_BASE) {
    status = "At BASE";
    detail = "Pick a color";
  } else if (armLocation == AT_HOME) {
    status = "At Home";
  }

  publishDisplay(status, detail);
}

//read up to 32 characters at a time so sorting can keep running
void readSerialCommands() {
  for (int n = 0; !emergencyRequested.load() && n < 32 && Serial.available(); ++n) {
    const char c = Serial.read();
    //a newline ends the command, so run it and clear the buffer
    if (c == '\r' || c == '\n') {
      if (overflow) {
        Serial.println("Command too long.");
      } else if (used) {
        line[used] = '\0';
        handleCommand(line);
      }
      used = 0;
      overflow = false;
    } else if (used < sizeof(line) - 1) {
      line[used++] = c;
    } else {
      //drop a command that is too long when its newline arrives
      overflow = true;
    }
  }
}

//wait for setup, then keep track of what the arm should do next
void sortingTask(void *) {
  uint32_t signals = 0;
  do {
    xTaskNotifyWait(0, UINT32_MAX, &signals, portMAX_DELAY);
  } while (!(signals & SORT_STARTUP));
  if (!emergencyRequested.load()) {
    Serial.println("Sorter ready. Outputs off. Press Start or send auto.");
  }

  for (;;) {
    if (emergencyRequested.load()) {
      watchBase.store(false);
      updateDisplayStatus();
      //stay stopped after showing the emergency message
      vTaskSuspend(nullptr);
    }

    SensorSample sample;
    //use the latest sensor reading before choosing the next move
    if ((signals & SORT_SENSOR) && xQueueReceive(sensorQueue, &sample, 0) == pdTRUE) {
      applySensorSample(sample);
    }
    //start auto on a fresh button press when the arm is idle
    const bool start = digitalRead(START_BUTTON) == LOW;
    if (start && !lastStart && !sequence && cancelReason == CancelReason::None) {
      enableAutomatic();
    }
    lastStart = start;
    readSerialCommands();
    if (!emergencyRequested.load()) {
      //motion sends one reply per step, then sorting can pick what comes next
      handleMotionReply(signals);
      chooseNextPickup();
      watchBase.store(shouldWatchBase());
    }
    updateDisplayStatus();

    //wake on a new message or after 10 ms to check start and serial
    signals = 0;
    xTaskNotifyWait(0, UINT32_MAX, &signals, pdMS_TO_TICKS(INPUT_POLL_MS));
  }
}

//set up the two i2c buses and the ultrasonic pins
bool initializeHardware() {
  if (USE_ULTRASONIC) {
    pinMode(TRIG_PIN, OUTPUT);
    digitalWrite(TRIG_PIN, LOW);
    pinMode(ECHO_PIN, INPUT);
  }
  //servo driver uses the first i2c bus
  Wire.begin(21, 22);
  Wire.setTimeOut(50);
  if (!pwm.begin()) {
    Serial.println("PCA9685 not found at 0x40.");
    return false;
  }
  //leave the servo signals off while the rest of setup runs
  if (!disableOutputs()) {
    Serial.println("Could not switch all outputs off. Check I2C.");
    return false;
  }
  pwm.setPWMFreq(50);
  //read the driver timing so we can convert a pulse length to ticks
  const uint8_t prescale = pwm.readPrescale();
  if (prescale < 3 || prescale == 255) {
    Serial.println("PCA9685 timing read failed. Check I2C.");
    return false;
  }
  pwmTickUs = 1000000.0 * (prescale + 1) / pwm.getOscillatorFrequency();
  //color sensor uses the second i2c bus
  if (Wire1.begin(COLOR_SDA, COLOR_SCL)) {
    Wire1.setTimeOut(50);
    colorReady = colorSensor.begin(TCS34725_ADDRESS, &Wire1);
  }
  if (!colorReady) {
    Serial.printf("TCS34725 unavailable on SDA %d, SCL %d. Manual test is available.\n",
                  COLOR_SDA, COLOR_SCL);
  }
  return true;
}

//set up the hardware, queues, and tasks before starting the sorter
void setup() {
  Serial.begin(115200);
  pinMode(START_BUTTON, INPUT_PULLUP);
  pinMode(EMERGENCY_BUTTON, INPUT_PULLUP);
  const bool stopHeldAtBoot = digitalRead(EMERGENCY_BUTTON) == LOW;
  attachInterrupt(EMERGENCY_BUTTON, wakeSafety, FALLING);

  //start lcd early so it can show a setup error
  displayQueue = xQueueCreate(1, sizeof(DisplayText));
  if (!displayQueue ||
      xTaskCreatePinnedToCore(displayTask, "LCD", 3072, nullptr, DISPLAY_PRIORITY, nullptr,
                              ARDUINO_RUNNING_CORE) != pdPASS) {
    Serial.println("Could not start the LCD task.");
    return;
  }
  publishDisplay("Starting", "Checking hardware");
  if (!initializeHardware()) {
    publishDisplay("Setup error", "Check Serial");
    return;
  }

  //send one move at a time and keep only the latest sensor and servo readings
  motorQueue = xQueueCreate(1, sizeof(Step));
  sensorQueue = xQueueCreate(1, sizeof(SensorSample));
  positionQueue = xQueueCreate(1, sizeof(ServoPosition));
  //start the tasks with their priorities on the same core
  if (!motorQueue || !sensorQueue || !positionQueue ||
      xTaskCreatePinnedToCore(safetyTask, "Safety", 2048, nullptr, SAFETY_PRIORITY, &safetyHandle,
                              ARDUINO_RUNNING_CORE) != pdPASS ||
      xTaskCreatePinnedToCore(motionTask, "Motion", 4096, nullptr, MOTION_PRIORITY, &motionHandle,
                              ARDUINO_RUNNING_CORE) != pdPASS ||
      xTaskCreatePinnedToCore(sensorTask, "Sensor", 4096, nullptr, SENSOR_PRIORITY, &sensorHandle,
                              ARDUINO_RUNNING_CORE) != pdPASS ||
      xTaskCreatePinnedToCore(sortingTask, "Sorting", 4096, nullptr, SORTING_PRIORITY, &sortingHandle,
                              ARDUINO_RUNNING_CORE) != pdPASS) {
    Serial.println("Could not start the sorter tasks or queues. Outputs stay off.");
    publishDisplay("Setup error", "Check Serial");
    return;
  }

  //let the interrupt wake safety and pass along any stop press from setup
  safetyCanWake.store(true);
  if (stopHeldAtBoot || stopEdgeSeen.load() || digitalRead(EMERGENCY_BUTTON) == LOW) {
    xTaskNotifyGive(safetyHandle);
  }
  //remember the current start button state and let the tasks begin
  lastStart = digitalRead(START_BUTTON) == LOW;
  xTaskNotify(sortingHandle, SORT_STARTUP, eSetBits);
  xTaskNotifyGive(sensorHandle);
}

void loop() {
  //the freertos tasks do the work, so the arduino loop can sleep
  vTaskDelay(portMAX_DELAY);
}
