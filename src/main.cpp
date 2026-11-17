#include <Arduino.h>
#include "Lpf2Hub.h"
#include <Bounce2.h>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

// Speed supervision: stop the motor if the speedometer value deviates from the
// commanded speed for longer than SPEED_DEVIATION_TIME_MS.
// NOTE: verify on the serial monitor that the speedometer values are in the
// same range as the commanded speed (-100..100); otherwise disable it (0).
#define SPEED_SUPERVISION_ENABLED 1
#define SPEED_TOLERANCE_PERCENT   20      // allowed deviation in % of set speed
#define SPEED_SETTLE_TIME_MS      2000UL  // ignore deviation after a speed change (acceleration)
#define SPEED_DEVIATION_TIME_MS   1000UL  // deviation must persist this long

// Legoino scans 10 s for a hub; give up connecting after this time
#define CONNECT_TIMEOUT_MS        15000UL

// Minimum change of the speed value (in %) before a new command is sent (ADC noise)
#define SPEED_HYSTERESIS          2

// Sync mode: the backward running train (follower) gets the speedometer value of
// the forward running train (leader) as motor speed, so it does not push.
//   SYNC_SPEEDO_TO_MOTOR_FACTOR: converts speedometer units to motor speed (-100..100).
//     Calibrate: drive one train alone at a fixed speed and compare "Set Speed" with
//     the logged speedometer value: factor = set speed / speedometer value.
//   SYNC_FOLLOWER_PERCENT: follower runs slightly slower, so it is pulled, never pushes.
#define SYNC_SPEEDO_TO_MOTOR_FACTOR 1.0f
#define SYNC_FOLLOWER_PERCENT       90
#define SYNC_DEBUG_PRINT_MS         500UL  // interval of the leader/follower log output

#define COLOR_IDX_INVALID         0xFFu

// Per-train pin definitions
struct TRAIN_PINS {
  int potMotorPin;
  int potColorPin;
  int potSoundPin;
  int enablePin1;
  int enablePin2;
  int driveFwdPin;
  int driveBckwdPin;
  int hornPin;
  int lightOutTrain1;
  int lightOutTrain2;
  int lightOutGlobal;
};

// Define pins for both trains (as soldered on the board)
//   pots:    motor 4, color 2, sound 15   -> ADC2 pins (OK with Bluetooth, NOT usable with WiFi)
//   enable:  train1 23, train2 22
//   drive:   fwd 17, bckwd 16
//   horn:    21
//   LEDs:    train1 19, train2 18, global 5
// NOTE: GPIO 2, 5 and 15 are strapping pins (only relevant for flashing / boot log).
const TRAIN_PINS trainPins = {4, 2, 15, 23, 22, 17, 16, 21, 19, 18, 5};

// Per-train IO grouping so trains can be accessed by index (0..1)
struct TRAIN_IO {
  // Shared analog/button pins (one set shared by both logical trains)
  int potMotorPin;
  int potColorPin;
  int potSoundPin;
  int driveFwdPin;
  int driveBckwdPin;
  int hornPin;
  // Per-train enable pins + per-train LED outputs
  int enablePin[2];
  int lightOut[2];
  int lightOutGlobal;
  // Buttons: enables are per-train, other controls are shared
  Bounce2::Button enableBtn[2];
  Bounce2::Button driveFwdBtn;
  Bounce2::Button driveBckwdBtn;
  Bounce2::Button hornBtn;
};
TRAIN_IO s_ioTrains;

typedef enum
{
  TRAIN_STATE_IDLE,
  TRAIN_STATE_INIT,
  TRAIN_STATE_CONNECT,
  TRAIN_STATE_SYNC_MOVE,
  TRAIN_STATE_CONNECTED
} TRAIN_STATE;

typedef struct
{
  TRAIN_STATE eState;
  Lpf2Hub sHub;
  uint8_t u8StateEnablePin;
  uint8_t u8StateDriveFwdPin;
  uint8_t u8StateDriveBackwdPin;
  uint8_t u8StateHornPin;
  bool bShutdownRequest;
  int u16StateDrivePot;          // commanded signed speed value (-100..100)
  uint8_t u8StateColorIdx;       // last color index sent to the hub
  uint16_t u16CurrentMotorPot;
  uint16_t u16CurrentColorPot;
  uint16_t u16CurrentSoundPot;
  unsigned long u32ConnectStartMs;
  // speed supervision (measured values are written from the NimBLE task)
  volatile int i16MeasuredSpeed;
  volatile bool bMeasuredSpeedValid;
  unsigned long u32LastSpeedCmdMs;
  unsigned long u32DeviationSinceMs;
  bool bDeviationActive;
} TRAIN_DEFINE;

byte motorPort = (byte)DuploTrainHubPort::MOTOR;

static TRAIN_DEFINE s_tTrains[2];

// Blink states
typedef enum {
  BLINK_OFF = 0,
  BLINK_ON,
  BLINK_SLOW,
  BLINK_FAST
} BLINK_STATE;

// Global blink state/timers: two per-train LEDs, plus one global LED
static uint8_t g_u8BlinkStateTrain[2];
static unsigned long g_u32BlinkTimerTrain[2];
static uint8_t g_u8BlinkStateGlobal = BLINK_OFF;
static unsigned long g_u32BlinkTimerGlobal = 0;

// Pin switch state machine: which logical train owns the shared controls
typedef enum {
  PIN_IDLE = 0,
  PIN_TRAIN1,
  PIN_TRAIN2,
  PIN_SYNC
} PIN_SWITCH_STATE;

static PIN_SWITCH_STATE g_ePinSwitchState = PIN_IDLE;

// Set when one enable button is pressed while the other one is held
static bool g_bSyncRequest = false;
// Last direction used for the LED colors in sync mode (1 fwd, -1 bwd, 0 none)
static int8_t g_i8SyncDirection = 0;

static int Find_TrainIndex(Lpf2Hub *hub)
{
  for (int i = 0; i < 2; ++i)
  {
    if (&s_tTrains[i].sHub == hub)
    {
      return i;
    }
  }
  return -1;
}

// Reset all user inputs / commanded values of a train so that it does not
// start driving with stale values after (re)connecting.
static void Reset_TrainControls(int t)
{
  s_tTrains[t].u8StateDriveFwdPin = 0u;
  s_tTrains[t].u8StateDriveBackwdPin = 0u;
  s_tTrains[t].u8StateHornPin = 0u;
  s_tTrains[t].bShutdownRequest = false;
  s_tTrains[t].u16StateDrivePot = 0;
  s_tTrains[t].u8StateColorIdx = COLOR_IDX_INVALID;
  s_tTrains[t].bMeasuredSpeedValid = false;
  s_tTrains[t].bDeviationActive = false;
}

static void Set_MotorSpeed(int t, int speed)
{
  if (speed == 0)
  {
    s_tTrains[t].sHub.stopBasicMotor(motorPort);
  }
  else
  {
    s_tTrains[t].sHub.setBasicMotorSpeed(motorPort, speed);
  }
  s_tTrains[t].u16StateDrivePot = speed;
  s_tTrains[t].u32LastSpeedCmdMs = millis();
  s_tTrains[t].bDeviationActive = false;
}

// true if the new speed should be sent to the hub (filters ADC noise)
static bool Speed_Changed(int newSpeed, int oldSpeed)
{
  if (newSpeed == oldSpeed) return false;
  if (newSpeed == 0 || oldSpeed == 0) return true;
  if ((newSpeed > 0) != (oldSpeed > 0)) return true;   // direction change
  return abs(newSpeed - oldSpeed) >= SPEED_HYSTERESIS;
}

static void Play_SoundForPot(Lpf2Hub &hub, uint16_t snd)
{
  if (snd < 819)
  {
    Serial.println("PlaySound: HORN");
    hub.playSound((byte)DuploTrainBaseSound::HORN);
  }
  else if (snd < 1638)
  {
    Serial.println("PlaySound: BRAKE");
    hub.playSound((byte)DuploTrainBaseSound::BRAKE);
  }
  else if (snd < 2457)
  {
    Serial.println("PlaySound: STATION_DEPARTURE");
    hub.playSound((byte)DuploTrainBaseSound::STATION_DEPARTURE);
  }
  else if (snd < 3276)
  {
    Serial.println("PlaySound: WATER_REFILL");
    hub.playSound((byte)DuploTrainBaseSound::WATER_REFILL);
  }
  else
  {
    Serial.println("PlaySound: STEAM");
    hub.playSound((byte)DuploTrainBaseSound::STEAM);
  }
}

// Called from the NimBLE task
void colorSensorCallback(void *hub, byte portNumber, DeviceType deviceType, uint8_t *pData)
{
  Lpf2Hub *myHub = (Lpf2Hub *)hub;

  if (deviceType == DeviceType::DUPLO_TRAIN_BASE_COLOR_SENSOR)
  {
    int color = myHub->parseColor(pData);
    Serial.print("Color: ");
    // sensor may report NONE (255) -> COLOR_STRING has only NUM_COLORS + 1 entries
    if (color >= 0 && color <= (int)NUM_COLORS)
      Serial.println(COLOR_STRING[color]);
    else
      Serial.println(color);

    if (color == (byte)RED)
    {
      Serial.println("PlaySound: BRAKE");
      myHub->playSound((byte)DuploTrainBaseSound::BRAKE);
    }
    else if (color == (byte)BLUE)
    {
      Serial.println("PlaySound: WATER_REFILL");
      myHub->playSound((byte)DuploTrainBaseSound::WATER_REFILL);
    }
    else if (color == (byte)YELLOW)
    {
      Serial.println("PlaySound: HORN");
      myHub->playSound((byte)DuploTrainBaseSound::HORN);
    }
    else if (color == (byte)WHITE)
    {
      Serial.println("PlaySound: STEAM");
      myHub->playSound((byte)DuploTrainBaseSound::STEAM);
    }
  }
}

// Called from the NimBLE task: only store the value, evaluation is done in loop()
void speedometerSensorCallback(void *hub, byte portNumber, DeviceType deviceType, uint8_t *pData)
{
  Lpf2Hub *myHub = (Lpf2Hub *)hub;

  if (deviceType == DeviceType::DUPLO_TRAIN_BASE_SPEEDOMETER)
  {
    int speed = myHub->parseSpeedometer(pData);
    int trainIdx = Find_TrainIndex(myHub);
    if (trainIdx < 0)
    {
      return;
    }
    s_tTrains[trainIdx].i16MeasuredSpeed = speed;
    s_tTrains[trainIdx].bMeasuredSpeedValid = true;
  }
}

// Speed (0..maxSpeed) for the follower in sync mode, derived from the
// speedometer of the leader. Returns 0 while no valid measurement is available.
static int Get_FollowerSpeed(int leader, int maxSpeed)
{
  static unsigned long s_u32LastPrintMs = 0;

  if (!s_tTrains[leader].bMeasuredSpeedValid)
  {
    return 0;
  }
  int measured = s_tTrains[leader].i16MeasuredSpeed;
  // only follow a leader that really moves in its forward direction
  // (e.g. right after a direction change it is still rolling backwards)
  if (measured < 0) measured = 0;

  int speed = (int)((float)measured * SYNC_SPEEDO_TO_MOTOR_FACTOR * SYNC_FOLLOWER_PERCENT / 100.0f);
  if (speed < 5) speed = 0;                 // same dead zone as the poti
  if (speed > maxSpeed) speed = maxSpeed;   // never faster than the leader's set speed

  unsigned long now = millis();
  if ((now - s_u32LastPrintMs) >= SYNC_DEBUG_PRINT_MS)
  {
    s_u32LastPrintMs = now;
    Serial.print("SYNC leader "); Serial.print(leader);
    Serial.print(" set "); Serial.print(s_tTrains[leader].u16StateDrivePot);
    Serial.print(" speedometer "); Serial.print(s_tTrains[leader].i16MeasuredSpeed);
    Serial.print(" -> follower "); Serial.println(speed);
  }
  return speed;
}

// Stop the motor if the measured speed deviates too long from the set speed.
// ctrlTrain is the train whose direction buttons control train t
// (t itself, or train 0 in sync mode).
static void Check_SpeedSupervision(int t, int ctrlTrain)
{
#if SPEED_SUPERVISION_ENABLED
  TRAIN_DEFINE &tr = s_tTrains[t];
  int setSpeed = tr.u16StateDrivePot;
  unsigned long now = millis();

  if (setSpeed == 0 || !tr.bMeasuredSpeedValid || (now - tr.u32LastSpeedCmdMs) < SPEED_SETTLE_TIME_MS)
  {
    tr.bDeviationActive = false;
    return;
  }

  int measured = tr.i16MeasuredSpeed;
  int diff = abs(measured - setSpeed);
  int allowed = (abs(setSpeed) * SPEED_TOLERANCE_PERCENT) / 100;
  if (diff <= allowed)
  {
    tr.bDeviationActive = false;
    return;
  }

  if (!tr.bDeviationActive)
  {
    tr.bDeviationActive = true;
    tr.u32DeviationSinceMs = now;
    return;
  }

  if ((now - tr.u32DeviationSinceMs) >= SPEED_DEVIATION_TIME_MS)
  {
    Serial.print("Train "); Serial.print(t);
    Serial.print(" Stop Motor - speed deviate: set "); Serial.print(setSpeed);
    Serial.print(" measured "); Serial.print(measured);
    Serial.print(" (diff "); Serial.print(diff);
    Serial.print(" > allowed "); Serial.print(allowed); Serial.println(")");
    Set_MotorSpeed(t, 0);
    // clear the direction so the user has to press the drive button again
    s_tTrains[ctrlTrain].u8StateDriveFwdPin = 0u;
    s_tTrains[ctrlTrain].u8StateDriveBackwdPin = 0u;
  }
#endif
}

void setup()
{
  Serial.begin(115200);
  // attach and configure buttons and pins (shared controls)
  pinMode(trainPins.potMotorPin, INPUT);
  pinMode(trainPins.potColorPin, INPUT);
  pinMode(trainPins.potSoundPin, INPUT);

  // initialize shared s_ioTrains pins
  s_ioTrains.potMotorPin = trainPins.potMotorPin;
  s_ioTrains.potColorPin = trainPins.potColorPin;
  s_ioTrains.potSoundPin = trainPins.potSoundPin;
  s_ioTrains.driveFwdPin = trainPins.driveFwdPin;
  s_ioTrains.driveBckwdPin = trainPins.driveBckwdPin;
  s_ioTrains.hornPin = trainPins.hornPin;
  // enable pins are separate fields in trainPins
  s_ioTrains.enablePin[0] = trainPins.enablePin1;
  s_ioTrains.enablePin[1] = trainPins.enablePin2;

  // per-train LED outputs and per-train init
  for (int i = 0; i < 2; ++i)
  {
    s_ioTrains.lightOut[i] = (i == 0) ? trainPins.lightOutTrain1 : trainPins.lightOutTrain2;
    pinMode(s_ioTrains.lightOut[i], OUTPUT);
    digitalWrite(s_ioTrains.lightOut[i], LOW);

    // buttons are active HIGH -> internal pull-down resistors enabled (INPUT_PULLDOWN)
    s_ioTrains.enableBtn[i].attach(s_ioTrains.enablePin[i], INPUT_PULLDOWN);
    s_ioTrains.enableBtn[i].interval(5);
    s_ioTrains.enableBtn[i].setPressedState(HIGH);

    s_tTrains[i].eState = TRAIN_STATE_IDLE;
    s_tTrains[i].u8StateEnablePin = 0u;
    Reset_TrainControls(i);
    g_u8BlinkStateTrain[i] = BLINK_OFF;
    g_u32BlinkTimerTrain[i] = 0;
  }

  // attach shared control buttons
  s_ioTrains.driveFwdBtn.attach(s_ioTrains.driveFwdPin, INPUT_PULLDOWN);
  s_ioTrains.driveFwdBtn.interval(5);
  s_ioTrains.driveFwdBtn.setPressedState(HIGH);

  s_ioTrains.driveBckwdBtn.attach(s_ioTrains.driveBckwdPin, INPUT_PULLDOWN);
  s_ioTrains.driveBckwdBtn.interval(5);
  s_ioTrains.driveBckwdBtn.setPressedState(HIGH);

  s_ioTrains.hornBtn.attach(s_ioTrains.hornPin, INPUT_PULLDOWN);
  s_ioTrains.hornBtn.interval(5);
  s_ioTrains.hornBtn.setPressedState(HIGH);
  // Global LED pin (all trains) setup
  s_ioTrains.lightOutGlobal = trainPins.lightOutGlobal;
  pinMode(s_ioTrains.lightOutGlobal, OUTPUT);
  digitalWrite(s_ioTrains.lightOutGlobal, LOW);
}

void Update_Pins(void)
{
  // Update enable buttons (per-train)
  for (int i = 0; i < 2; ++i)
  {
    if (s_ioTrains.enableBtn[i].update())
    {
      if (s_ioTrains.enableBtn[i].isPressed())
      {
        s_tTrains[i].u8StateEnablePin = 1u;
        // pressing one enable button while the other one is held -> sync request
        if (s_ioTrains.enableBtn[1 - i].isPressed())
        {
          g_bSyncRequest = true;
        }
      }
    }
  }

  bool en0 = s_ioTrains.enableBtn[0].isPressed();
  bool en1 = s_ioTrains.enableBtn[1].isPressed();
  if (en0 && en1)
  {
    g_ePinSwitchState = PIN_SYNC;
  }
  else if (en0)
  {
    g_ePinSwitchState = PIN_TRAIN1;
    if (s_tTrains[0].eState == TRAIN_STATE_CONNECTED) g_u8BlinkStateTrain[0] = BLINK_SLOW;
    s_tTrains[1].u8StateEnablePin = 0u;
  }
  else if (en1)
  {
    g_ePinSwitchState = PIN_TRAIN2;
    if (s_tTrains[1].eState == TRAIN_STATE_CONNECTED) g_u8BlinkStateTrain[1] = BLINK_SLOW;
    s_tTrains[0].u8StateEnablePin = 0u;
  }

  int activeTrain = -1;
  if (s_tTrains[0].eState == TRAIN_STATE_SYNC_MOVE && s_tTrains[1].eState == TRAIN_STATE_SYNC_MOVE)
    activeTrain = 0;   // in sync mode train 0 always owns the shared controls
  else if (g_ePinSwitchState == PIN_TRAIN1) activeTrain = 0;
  else if (g_ePinSwitchState == PIN_TRAIN2) activeTrain = 1;
  else if (g_ePinSwitchState == PIN_SYNC) activeTrain = 0;

  // Shared drive/horn buttons - apply to active train only
  // Forward and backward are toggles that exclude each other
  if (s_ioTrains.driveFwdBtn.update())
  {
    if (s_ioTrains.driveFwdBtn.isPressed() && activeTrain >= 0)
    {
      s_tTrains[activeTrain].u8StateDriveFwdPin = s_tTrains[activeTrain].u8StateDriveFwdPin == 0u ? 1u : 0u;
      s_tTrains[activeTrain].u8StateDriveBackwdPin = 0u;
    }
  }

  if (s_ioTrains.driveBckwdBtn.update())
  {
    if (s_ioTrains.driveBckwdBtn.isPressed() && activeTrain >= 0)
    {
      s_tTrains[activeTrain].u8StateDriveBackwdPin = s_tTrains[activeTrain].u8StateDriveBackwdPin == 0u ? 1u : 0u;
      s_tTrains[activeTrain].u8StateDriveFwdPin = 0u;
    }
  }

  if (s_ioTrains.hornBtn.update())
  {
    if (s_ioTrains.hornBtn.isPressed() && activeTrain >= 0)
    {
      // horn while holding only this train's enable button -> shut down hub
      if (s_tTrains[activeTrain].eState == TRAIN_STATE_CONNECTED
          && s_ioTrains.enableBtn[activeTrain].isPressed()
          && !s_ioTrains.enableBtn[1 - activeTrain].isPressed())
      {
        s_tTrains[activeTrain].bShutdownRequest = true;
      }
      else
      {
        s_tTrains[activeTrain].u8StateHornPin = 1u;
      }
    }
  }

  if (activeTrain >= 0)
  {
    s_tTrains[activeTrain].u16CurrentMotorPot = analogRead(s_ioTrains.potMotorPin);
    s_tTrains[activeTrain].u16CurrentColorPot = analogRead(s_ioTrains.potColorPin);
    s_tTrains[activeTrain].u16CurrentSoundPot = analogRead(s_ioTrains.potSoundPin);
  }
}

// main loop
void loop()
{
  Update_Pins();

  // If both trains are connected and one enable button was pressed while the other
  // one is held, transition both trains into a synchronized move state.
  if (g_bSyncRequest
      && s_tTrains[0].eState == TRAIN_STATE_CONNECTED && s_tTrains[1].eState == TRAIN_STATE_CONNECTED)
  {
    Serial.println("Enter SYNC mode");
    s_tTrains[0].u8StateEnablePin = 0u;
    s_tTrains[1].u8StateEnablePin = 0u;
    s_tTrains[0].eState = TRAIN_STATE_SYNC_MOVE;
    s_tTrains[1].eState = TRAIN_STATE_SYNC_MOVE;
    g_i8SyncDirection = 0;
  }
  g_bSyncRequest = false;

  for (int t = 0; t < 2; ++t)
  {
    switch (s_tTrains[t].eState)
    {
      case TRAIN_STATE_IDLE:
      {
        Reset_TrainControls(t);
        if (s_tTrains[t].u8StateEnablePin)
        {
          s_tTrains[t].u8StateEnablePin = 0u;
          s_tTrains[t].eState = TRAIN_STATE_INIT;
        }
        // ensure LED is off while idle
        g_u8BlinkStateTrain[t] = BLINK_OFF;
        g_u8BlinkStateGlobal = BLINK_ON;
        break;
      }
      case TRAIN_STATE_INIT:
      {
        // Legoino uses one global BLE scan: wait until the other train finished connecting
        if (s_tTrains[1 - t].eState != TRAIN_STATE_CONNECT)
        {
          Serial.print("Train "); Serial.print(t); Serial.println(" scanning for hub");
          s_tTrains[t].sHub.init();
          s_tTrains[t].u32ConnectStartMs = millis();
          s_tTrains[t].eState = TRAIN_STATE_CONNECT;
        }
        // while connecting blink the status LED fast
        g_u8BlinkStateTrain[t] = BLINK_FAST;
        g_u8BlinkStateGlobal = BLINK_ON;
        break;
      }
      case TRAIN_STATE_CONNECT:
      {
        if (s_tTrains[t].sHub.isConnecting())
        {
          s_tTrains[t].sHub.connectHub();
          if (s_tTrains[t].sHub.isConnected())
          {
            Serial.print("Train "); Serial.print(t); Serial.println(" connected to Duplo Hub");
            delay(200);
            // connect speed sensor and activate it for updates
            s_tTrains[t].sHub.activatePortDevice((byte)DuploTrainHubPort::SPEEDOMETER, speedometerSensorCallback);
            delay(200);
            // connect color sensor and activate it for updates
            s_tTrains[t].sHub.activatePortDevice((byte)DuploTrainHubPort::COLOR, colorSensorCallback);
            Reset_TrainControls(t);
            s_tTrains[t].u8StateEnablePin = 0u;
            s_tTrains[t].eState = TRAIN_STATE_CONNECTED;
          }
        }

        if (s_tTrains[t].eState == TRAIN_STATE_CONNECT
            && (millis() - s_tTrains[t].u32ConnectStartMs) >= CONNECT_TIMEOUT_MS)
        {
          Serial.print("Train "); Serial.print(t); Serial.println(" no hub found - back to IDLE");
          NimBLEDevice::getScan()->stop();
          s_tTrains[t].eState = TRAIN_STATE_IDLE;
        }
        g_u8BlinkStateGlobal = BLINK_ON;
        break;
      }
      case TRAIN_STATE_CONNECTED:
      {
        if (s_tTrains[t].sHub.isConnected())
        {
          if (s_tTrains[t].bShutdownRequest)
          {
            Serial.print("Train "); Serial.print(t); Serial.println(" shut down hub");
            s_tTrains[t].u8StateEnablePin = 0u;
            s_tTrains[t].sHub.shutDownHub();
            s_tTrains[t].eState = TRAIN_STATE_IDLE;
            Reset_TrainControls(t);
            break;
          }
          s_tTrains[t].u8StateEnablePin = 0u;

          if (s_tTrains[t].u8StateHornPin == 1u)
          {
            Serial.print("Train "); Serial.print(t); Serial.print(" ");
            Play_SoundForPot(s_tTrains[t].sHub, s_tTrains[t].u16CurrentSoundPot);
            s_tTrains[t].u8StateHornPin = 0u;
          }

          // compare the color index, not the raw (noisy) ADC value
          uint8_t u8ColorIdx = s_tTrains[t].u16CurrentColorPot / 400;   // 0..10
          if (u8ColorIdx != s_tTrains[t].u8StateColorIdx)
          {
            Serial.print("Train "); Serial.print(t); Serial.print(" Set Color to: ");
            Serial.println(u8ColorIdx);
            s_tTrains[t].sHub.setLedColor((Color)u8ColorIdx);
            s_tTrains[t].u8StateColorIdx = u8ColorIdx;
          }

          int baseSpeed = (s_tTrains[t].u16CurrentMotorPot * 100) / 4095; // 0..100
          if (baseSpeed < 5) baseSpeed = 0;

          int speed = 0;
          if (s_tTrains[t].u8StateDriveFwdPin == 1u)
            speed = baseSpeed;
          else if (s_tTrains[t].u8StateDriveBackwdPin == 1u)
            speed = -baseSpeed;

          if (Speed_Changed(speed, s_tTrains[t].u16StateDrivePot))
          {
            Serial.print("Train "); Serial.print(t); Serial.print(" Set Speed to: ");
            Serial.println(speed);
            Set_MotorSpeed(t, speed);
          }

          Check_SpeedSupervision(t, t);
        }
        else
        {
          Serial.print("Train "); Serial.print(t); Serial.println(" disconnected");
          s_tTrains[t].eState = TRAIN_STATE_IDLE;
          Reset_TrainControls(t);
          break;
        }
        if (t == 0)
        {
          if (g_ePinSwitchState != PIN_TRAIN1) g_u8BlinkStateTrain[t] = BLINK_ON;
        }
        else
        {
          if (g_ePinSwitchState != PIN_TRAIN2) g_u8BlinkStateTrain[t] = BLINK_ON;
        }
        g_u8BlinkStateGlobal = BLINK_ON;
        break;
      }
      case TRAIN_STATE_SYNC_MOVE:
      {
        // if train 0 requested exit from sync mode, return both trains to CONNECTED
        if (s_tTrains[0].u8StateEnablePin == 1u)
        {
          Serial.println("Leave SYNC mode");
          s_tTrains[0].u8StateEnablePin = 0u;
          s_tTrains[1].u8StateEnablePin = 0u;
          for (int i = 0; i < 2; ++i)
          {
            if (s_tTrains[i].eState == TRAIN_STATE_SYNC_MOVE)
            {
              s_tTrains[i].eState = TRAIN_STATE_CONNECTED;
              // re-apply the color of the color poti
              s_tTrains[i].u8StateColorIdx = COLOR_IDX_INVALID;
            }
          }
          break;
        }

        if (s_tTrains[t].sHub.isConnected())
        {
          if (t == 0)
          {
            // forward horn input from train 0: play mapped sound on both trains
            if (s_tTrains[0].u8StateHornPin == 1u)
            {
              Serial.print("SYNC train 0 ");
              Play_SoundForPot(s_tTrains[0].sHub, s_tTrains[0].u16CurrentSoundPot);
              if (s_tTrains[1].sHub.isConnected())
              {
                Serial.print("SYNC train 1 ");
                Play_SoundForPot(s_tTrains[1].sHub, s_tTrains[0].u16CurrentSoundPot);
              }
              s_tTrains[0].u8StateHornPin = 0u;
            }

            // set LED colors during sync-move based on train 0 direction (only on change)
            int8_t dir = 0;
            if (s_tTrains[0].u8StateDriveFwdPin == 1u) dir = 1;
            else if (s_tTrains[0].u8StateDriveBackwdPin == 1u) dir = -1;
            if (dir != 0 && dir != g_i8SyncDirection && s_tTrains[1].sHub.isConnected())
            {
              if (dir > 0)
              {
                Serial.println("SYNC SetColor: train0 WHITE, train1 RED");
                s_tTrains[0].sHub.setLedColor((Color)WHITE);
                s_tTrains[1].sHub.setLedColor((Color)RED);
              }
              else
              {
                Serial.println("SYNC SetColor: train0 RED, train1 WHITE");
                s_tTrains[0].sHub.setLedColor((Color)RED);
                s_tTrains[1].sHub.setLedColor((Color)WHITE);
              }
            }
            g_i8SyncDirection = dir;
          }

          // use only train 0's pot and direction to determine the speed
          int speed0 = (s_tTrains[0].u16CurrentMotorPot * 100) / 4095;
          if (speed0 < 5) speed0 = 0;
          if (s_tTrains[0].u8StateDriveFwdPin == 1u) { /* forward */ }
          else if (s_tTrains[0].u8StateDriveBackwdPin == 1u) speed0 = -speed0;
          else speed0 = 0;

          // Trains are coupled back to back: train 1 drives inverted.
          // The forward running train (positive speed) leads with the poti speed,
          // the backward running train follows the leader's measured speed so it
          // never pushes the leader off the rails.
          int potSpeed = (t == 0) ? speed0 : -speed0;
          int leader = -1;
          if (speed0 > 0) leader = 0;
          else if (speed0 < 0) leader = 1;

          int speed;
          if (leader < 0 || t == leader)
          {
            speed = potSpeed;
          }
          else
          {
            speed = -Get_FollowerSpeed(leader, abs(potSpeed));
          }

          if (Speed_Changed(speed, s_tTrains[t].u16StateDrivePot))
          {
            Serial.print("SYNC Train "); Serial.print(t);
            Serial.print((t == leader) ? " (leader)" : " (follower)");
            Serial.print(" Set Speed: "); Serial.println(speed);
            Set_MotorSpeed(t, speed);
          }

          // the follower speed is derived from the speedometer -> supervise the leader only
          if (t == leader)
          {
            Check_SpeedSupervision(t, 0);
          }
        }
        else
        {
          Serial.print("SYNC Train "); Serial.print(t); Serial.println(" disconnected");
          s_tTrains[t].eState = TRAIN_STATE_IDLE;
          Reset_TrainControls(t);
          break;
        }
        g_u8BlinkStateGlobal = BLINK_SLOW;
        g_u8BlinkStateTrain[t] = BLINK_SLOW;
        break;
      }
    }
    // Per-train blink handling
    unsigned long now = millis();
    unsigned long interval = 0;
    if (g_u8BlinkStateTrain[t] == BLINK_SLOW)
      interval = 1000UL;
    else if (g_u8BlinkStateTrain[t] == BLINK_FAST)
      interval = 500UL;

    if (interval > 0)
    {
      if ((now - g_u32BlinkTimerTrain[t]) >= interval)
      {
        int pin = s_ioTrains.lightOut[t];
        int val = digitalRead(pin);
        digitalWrite(pin, val == HIGH ? LOW : HIGH);
        g_u32BlinkTimerTrain[t] = now;
      }
    }
    else if (g_u8BlinkStateTrain[t] == BLINK_OFF)
    {
      digitalWrite(s_ioTrains.lightOut[t], LOW);
    }
    else if (g_u8BlinkStateTrain[t] == BLINK_ON)
    {
      digitalWrite(s_ioTrains.lightOut[t], HIGH);
    }
  }
  // Global LED blink handling
  unsigned long gInterval = 0;
  if (g_u8BlinkStateGlobal == BLINK_SLOW)
    gInterval = 1000UL;
  else if (g_u8BlinkStateGlobal == BLINK_FAST)
    gInterval = 500UL;

  if (gInterval > 0)
  {
    unsigned long now = millis();
    if ((now - g_u32BlinkTimerGlobal) >= gInterval)
    {
      int gpin = s_ioTrains.lightOutGlobal;
      int gval = digitalRead(gpin);
      digitalWrite(gpin, gval == HIGH ? LOW : HIGH);
      g_u32BlinkTimerGlobal = now;
    }
  }
  else if (g_u8BlinkStateGlobal == BLINK_OFF)
  {
    digitalWrite(s_ioTrains.lightOutGlobal, LOW);
  }
  else if (g_u8BlinkStateGlobal == BLINK_ON)
  {
    digitalWrite(s_ioTrains.lightOutGlobal, HIGH);
  }
} // End of loop
