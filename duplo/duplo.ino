#include "Lpf2Hub.h"
#include <Bounce2.h> 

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

// Define pins for both trains
const TRAIN_PINS trainPins = {36, 39, 34, 25, 26, 27, 14, 12, 4, 0, 2};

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
  int u16StateDrivePot; // now stores signed speed value (-100..100)
  uint16_t u16StateColorPot;
  uint16_t u16CurrentMotorPot;
  uint16_t u16CurrentColorPot;
  uint16_t u16CurrentSoundPot;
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

void colorSensorCallback(void *hub, byte portNumber, DeviceType deviceType, uint8_t *pData)
{
  Lpf2Hub *myHub = (Lpf2Hub *)hub;

  if (deviceType == DeviceType::DUPLO_TRAIN_BASE_COLOR_SENSOR)
  {
    int color = myHub->parseColor(pData);
    Serial.print("Color: ");
    Serial.println(COLOR_STRING[color]);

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

void speedometerSensorCallback(void *hub, byte portNumber, DeviceType deviceType, uint8_t *pData)
{
  Lpf2Hub *myHub = (Lpf2Hub *)hub;

  if (deviceType == DeviceType::DUPLO_TRAIN_BASE_SPEEDOMETER)
  {
    int speed = myHub->parseSpeedometer(pData);
    Serial.print("Speed: ");
    Serial.println(speed);
    // find which train this hub corresponds to (compare hub instance addresses)
    int trainIdx = -1;
    for (int i = 0; i < 2; ++i)
    {
      if (&s_tTrains[i].sHub == myHub)
      {
        trainIdx = i;
        break;
      }
    }

    if (trainIdx < 0)
    {
      // unknown hub instance -- nothing to enforce here
      return;
    }

    int setSpeed = s_tTrains[trainIdx].u16StateDrivePot;

    int diff = abs(speed - setSpeed);
    int allowed = abs(setSpeed) * 0.20f; // 20% tolerance
    if (diff > allowed)
    {
      Serial.print("Stop Motor - speed deviate: ");
      Serial.print(diff);
      Serial.print(" > allowed ");
      Serial.println(allowed);
      myHub->stopBasicMotor(motorPort);
    }
  }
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
    pinMode((i == 0) ? trainPins.lightOutTrain1 : trainPins.lightOutTrain2, OUTPUT);
    s_ioTrains.lightOut[i] = (i == 0) ? trainPins.lightOutTrain1 : trainPins.lightOutTrain2;

    s_ioTrains.enableBtn[i].attach(s_ioTrains.enablePin[i], INPUT);
    s_ioTrains.enableBtn[i].interval(5);
    s_ioTrains.enableBtn[i].setPressedState(HIGH);

    s_tTrains[i].eState = TRAIN_STATE_IDLE;
    g_u8BlinkStateTrain[i] = BLINK_OFF;
    g_u32BlinkTimerTrain[i] = 0;
  }

  // attach shared control buttons
  s_ioTrains.driveFwdBtn.attach(s_ioTrains.driveFwdPin, INPUT);
  s_ioTrains.driveFwdBtn.interval(5);
  s_ioTrains.driveFwdBtn.setPressedState(HIGH);

  s_ioTrains.driveBckwdBtn.attach(s_ioTrains.driveBckwdPin, INPUT);
  s_ioTrains.driveBckwdBtn.interval(5);
  s_ioTrains.driveBckwdBtn.setPressedState(HIGH);

  s_ioTrains.hornBtn.attach(s_ioTrains.hornPin, INPUT);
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
    if(s_tTrains[0].eState == TRAIN_STATE_CONNECTED) g_u8BlinkStateTrain[0] = BLINK_SLOW;
    s_tTrains[1].u8StateEnablePin = 0u;
  } 
  else if (en1)
  {
    g_ePinSwitchState = PIN_TRAIN2;
    if(s_tTrains[1].eState == TRAIN_STATE_CONNECTED) g_u8BlinkStateTrain[1] = BLINK_SLOW;
    s_tTrains[0].u8StateEnablePin = 0u;
  } 

  int activeTrain = -1;
  if (g_ePinSwitchState == PIN_TRAIN1) activeTrain = 0;
  else if (g_ePinSwitchState == PIN_TRAIN2) activeTrain = 1;
  else if (g_ePinSwitchState == PIN_SYNC) activeTrain = 0;

  // Shared drive/horn buttons - apply to active train only
  if (s_ioTrains.driveFwdBtn.update())
  {
    if (s_ioTrains.driveFwdBtn.isPressed())
    {
      if (activeTrain >= 0)
      {
        s_tTrains[activeTrain].u8StateDriveFwdPin = s_tTrains[activeTrain].u8StateDriveFwdPin == 0u ? 1u : 0u;
      }
    }
  }

  if (s_ioTrains.driveBckwdBtn.update())
  {
    if (s_ioTrains.driveBckwdBtn.isPressed())
    {
      if (activeTrain >= 0)
      {
        s_tTrains[activeTrain].u8StateDriveBackwdPin = s_tTrains[activeTrain].u8StateDriveBackwdPin == 0u ? 1u : 0u;
      }
    }
  }

  if (s_ioTrains.hornBtn.update())
  {
    if (s_ioTrains.hornBtn.isPressed())
    {
      if (activeTrain >= 0)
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

static long Timer_Old = 0u;
// main loop
void loop()
{
  Update_Pins();

  // If both trains are connected and both enable pins were pressed simultaneously,
  // transition both trains into a synchronized move state.
  if (s_tTrains[0].eState == TRAIN_STATE_CONNECTED && s_tTrains[1].eState == TRAIN_STATE_CONNECTED
      && s_tTrains[0].u8StateEnablePin == 1u && s_tTrains[1].u8StateEnablePin == 1u)
  {
    s_tTrains[0].u8StateEnablePin = 0u;
    s_tTrains[1].u8StateEnablePin = 0u;
    s_tTrains[0].eState = TRAIN_STATE_SYNC_MOVE;
    s_tTrains[1].eState = TRAIN_STATE_SYNC_MOVE;
  }

  for (int t = 0; t < 2; ++t)
  {
    switch (s_tTrains[t].eState)
    {
      case TRAIN_STATE_IDLE:
      {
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
        s_tTrains[t].sHub.init();
        s_tTrains[t].eState = TRAIN_STATE_CONNECT;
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
            Serial.println("Connected to Duplo Hub");
            delay(200);
            // connect color sensor and activate it for updates
            s_tTrains[t].sHub.activatePortDevice((byte)DuploTrainHubPort::SPEEDOMETER, speedometerSensorCallback);
            delay(200);
            // connect speed sensor and activate it for updates
            s_tTrains[t].sHub.activatePortDevice((byte)DuploTrainHubPort::COLOR, colorSensorCallback);
            s_tTrains[t].eState = TRAIN_STATE_CONNECTED;
          }
        }
        g_u8BlinkStateGlobal = BLINK_ON;
        break;
      }
      case TRAIN_STATE_CONNECTED:
      {
        if (s_tTrains[t].sHub.isConnected())
        {

          if (s_tTrains[t].u8StateEnablePin == 1u && s_tTrains[t].u8StateHornPin == 1u)
          {
            s_tTrains[t].u8StateEnablePin = 0u;
            s_tTrains[t].u8StateHornPin = 0u;
            s_tTrains[t].sHub.shutDownHub();
            s_tTrains[t].eState = TRAIN_STATE_IDLE;
            break;
          }
          else
          {
            s_tTrains[t].u8StateEnablePin = 0u;
          }

          if (s_tTrains[t].u8StateHornPin == 1u)
          {
            uint16_t snd = s_tTrains[t].u16CurrentSoundPot;
            if (snd < 819)
            {
              Serial.print("Train "); Serial.print(t); Serial.println(" PlaySound: HORN");
              s_tTrains[t].sHub.playSound((byte)DuploTrainBaseSound::HORN);
            }
            else if (snd < 1638)
            {
              Serial.print("Train "); Serial.print(t); Serial.println(" PlaySound: BRAKE");
              s_tTrains[t].sHub.playSound((byte)DuploTrainBaseSound::BRAKE);
            }
            else if (snd < 2457)
            {
              Serial.print("Train "); Serial.print(t); Serial.println(" PlaySound: STATION_DEPARTURE");
              s_tTrains[t].sHub.playSound((byte)DuploTrainBaseSound::STATION_DEPARTURE);
            }
            else if (snd < 3276)
            {
              Serial.print("Train "); Serial.print(t); Serial.println(" PlaySound: WATER_REFILL");
              s_tTrains[t].sHub.playSound((byte)DuploTrainBaseSound::WATER_REFILL);
            }
            else
            {
              Serial.print("Train "); Serial.print(t); Serial.println(" PlaySound: STEAM");
              s_tTrains[t].sHub.playSound((byte)DuploTrainBaseSound::STEAM);
            }
            s_tTrains[t].u8StateHornPin = 0u;
          }

          if (s_tTrains[t].u16CurrentColorPot != s_tTrains[t].u16StateColorPot)
          {
            uint8_t u8ColorIdx = s_tTrains[t].u16CurrentColorPot / 400;
            Serial.print("Set Color to: ");
            Serial.println(u8ColorIdx);
            s_tTrains[t].sHub.setLedColor((Color)u8ColorIdx);
            s_tTrains[t].u16StateColorPot = s_tTrains[t].u16CurrentColorPot;
          }

          // compute scaled speed once (avoid integer-division bug)
          int baseSpeed = (s_tTrains[t].u16CurrentMotorPot * 100) / 4095; // 0..100

          if (s_tTrains[t].u8StateDriveFwdPin == 1u)
          {
            int speed = baseSpeed;
            if (speed < 5) speed = 0;
            if (speed != s_tTrains[t].u16StateDrivePot)
            {
              Serial.print("Set Speed to: ");
              Serial.println(speed);
              s_tTrains[t].sHub.setBasicMotorSpeed(motorPort, speed);
              s_tTrains[t].u16StateDrivePot = speed;
            }
          }
          else if (s_tTrains[t].u8StateDriveBackwdPin == 1u)
          {
            int speed = -baseSpeed;
            if (speed > -5) speed = 0;
            if (speed != s_tTrains[t].u16StateDrivePot)
            {
              Serial.print("Set Speed to: ");
              Serial.println(speed);
              s_tTrains[t].sHub.setBasicMotorSpeed(motorPort, speed);
              s_tTrains[t].u16StateDrivePot = speed;
            }
          }
          else
          {
            if (s_tTrains[t].u16StateDrivePot != 0)
            {
              Serial.print("Train "); Serial.print(t); Serial.println(" Stop BasicMotor");
              s_tTrains[t].sHub.stopBasicMotor(motorPort);
              s_tTrains[t].u16StateDrivePot = 0;
            }
          }
        }
        else
        {
          s_tTrains[t].sHub.shutDownHub();
          s_tTrains[t].eState = TRAIN_STATE_IDLE;
        }
        if(t == 0)
        {
          if( g_ePinSwitchState != PIN_TRAIN1) g_u8BlinkStateTrain[t] = BLINK_ON;
        }
        else
        {
           if( g_ePinSwitchState != PIN_TRAIN2) g_u8BlinkStateTrain[t] = BLINK_ON;
        }
        g_u8BlinkStateGlobal = BLINK_ON;
        break;
      }
      case TRAIN_STATE_SYNC_MOVE:
      {
        // if train 0 requested exit from sync mode, return both trains to CONNECTED
        if (s_tTrains[0].u8StateEnablePin == 1u)
        {
          s_tTrains[0].u8StateEnablePin = 0u;
          s_tTrains[1].u8StateEnablePin = 0u;
          s_tTrains[0].eState = TRAIN_STATE_CONNECTED;
          s_tTrains[1].eState = TRAIN_STATE_CONNECTED;
          break;
        }

        if (s_tTrains[t].sHub.isConnected())
        {
          // forward horn input from train 0: play mapped sound on both trains
          if (s_tTrains[0].u8StateHornPin == 1u)
          {
            uint16_t snd = s_tTrains[0].u16CurrentSoundPot;
            if (snd < 819)
            {
              Serial.println("SYNC PlaySound: HORN on train 0 and 1");
              s_tTrains[0].sHub.playSound((byte)DuploTrainBaseSound::HORN);
              s_tTrains[1].sHub.playSound((byte)DuploTrainBaseSound::HORN);
            }
            else if (snd < 1638)
            {
              Serial.println("SYNC PlaySound: BRAKE on train 0 and 1");
              s_tTrains[0].sHub.playSound((byte)DuploTrainBaseSound::BRAKE);
              s_tTrains[1].sHub.playSound((byte)DuploTrainBaseSound::BRAKE);
            }
            else if (snd < 2457)
            {
              Serial.println("SYNC PlaySound: STATION_DEPARTURE on train 0 and 1");
              s_tTrains[0].sHub.playSound((byte)DuploTrainBaseSound::STATION_DEPARTURE);
              s_tTrains[1].sHub.playSound((byte)DuploTrainBaseSound::STATION_DEPARTURE);
            }
            else if (snd < 3276)
            {
              Serial.println("SYNC PlaySound: WATER_REFILL on train 0 and 1");
              s_tTrains[0].sHub.playSound((byte)DuploTrainBaseSound::WATER_REFILL);
              s_tTrains[1].sHub.playSound((byte)DuploTrainBaseSound::WATER_REFILL);
            }
            else
            {
              Serial.println("SYNC PlaySound: STEAM on train 0 and 1");
              s_tTrains[0].sHub.playSound((byte)DuploTrainBaseSound::STEAM);
              s_tTrains[1].sHub.playSound((byte)DuploTrainBaseSound::STEAM);
            }
            s_tTrains[0].u8StateHornPin = 0u;
          }

          // set LED colors during sync-move based on train 0 direction
          if (s_tTrains[0].u8StateDriveFwdPin == 1u)
          {
            Serial.println("SYNC SetColor: train0 WHITE, train1 RED");
            s_tTrains[0].sHub.setLedColor((Color)WHITE);
            s_tTrains[1].sHub.setLedColor((Color)RED);
          }
          else if (s_tTrains[0].u8StateDriveBackwdPin == 1u)
          {
            Serial.println("SYNC SetColor: train0 RED, train1 WHITE");
            s_tTrains[0].sHub.setLedColor((Color)RED);
            s_tTrains[1].sHub.setLedColor((Color)WHITE);
          }

          // use only train 0's pot to determine base speed
          uint32_t pot0 = s_tTrains[0].u16CurrentMotorPot;
          int speed0 = (pot0 * 100) / 4095;

          // if train 0 has a direction (forward or backward) use it, otherwise stop both
          if (s_tTrains[0].u8StateDriveFwdPin == 1u || s_tTrains[0].u8StateDriveBackwdPin == 1u)
          {
            // apply train 0's direction (forward/backward) to base speed
            if (s_tTrains[0].u8StateDriveBackwdPin == 1u)
            {
              speed0 = -speed0;
            }

            if (t == 0)
            {
              // train 0: use base speed only if pot changed
              if (speed0 != s_tTrains[t].u16StateDrivePot)
              {
                Serial.print("SYNC Train "); Serial.print(t); Serial.print(" Set Speed: "); Serial.println(speed0);
                s_tTrains[t].sHub.setBasicMotorSpeed(motorPort, speed0);
                s_tTrains[t].u16StateDrivePot = speed0;
              }
            }
            else
            {
              // train 1: inverted speed from train 0, apply only if pot changed
              int speed1 = -speed0;
              if (speed1 != s_tTrains[t].u16StateDrivePot)
              {
                Serial.print("SYNC Train "); Serial.print(t); Serial.print(" Set Speed: "); Serial.println(speed1);
                s_tTrains[t].sHub.setBasicMotorSpeed(motorPort, speed1);
                s_tTrains[t].u16StateDrivePot = speed1;
              }
            }
          }
          else
          {
            // no direction set on train 0 -> stop motors for both trains,
            // but only if we previously had a non-zero commanded pot
            if (s_tTrains[t].u16StateDrivePot != 0)
            {
              Serial.print("SYNC Train "); Serial.print(t); Serial.println(" Stop BasicMotor");
              s_tTrains[t].sHub.stopBasicMotor(motorPort);
              s_tTrains[t].u16StateDrivePot = 0;
            }
          }
        }
        else
        {
          s_tTrains[t].sHub.shutDownHub();
          s_tTrains[t].eState = TRAIN_STATE_IDLE;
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