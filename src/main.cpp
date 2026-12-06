#include <Arduino.h>
#include "Lpf2Hub.h"
#include <Bounce2.h>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

// Movement supervision (collision / stall detection): stop the motor if the
// speedometer shows no movement for SPEED_NO_MOVEMENT_TIME_MS, counted from the
// last speed change or the last time the train was seen moving.
#define SPEED_SUPERVISION_ENABLED 1
// below this set speed (abs) the supervision is off: the train starts moving
// only at about 40 %
#define SPEED_SUPERVISION_MIN_SPEED 40
#define SPEED_NO_MOVEMENT_TIME_MS 2000UL
// raw speedometer value (abs) from which the train counts as moving
#define SPEED_MOVING_MIN_RAW      10

// Legoino scans 10 s for a hub; give up connecting after this time
#define CONNECT_TIMEOUT_MS        15000UL

// Minimum change of the speed value (in %) before a new command is sent (ADC noise)
#define SPEED_HYSTERESIS          3

// Sync mode: the forward running train (leader) drives with the motor poti
// speed, the backward running train (follower) with a percentage of it, set
// by the color poti (0..100 %, full = same speed as the leader). Set it a bit
// below the leader so the follower is pulled and never pushes.
#define SYNC_DEBUG_PRINT_MS         500UL  // interval of the leader/follower log output

#define COLOR_IDX_INVALID         0xFFu

// Button debounce time. The drive buttons are toggles: a contact bouncing longer
// than this is counted as two presses (on + off again) and looks like "no reaction".
#define BUTTON_DEBOUNCE_MS        25

// BLE: commands are sent with write-with-response and retried on failure
#define BLE_WRITE_ATTEMPTS        3
#define BLE_WRITE_RETRY_DELAY_MS  30
// minimum time between two speed commands while turning the poti (stop and
// direction changes are always sent immediately)
#define SPEED_CMD_MIN_INTERVAL_MS 100UL

// Number of trains (hub slots). More than 3 needs CONFIG_BT_NIMBLE_MAX_CONNECTIONS
// raised in platformio.ini (NimBLE default is 3 connections).
#define NUM_TRAINS                4
// Selection list: trains 0..NUM_TRAINS-1, then the sync pair
#define SEL_SYNC                  NUM_TRAINS
#define NUM_SEL                   (NUM_TRAINS + 1)
// the two trains of the sync entry (coupled back to back)
#define SYNC_TRAIN_A              0
#define SYNC_TRAIN_B              1

// Hold HORN this long to shut down the hub of the selected train
#define HORN_SHUTDOWN_HOLD_MS     3000UL

// FORWARD button: short press = drive forward, held this long = drive backward
#define DRIVE_BACKWARD_HOLD_MS    2000UL
// Speed knob below this (%) for SPEED_KNOB_STOP_DELAY_MS stops the train and
// clears its direction (the train keeps the knob speed during the delay)
#define SPEED_KNOB_STOP_PERCENT   20
#define SPEED_KNOB_STOP_DELAY_MS  2000UL

// Sync mode without a direction: both hub LEDs blink yellow
#define SYNC_IDLE_BLINK_MS        1000UL

// Identification: the hub LED of a newly selected train blinks
// IDENT_BLINK_COUNT times (off/on) with its current color
#define IDENT_BLINK_COUNT         3
#define IDENT_BLINK_MS            250UL

// Selection LEDs: T4 alternation / SYNC blink period, connecting flicker,
// short flash of an empty slot
#define SEL_LED_PATTERN_MS        500UL
#define SEL_LED_CONNECTING_MS     100UL
#define SEL_LED_EMPTY_PERIOD_MS   1500UL
#define SEL_LED_EMPTY_ON_MS       200UL

// Poti filtering: median of POT_SAMPLES reads (removes spikes), then an
// exponential moving average with weight 1/POT_EMA_DIV (removes noise)
#define POT_SAMPLES               5
#define POT_EMA_DIV               4
#define POT_EMA_SCALE             16
// color index only changes if the poti is this far (ADC counts) past the boundary
#define COLOR_POT_HYSTERESIS      60

// Stop tile: the train stops and honks once when the color sensor reports
// STOP_TILE_COLOR and no other color for STOP_TILE_DEBOUNCE_MS (the sensor
// only reports changes, so the debounce is time based; short glitches are ignored)
#define STOP_TILE_COLOR           GREEN
#define STOP_TILE_DEBOUNCE_MS     60UL

// Diagnostics (serial command "run"): speedometer sampling interval
#define RUN_WAIT_STEP_MS          20UL

// Pin definitions
struct TRAIN_PINS {
  int potMotorPin;
  int potColorPin;
  int potSoundPin;
  int selPrevPin;
  int selNextPin;
  int driveFwdPin;
  int setColorPin;
  int hornPin;
  int lightOut1;
  int lightOut2;
  int lightOutGlobal;
};

// Pins (as soldered on the board)
//   pots:    motor 4, color 2, sound 15   -> ADC2 pins (OK with Bluetooth, NOT usable with WiFi)
//   select:  previous 23 (ENABLE 1), next 22 (ENABLE 2)
//   drive:   17 (short = forward, long = backward), set color 16
//   horn:    21
//   LEDs:    selection LED1 19, LED2 18, global 5
// NOTE: GPIO 2, 5 and 15 are strapping pins (only relevant for flashing / boot log).
const TRAIN_PINS trainPins = {4, 2, 15, 23, 22, 17, 16, 21, 19, 18, 5};

// Inputs/outputs of the control box (one set, shared by all trains)
struct TRAIN_IO {
  int potMotorPin;
  int potColorPin;
  int potSoundPin;
  int lightOut[2];          // selection display
  int lightOutGlobal;
  Bounce2::Button selPrevBtn;
  Bounce2::Button selNextBtn;
  Bounce2::Button driveFwdBtn;
  Bounce2::Button setColorBtn;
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
  bool bConnectRequest;          // FORWARD pressed on the empty slot
  uint8_t u8StateDriveFwdPin;
  uint8_t u8StateDriveBackwdPin;
  uint8_t u8StateHornPin;
  bool bSetColorRequest;         // SET COLOR pressed: apply the color poti
  bool bShutdownRequest;
  int u16StateDrivePot;          // commanded signed speed value (-100..100)
  uint8_t u8StateColorIdx;       // color index chosen with the color poti
  uint8_t u8LedColor;            // color currently shown by the hub LED
  // after selecting the train the speed poti is ignored (speed held at
  // i16HeldBase) until a direction button is pressed once
  bool bSpeedLocked;
  int i16HeldBase;
  // identification blink of the hub LED: remaining off/on steps
  uint8_t u8IdentSteps;
  unsigned long u32IdentNextMs;
  unsigned long u32ConnectStartMs;
  // speed supervision (measured values are written from the NimBLE task)
  volatile int i16MeasuredSpeed;
  volatile bool bMeasuredSpeedValid;
  volatile unsigned long u32MeasuredMs;  // time of the last speedometer report
  unsigned long u32StartMs;              // time the motor was started from standstill
  unsigned long u32LastSpeedCmdMs;     // last speed change (settle time, rate limit)
  unsigned long u32LastMovingMs;       // last time the speedometer showed movement
  // hub ports, resolved by device type after connecting (newer hub revisions
  // may use other port numbers than the classic Hub No. 5)
  byte u8MotorPort;
  // Hub No. 16 (2023+ trains, e.g. 10427/10428): no LED/speaker device, LED and
  // horn are controlled via a "multi" port (device type 90), sounds via port 0x01
  bool bNewHub;
  byte u8MultiPort;
  byte u8LedPort;                      // Hub No. 5 LED port
  NimBLERemoteCharacteristic *pChar;   // LWP characteristic, for confirmed writes
  unsigned long u32BleWriteErrors;
  // color sensor (written from the NimBLE task): last color and since when
  volatile int16_t i16LastColor;       // -1 = none yet
  volatile unsigned long u32ColorSinceMs;
  bool bStopTileHandled;               // current stop tile already handled
} TRAIN_DEFINE;

// Hub No. 16 specifics (from https://github.com/micschr0/duplo-train-10427-ble2mqtt)
#define NEWHUB_DEVICE_TYPE_MULTI  90     // 0x5A, reported on port 0x34
#define NEWHUB_MULTI_PORT_DEFAULT 0x34
#define NEWHUB_SPEAKER_PORT       0x01
#define NEWHUB_SUBCMD_LED         0x04
#define NEWHUB_SUBCMD_HORN        0x07

static TRAIN_DEFINE s_tTrains[NUM_TRAINS];

// Selected entry: train 0..NUM_TRAINS-1 or SEL_SYNC
static int g_iSel = 0;
// Last direction used for the LED colors in sync mode (1 fwd, -1 bwd, 0 none)
static int8_t g_i8SyncDirection = 0;
// Yellow standstill blink in sync mode
static unsigned long g_u32SyncBlinkMs = 0;
static bool g_bSyncBlinkOn = false;

// Filtered poti values (one physical set of potis)
static uint16_t g_u16MotorPot = 0;
static uint16_t g_u16ColorPot = 0;
static uint16_t g_u16SoundPot = 0;

// Train whose direction buttons / potis are used (train A in sync mode)
static int Ctrl_Train()
{
  return (g_iSel == SEL_SYNC) ? SYNC_TRAIN_A : g_iSel;
}

static bool Is_Connected(int t)
{
  return s_tTrains[t].eState == TRAIN_STATE_CONNECTED || s_tTrains[t].eState == TRAIN_STATE_SYNC_MOVE;
}

static bool Sync_Active()
{
  return s_tTrains[SYNC_TRAIN_A].eState == TRAIN_STATE_SYNC_MOVE
      && s_tTrains[SYNC_TRAIN_B].eState == TRAIN_STATE_SYNC_MOVE;
}

static int Find_TrainIndex(Lpf2Hub *hub)
{
  for (int i = 0; i < NUM_TRAINS; ++i)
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
  s_tTrains[t].bSetColorRequest = false;
  s_tTrains[t].bShutdownRequest = false;
  s_tTrains[t].u16StateDrivePot = 0;
  s_tTrains[t].u8StateColorIdx = COLOR_IDX_INVALID;
  s_tTrains[t].u8LedColor = COLOR_IDX_INVALID;
  s_tTrains[t].bSpeedLocked = false;
  s_tTrains[t].i16HeldBase = 0;
  s_tTrains[t].u8IdentSteps = 0;
  s_tTrains[t].bMeasuredSpeedValid = false;
  s_tTrains[t].i16LastColor = -1;
  s_tTrains[t].bStopTileHandled = false;
}

// Send one LWP message to the hub (common header is added here).
// Uses write WITH response, so the BLE stack confirms that the hub received it,
// and retries on failure. Legoino's own WriteValue() ignores errors.
static bool Hub_Send(int t, const byte *payload, size_t len)
{
  TRAIN_DEFINE &tr = s_tTrains[t];
  byte msg[len + 2];
  msg[0] = (byte)(len + 2);
  msg[1] = 0x00;
  memcpy(msg + 2, payload, len);

  for (int attempt = 1; attempt <= BLE_WRITE_ATTEMPTS; ++attempt)
  {
    if (tr.pChar == nullptr || !tr.sHub.isConnected())
    {
      Serial.print("Train "); Serial.print(t + 1); Serial.println(" BLE write skipped: not connected");
      return false;
    }
    if (tr.pChar->writeValue(msg, len + 2, true))
    {
      if (attempt > 1)
      {
        Serial.print("Train "); Serial.print(t + 1);
        Serial.print(" BLE write ok after attempt "); Serial.println(attempt);
      }
      return true;
    }
    Serial.print("Train "); Serial.print(t + 1);
    Serial.print(" BLE write FAILED (attempt "); Serial.print(attempt);
    Serial.print("), msg type 0x"); Serial.print(payload[0], HEX);
    Serial.print(" port 0x"); Serial.println(payload[1], HEX);
    delay(BLE_WRITE_RETRY_DELAY_MS);
  }
  tr.u32BleWriteErrors++;
  return false;
}

// LWP motor power: -100..100 %, 127 = brake. Legoino's MapSpeed() maps to
// 0..126 / -1..-128 instead; the hub silently ignores values beyond +-100, so
// speeds above ~80 % (and below ~-79 %) never reached the motor.
static byte Motor_Power(int speed)
{
  if (speed == 0) return 127;   // brake
  if (speed > 100) speed = 100;
  if (speed < -100) speed = -100;
  return (byte)(int8_t)speed;
}

static void Set_MotorSpeed(int t, int speed)
{
  byte cmd[6] = {0x81, s_tTrains[t].u8MotorPort, 0x11, 0x51, 0x00, Motor_Power(speed)};
  Hub_Send(t, cmd, sizeof(cmd));
  if (s_tTrains[t].u16StateDrivePot == 0 && speed != 0) s_tTrains[t].u32StartMs = millis();
  s_tTrains[t].u16StateDrivePot = speed;
  s_tTrains[t].u32LastSpeedCmdMs = millis();
}

// Hub No. 16: write mode 1 of the multi port (sub command + value)
static void NewHub_MultiCommand(int t, byte subCmd, byte value)
{
  byte cmd[9] = {0x81, s_tTrains[t].u8MultiPort, 0x11, 0x51, 0x01, subCmd, 0x01, value, 0x00};
  Hub_Send(t, cmd, sizeof(cmd));
}

// Send a LED color without remembering it (used by the identification blink)
static void Hub_SendLedColor(int t, Color color)
{
  if (s_tTrains[t].bNewHub)
  {
    NewHub_MultiCommand(t, NEWHUB_SUBCMD_LED, (byte)color);
  }
  else
  {
    // same messages as Legoino's setLedColor(): select color mode, then set color
    byte port = s_tTrains[t].u8LedPort;
    byte setMode[8] = {0x41, port, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00};
    Hub_Send(t, setMode, sizeof(setMode));
    byte setColor[6] = {0x81, port, 0x11, 0x51, 0x00, (byte)color};
    Hub_Send(t, setColor, sizeof(setColor));
  }
}

static void Hub_SetLedColor(int t, Color color)
{
  Hub_SendLedColor(t, color);
  s_tTrains[t].u8LedColor = (uint8_t)color;
}

// Start the identification blink of the hub LED
static void Ident_Start(int t)
{
  s_tTrains[t].u8IdentSteps = 2 * IDENT_BLINK_COUNT;
  s_tTrains[t].u32IdentNextMs = millis();
}

// Identification blink: alternately off and the current color (white if the
// LED is off or unknown), ends with the current color again
static void Ident_Process(int t)
{
  TRAIN_DEFINE &tr = s_tTrains[t];
  if (tr.u8IdentSteps == 0 || (long)(millis() - tr.u32IdentNextMs) < 0) return;
  tr.u8IdentSteps--;
  tr.u32IdentNextMs = millis() + IDENT_BLINK_MS;
  bool known = tr.u8LedColor != COLOR_IDX_INVALID;
  if (tr.u8IdentSteps % 2 == 1)
    Hub_SendLedColor(t, (Color)BLACK);
  else if (tr.u8IdentSteps > 0)
    Hub_SendLedColor(t, (known && tr.u8LedColor != BLACK) ? (Color)tr.u8LedColor : (Color)WHITE);
  else if (known)
    Hub_SendLedColor(t, (Color)tr.u8LedColor);
}

static void Hub_PlaySound(int t, DuploTrainBaseSound sound)
{
  if (!s_tTrains[t].bNewHub)
  {
    // same messages as Legoino's playSound(): select sound mode, then play
    byte setMode[8] = {0x41, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x01};
    Hub_Send(t, setMode, sizeof(setMode));
    byte play[6] = {0x81, 0x01, 0x11, 0x51, 0x01, (byte)sound};
    Hub_Send(t, play, sizeof(play));
  }
  else if (sound == DuploTrainBaseSound::HORN)
  {
    NewHub_MultiCommand(t, NEWHUB_SUBCMD_HORN, 0x00);
  }
  else
  {
    // no port input format setup here: the hub does not report a speaker device
    byte cmd[6] = {0x81, NEWHUB_SPEAKER_PORT, 0x11, 0x51, 0x01, (byte)sound};
    Hub_Send(t, cmd, sizeof(cmd));
  }
}

// Median of POT_SAMPLES ADC reads: single spikes (e.g. 0 or 4095) are dropped
static uint16_t Read_PotMedian(int pin)
{
  uint16_t v[POT_SAMPLES];
  for (int i = 0; i < POT_SAMPLES; ++i)
  {
    uint16_t x = analogRead(pin);
    int j = i;
    while (j > 0 && v[j - 1] > x) { v[j] = v[j - 1]; --j; }   // insertion sort
    v[j] = x;
  }
  return v[POT_SAMPLES / 2];
}

// Median + exponential moving average, per poti (0 motor, 1 color, 2 sound)
static uint16_t Read_PotFiltered(int idx, int pin)
{
  static int32_t s_i32Filt[3];
  static bool s_bValid[3] = {false, false, false};
  int32_t x = (int32_t)Read_PotMedian(pin) * POT_EMA_SCALE;
  int32_t &f = s_i32Filt[idx];
  if (!s_bValid[idx])
    f = x;
  else
    f += (x - f) / POT_EMA_DIV;
  s_bValid[idx] = true;
  return (uint16_t)((f + POT_EMA_SCALE / 2) / POT_EMA_SCALE);
}

// Color index 0..10 from the poti, with hysteresis around the boundaries
static uint8_t Color_IdxFromPot(uint16_t pot, uint8_t oldIdx)
{
  uint8_t idx = pot / 400;
  if (idx > 10) idx = 10;
  if (oldIdx == COLOR_IDX_INVALID || idx == oldIdx) return idx;
  // only accept the new index if the poti is clearly inside it
  int lo = oldIdx * 400 - COLOR_POT_HYSTERESIS;
  int hi = (oldIdx + 1) * 400 + COLOR_POT_HYSTERESIS;
  if ((int)pot >= lo && (int)pot < hi) return oldIdx;
  return idx;
}

// true if the new speed should be sent to the hub (filters ADC noise)
static bool Speed_Changed(int t, int newSpeed)
{
  int oldSpeed = s_tTrains[t].u16StateDrivePot;
  if (newSpeed == oldSpeed) return false;
  if (newSpeed == 0 || oldSpeed == 0) return true;
  if ((newSpeed > 0) != (oldSpeed > 0)) return true;   // direction change
  if ((millis() - s_tTrains[t].u32LastSpeedCmdMs) < SPEED_CMD_MIN_INTERVAL_MS) return false;
  return abs(newSpeed - oldSpeed) >= SPEED_HYSTERESIS;
}

static void Play_SoundForPot(int t, uint16_t snd)
{
  if (snd < 819)
  {
    Serial.println("PlaySound: HORN");
    Hub_PlaySound(t, DuploTrainBaseSound::HORN);
  }
  else if (snd < 1638)
  {
    Serial.println("PlaySound: BRAKE");
    Hub_PlaySound(t, DuploTrainBaseSound::BRAKE);
  }
  else if (snd < 2457)
  {
    Serial.println("PlaySound: STATION_DEPARTURE");
    Hub_PlaySound(t, DuploTrainBaseSound::STATION_DEPARTURE);
  }
  else if (snd < 3276)
  {
    Serial.println("PlaySound: WATER_REFILL");
    Hub_PlaySound(t, DuploTrainBaseSound::WATER_REFILL);
  }
  else
  {
    Serial.println("PlaySound: STEAM");
    Hub_PlaySound(t, DuploTrainBaseSound::STEAM);
  }
}

// Diagnostics: print every sensor value with a timestamp (serial command "run")
static volatile bool g_bTraceSensors = false;

// Called from the NimBLE task: no BLE writes here (a confirmed write would wait
// for the NimBLE task itself -> deadlock), the stop tile is handled in loop()
void colorSensorCallback(void *hub, byte portNumber, DeviceType deviceType, uint8_t *pData)
{
  Lpf2Hub *myHub = (Lpf2Hub *)hub;

  if (deviceType == DeviceType::DUPLO_TRAIN_BASE_COLOR_SENSOR)
  {
    int t = Find_TrainIndex(myHub);
    if (t < 0) return;
    int color = myHub->parseColor(pData);
    if (g_bTraceSensors) { Serial.print(millis()); Serial.print(" ms  "); }
    Serial.print("Color: ");
    // sensor may report NONE (255) -> COLOR_STRING has only NUM_COLORS + 1 entries
    if (color >= 0 && color <= (int)NUM_COLORS)
      Serial.println(COLOR_STRING[color]);
    else
      Serial.println(color);

    TRAIN_DEFINE &tr = s_tTrains[t];
    if (color != tr.i16LastColor)
    {
      tr.u32ColorSinceMs = millis();
      tr.i16LastColor = (int16_t)color;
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
    s_tTrains[trainIdx].u32MeasuredMs = millis();
    if (g_bTraceSensors)
    {
      Serial.print(millis()); Serial.print(" ms  speedometer "); Serial.println(speed);
    }
    s_tTrains[trainIdx].bMeasuredSpeedValid = true;
  }
}

// Stop tile: stop the train and play the horn once. Handled once per tile;
// a train already standing still (e.g. started on the tile) is not stopped
// again, so it can drive off the tile.
// ctrlTrain is the train whose direction buttons control train t.
static void Check_StopTile(int t, int ctrlTrain)
{
  TRAIN_DEFINE &tr = s_tTrains[t];
  unsigned long since = tr.u32ColorSinceMs;
  if (tr.i16LastColor != (int16_t)STOP_TILE_COLOR)
  {
    tr.bStopTileHandled = false;
    return;
  }
  if (tr.bStopTileHandled || (millis() - since) < STOP_TILE_DEBOUNCE_MS) return;
  tr.bStopTileHandled = true;
  if (tr.u16StateDrivePot == 0) return;

  Serial.print("Train "); Serial.print(t + 1); Serial.println(" stop tile -> stop + horn");
  Set_MotorSpeed(t, 0);
  // clear the direction so the user has to press the drive button again
  // (in sync mode this stops the other train as well)
  s_tTrains[ctrlTrain].u8StateDriveFwdPin = 0u;
  s_tTrains[ctrlTrain].u8StateDriveBackwdPin = 0u;
  Hub_PlaySound(t, DuploTrainBaseSound::HORN);
}

// Speed (0..leaderSpeed) of the follower in sync mode: the leader's set speed
// scaled by the color poti (full poti = 100 %).
static int Get_FollowerSpeed(int leaderSpeed)
{
  static unsigned long s_u32LastPrintMs = 0;

  int percent = (g_u16ColorPot * 100 + 2047) / 4095;
  int speed = leaderSpeed * percent / 100;
  if (speed < 5) speed = 0;                 // same dead zone as the poti

  unsigned long now = millis();
  if ((now - s_u32LastPrintMs) >= SYNC_DEBUG_PRINT_MS)
  {
    s_u32LastPrintMs = now;
    Serial.print("SYNC leader speed "); Serial.print(leaderSpeed);
    Serial.print(" x color poti "); Serial.print(percent);
    Serial.print(" % -> follower "); Serial.println(speed);
  }
  return speed;
}

// Stop the motor if the train does not move for SPEED_NO_MOVEMENT_TIME_MS
// (collision, stalled motor). Only checks that there is any movement, not how
// fast, since the speed depends strongly on battery and load.
// ctrlTrain is the train whose direction buttons control train t
// (t itself, or train 0 in sync mode).
static void Check_SpeedSupervision(int t, int ctrlTrain)
{
#if SPEED_SUPERVISION_ENABLED
  TRAIN_DEFINE &tr = s_tTrains[t];
  int setSpeed = tr.u16StateDrivePot;
  unsigned long now = millis();

  if (abs(setSpeed) < SPEED_SUPERVISION_MIN_SPEED)
  {
    return;
  }

  // moving: a speedometer report since the start from standstill (the old
  // value is stale after a stop) showing a speed above the noise level
  if (tr.bMeasuredSpeedValid
      && (long)(tr.u32MeasuredMs - tr.u32StartMs) >= 0
      && abs(tr.i16MeasuredSpeed) >= SPEED_MOVING_MIN_RAW)
  {
    tr.u32LastMovingMs = now;
    return;
  }

  // grace time counts from the last speed change or the last movement
  unsigned long since = tr.u32LastSpeedCmdMs;
  if ((long)(tr.u32LastMovingMs - since) > 0) since = tr.u32LastMovingMs;
  if ((now - since) >= SPEED_NO_MOVEMENT_TIME_MS)
  {
    Serial.print("Train "); Serial.print(t + 1);
    Serial.print(" Stop Motor - no movement for "); Serial.print(now - since);
    Serial.print(" ms: set "); Serial.print(setSpeed);
    Serial.print(" speedometer "); Serial.println(tr.i16MeasuredSpeed);
    Set_MotorSpeed(t, 0);
    // clear the direction so the user has to press the drive button again
    s_tTrains[ctrlTrain].u8StateDriveFwdPin = 0u;
    s_tTrains[ctrlTrain].u8StateDriveBackwdPin = 0u;
  }
#endif
}

// Port of the device with the given type, or the classic Duplo port as fallback
static byte Resolve_Port(Lpf2Hub &hub, DeviceType type, DuploTrainHubPort fallback, const char *name)
{
  byte port = hub.getPortForDeviceType((byte)type);
  if (port == 255)
  {
    port = (byte)fallback;
    Serial.print("  "); Serial.print(name);
    Serial.print(": device type not found, using default port 0x"); Serial.println(port, HEX);
  }
  else
  {
    Serial.print("  "); Serial.print(name);
    Serial.print(": port 0x"); Serial.println(port, HEX);
  }
  return port;
}

// The LWP characteristic of the hub's BLE connection (Legoino keeps its own copy private)
static NimBLERemoteCharacteristic *Get_HubCharacteristic(Lpf2Hub &hub)
{
  NimBLEClient *client = NimBLEDevice::getClientByPeerAddress(hub.getHubAddress());
  if (client == nullptr) return nullptr;
  NimBLERemoteService *service = client->getService(LPF2_UUID);
  if (service == nullptr) return nullptr;
  return service->getCharacteristic(LPF2_CHARACHTERISTIC);
}

// Print what the hub reports, to diagnose hub revisions (e.g. Hub No. 5 vs. No. 16)
static void Print_HubInfo(int t)
{
  Lpf2Hub &hub = s_tTrains[t].sHub;
  Serial.print("Train "); Serial.print(t + 1);
  Serial.print(" hub name '"); Serial.print(hub.getHubName().c_str());
  Serial.print("' address "); Serial.print(hub.getHubAddress().toString().c_str());
  Serial.print(" hub type "); Serial.print((int)hub.getHubType());
  Serial.println(" (5 = Duplo train hub, 0 = unknown)");
  for (int p = 0; p < 0x80; ++p)
  {
    if (hub.getDeviceIndexForPortNumber((byte)p) >= 0)
    {
      Serial.print("  port 0x"); Serial.print(p, HEX);
      Serial.print(" device type "); Serial.println(hub.getDeviceTypeForPortNumber((byte)p));
    }
  }
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

// Wait ms. Returns false if aborted
// (any serial input) or the hub disconnected.
static bool Run_Wait(int t, unsigned long ms)
{
  unsigned long start = millis();
  while ((millis() - start) < ms)
  {
    if (Serial.available() || !s_tTrains[t].sHub.isConnected()) return false;
    delay(RUN_WAIT_STEP_MS);
  }
  return true;
}

// Diagnostics: drive train t at one speed for ms and print every sensor value
static void Run_SpeedTest(int t, int speed, unsigned long ms)
{
  Serial.print("=== run train "); Serial.print(t + 1); Serial.print(" speed "); Serial.print(speed);
  Serial.print(" for "); Serial.print(ms); Serial.println(" ms (any character aborts) ===");
  while (Serial.available()) Serial.read();
  g_bTraceSensors = true;
  Serial.print(millis()); Serial.print(" ms  cmd speed "); Serial.println(speed);
  Set_MotorSpeed(t, speed);
  bool ok = Run_Wait(t, ms);
  Serial.print(millis()); Serial.println(" ms  cmd speed 0");
  Set_MotorSpeed(t, 0);
  delay(500);
  g_bTraceSensors = false;
  s_tTrains[t].u8StateDriveFwdPin = 0u;
  s_tTrains[t].u8StateDriveBackwdPin = 0u;
  while (Serial.available()) Serial.read();
  Serial.println(ok ? "=== run done ===" : "=== run aborted ===");
}

// Serial commands (115200 baud, send with newline):
//   run<1..4> <speed> <s> - drive train 1..4 and trace all sensors
static void Handle_SerialCommands()
{
  static char buf[32];
  static uint8_t len = 0;
  while (Serial.available())
  {
    char c = (char)Serial.read();
    if (c != '\n' && c != '\r')
    {
      if (len < sizeof(buf) - 1) buf[len++] = c;
      continue;
    }
    if (len == 0) continue;
    buf[len] = '\0';
    len = 0;

    if (strncmp(buf, "run", 3) == 0)
    {
      // run<1..4> <speed -100..100> <seconds 1..10>
      int num = 0, speed = 0, sec = 0;
      if (sscanf(buf, "run%d %d %d", &num, &speed, &sec) != 3 || num < 1 || num > NUM_TRAINS
          || speed < -100 || speed > 100 || sec < 1 || sec > 10)
      {
        Serial.println("usage: run<1..4> <speed -100..100> <seconds 1..10>, e.g. run2 50 2");
      }
      else if (s_tTrains[num - 1].eState != TRAIN_STATE_CONNECTED)
      {
        Serial.println("run: train not connected (or in sync mode)");
      }
      else
      {
        Run_SpeedTest(num - 1, speed, sec * 1000UL);
      }
    }
    else
    {
      Serial.print("unknown command '"); Serial.print(buf); Serial.println("' (commands: run<1..4> <speed> <s>)");
    }
  }
}

static void Setup_Button(Bounce2::Button &btn, int pin)
{
  // buttons are active HIGH -> internal pull-down resistors enabled
  btn.attach(pin, INPUT_PULLDOWN);
  btn.interval(BUTTON_DEBOUNCE_MS);
  btn.setPressedState(HIGH);
}

void setup()
{
  Serial.begin(115200);
  pinMode(trainPins.potMotorPin, INPUT);
  pinMode(trainPins.potColorPin, INPUT);
  pinMode(trainPins.potSoundPin, INPUT);
  s_ioTrains.potMotorPin = trainPins.potMotorPin;
  s_ioTrains.potColorPin = trainPins.potColorPin;
  s_ioTrains.potSoundPin = trainPins.potSoundPin;

  s_ioTrains.lightOut[0] = trainPins.lightOut1;
  s_ioTrains.lightOut[1] = trainPins.lightOut2;
  s_ioTrains.lightOutGlobal = trainPins.lightOutGlobal;
  for (int pin : {s_ioTrains.lightOut[0], s_ioTrains.lightOut[1], s_ioTrains.lightOutGlobal})
  {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  Setup_Button(s_ioTrains.selPrevBtn, trainPins.selPrevPin);
  Setup_Button(s_ioTrains.selNextBtn, trainPins.selNextPin);
  Setup_Button(s_ioTrains.driveFwdBtn, trainPins.driveFwdPin);
  Setup_Button(s_ioTrains.setColorBtn, trainPins.setColorPin);
  Setup_Button(s_ioTrains.hornBtn, trainPins.hornPin);

  for (int i = 0; i < NUM_TRAINS; ++i)
  {
    s_tTrains[i].eState = TRAIN_STATE_IDLE;
    s_tTrains[i].bConnectRequest = false;
    s_tTrains[i].u8MotorPort = (byte)DuploTrainHubPort::MOTOR;
    s_tTrains[i].bNewHub = false;
    s_tTrains[i].u8MultiPort = NEWHUB_MULTI_PORT_DEFAULT;
    s_tTrains[i].u8LedPort = (byte)DuploTrainHubPort::LED;
    s_tTrains[i].pChar = nullptr;
    s_tTrains[i].u32BleWriteErrors = 0;
    s_tTrains[i].u32ColorSinceMs = 0;
    Reset_TrainControls(i);
  }
}

// ---------------------------------------------------------------------------
// Train selection
// ---------------------------------------------------------------------------

static void Print_Sel(int sel)
{
  if (sel == SEL_SYNC)
  {
    Serial.print("SYNC (train "); Serial.print(SYNC_TRAIN_A + 1);
    Serial.print(" + "); Serial.print(SYNC_TRAIN_B + 1); Serial.print(")");
  }
  else
  {
    Serial.print("train "); Serial.print(sel + 1);
  }
}

// Speed poti is ignored until a direction button is pressed once
static void Lock_Speed(int t)
{
  s_tTrains[t].bSpeedLocked = true;
  s_tTrains[t].i16HeldBase = abs(s_tTrains[t].u16StateDrivePot);
}

// Speed knob 0..100 %
static int Knob_Percent()
{
  return (g_u16MotorPot * 100) / 4095;
}

// Speed 0..100 from the poti, or the held speed while locked
static int Get_BaseSpeed(int t)
{
  if (s_tTrains[t].bSpeedLocked) return s_tTrains[t].i16HeldBase;
  int base = Knob_Percent();
  return (base < 5) ? 0 : base;
}

static bool Has_Direction(int t)
{
  return s_tTrains[t].u8StateDriveFwdPin == 1u || s_tTrains[t].u8StateDriveBackwdPin == 1u;
}

// Speed knob below SPEED_KNOB_STOP_PERCENT for SPEED_KNOB_STOP_DELAY_MS: stop
// the train and clear its direction, so it does not start again when the knob
// is turned up (not while the knob is locked after switching trains)
static void Check_KnobStop(int t)
{
  static bool s_bLow = false;
  static unsigned long s_u32LowSinceMs = 0;
  TRAIN_DEFINE &tr = s_tTrains[t];
  if (tr.bSpeedLocked || Knob_Percent() >= SPEED_KNOB_STOP_PERCENT)
  {
    s_bLow = false;
    return;
  }
  if (!s_bLow)
  {
    s_bLow = true;
    s_u32LowSinceMs = millis();
  }
  if (!Has_Direction(t) || (millis() - s_u32LowSinceMs) < SPEED_KNOB_STOP_DELAY_MS) return;
  Serial.print("Train "); Serial.print(t + 1);
  Serial.println(" speed knob below 20 % for 2 s -> stop");
  tr.u8StateDriveFwdPin = 0u;
  tr.u8StateDriveBackwdPin = 0u;
}

static void Enter_Sync()
{
  Serial.println("Enter SYNC mode");
  s_tTrains[SYNC_TRAIN_A].eState = TRAIN_STATE_SYNC_MOVE;
  s_tTrains[SYNC_TRAIN_B].eState = TRAIN_STATE_SYNC_MOVE;
  g_i8SyncDirection = 0;
  g_u32SyncBlinkMs = millis() - SYNC_IDLE_BLINK_MS;   // start blinking at once
  g_bSyncBlinkOn = false;
}

// Both trains back to normal mode. Each keeps driving with its current speed;
// the direction buttons state is taken over from it.
static void Leave_Sync()
{
  Serial.println("Leave SYNC mode");
  for (int t : {SYNC_TRAIN_A, SYNC_TRAIN_B})
  {
    TRAIN_DEFINE &tr = s_tTrains[t];
    if (tr.eState != TRAIN_STATE_SYNC_MOVE) continue;
    tr.eState = TRAIN_STATE_CONNECTED;
    tr.u8StateDriveFwdPin = tr.u16StateDrivePot > 0 ? 1u : 0u;
    tr.u8StateDriveBackwdPin = tr.u16StateDrivePot < 0 ? 1u : 0u;
    // restore the color of the color poti (sync mode shows white/red)
    if (tr.u8StateColorIdx != COLOR_IDX_INVALID && tr.sHub.isConnected())
      Hub_SetLedColor(t, (Color)tr.u8StateColorIdx);
  }
}

// One step backward (-1) or forward (+1) in the selection list.
// The sync entry is skipped unless both of its trains are connected.
static void Select_Step(int dir)
{
  int oldSel = g_iSel;
  int sel = oldSel;
  do
  {
    sel = (sel + dir + NUM_SEL) % NUM_SEL;
  } while (sel == SEL_SYNC && !(Is_Connected(SYNC_TRAIN_A) && Is_Connected(SYNC_TRAIN_B)));

  if (sel == oldSel) return;
  if (oldSel == SEL_SYNC) Leave_Sync();
  g_iSel = sel;
  Serial.print("Selected "); Print_Sel(sel); Serial.println();

  if (sel == SEL_SYNC)
  {
    Enter_Sync();
    Lock_Speed(SYNC_TRAIN_A);
    Ident_Start(SYNC_TRAIN_A);
    Ident_Start(SYNC_TRAIN_B);
  }
  else if (Is_Connected(sel))
  {
    Lock_Speed(sel);
    Ident_Start(sel);
  }
  if (s_tTrains[Ctrl_Train()].bSpeedLocked && s_tTrains[Ctrl_Train()].i16HeldBase > 0)
    Serial.println("  speed knob locked: press the direction button once to take it over");
}

// A train of the sync pair is gone: stop the other one (it must not push or
// pull a train that is no longer controlled) and select train A
static void Check_SyncBroken()
{
  bool a = s_tTrains[SYNC_TRAIN_A].eState == TRAIN_STATE_SYNC_MOVE;
  bool b = s_tTrains[SYNC_TRAIN_B].eState == TRAIN_STATE_SYNC_MOVE;
  if (a == b) return;
  int t = a ? SYNC_TRAIN_A : SYNC_TRAIN_B;
  Serial.print("SYNC broken: stop train "); Serial.println(t + 1);
  Set_MotorSpeed(t, 0);
  s_tTrains[t].eState = TRAIN_STATE_CONNECTED;
  s_tTrains[t].u8StateDriveFwdPin = 0u;
  s_tTrains[t].u8StateDriveBackwdPin = 0u;
  g_iSel = SYNC_TRAIN_A;
}

// ---------------------------------------------------------------------------
// Inputs
// ---------------------------------------------------------------------------

// Log a button press; returns true if the controlled train is connected
static bool Log_Button(const char *name, int t)
{
  Serial.print("Button "); Serial.print(name);
  Serial.print(" -> train "); Serial.print(t + 1);
  if (!Is_Connected(t))
  {
    Serial.println(" ignored: train not connected");
    return false;
  }
  Serial.println();
  return true;
}

// DRIVE button on a stopped train: set the direction (short press forward,
// long press backward)
static void Drive_Start(int t, bool fwd)
{
  TRAIN_DEFINE &tr = s_tTrains[t];
  if (Knob_Percent() < SPEED_KNOB_STOP_PERCENT)
  {
    Serial.println("  -> ignored: speed knob below 20 %");
    return;
  }
  tr.u8StateDriveFwdPin = fwd ? 1u : 0u;
  tr.u8StateDriveBackwdPin = fwd ? 0u : 1u;
  Serial.println(fwd ? "  -> forward" : "  -> backward");
}

// DRIVE button pressed down: the first press after selecting the train unlocks
// the speed knob (a moving train keeps driving), otherwise a moving train
// stops. Returns true if the press is used up by this.
static bool Drive_PressDown(int t)
{
  TRAIN_DEFINE &tr = s_tTrains[t];
  if (tr.bSpeedLocked)
  {
    tr.bSpeedLocked = false;
    if (Has_Direction(t))
    {
      Serial.println("  -> speed knob confirmed");
      return true;
    }
    return false;
  }
  if (Has_Direction(t))
  {
    Serial.println("  -> stop");
    tr.u8StateDriveFwdPin = 0u;
    tr.u8StateDriveBackwdPin = 0u;
    return true;
  }
  return false;
}

void Update_Pins(void)
{
  if (s_ioTrains.selPrevBtn.update() && s_ioTrains.selPrevBtn.pressed())
  {
    Serial.println("Button PREV");
    Select_Step(-1);
  }
  if (s_ioTrains.selNextBtn.update() && s_ioTrains.selNextBtn.pressed())
  {
    Serial.println("Button NEXT");
    Select_Step(+1);
  }

  int t = Ctrl_Train();

  // Every press is logged, so a missed reaction can be told apart:
  // no "Button" line -> input/wiring, "ignored" -> train not connected,
  // "BLE write FAILED" -> Bluetooth.
  // DRIVE: pressing it stops a moving train (or only confirms the speed knob
  // after switching trains). On a stopped train: released before
  // DRIVE_BACKWARD_HOLD_MS = forward (or connect on an empty slot), held
  // DRIVE_BACKWARD_HOLD_MS = backward (fires while held).
  static bool s_bDriveDone = false;   // press already used up
  bool driveChanged = s_ioTrains.driveFwdBtn.update();
  if (driveChanged && s_ioTrains.driveFwdBtn.pressed())
  {
    s_bDriveDone = false;
    if (Is_Connected(t) && Log_Button("DRIVE", t)) s_bDriveDone = Drive_PressDown(t);
  }
  else if (driveChanged && s_ioTrains.driveFwdBtn.released() && !s_bDriveDone)
  {
    if (g_iSel != SEL_SYNC && s_tTrains[t].eState == TRAIN_STATE_IDLE)
    {
      Serial.print("Button DRIVE -> train "); Serial.print(t + 1); Serial.println(": connect");
      s_tTrains[t].bConnectRequest = true;
    }
    else if (Log_Button("DRIVE short", t))
    {
      Drive_Start(t, true);
    }
  }
  if (s_ioTrains.driveFwdBtn.isPressed() && !s_bDriveDone
      && s_ioTrains.driveFwdBtn.currentDuration() >= DRIVE_BACKWARD_HOLD_MS)
  {
    s_bDriveDone = true;
    if (Log_Button("DRIVE long", t)) Drive_Start(t, false);
  }

  // SET COLOR: apply the color poti to the selected train (not in sync mode,
  // there the color poti sets the follower speed)
  if (s_ioTrains.setColorBtn.update() && s_ioTrains.setColorBtn.pressed())
  {
    if (g_iSel == SEL_SYNC)
      Serial.println("Button SET COLOR ignored in sync mode");
    else if (Log_Button("SET COLOR", t))
      s_tTrains[t].bSetColorRequest = true;
  }

  // HORN: press plays the sound, holding it shuts down the hub (not in sync mode)
  static bool s_bHornShutdownDone = false;
  if (s_ioTrains.hornBtn.update() && s_ioTrains.hornBtn.pressed())
  {
    s_bHornShutdownDone = false;
    if (Log_Button("HORN", t)) s_tTrains[t].u8StateHornPin = 1u;
  }
  if (s_ioTrains.hornBtn.isPressed() && !s_bHornShutdownDone
      && s_ioTrains.hornBtn.currentDuration() >= HORN_SHUTDOWN_HOLD_MS)
  {
    s_bHornShutdownDone = true;
    if (g_iSel != SEL_SYNC && s_tTrains[t].eState == TRAIN_STATE_CONNECTED)
    {
      Serial.print("HORN held -> shut down train "); Serial.println(t + 1);
      s_tTrains[t].bShutdownRequest = true;
    }
  }

  g_u16MotorPot = Read_PotFiltered(0, s_ioTrains.potMotorPin);
  g_u16ColorPot = Read_PotFiltered(1, s_ioTrains.potColorPin);
  g_u16SoundPot = Read_PotFiltered(2, s_ioTrains.potSoundPin);

  if (Is_Connected(t)) Check_KnobStop(t);
}

// ---------------------------------------------------------------------------
// LEDs
// ---------------------------------------------------------------------------

// Selection display with the two LEDs:
//   train 1 = LED1, train 2 = LED2, train 3 = both, train 4 = alternating,
//   SYNC = both blinking together.
// Connected: pattern steady, connecting: fast flicker, empty slot: short flash.
static void Update_Leds()
{
  unsigned long now = millis();
  bool phase = ((now / SEL_LED_PATTERN_MS) % 2) == 0;
  bool l1, l2;
  switch (g_iSel)
  {
    case 0:  l1 = true;   l2 = false;  break;
    case 1:  l1 = false;  l2 = true;   break;
    case 2:  l1 = true;   l2 = true;   break;
    case 3:  l1 = phase;  l2 = !phase; break;
    default: l1 = phase;  l2 = phase;  break;   // SYNC
  }

  bool gate = true;
  if (g_iSel != SEL_SYNC)
  {
    TRAIN_STATE st = s_tTrains[g_iSel].eState;
    if (st == TRAIN_STATE_IDLE)
      gate = (now % SEL_LED_EMPTY_PERIOD_MS) < SEL_LED_EMPTY_ON_MS;
    else if (st == TRAIN_STATE_INIT || st == TRAIN_STATE_CONNECT)
      gate = ((now / SEL_LED_CONNECTING_MS) % 2) == 0;
  }
  digitalWrite(s_ioTrains.lightOut[0], (l1 && gate) ? HIGH : LOW);
  digitalWrite(s_ioTrains.lightOut[1], (l2 && gate) ? HIGH : LOW);

  // main LED: on when ready, slow blink in sync mode
  bool g = !Sync_Active() || ((now / 1000UL) % 2) == 0;
  digitalWrite(s_ioTrains.lightOutGlobal, g ? HIGH : LOW);
}

// ---------------------------------------------------------------------------
// Train state machine
// ---------------------------------------------------------------------------

static void Connect_Hub(int t)
{
  Serial.print("Train "); Serial.print(t + 1); Serial.println(" connected to Duplo Hub");
  // give the hub time to report its attached devices (port attach messages)
  delay(500);
  Print_HubInfo(t);
  Lpf2Hub &hub = s_tTrains[t].sHub;
  s_tTrains[t].u8MotorPort = Resolve_Port(hub, DeviceType::DUPLO_TRAIN_BASE_MOTOR, DuploTrainHubPort::MOTOR, "motor");
  byte multiPort = hub.getPortForDeviceType(NEWHUB_DEVICE_TYPE_MULTI);
  s_tTrains[t].bNewHub = (multiPort != 255);
  if (s_tTrains[t].bNewHub) s_tTrains[t].u8MultiPort = multiPort;
  Serial.println(s_tTrains[t].bNewHub ? "  -> Hub No. 16 (new protocol for LED/sound)" : "  -> Hub No. 5");
  if (!s_tTrains[t].bNewHub)
    s_tTrains[t].u8LedPort = Resolve_Port(hub, DeviceType::HUB_LED, DuploTrainHubPort::LED, "LED");
  s_tTrains[t].pChar = Get_HubCharacteristic(hub);
  if (s_tTrains[t].pChar == nullptr)
    Serial.println("  WARNING: LWP characteristic not found, commands cannot be sent");
  byte speedoPort = Resolve_Port(hub, DeviceType::DUPLO_TRAIN_BASE_SPEEDOMETER, DuploTrainHubPort::SPEEDOMETER, "speedometer");
  byte colorPort = Resolve_Port(hub, DeviceType::DUPLO_TRAIN_BASE_COLOR_SENSOR, DuploTrainHubPort::COLOR, "color sensor");
  // connect speed sensor and activate it for updates
  hub.activatePortDevice(speedoPort, speedometerSensorCallback);
  delay(200);
  // connect color sensor and activate it for updates
  hub.activatePortDevice(colorPort, colorSensorCallback);
  Reset_TrainControls(t);
  s_tTrains[t].bConnectRequest = false;
  s_tTrains[t].eState = TRAIN_STATE_CONNECTED;
  if (t == g_iSel) Ident_Start(t);   // show which hub got this slot
}

static bool Any_Connecting()
{
  for (int i = 0; i < NUM_TRAINS; ++i)
    if (s_tTrains[i].eState == TRAIN_STATE_CONNECT) return true;
  return false;
}

// main loop
void loop()
{
  Handle_SerialCommands();
  Update_Pins();
  Check_SyncBroken();

  for (int t = 0; t < NUM_TRAINS; ++t)
  {
    TRAIN_DEFINE &tr = s_tTrains[t];
    switch (tr.eState)
    {
      case TRAIN_STATE_IDLE:
      {
        Reset_TrainControls(t);
        tr.pChar = nullptr;   // BLE connection is gone / not yet there
        if (tr.bConnectRequest)
        {
          tr.bConnectRequest = false;
          tr.eState = TRAIN_STATE_INIT;
        }
        break;
      }
      case TRAIN_STATE_INIT:
      {
        // Legoino uses one global BLE scan: wait until no other train is connecting
        if (!Any_Connecting())
        {
          Serial.print("Train "); Serial.print(t + 1); Serial.println(" scanning for hub");
          tr.sHub.init();
          tr.u32ConnectStartMs = millis();
          tr.eState = TRAIN_STATE_CONNECT;
        }
        break;
      }
      case TRAIN_STATE_CONNECT:
      {
        if (tr.sHub.isConnecting())
        {
          tr.sHub.connectHub();
          if (tr.sHub.isConnected()) Connect_Hub(t);
        }

        if (tr.eState == TRAIN_STATE_CONNECT
            && (millis() - tr.u32ConnectStartMs) >= CONNECT_TIMEOUT_MS)
        {
          Serial.print("Train "); Serial.print(t + 1); Serial.println(" no hub found - back to IDLE");
          NimBLEDevice::getScan()->stop();
          tr.eState = TRAIN_STATE_IDLE;
        }
        break;
      }
      case TRAIN_STATE_CONNECTED:
      {
        if (!tr.sHub.isConnected())
        {
          Serial.print("Train "); Serial.print(t + 1); Serial.println(" disconnected");
          tr.eState = TRAIN_STATE_IDLE;
          Reset_TrainControls(t);
          break;
        }
        if (tr.bShutdownRequest)
        {
          Serial.print("Train "); Serial.print(t + 1); Serial.println(" shut down hub");
          tr.sHub.shutDownHub();
          tr.eState = TRAIN_STATE_IDLE;
          Reset_TrainControls(t);
          break;
        }

        // only the selected train follows the controls, the others keep driving
        if (t == g_iSel)
        {
          if (tr.u8StateHornPin == 1u)
          {
            Serial.print("Train "); Serial.print(t + 1); Serial.print(" ");
            Play_SoundForPot(t, g_u16SoundPot);
            tr.u8StateHornPin = 0u;
          }

          if (tr.bSetColorRequest)
          {
            tr.bSetColorRequest = false;
            uint8_t u8ColorIdx = Color_IdxFromPot(g_u16ColorPot, tr.u8StateColorIdx);
            Serial.print("Train "); Serial.print(t + 1); Serial.print(" Set Color to: ");
            Serial.println(u8ColorIdx);
            Hub_SetLedColor(t, (Color)u8ColorIdx);
            tr.u8StateColorIdx = u8ColorIdx;
          }

          int baseSpeed = Get_BaseSpeed(t);
          int speed = 0;
          if (tr.u8StateDriveFwdPin == 1u)
            speed = baseSpeed;
          else if (tr.u8StateDriveBackwdPin == 1u)
            speed = -baseSpeed;

          if (Speed_Changed(t, speed))
          {
            Serial.print("Train "); Serial.print(t + 1); Serial.print(" Set Speed to: ");
            Serial.println(speed);
            Set_MotorSpeed(t, speed);
          }
        }

        Ident_Process(t);
        Check_SpeedSupervision(t, t);
        Check_StopTile(t, t);
        break;
      }
      case TRAIN_STATE_SYNC_MOVE:
      {
        if (!tr.sHub.isConnected())
        {
          Serial.print("SYNC Train "); Serial.print(t + 1); Serial.println(" disconnected");
          tr.eState = TRAIN_STATE_IDLE;
          Reset_TrainControls(t);
          break;
        }
        const int a = SYNC_TRAIN_A;
        const int b = SYNC_TRAIN_B;

        if (t == a)
        {
          // horn: play the mapped sound on both trains
          if (s_tTrains[a].u8StateHornPin == 1u)
          {
            Serial.print("SYNC train A ");
            Play_SoundForPot(a, g_u16SoundPot);
            if (s_tTrains[b].sHub.isConnected())
            {
              Serial.print("SYNC train B ");
              Play_SoundForPot(b, g_u16SoundPot);
            }
            s_tTrains[a].u8StateHornPin = 0u;
          }

          // LED colors based on the direction (only on change)
          int8_t dir = 0;
          if (s_tTrains[a].u8StateDriveFwdPin == 1u) dir = 1;
          else if (s_tTrains[a].u8StateDriveBackwdPin == 1u) dir = -1;
          if (dir != 0 && dir != g_i8SyncDirection && s_tTrains[b].sHub.isConnected())
          {
            Serial.println(dir > 0 ? "SYNC SetColor: A WHITE, B RED" : "SYNC SetColor: A RED, B WHITE");
            Hub_SetLedColor(a, dir > 0 ? (Color)WHITE : (Color)RED);
            Hub_SetLedColor(b, dir > 0 ? (Color)RED : (Color)WHITE);
          }
          g_i8SyncDirection = dir;

          // no direction: both LEDs blink yellow (not during the identification blink)
          if (dir == 0 && s_tTrains[a].u8IdentSteps == 0 && s_tTrains[b].u8IdentSteps == 0
              && (millis() - g_u32SyncBlinkMs) >= SYNC_IDLE_BLINK_MS)
          {
            g_u32SyncBlinkMs = millis();
            g_bSyncBlinkOn = !g_bSyncBlinkOn;
            Color c = g_bSyncBlinkOn ? (Color)YELLOW : (Color)BLACK;
            Hub_SendLedColor(a, c);
            if (s_tTrains[b].sHub.isConnected()) Hub_SendLedColor(b, c);
          }
        }

        // only train A's direction and the speed poti determine the speed
        int speed0 = Get_BaseSpeed(a);
        if (s_tTrains[a].u8StateDriveFwdPin == 1u) { /* forward */ }
        else if (s_tTrains[a].u8StateDriveBackwdPin == 1u) speed0 = -speed0;
        else speed0 = 0;

        // Trains are coupled back to back: train B drives inverted.
        // The forward running train (positive speed) leads with the poti speed,
        // the backward running train follows with the color poti percentage of
        // the leader's speed so it never pushes the leader off the rails.
        int potSpeed = (t == a) ? speed0 : -speed0;
        int leader = -1;
        if (speed0 > 0) leader = a;
        else if (speed0 < 0) leader = b;

        int speed;
        if (leader < 0 || t == leader)
          speed = potSpeed;
        else
          speed = -Get_FollowerSpeed(abs(speed0));

        if (Speed_Changed(t, speed))
        {
          Serial.print("SYNC Train "); Serial.print(t + 1);
          Serial.print((t == leader) ? " (leader)" : " (follower)");
          Serial.print(" Set Speed: "); Serial.println(speed);
          Set_MotorSpeed(t, speed);
        }

        Ident_Process(t);
        // both trains supervised like in normal mode; a stop of either one
        // clears train A's direction, which stops the other one as well
        Check_SpeedSupervision(t, a);
        Check_StopTile(t, a);
        break;
      }
    }
  }

  Update_Leds();
} // End of loop
