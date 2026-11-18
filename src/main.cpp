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
// The hub stops the motor if it gets no speed command for a while: the current
// (unchanged) speed is resent at this interval while the motor is running
#define SPEED_RESEND_INTERVAL_MS  1000UL

// When the shared controls switch to the other train, that train keeps its old
// speed until the motor poti is moved by more than this (ADC counts, 0..4095)
#define POT_PICKUP_THRESHOLD      120

// Poti filtering: median of POT_SAMPLES reads (removes spikes), then an
// exponential moving average with weight 1/POT_EMA_DIV (removes noise)
#define POT_SAMPLES               5
#define POT_EMA_DIV               4
#define POT_EMA_SCALE             16
// color index only changes if the poti is this far (ADC counts) past the boundary
#define COLOR_POT_HYSTERESIS      60

// Color tile sounds: at most one every COLOR_SOUND_MIN_INTERVAL_MS, never the
// same sound twice in a row, and at most one pending play (no queue)
#define COLOR_SOUND_MIN_INTERVAL_MS 5000UL

// Diagnostics (serial command "run"): speedometer sampling interval
#define RUN_WAIT_STEP_MS          20UL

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
  volatile unsigned long u32MeasuredMs;  // time of the last speedometer report
  unsigned long u32StartMs;              // time the motor was started from standstill
  unsigned long u32LastSpeedCmdMs;     // last speed CHANGE (settle time, rate limit)
  unsigned long u32LastSpeedTxMs;      // last speed command sent (incl. keep-alive)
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
  // filtered poti values (exponential moving average, scaled by POT_EMA_SCALE)
  int32_t i32PotFilt[3];
  bool bPotFiltValid;
  // motor poti "pickup" after switching trains: hold the old speed until the
  // poti is moved away from the position it had at the switch
  bool bMotorPotHeld;
  uint16_t u16MotorPotHeldAt;
  volatile int16_t i16PendingSound;    // sound requested by the color sensor, -1 = none
  volatile int16_t i16LastTileSound;   // last sound played for a color tile, -1 = none
  volatile unsigned long u32LastTileSoundMs;
} TRAIN_DEFINE;

// Hub No. 16 specifics (from https://github.com/micschr0/duplo-train-10427-ble2mqtt)
#define NEWHUB_DEVICE_TYPE_MULTI  90     // 0x5A, reported on port 0x34
#define NEWHUB_MULTI_PORT_DEFAULT 0x34
#define NEWHUB_SPEAKER_PORT       0x01
#define NEWHUB_SUBCMD_LED         0x04
#define NEWHUB_SUBCMD_HORN        0x07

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
// train that currently owns the shared controls (-1 = none)
static int g_iActiveTrain = -1;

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
  s_tTrains[t].i16PendingSound = -1;
  s_tTrains[t].i16LastTileSound = -1;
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
      Serial.print("Train "); Serial.print(t); Serial.println(" BLE write skipped: not connected");
      return false;
    }
    if (tr.pChar->writeValue(msg, len + 2, true))
    {
      if (attempt > 1)
      {
        Serial.print("Train "); Serial.print(t);
        Serial.print(" BLE write ok after attempt "); Serial.println(attempt);
      }
      return true;
    }
    Serial.print("Train "); Serial.print(t);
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
  s_tTrains[t].u32LastSpeedTxMs = s_tTrains[t].u32LastSpeedCmdMs;
}

// Keep-alive: resend the unchanged speed so the hub does not stop the motor.
// Does not touch the speed change time, so the speed supervision keeps working.
static void Resend_MotorSpeed(int t)
{
  TRAIN_DEFINE &tr = s_tTrains[t];
  if (tr.u16StateDrivePot == 0) return;
  unsigned long now = millis();
  if ((now - tr.u32LastSpeedTxMs) < SPEED_RESEND_INTERVAL_MS) return;
  byte cmd[6] = {0x81, tr.u8MotorPort, 0x11, 0x51, 0x00, Motor_Power(tr.u16StateDrivePot)};
  Hub_Send(t, cmd, sizeof(cmd));
  tr.u32LastSpeedTxMs = now;
}

// Hub No. 16: write mode 1 of the multi port (sub command + value)
static void NewHub_MultiCommand(int t, byte subCmd, byte value)
{
  byte cmd[9] = {0x81, s_tTrains[t].u8MultiPort, 0x11, 0x51, 0x01, subCmd, 0x01, value, 0x00};
  Hub_Send(t, cmd, sizeof(cmd));
}

static void Hub_SetLedColor(int t, Color color)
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

// Median + exponential moving average, per train and poti (0 motor, 1 color, 2 sound)
static uint16_t Read_PotFiltered(int t, int idx, int pin)
{
  int32_t x = (int32_t)Read_PotMedian(pin) * POT_EMA_SCALE;
  int32_t &f = s_tTrains[t].i32PotFilt[idx];
  if (!s_tTrains[t].bPotFiltValid)
    f = x;
  else
    f += (x - f) / POT_EMA_DIV;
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
// for the NimBLE task itself -> deadlock), the sound is played in loop()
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

    int16_t snd = -1;
    if (color == (byte)RED)         snd = (int16_t)DuploTrainBaseSound::BRAKE;
    else if (color == (byte)BLUE)   snd = (int16_t)DuploTrainBaseSound::WATER_REFILL;
    else if (color == (byte)YELLOW) snd = (int16_t)DuploTrainBaseSound::HORN;
    else if (color == (byte)WHITE)  snd = (int16_t)DuploTrainBaseSound::STEAM;
    if (snd < 0) return;

    TRAIN_DEFINE &tr = s_tTrains[t];
    if (tr.i16PendingSound >= 0)
    {
      Serial.println("  tile sound skipped: another one is still pending");
    }
    else if (snd == tr.i16LastTileSound)
    {
      Serial.println("  tile sound skipped: same as previous");
    }
    else if (tr.i16LastTileSound >= 0 && (millis() - tr.u32LastTileSoundMs) < COLOR_SOUND_MIN_INTERVAL_MS)
    {
      Serial.println("  tile sound skipped: less than 5 s since the last one");
    }
    else
    {
      tr.i16PendingSound = snd;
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

// Play a sound requested by the color sensor callback
static void Play_PendingSound(int t)
{
  int16_t snd = s_tTrains[t].i16PendingSound;
  if (snd < 0) return;
  s_tTrains[t].i16PendingSound = -1;
  s_tTrains[t].i16LastTileSound = snd;
  s_tTrains[t].u32LastTileSoundMs = millis();
  Serial.print("Train "); Serial.print(t); Serial.print(" color tile -> PlaySound ");
  Serial.println(snd);
  Hub_PlaySound(t, (DuploTrainBaseSound)snd);
}

// Speed (0..leaderSpeed) of the follower in sync mode: the leader's set speed
// scaled by the color poti of train 0 (full poti = 100 %).
static int Get_FollowerSpeed(int leaderSpeed)
{
  static unsigned long s_u32LastPrintMs = 0;

  int percent = (s_tTrains[0].u16CurrentColorPot * 100 + 2047) / 4095;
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
    Serial.print("Train "); Serial.print(t);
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
  Serial.print("Train "); Serial.print(t);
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

// Wait ms while keeping the motor command alive. Returns false if aborted
// (any serial input) or the hub disconnected.
static bool Run_Wait(int t, unsigned long ms)
{
  unsigned long start = millis();
  while ((millis() - start) < ms)
  {
    if (Serial.available() || !s_tTrains[t].sHub.isConnected()) return false;
    Resend_MotorSpeed(t);
    delay(RUN_WAIT_STEP_MS);
  }
  return true;
}

// Diagnostics: drive train t at one speed for ms and print every sensor value
static void Run_SpeedTest(int t, int speed, unsigned long ms)
{
  Serial.print("=== run train "); Serial.print(t); Serial.print(" speed "); Serial.print(speed);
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
//   run<1|2> <speed> <s> - drive the train of enable button 1 / 2 and trace all sensors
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
      // run<1|2> <speed -100..100> <seconds 1..10>
      int btn = 0, speed = 0, sec = 0;
      if (sscanf(buf, "run%d %d %d", &btn, &speed, &sec) != 3 || btn < 1 || btn > 2
          || speed < -100 || speed > 100 || sec < 1 || sec > 10)
      {
        Serial.println("usage: run<1|2> <speed -100..100> <seconds 1..10>, e.g. run2 50 2");
      }
      else if (s_tTrains[btn - 1].eState != TRAIN_STATE_CONNECTED)
      {
        Serial.println("run: train not connected (or in sync mode)");
      }
      else
      {
        Run_SpeedTest(btn - 1, speed, sec * 1000UL);
      }
    }
    else
    {
      Serial.print("unknown command '"); Serial.print(buf); Serial.println("' (commands: run<1|2> <speed> <s>)");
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
    s_ioTrains.lightOut[i] = (i == 0) ? trainPins.lightOutTrain1 : trainPins.lightOutTrain2;
    pinMode(s_ioTrains.lightOut[i], OUTPUT);
    digitalWrite(s_ioTrains.lightOut[i], LOW);

    // buttons are active HIGH -> internal pull-down resistors enabled (INPUT_PULLDOWN)
    s_ioTrains.enableBtn[i].attach(s_ioTrains.enablePin[i], INPUT_PULLDOWN);
    s_ioTrains.enableBtn[i].interval(BUTTON_DEBOUNCE_MS);
    s_ioTrains.enableBtn[i].setPressedState(HIGH);

    s_tTrains[i].eState = TRAIN_STATE_IDLE;
    s_tTrains[i].u8StateEnablePin = 0u;
    s_tTrains[i].u8MotorPort = (byte)DuploTrainHubPort::MOTOR;
    s_tTrains[i].bNewHub = false;
    s_tTrains[i].u8MultiPort = NEWHUB_MULTI_PORT_DEFAULT;
    s_tTrains[i].u8LedPort = (byte)DuploTrainHubPort::LED;
    s_tTrains[i].pChar = nullptr;
    s_tTrains[i].u32BleWriteErrors = 0;
    s_tTrains[i].bPotFiltValid = false;
    s_tTrains[i].bMotorPotHeld = false;
    s_tTrains[i].u16MotorPotHeldAt = 0;
    s_tTrains[i].i16PendingSound = -1;
    s_tTrains[i].i16LastTileSound = -1;
    s_tTrains[i].u32LastTileSoundMs = 0;
    Reset_TrainControls(i);
    g_u8BlinkStateTrain[i] = BLINK_OFF;
    g_u32BlinkTimerTrain[i] = 0;
  }

  // attach shared control buttons
  s_ioTrains.driveFwdBtn.attach(s_ioTrains.driveFwdPin, INPUT_PULLDOWN);
  s_ioTrains.driveFwdBtn.interval(BUTTON_DEBOUNCE_MS);
  s_ioTrains.driveFwdBtn.setPressedState(HIGH);

  s_ioTrains.driveBckwdBtn.attach(s_ioTrains.driveBckwdPin, INPUT_PULLDOWN);
  s_ioTrains.driveBckwdBtn.interval(BUTTON_DEBOUNCE_MS);
  s_ioTrains.driveBckwdBtn.setPressedState(HIGH);

  s_ioTrains.hornBtn.attach(s_ioTrains.hornPin, INPUT_PULLDOWN);
  s_ioTrains.hornBtn.interval(BUTTON_DEBOUNCE_MS);
  s_ioTrains.hornBtn.setPressedState(HIGH);
  // Global LED pin (all trains) setup
  s_ioTrains.lightOutGlobal = trainPins.lightOutGlobal;
  pinMode(s_ioTrains.lightOutGlobal, OUTPUT);
  digitalWrite(s_ioTrains.lightOutGlobal, LOW);
}

// Log a button press; returns true if there is a train it applies to
static bool Log_Button(const char *name, int activeTrain)
{
  Serial.print("Button "); Serial.print(name);
  if (activeTrain < 0)
  {
    Serial.println(" ignored: no train selected (press an enable button first)");
    return false;
  }
  Serial.print(" -> train "); Serial.print(activeTrain);
  TRAIN_STATE st = s_tTrains[activeTrain].eState;
  if (st != TRAIN_STATE_CONNECTED && st != TRAIN_STATE_SYNC_MOVE)
  {
    Serial.println(" ignored: train not connected");
    return false;
  }
  Serial.println();
  return true;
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

  // Shared drive/horn buttons - apply to active train only.
  // Every press is logged, so a missed reaction can be told apart:
  // no "Button" line -> input/wiring, "ignored" -> no train selected/connected,
  // "BLE write FAILED" -> Bluetooth.
  // Forward and backward are toggles that exclude each other
  if (s_ioTrains.driveFwdBtn.update())
  {
    if (s_ioTrains.driveFwdBtn.isPressed() && Log_Button("FWD", activeTrain))
    {
      s_tTrains[activeTrain].u8StateDriveFwdPin = s_tTrains[activeTrain].u8StateDriveFwdPin == 0u ? 1u : 0u;
      s_tTrains[activeTrain].u8StateDriveBackwdPin = 0u;
      Serial.println(s_tTrains[activeTrain].u8StateDriveFwdPin ? "  -> forward ON" : "  -> forward OFF");
    }
  }

  if (s_ioTrains.driveBckwdBtn.update())
  {
    if (s_ioTrains.driveBckwdBtn.isPressed() && Log_Button("BCKWD", activeTrain))
    {
      s_tTrains[activeTrain].u8StateDriveBackwdPin = s_tTrains[activeTrain].u8StateDriveBackwdPin == 0u ? 1u : 0u;
      s_tTrains[activeTrain].u8StateDriveFwdPin = 0u;
      Serial.println(s_tTrains[activeTrain].u8StateDriveBackwdPin ? "  -> backward ON" : "  -> backward OFF");
    }
  }

  if (s_ioTrains.hornBtn.update())
  {
    if (s_ioTrains.hornBtn.isPressed() && Log_Button("HORN", activeTrain))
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

  g_iActiveTrain = activeTrain;

  // switched to another train: it keeps its old speed until the poti is moved
  static int s_lastActiveTrain = -1;
  if (activeTrain != s_lastActiveTrain)
  {
    if (activeTrain >= 0 && s_tTrains[activeTrain].bPotFiltValid)
    {
      s_tTrains[activeTrain].bMotorPotHeld = true;
      s_tTrains[activeTrain].u16MotorPotHeldAt = Read_PotMedian(s_ioTrains.potMotorPin);
      Serial.print("Train "); Serial.print(activeTrain);
      Serial.println(" selected: keeps its speed until the motor poti is moved");
    }
    s_lastActiveTrain = activeTrain;
  }

  if (activeTrain >= 0)
  {
    TRAIN_DEFINE &tr = s_tTrains[activeTrain];
    if (tr.bMotorPotHeld)
    {
      uint16_t m = Read_PotMedian(s_ioTrains.potMotorPin);
      if (abs((int)m - (int)tr.u16MotorPotHeldAt) > POT_PICKUP_THRESHOLD)
      {
        // poti moved: take over its position (restart the filter there)
        tr.bMotorPotHeld = false;
        tr.i32PotFilt[0] = (int32_t)m * POT_EMA_SCALE;
        tr.u16CurrentMotorPot = m;
        Serial.print("Train "); Serial.print(activeTrain); Serial.println(" motor poti taken over");
      }
    }
    else
    {
      tr.u16CurrentMotorPot = Read_PotFiltered(activeTrain, 0, s_ioTrains.potMotorPin);
    }
    s_tTrains[activeTrain].u16CurrentColorPot = Read_PotFiltered(activeTrain, 1, s_ioTrains.potColorPin);
    s_tTrains[activeTrain].u16CurrentSoundPot = Read_PotFiltered(activeTrain, 2, s_ioTrains.potSoundPin);
    s_tTrains[activeTrain].bPotFiltValid = true;
  }
}

// main loop
void loop()
{
  Handle_SerialCommands();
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
        s_tTrains[t].pChar = nullptr;   // BLE connection is gone / not yet there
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
            Play_SoundForPot(t, s_tTrains[t].u16CurrentSoundPot);
            s_tTrains[t].u8StateHornPin = 0u;
          }

          // compare the color index, not the raw (noisy) ADC value
          uint8_t u8ColorIdx = Color_IdxFromPot(s_tTrains[t].u16CurrentColorPot, s_tTrains[t].u8StateColorIdx);
          if (u8ColorIdx != s_tTrains[t].u8StateColorIdx)
          {
            Serial.print("Train "); Serial.print(t); Serial.print(" Set Color to: ");
            Serial.println(u8ColorIdx);
            Hub_SetLedColor(t, (Color)u8ColorIdx);
            s_tTrains[t].u8StateColorIdx = u8ColorIdx;
          }

          int baseSpeed = (s_tTrains[t].u16CurrentMotorPot * 100) / 4095; // 0..100
          if (baseSpeed < 5) baseSpeed = 0;

          int speed = 0;
          if (s_tTrains[t].u8StateDriveFwdPin == 1u)
            speed = baseSpeed;
          else if (s_tTrains[t].u8StateDriveBackwdPin == 1u)
            speed = -baseSpeed;

          if (Speed_Changed(t, speed))
          {
            Serial.print("Train "); Serial.print(t); Serial.print(" Set Speed to: ");
            Serial.println(speed);
            Set_MotorSpeed(t, speed);
          }
          else
          {
            Resend_MotorSpeed(t);
          }

          Check_SpeedSupervision(t, t);
          Play_PendingSound(t);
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
              Play_SoundForPot(0, s_tTrains[0].u16CurrentSoundPot);
              if (s_tTrains[1].sHub.isConnected())
              {
                Serial.print("SYNC train 1 ");
                Play_SoundForPot(1, s_tTrains[0].u16CurrentSoundPot);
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
                Hub_SetLedColor(0, (Color)WHITE);
                Hub_SetLedColor(1, (Color)RED);
              }
              else
              {
                Serial.println("SYNC SetColor: train0 RED, train1 WHITE");
                Hub_SetLedColor(0, (Color)RED);
                Hub_SetLedColor(1, (Color)WHITE);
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
          // the backward running train follows with the color poti percentage of
          // the leader's speed so it never pushes the leader off the rails.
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
            speed = -Get_FollowerSpeed(abs(speed0));
          }

          if (Speed_Changed(t, speed))
          {
            Serial.print("SYNC Train "); Serial.print(t);
            Serial.print((t == leader) ? " (leader)" : " (follower)");
            Serial.print(" Set Speed: "); Serial.println(speed);
            Set_MotorSpeed(t, speed);
          }
          else
          {
            Resend_MotorSpeed(t);
          }

          // both trains supervised like in normal mode; a stop of either one
          // clears train 0's direction, which stops the other one as well
          Check_SpeedSupervision(t, 0);
          Play_PendingSound(t);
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
