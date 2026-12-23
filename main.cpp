#include <Arduino.h>
/**
 * @file    main.cpp
 * @brief   Gripper control for a single DYNAMIXEL XL330-M288-T servo
 *          driven by an OpenRB-150 controller. The gripper can be
 *          commanded from THREE sources, all active at the same time:
 *
 *            1. ESP32 over UART (WiFi web page / future URCap)  <- NEW
 *            2. UR10 tool digital output TO0 via optocoupler on D1
 *            3. Serial Monitor commands over USB (testing/calibration)
 *
 * @details
 *   The gripper is controlled in Current-based Position Mode. Two limit
 *   positions are defined:
 *
 *      GRIPPER_OPEN_POS   - servo position when the gripper is fully open
 *      GRIPPER_CLOSED_POS - servo position when the gripper is fully closed
 *
 *   All motion commands are clamped between these two limits, so the
 *   gripper physically cannot be driven past the range you configure
 *   below - this protects the mechanism (and whatever it's gripping)
 *   from being over-driven.
 *
 *   ESP32 LINK (Serial3, 115200 baud, newline-terminated text):
 *      Wiring:  ESP32 TX2 (GPIO17) -> OpenRB D13 (RX, SERCOM5)
 *               ESP32 RX2 (GPIO16) -> OpenRB D14 (TX, SERCOM5)
 *               ESP32 GND          -> OpenRB GND
 *
 *      Commands the ESP32 can send:
 *         OPEN        -> open the gripper fully
 *         CLOSE       -> close the gripper fully
 *         POS <n>     -> move to a raw position, e.g. "POS 1500"
 *         FORCE <mA>  -> set the grip force (closing current), e.g. "FORCE 400"
 *         STATUS      -> reply with "STATUS <OPEN|CLOSED> <position>"
 *
 *   GRIP FORCE: the servo runs in current-based position mode, so it
 *   moves to the goal position but never uses more than GRIP_CURRENT_MA
 *   while closing. On an object it stops and holds with that force
 *   instead of stalling at full current.
 *
 *      Replies the OpenRB sends back:
 *         OK <command>         -> command received and started
 *         DONE <OPEN|CLOSED|POS> <position>
 *                              -> motion finished (servo stopped). When
 *                                 closing on an object the servo stalls
 *                                 against it, which also counts as done.
 *         TIMEOUT <position>   -> motion did not finish within
 *                                 MOTION_TIMEOUT_MS (check the mechanism)
 *         ERR <text>           -> unknown command
 *
 *      The DONE reply is what a robot program can wait for instead of
 *      a fixed delay.
 *
 *   UR10 TRIGGER INPUT:
 *      A UR10 tool digital output (DO[0]/TO0) is read through an
 *      optocoupler, which isolates and level-shifts it down to 3.3V
 *      logic before it reaches TRIGGER_PIN (D1). The CB3's tool
 *      outputs are NPN/sinking - "On" pulls the wire to GND, "Off"
 *      leaves it floating - so the optocoupler's input side is wired:
 *
 *          Gray (constant 12V)  -> Optocoupler INPUT+
 *          Blue (TO0, sinking)  -> Optocoupler INPUT-
 *
 *      On the OpenRB-150 side the logic is ACTIVE-LOW:
 *
 *          UR10 TO0 OFF -> optocoupler LED off -> D1 reads HIGH
 *          UR10 TO0 ON  -> optocoupler LED on  -> D1 reads LOW
 *
 *      Each falling edge (HIGH -> LOW) toggles the gripper open/closed.
 *
 *   Hardware:
 *      - OpenRB-150 controller
 *      - 1x DYNAMIXEL XL330-M288-T (default ID = 1, Protocol 2.0)
 *      - Servo connected to any of the OpenRB-150's 4 DYNAMIXEL ports
 *      - ESP32 DevKit V1 on Serial3 (D13/D14) - see wiring above
 *      - Optocoupler OUT -> D1 (TRIGGER_PIN), VCC -> +3V3, GND -> GND
 *      - Optocoupler INPUT+ -> UR10 Gray (12V), INPUT- -> UR10 Blue (TO0)
 *      - Buck converter: UR10 Gray (12V)/Red (GND) -> OpenRB-150 VIN/GND
 *
 *   POWER ORDER: power the OpenRB-150 before (or together with) the
 *   ESP32. If the ESP32 runs while the OpenRB is unpowered, its TX line
 *   back-powers the OpenRB through D13 and the board misbehaves.
 *
 *   Serial Monitor commands (115200 baud, "No line ending" or "Newline"):
 *      o        -> open the gripper fully
 *      c        -> close the gripper fully
 *      p<value> -> move to a raw position value, e.g. "p1800"
 *      g<value> -> set the grip force in mA, e.g. "g400"
 *      s        -> print current status (position, moving, load)
 *      d        -> print diagnostics (voltage, torque, hardware errors)
 *      z        -> zero the encoder at the current physical position
 *
 * @author  (your name)
 * @date    2026
 */

#include <Dynamixel2Arduino.h>

// ---------------------------------------------------------------------------
// Board-specific serial port configuration
// ---------------------------------------------------------------------------
#if defined(ARDUINO_OpenRB)
  #define DXL_SERIAL   Serial1   // DYNAMIXEL ports
  #define DEBUG_SERIAL Serial    // USB / Serial Monitor
  #define ESP_SERIAL   Serial3   // D13 (RX) / D14 (TX) -> ESP32
  const int DXL_DIR_PIN = -1;
#else
  #error "This sketch is written for the OpenRB-150 board. Select it in Tools > Board."
#endif

// ---------------------------------------------------------------------------
// User-configurable parameters
// ---------------------------------------------------------------------------

const uint8_t DXL_ID = 1;
const float DXL_PROTOCOL_VERSION = 2.0;
const int32_t DXL_BAUDRATE = 57600;

int32_t GRIPPER_OPEN_POS = 500;
// Closed target: your calibrated value. The jaws physically meet at about
// 2235, and any object is gripped before that. Because closing is
// current-limited (GRIP_CURRENT_MA below), the servo stops on the object and
// holds it with that force instead of stalling at full current.
int32_t GRIPPER_CLOSED_POS = 2260;

const int32_t GRIPPER_VELOCITY = 150;
const int32_t GRIPPER_ACCELERATION = 40;

/**
 * @brief Grip force, as the maximum motor current (mA) while CLOSING.
 *        This is what decides how hard the gripper squeezes. Higher =
 *        stronger grip, more heat and more current from the robot's tool
 *        connector (~600 mA at 12 V available). Change it live with the
 *        Serial Monitor command "g<value>" (e.g. "g400") or the ESP32
 *        command "FORCE <value>".
 *        XL330-M288 stalls at ~1470 mA at 5 V; start around 300 mA.
 */
int32_t GRIP_CURRENT_MA = 500;

/** Current allowed while OPENING (no object to squeeze, just friction). */
const int32_t OPEN_CURRENT_MA = 500;

/** Safe range for GRIP_CURRENT_MA changes from commands. */
const int32_t GRIP_CURRENT_MIN_MA = 50;
const int32_t GRIP_CURRENT_MAX_MA = 1000;

/** Baud rate of the ESP32 link. Must match Serial2.begin() on the ESP32. */
const uint32_t ESP_BAUDRATE = 115200;

/**
 * @brief Digital pin connected to the optocoupler's OUT terminal,
 *        carrying the (isolated, level-shifted) UR10 trigger signal.
 */
const uint8_t TRIGGER_PIN = 1;

/** Minimum time (ms) between accepted trigger edges (noise/bounce filter). */
const unsigned long TRIGGER_DEBOUNCE_MS = 200;

/**
 * @brief Motion-complete detection. After a move starts, the servo is
 *        given MOTION_START_GRACE_MS to begin moving, then polled every
 *        MOTION_POLL_MS until its MOVING flag clears. If it never clears
 *        within MOTION_TIMEOUT_MS, a TIMEOUT reply is sent instead.
 */
const unsigned long MOTION_START_GRACE_MS = 80;
const unsigned long MOTION_POLL_MS        = 20;
const unsigned long MOTION_TIMEOUT_MS     = 5000;

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

/** Tracks whether the gripper is currently considered open or closed. */
bool gripperIsOpen = true;

/** Previous trigger pin reading, for falling-edge detection. */
int previousTriggerState = HIGH;

/** Timestamp of the last accepted trigger, for debounce filtering. */
unsigned long lastTriggerTime = 0;

/** Line buffer for text commands arriving from the ESP32. */
const size_t ESP_LINE_MAX = 32;
char espLine[ESP_LINE_MAX];
size_t espLineLength = 0;

/**
 * @brief Whole-turn offset of the servo's position counter.
 *        In current-based position mode the XL330 counts whole turns
 *        (multi-turn), so its raw position can read e.g. -14752 instead of
 *        1632 (= -14752 + 4 x 4096). All gripper positions in this file
 *        (800 open, 2260 closed) are "within one turn" values, so every
 *        command adds this offset and every reading subtracts it.
 */
int32_t positionTurnOffset = 0;

/** Moves are refused if the gripper's position is outside this range. */
const int32_t POSITION_SANITY_MARGIN = 400;
bool positionIsSane = true;

/** Motion tracking, so a DONE reply can be sent when a move finishes. */
bool motionInProgress = false;
unsigned long motionStartTime = 0;
unsigned long lastMotionPoll = 0;
const char* motionLabel = "";

// ---------------------------------------------------------------------------
// Function prototypes
// ---------------------------------------------------------------------------

void setupGripper();
int32_t readGripperPosition();
void updateTurnOffset();
void setGripCurrent(int32_t milliAmps);
int32_t clampToGripperLimits(int32_t targetPosition);
void moveGripperTo(int32_t targetPosition, const char* label);
void openGripper();
void closeGripper();
void printGripperStatus();
void handleSerialCommands();
void handleEspCommands();
void processEspCommand(char* command);
void updateMotionStatus();
void zeroCurrentPosition();
void printDiagnostics();
void checkUr10Trigger();

// ---------------------------------------------------------------------------
// setup()
// ---------------------------------------------------------------------------

void setup() {
  DEBUG_SERIAL.begin(115200);
  // NOTE: no "while (!DEBUG_SERIAL) { ; }" here on purpose - that would
  // block setup() forever until a USB connection opens the port,
  // preventing standalone (no computer) operation.

  ESP_SERIAL.begin(ESP_BAUDRATE);

  setupGripper();

  // Optocoupler output is active-low; INPUT_PULLUP keeps D1 HIGH when
  // the UR10 output is off.
  pinMode(TRIGGER_PIN, INPUT_PULLUP);
  previousTriggerState = digitalRead(TRIGGER_PIN);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  DEBUG_SERIAL.println(F("=== Dynamixel Gripper Ready ==="));
  DEBUG_SERIAL.println(F("Commands: o=open  c=close  p<value>=go to position  g<mA>=grip force  s=status  d=diagnostics  z=zero current position"));
  DEBUG_SERIAL.print(F("Grip force: "));
  DEBUG_SERIAL.print(GRIP_CURRENT_MA);
  DEBUG_SERIAL.println(F(" mA (current-based position control)"));
  DEBUG_SERIAL.println(F("UR10 trigger input active on D1 (active-low)."));
  DEBUG_SERIAL.println(F("ESP32 link active on Serial3 (D13 RX / D14 TX)."));

  ESP_SERIAL.println(F("READY"));

  printGripperStatus();
  printDiagnostics();
}

// ---------------------------------------------------------------------------
// loop()
// ---------------------------------------------------------------------------

void loop() {
  handleSerialCommands();
  handleEspCommands();
  checkUr10Trigger();
  updateMotionStatus();
}

// ---------------------------------------------------------------------------
// ESP32 link
// ---------------------------------------------------------------------------

/**
 * @brief Collects characters from the ESP32 into a line buffer without
 *        blocking, and hands each complete line to processEspCommand().
 */
void handleEspCommands() {
  while (ESP_SERIAL.available()) {
    char ch = ESP_SERIAL.read();

    if (ch == '\n' || ch == '\r') {
      if (espLineLength > 0) {
        espLine[espLineLength] = '\0';
        processEspCommand(espLine);
        espLineLength = 0;
      }
    } else if (espLineLength < ESP_LINE_MAX - 1) {
      espLine[espLineLength++] = toupper(ch);
    } else {
      // Line too long - discard it to avoid acting on a garbled command.
      espLineLength = 0;
      ESP_SERIAL.println(F("ERR line too long"));
    }
  }
}

/**
 * @brief Executes one command line received from the ESP32.
 */
void processEspCommand(char* command) {
  DEBUG_SERIAL.print(F("From ESP32: "));
  DEBUG_SERIAL.println(command);

  if (strcmp(command, "OPEN") == 0) {
    ESP_SERIAL.println(F("OK OPEN"));
    openGripper();

  } else if (strcmp(command, "CLOSE") == 0) {
    ESP_SERIAL.println(F("OK CLOSE"));
    closeGripper();

  } else if (strncmp(command, "POS ", 4) == 0) {
    int32_t requestedPosition = atol(command + 4);
    ESP_SERIAL.print(F("OK POS "));
    ESP_SERIAL.println(clampToGripperLimits(requestedPosition));
    moveGripperTo(requestedPosition, "POS");

  } else if (strncmp(command, "FORCE ", 6) == 0) {
    setGripCurrent(atol(command + 6));
    ESP_SERIAL.print(F("OK FORCE "));
    ESP_SERIAL.println(GRIP_CURRENT_MA);

  } else if (strcmp(command, "STATUS") == 0) {
    ESP_SERIAL.print(F("STATUS "));
    ESP_SERIAL.print(gripperIsOpen ? F("OPEN ") : F("CLOSED "));
    ESP_SERIAL.println(readGripperPosition());

  } else {
    ESP_SERIAL.print(F("ERR unknown command: "));
    ESP_SERIAL.println(command);
  }
}

/**
 * @brief Non-blocking check for the end of the current move. Sends
 *        "DONE <label> <position>" to the ESP32 once the servo stops,
 *        or "TIMEOUT <position>" if it takes too long.
 */
void updateMotionStatus() {
  if (!motionInProgress) return;

  unsigned long now = millis();
  unsigned long elapsed = now - motionStartTime;

  if (elapsed < MOTION_START_GRACE_MS) return;
  if (now - lastMotionPoll < MOTION_POLL_MS) return;
  lastMotionPoll = now;

  // A move is finished only when BOTH are true:
  //   - MOVING = 0: the servo is not turning (arrived, or stalled on an object)
  //   - MOVING_STATUS bit 1 (Profile Ongoing) = 0: the servo's own motion
  //     profile has finished. Without this check, the slow start of the
  //     acceleration ramp can look like "not moving" and DONE fires early.
  bool isMoving = dxl.readControlTableItem(MOVING, DXL_ID);
  uint8_t movingStatus = dxl.readControlTableItem(MOVING_STATUS, DXL_ID);
  bool profileOngoing = (movingStatus & 0x02) != 0;

  if (!isMoving && !profileOngoing) {
    motionInProgress = false;
    int32_t position = readGripperPosition();

    ESP_SERIAL.print(F("DONE "));
    ESP_SERIAL.print(motionLabel);
    ESP_SERIAL.print(' ');
    ESP_SERIAL.println(position);

    DEBUG_SERIAL.print(F("Motion done at position: "));
    DEBUG_SERIAL.println(position);

  } else if (elapsed > MOTION_TIMEOUT_MS) {
    motionInProgress = false;
    int32_t position = readGripperPosition();

    ESP_SERIAL.print(F("TIMEOUT "));
    ESP_SERIAL.println(position);

    DEBUG_SERIAL.println(F("Motion TIMEOUT - check the mechanism."));
  }
}

// ---------------------------------------------------------------------------
// UR10 trigger
// ---------------------------------------------------------------------------

/**
 * @brief Watches TRIGGER_PIN for a falling edge (HIGH -> LOW), which
 *        indicates the UR10 has just turned its tool digital output
 *        ON. Each accepted trigger toggles the gripper open/closed.
 */
void checkUr10Trigger() {
  int currentState = digitalRead(TRIGGER_PIN);

  bool fallingEdge = (previousTriggerState == HIGH && currentState == LOW);
  bool debounceOk = (millis() - lastTriggerTime) > TRIGGER_DEBOUNCE_MS;

  if (fallingEdge && debounceOk) {
    lastTriggerTime = millis();
    DEBUG_SERIAL.println(F("UR10 trigger detected."));

    if (gripperIsOpen) {
      closeGripper();
    } else {
      openGripper();
    }
  }

  previousTriggerState = currentState;
}

// ---------------------------------------------------------------------------
// Gripper motion
// ---------------------------------------------------------------------------

void setupGripper() {
  dxl.begin(DXL_BAUDRATE);
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);

  dxl.torqueOff(DXL_ID);
  // Current-based position control: moves to a goal position like before,
  // but never uses more than the Goal Current. That makes the grip force
  // adjustable and stops the servo from stalling at full current.
  dxl.setOperatingMode(DXL_ID, OP_CURRENT_BASED_POSITION);

  // Reboot the servo so its multi-turn counter starts fresh within one
  // turn. Without this, a turn count left over from before (e.g. after
  // the OpenRB restarts while the servo stays powered) makes the position
  // read thousands of counts off, and the servo would spin several turns
  // trying to reach 800.
  dxl.reboot(DXL_ID);
  delay(1000);

  dxl.torqueOff(DXL_ID);
  dxl.writeControlTableItem(PROFILE_VELOCITY, DXL_ID, GRIPPER_VELOCITY);
  dxl.writeControlTableItem(PROFILE_ACCELERATION, DXL_ID, GRIPPER_ACCELERATION);
  dxl.setGoalCurrent(DXL_ID, OPEN_CURRENT_MA, UNIT_MILLI_AMPERE);

  // Hold the current position before enabling torque, so nothing moves
  // at startup.
  updateTurnOffset();
  dxl.setGoalPosition(DXL_ID, dxl.getPresentPosition(DXL_ID));
  dxl.torqueOn(DXL_ID);
}

/**
 * @brief Works out the whole-turn offset (a multiple of 4096) so the
 *        gripper position reads as a 0-4095 "within one turn" value, then
 *        checks that it is inside the calibrated open/closed range.
 */
void updateTurnOffset() {
  int32_t raw = dxl.getPresentPosition(DXL_ID);
  int32_t inTurn = ((raw % 4096) + 4096) % 4096;
  positionTurnOffset = raw - inTurn;

  int32_t lowerBound = min(GRIPPER_OPEN_POS, GRIPPER_CLOSED_POS) - POSITION_SANITY_MARGIN;
  int32_t upperBound = max(GRIPPER_OPEN_POS, GRIPPER_CLOSED_POS) + POSITION_SANITY_MARGIN;
  positionIsSane = (inTurn >= lowerBound && inTurn <= upperBound);

  DEBUG_SERIAL.print(F("Servo raw position "));
  DEBUG_SERIAL.print(raw);
  DEBUG_SERIAL.print(F(" -> gripper position "));
  DEBUG_SERIAL.println(inTurn);

  if (!positionIsSane) {
    DEBUG_SERIAL.println(F("WARNING: gripper position is outside the calibrated range."));
    DEBUG_SERIAL.println(F("Moves are BLOCKED. Check the mechanism, then re-calibrate."));
  }
}

/** Gripper position as a "within one turn" value (same scale as 800/2260). */
int32_t readGripperPosition() {
  return dxl.getPresentPosition(DXL_ID) - positionTurnOffset;
}

/** Sets the grip force (closing current), clamped to a safe range. */
void setGripCurrent(int32_t milliAmps) {
  if (milliAmps < GRIP_CURRENT_MIN_MA) milliAmps = GRIP_CURRENT_MIN_MA;
  if (milliAmps > GRIP_CURRENT_MAX_MA) milliAmps = GRIP_CURRENT_MAX_MA;
  GRIP_CURRENT_MA = milliAmps;

  // If the gripper is currently closed, apply the new force right away.
  if (!gripperIsOpen) {
    dxl.setGoalCurrent(DXL_ID, GRIP_CURRENT_MA, UNIT_MILLI_AMPERE);
  }

  DEBUG_SERIAL.print(F("Grip force set to "));
  DEBUG_SERIAL.print(GRIP_CURRENT_MA);
  DEBUG_SERIAL.println(F(" mA"));
}

int32_t clampToGripperLimits(int32_t targetPosition) {
  int32_t lowerBound = min(GRIPPER_OPEN_POS, GRIPPER_CLOSED_POS);
  int32_t upperBound = max(GRIPPER_OPEN_POS, GRIPPER_CLOSED_POS);

  if (targetPosition < lowerBound) targetPosition = lowerBound;
  if (targetPosition > upperBound) targetPosition = upperBound;

  return targetPosition;
}

/**
 * @brief Sends the servo to a (clamped) position and starts motion
 *        tracking so a DONE reply goes to the ESP32 when it finishes.
 */
void moveGripperTo(int32_t targetPosition, const char* label) {
  int32_t safePosition = clampToGripperLimits(targetPosition);

  if (!positionIsSane) {
    DEBUG_SERIAL.println(F("Move BLOCKED: gripper position is outside the calibrated range."));
    ESP_SERIAL.println(F("ERR position out of range"));
    return;
  }

  dxl.setGoalPosition(DXL_ID, safePosition + positionTurnOffset);

  motionInProgress = true;
  motionStartTime = millis();
  lastMotionPoll = 0;
  motionLabel = label;

  DEBUG_SERIAL.print(F("Moving to position: "));
  DEBUG_SERIAL.println(safePosition);
}

void openGripper() {
  DEBUG_SERIAL.println(F("Opening gripper..."));
  dxl.setGoalCurrent(DXL_ID, OPEN_CURRENT_MA, UNIT_MILLI_AMPERE);
  moveGripperTo(GRIPPER_OPEN_POS, "OPEN");
  gripperIsOpen = true;
  digitalWrite(LED_BUILTIN, LOW);    // USER LED off = open
}

void closeGripper() {
  DEBUG_SERIAL.print(F("Closing gripper with grip force "));
  DEBUG_SERIAL.print(GRIP_CURRENT_MA);
  DEBUG_SERIAL.println(F(" mA..."));
  dxl.setGoalCurrent(DXL_ID, GRIP_CURRENT_MA, UNIT_MILLI_AMPERE);
  moveGripperTo(GRIPPER_CLOSED_POS, "CLOSED");
  gripperIsOpen = false;
  digitalWrite(LED_BUILTIN, HIGH);   // USER LED on = closed
}

// ---------------------------------------------------------------------------
// Status, diagnostics, calibration
// ---------------------------------------------------------------------------

void printGripperStatus() {
  int32_t  presentPosition = readGripperPosition();
  bool     isMoving        = dxl.readControlTableItem(MOVING, DXL_ID);
  int16_t  presentCurrent  = dxl.readControlTableItem(PRESENT_CURRENT, DXL_ID);

  DEBUG_SERIAL.print(F("Position: "));
  DEBUG_SERIAL.print(presentPosition);
  DEBUG_SERIAL.print(F("  Moving: "));
  DEBUG_SERIAL.print(isMoving ? F("yes") : F("no"));
  DEBUG_SERIAL.print(F("  Current: "));
  DEBUG_SERIAL.print(presentCurrent);
  DEBUG_SERIAL.println(F(" mA"));
}

void zeroCurrentPosition() {
  int32_t currentPosition = dxl.getPresentPosition(DXL_ID);

  DEBUG_SERIAL.print(F("Zeroing at current raw position: "));
  DEBUG_SERIAL.println(currentPosition);

  dxl.torqueOff(DXL_ID);

  int32_t existingOffset = dxl.readControlTableItem(HOMING_OFFSET, DXL_ID);
  int32_t rawWithoutOffset = currentPosition - existingOffset;
  int32_t newOffset = -rawWithoutOffset;

  dxl.writeControlTableItem(HOMING_OFFSET, DXL_ID, newOffset);
  dxl.torqueOn(DXL_ID);

  DEBUG_SERIAL.print(F("New homing offset: "));
  DEBUG_SERIAL.println(newOffset);
  DEBUG_SERIAL.println(F("Current position should now read close to 0."));
  updateTurnOffset();
  printGripperStatus();
}

void printDiagnostics() {
  int16_t inputVoltage = dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, DXL_ID);
  uint8_t hwError      = dxl.readControlTableItem(HARDWARE_ERROR_STATUS, DXL_ID);
  bool    torqueState  = dxl.readControlTableItem(TORQUE_ENABLE, DXL_ID);

  DEBUG_SERIAL.println(F("--- Diagnostics ---"));
  DEBUG_SERIAL.print(F("Input voltage: "));
  DEBUG_SERIAL.print(inputVoltage / 10.0);
  DEBUG_SERIAL.println(F(" V"));
  DEBUG_SERIAL.print(F("Torque enabled: "));
  DEBUG_SERIAL.println(torqueState ? F("yes") : F("no"));
  DEBUG_SERIAL.print(F("Hardware error status: 0x"));
  DEBUG_SERIAL.println(hwError, HEX);
  if (hwError == 0) {
    DEBUG_SERIAL.println(F("  -> No hardware errors reported."));
  } else {
    if (hwError & 0x01) DEBUG_SERIAL.println(F("  -> Input Voltage Error"));
    if (hwError & 0x04) DEBUG_SERIAL.println(F("  -> Overheating Error"));
    if (hwError & 0x08) DEBUG_SERIAL.println(F("  -> Motor Encoder Error"));
    if (hwError & 0x10) DEBUG_SERIAL.println(F("  -> Electrical Shock Error"));
    if (hwError & 0x20) DEBUG_SERIAL.println(F("  -> Overload Error"));
  }
  DEBUG_SERIAL.println(F("-------------------"));
}

void handleSerialCommands() {
  if (!DEBUG_SERIAL.available()) return;

  char command = DEBUG_SERIAL.read();

  switch (command) {
    case 'o':
    case 'O':
      openGripper();
      break;

    case 'c':
    case 'C':
      closeGripper();
      break;

    case 's':
    case 'S':
      printGripperStatus();
      break;

    case 'd':
    case 'D':
      printDiagnostics();
      break;

    case 'z':
    case 'Z':
      zeroCurrentPosition();
      break;

    case 'p':
    case 'P': {
      int32_t requestedPosition = DEBUG_SERIAL.parseInt();
      moveGripperTo(requestedPosition, "POS");
      break;
    }

    case 'g':
    case 'G': {
      int32_t requestedCurrent = DEBUG_SERIAL.parseInt();
      setGripCurrent(requestedCurrent);
      break;
    }

    case '\n':
    case '\r':
    case ' ':
      break;

    default:
      DEBUG_SERIAL.println(F("Unknown command. Use: o, c, p<value>, g<mA>, s, d, z"));
      break;
  }
}