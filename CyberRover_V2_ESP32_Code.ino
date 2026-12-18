/*
 * ============================================================
 * CyberRover V2 - Fixed
 * Board: ESP32 Dev Module (ESP32 DevKit V1)
 *
 * WiFi:
 * SSID: ESP32_Car
 * Password: 12345678
 * Dashboard: http://192.168.4.1
 *
 * L298N:
 * IN1=14, IN2=27, IN3=26, IN4=25
 * ENA / ENB jumpers ON
 *
 * HC-SR04:
 * TRIG=4, ECHO=19
 *
 * SG90:
 * Signal=18
 *
 * Agents:
 * 1. Control Agent
 * 2. Navigation Agent
 * 3. WiFi Security Agent
 * 4. Vision Agent (Laptop results)
 *
 * ============================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_arduino_version.h>

// ============================================================
// SETTINGS
// ============================================================

const char* AP_SSID = "ESP32_Car";
const char* AP_PASS = "12345678";

// Motor pins
const int PIN_IN1 = 14;
const int PIN_IN2 = 27;
const int PIN_IN3 = 26;
const int PIN_IN4 = 25;

// Ultrasonic
const int PIN_TRIG = 4;
const int PIN_ECHO = 19;

// Servo
const int PIN_SERVO = 18;

// Motor direction
const bool LEFT_INVERT  = false;
const bool RIGHT_INVERT = false;

// Distance
const float OBSTACLE_CM  = 25.0;
const float SAFE_CM      = 35.0;
const float MIN_VALID_CM = 2.0;
const float MAX_VALID_CM = 400.0;

const unsigned long ECHO_TIMEOUT_US = 25000UL;

// Servo
const int SERVO_CENTER = 90;
const int SERVO_LEFT   = 140;
const int SERVO_RIGHT  = 40;

const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;
const int SERVO_HZ     = 50;
const int SERVO_BITS   = 16;
const int SERVO_CH     = 0;

// Timing
const unsigned long IDLE_SENSE_INTERVAL_MS = 300;
const unsigned long SENSE_INTERVAL_MS = 100;
const unsigned long MANUAL_TIMEOUT_MS = 600;
const unsigned long REVERSAL_PAUSE_MS = 80;

const unsigned long BRAKE_MS = 350;
const unsigned long SERVO_SETTLE_MS = 500;
const unsigned long SETTLE_MS = 400;
const unsigned long SCAN_PAUSE_MS = 500;

// Turning
const unsigned long TURN_MS_PER_DEG = 7;

const int TURN_DEG_SIDE = 60;
const int TURN_DEG_UTURN = 180;

// Auto safety
const int MAX_AVOIDS = 5;
const unsigned long CLEAR_RUN_MS = 2000;
const int MAX_INVALID_READINGS = 6;

// WiFi
const int MAX_NETS = 30;

// ============================================================
// TYPES AND STATES
// ============================================================

enum RoverMode {
  M_IDLE,
  M_MANUAL,
  M_AUTO,
  M_SCAN
};

enum RoverMotion {
  MO_STOP,
  MO_FWD,
  MO_BACK,
  MO_LEFT,
  MO_RIGHT
};

enum AutoState {
  A_SETTLE,
  A_DRIVE,
  A_BRAKE,
  A_LOOK_LEFT,
  A_LOOK_RIGHT,
  A_TURN,
  A_BLOCKED,
  A_SENSOR_ERROR
};

WebServer server(80);

RoverMode roverMode = M_IDLE;
RoverMotion motion = MO_STOP;

float lastDistance = -1;
float distLeft = -1;
float distRight = -1;

unsigned long lastSense = 0;
unsigned long lastIdleSense = 0;
unsigned long lastManualCmd = 0;

int invalidCount = 0;
int avoidCount = 0;

AutoState autoState = A_SETTLE;

unsigned long autoStateStart = 0;
unsigned long forwardSince = 0;

RoverMotion turnMotion = MO_LEFT;
unsigned long turnMs = 0;

const char* turnLabel = "";

// WiFi scan
bool scanRunning = false;
bool scanInProgress = false;

unsigned long scanFinishedAt = 0;

String scanJson = "[]";
int scanCount = 0;

// Vision
String visionName = "Unknown Person";
int visionId = -1;
String visionDept = "";
String visionRole = "";
String visionStatus = "No Face Detected";
String visionHost = "";

unsigned long visionUpdatedAt = 0;

// ============================================================
// MOTOR CONTROL
// ============================================================

void setSide(int pinA, int pinB, int dir, bool invert) {

  if (invert) {
    dir = -dir;
  }

  digitalWrite(pinA, dir > 0 ? HIGH : LOW);
  digitalWrite(pinB, dir < 0 ? HIGH : LOW);
}

void applyPins(RoverMotion m) {

  int left = 0;
  int right = 0;

  switch (m) {

    case MO_FWD:
      left = 1;
      right = 1;
      break;

    case MO_BACK:
      left = -1;
      right = -1;
      break;

    case MO_LEFT:
      left = -1;
      right = 1;
      break;

    case MO_RIGHT:
      left = 1;
      right = -1;
      break;

    default:
      break;
  }

  setSide(PIN_IN1, PIN_IN2, left, LEFT_INVERT);
  setSide(PIN_IN3, PIN_IN4, right, RIGHT_INVERT);
}

void stopMotors() {

  applyPins(MO_STOP);
  motion = MO_STOP;
}

void setMotion(RoverMotion m) {

  if (m == motion) {
    return;
  }

  if (motion != MO_STOP && m != MO_STOP) {

    applyPins(MO_STOP);
    motion = MO_STOP;

    delay(REVERSAL_PAUSE_MS);
  }

  applyPins(m);
  motion = m;
}

// ============================================================
// SERVO
// ============================================================

#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define SERVO_CORE3
#endif

void servoBegin() {

#ifdef SERVO_CORE3

  bool attached = ledcAttach(
    PIN_SERVO,
    SERVO_HZ,
    SERVO_BITS
  );

  if (!attached) {
    Serial.println("ERROR: Servo attach failed");
  }

#else

  ledcSetup(SERVO_CH, SERVO_HZ, SERVO_BITS);
  ledcAttachPin(PIN_SERVO, SERVO_CH);

#endif
}

void servoWriteAngle(int angle) {

  angle = constrain(angle, 0, 180);

  uint32_t pulseUs =
    SERVO_MIN_US +
    (uint32_t)(SERVO_MAX_US - SERVO_MIN_US)
    * angle / 180;

  uint32_t duty =
    (uint32_t)(
      ((uint64_t)pulseUs *
      ((1UL << SERVO_BITS) - 1)) / 20000UL
    );

#ifdef SERVO_CORE3
  ledcWrite(PIN_SERVO, duty);
#else
  ledcWrite(SERVO_CH, duty);
#endif
}

// ============================================================
// ULTRASONIC SENSOR
// ============================================================

float readDistanceCm() {

  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(5);

  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(
    PIN_ECHO,
    HIGH,
    ECHO_TIMEOUT_US
  );

  // No echo within the measurement window:
  // treat as no obstacle detected within range.
  // This assumes the sensor and wiring are working.
  if (duration == 0) {
    return MAX_VALID_CM;
  }

  float cm = duration * 0.0343f / 2.0f;

  if (cm < MIN_VALID_CM) {
    return -1;
  }

  if (cm > MAX_VALID_CM) {
    return MAX_VALID_CM;
  }

  return cm;
}

float readMedianCm() {

  float values[3];
  int count = 0;

  for (int i = 0; i < 3; i++) {

    float d = readDistanceCm();

    if (d > 0) {
      values[count++] = d;
    }

    delay(35);
  }

  if (count == 0) {
    return -1;
  }

  if (count == 1) {
    return values[0];
  }

  if (count == 2) {
    return (values[0] + values[1]) / 2.0f;
  }

  float a = values[0];
  float b = values[1];
  float c = values[2];

  return max(
    min(a, b),
    min(max(a, b), c)
  );
}

// ============================================================
// NAVIGATION AGENT
// ============================================================

void setAutoState(AutoState s) {

  autoState = s;
  autoStateStart = millis();

  if (s != A_DRIVE) {
    forwardSince = 0;
  }
}

void decideAndTurn() {

  float left = distLeft;
  float right = distRight;

  bool leftValid = left >= MIN_VALID_CM;
  bool rightValid = right >= MIN_VALID_CM;

  if (!leftValid && !rightValid) {

    stopMotors();
    setAutoState(A_SENSOR_ERROR);

    return;
  }

  if (leftValid && !rightValid) {

    if (left >= SAFE_CM) {

      turnMotion = MO_LEFT;
      turnMs = TURN_MS_PER_DEG * TURN_DEG_SIDE;
      turnLabel = "Turning left";

    } else {

      turnMotion = MO_RIGHT;
      turnMs = TURN_MS_PER_DEG * TURN_DEG_UTURN;
      turnLabel = "U-turn";
    }
  }

  else if (!leftValid && rightValid) {

    if (right >= SAFE_CM) {

      turnMotion = MO_RIGHT;
      turnMs = TURN_MS_PER_DEG * TURN_DEG_SIDE;
      turnLabel = "Turning right";

    } else {

      turnMotion = MO_LEFT;
      turnMs = TURN_MS_PER_DEG * TURN_DEG_UTURN;
      turnLabel = "U-turn";
    }
  }

  else {

    if (left >= SAFE_CM || right >= SAFE_CM) {

      if (left >= right) {

        turnMotion = MO_LEFT;
        turnLabel = "Turning left";

      } else {

        turnMotion = MO_RIGHT;
        turnLabel = "Turning right";
      }

      turnMs = TURN_MS_PER_DEG * TURN_DEG_SIDE;

    } else {

      turnMotion = MO_RIGHT;
      turnMs = TURN_MS_PER_DEG * TURN_DEG_UTURN;

      turnLabel = "U-turn (both sides blocked)";
    }
  }

  stopMotors();
  setMotion(turnMotion);

  setAutoState(A_TURN);
}

void updateAuto(unsigned long now) {

  switch (autoState) {

    case A_SETTLE:

      stopMotors();

      if (now - autoStateStart >= SETTLE_MS) {

        servoWriteAngle(SERVO_CENTER);
        setAutoState(A_DRIVE);
      }

      break;

    case A_DRIVE: {

      if (now - lastSense < SENSE_INTERVAL_MS) {
        break;
      }

      lastSense = now;

      float d = readDistanceCm();

      lastDistance = d;

      if (d < 0) {

        stopMotors();
        forwardSince = 0;

        invalidCount++;

        if (invalidCount >= MAX_INVALID_READINGS) {
          setAutoState(A_SENSOR_ERROR);
        }

        break;
      }

      invalidCount = 0;

      if (d <= OBSTACLE_CM) {

        stopMotors();
        forwardSince = 0;

        avoidCount++;

        if (avoidCount > MAX_AVOIDS) {
          setAutoState(A_BLOCKED);
        } else {
          setAutoState(A_BRAKE);
        }

        break;
      }

      if (motion != MO_FWD) {

        setMotion(MO_FWD);
        forwardSince = millis();
      }

      if (forwardSince == 0) {
        forwardSince = now;
      }

      if (now - forwardSince >= CLEAR_RUN_MS) {

        avoidCount = 0;
        forwardSince = now;
      }

      break;
    }

    case A_BRAKE:

      if (now - autoStateStart >= BRAKE_MS) {

        distLeft = -1;
        distRight = -1;

        servoWriteAngle(SERVO_LEFT);

        setAutoState(A_LOOK_LEFT);
      }

      break;

    case A_LOOK_LEFT:

      if (now - autoStateStart >= SERVO_SETTLE_MS) {

        distLeft = readMedianCm();

        servoWriteAngle(SERVO_RIGHT);

        setAutoState(A_LOOK_RIGHT);
      }

      break;

    case A_LOOK_RIGHT:

      if (now - autoStateStart >= SERVO_SETTLE_MS) {

        distRight = readMedianCm();

        servoWriteAngle(SERVO_CENTER);

        decideAndTurn();
      }

      break;

    case A_TURN:

      if (now - autoStateStart >= turnMs) {

        stopMotors();

        servoWriteAngle(SERVO_CENTER);

        lastSense = 0;

        setAutoState(A_SETTLE);
      }

      break;

    case A_BLOCKED:

      stopMotors();
      break;

    case A_SENSOR_ERROR:

      stopMotors();
      break;
  }
}

const char* autoText() {

  switch (autoState) {

    case A_SETTLE:
      return "Preparing";

    case A_DRIVE:
      return motion == MO_FWD
        ? "Driving forward"
        : "Waiting for reading";

    case A_BRAKE:
      return "Obstacle! Stopping";

    case A_LOOK_LEFT:
      return "Scanning left";

    case A_LOOK_RIGHT:
      return "Scanning right";

    case A_TURN:
      return turnLabel;

    case A_BLOCKED:
      return "Blocked - press STOP";

    case A_SENSOR_ERROR:
      return "Sensor error - press STOP";
  }

  return "";
}

// ============================================================
// WIFI SECURITY AGENT
// ============================================================

String jsonEscape(const String& s) {

  String output;
  output.reserve(s.length() + 4);

  for (size_t i = 0; i < s.length(); i++) {

    char c = s[i];

    if (c == '"' || c == '\\') {

      output += '\\';
      output += c;

    } else if ((uint8_t)c < 0x20) {

      output += ' ';

    } else {

      output += c;
    }
  }

  return output;
}

const char* authName(wifi_auth_mode_t type) {

  switch (type) {

    case WIFI_AUTH_OPEN: return "Open";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA";
    case WIFI_AUTH_WPA2_PSK: return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-Ent";
    case WIFI_AUTH_WPA3_PSK: return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";

    default: return "Other";
  }
}

void collectScan(int n) {

  int count = min(n, MAX_NETS);

  String json = "[";

  for (int i = 0; i < count; i++) {

    if (i > 0) json += ',';

    json += "{\"s\":\"";
    json += jsonEscape(WiFi.SSID(i));

    json += "\",\"r\":";
    json += String(WiFi.RSSI(i));

    json += ",\"c\":";
    json += String(WiFi.channel(i));

    json += ",\"e\":\"";
    json += authName(WiFi.encryptionType(i));

    json += "\"}";
  }

  json += "]";

  scanJson = json;
  scanCount = count;
}

void startWiFiScan() {

  if (!scanRunning || scanInProgress) {
    return;
  }

  if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) {
    scanInProgress = true;
    return;
  }

  int result = WiFi.scanNetworks(true, true, true);

  if (result == WIFI_SCAN_RUNNING) {

    scanInProgress = true;

    Serial.println("WiFi scan started");

  } else if (result >= 0) {

    collectScan(result);

    WiFi.scanDelete();

    scanRunning = false;
    scanInProgress = false;

    Serial.println("WiFi scan completed");

  } else {

    scanRunning = false;
    scanInProgress = false;

    Serial.println("WiFi scan could not start");
  }
}

void scanTick() {

  if (scanInProgress) {

    int result = WiFi.scanComplete();

    if (result == WIFI_SCAN_RUNNING) {
      return;
    }

    if (result >= 0 && scanRunning) {

      collectScan(result);

      Serial.print("Networks found: ");
      Serial.println(scanCount);

    } else {

      Serial.println("WiFi scan failed");
    }

    WiFi.scanDelete();

    scanInProgress = false;
    scanRunning = false;

    scanFinishedAt = millis();

    return;
  }

  if (
    scanRunning &&
    millis() - scanFinishedAt >= SCAN_PAUSE_MS
  ) {
    startWiFiScan();
  }
}

// ============================================================
// MODE SUPERVISOR
// ============================================================

void setRoverMode(RoverMode m) {

  stopMotors();

  if (roverMode == M_SCAN && m != M_SCAN) {
    scanRunning = false;
  }

  roverMode = m;

  servoWriteAngle(SERVO_CENTER);

  switch (m) {

    case M_AUTO:

      avoidCount = 0;
      invalidCount = 0;

      distLeft = -1;
      distRight = -1;

      lastDistance = -1;
      lastSense = 0;
      forwardSince = 0;

      setAutoState(A_SETTLE);

      break;

    case M_SCAN:

      scanJson = "[]";
      scanCount = 0;

      scanFinishedAt = 0;
      scanRunning = true;

      break;

    case M_MANUAL:

      lastManualCmd = millis();

      break;

    default:
      break;
  }
}

const char* modeName() {

  switch (roverMode) {

    case M_MANUAL: return "MANUAL";
    case M_AUTO: return "AUTO";
    case M_SCAN: return "SCAN";

    default: return "STOPPED";
  }
}

const char* motionName() {

  switch (motion) {

    case MO_FWD: return "FORWARD";
    case MO_BACK: return "BACKWARD";
    case MO_LEFT: return "LEFT";
    case MO_RIGHT: return "RIGHT";

    default: return "STOP";
  }
}

// ============================================================
// DASHBOARD
// ============================================================

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>CyberRover</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0 auto;padding:14px;background:#0f1419;color:#e6edf3;font-family:Arial,sans-serif;max-width:480px}
h1{font-size:20px;margin:0 0 10px;display:flex;justify-content:space-between}
.card{background:#1a212b;border-radius:12px;padding:12px;margin-bottom:12px}
.row{display:flex;gap:8px;margin-bottom:12px}
.row button{flex:1}
button{background:#2b3645;color:#e6edf3;border:0;border-radius:10px;min-height:54px;font-size:16px;font-weight:600}
button.active{background:#1f6feb}
button:disabled{opacity:.3}
.stop{width:100%;background:#da3633;font-size:22px;min-height:64px;margin-bottom:12px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:12px;touch-action:none}
.pad button{min-height:78px;font-size:30px}
.kv{display:grid;grid-template-columns:auto 1fr;gap:6px 12px;font-size:15px}
.kv b{text-align:right}
.danger{color:#ff7b72}
table{width:100%;border-collapse:collapse;font-size:13px}
th,td{padding:5px 4px;text-align:left;border-bottom:1px solid #2b3645}
#msg{font-size:13px;color:#d29922;min-height:18px}
.small{font-size:12px;color:#8b949e}
input{width:100%;padding:10px;margin:5px 0;border-radius:8px;border:1px solid #2b3645;background:#0f1419;color:#e6edf3}
</style>
</head>
<body>

<h1>CyberRover <span id="conn">connecting...</span></h1>

<div class="card kv">
<span>Mode</span><b id="vMode">-</b>
<span>Motion</span><b id="vMotion">-</b>
<span>Front distance</span><b id="vDist">-</b>
<span id="lrLabel" style="display:none">Left / Right</span>
<b id="vLR" style="display:none">-</b>
<span id="autoLabel" style="display:none">Auto status</span>
<b id="vAuto" style="display:none">-</b>
</div>

<div id="msg"></div>

<div class="row">
<button id="bManual" onclick="setMode('manual')">Manual</button>
<button id="bAuto" onclick="setMode('auto')">Auto</button>
<button id="bScan" onclick="setMode('scan')">Wi-Fi Scan</button>
</div>

<button class="stop" onpointerdown="stopAll(5)">STOP</button>

<div class="pad" id="pad">
<span></span><button data-c="F">&#9650;</button><span></span>
<button data-c="L">&#9664;</button><button data-c="S">&#9632;</button><button data-c="R">&#9654;</button>
<span></span><button data-c="B">&#9660;</button><span></span>
</div>

<div class="card" id="scanCard" style="display:none">
<div id="scanTitle">-</div>
<table>
<thead><tr><th>SSID</th><th>RSSI</th><th>Ch</th><th>Security</th></tr></thead>
<tbody id="nets"></tbody>
</table>
<p class="small">Passive Wi-Fi discovery only.</p>
</div>

<div class="card" id="aiCard">
<b>AI Face Recognition</b>
<img id="camStream" alt="camera" style="width:100%;border-radius:8px;background:#000;display:block;min-height:120px;margin-top:8px">
<div class="kv" style="margin-top:10px">
<span>Camera</span><b id="vCam">-</b>
<span>Person</span><b id="vName">-</b>
<span>ID</span><b id="vId">-</b>
<span>Department</span><b id="vDept">-</b>
<span>Role</span><b id="vRole">-</b>
<span>Status</span><b id="vStatus">-</b>
</div>

<div id="regBox" style="display:none;margin-top:12px">
<b>Register this person</b>
<input id="rName" placeholder="Name">
<input id="rId" placeholder="ID">
<input id="rDept" placeholder="Department">
<input id="rRole" placeholder="Role">
<label><input type="checkbox" id="rConsent" onchange="$('rBtn').disabled=!this.checked"> I have consent to store this person's face data.</label>
<input id="rPin" type="password" placeholder="PIN">
<button id="rBtn" onclick="registerPerson()" disabled style="width:100%">Save to database</button>
<div id="rMsg"></div>
</div>

<details style="margin-top:12px">
<summary>Registered people</summary>
<input id="dPin" type="password" placeholder="PIN">
<button onclick="loadPeople()" style="width:100%">Refresh list</button>
<div id="people"></div>
<div id="dMsg"></div>
</details>
</div>

<script>
const $=id=>document.getElementById(id);

function get(url,ms){
 const controller=new AbortController();
 const timer=setTimeout(()=>controller.abort(),ms||1500);
 return fetch(url,{cache:'no-store',signal:controller.signal})
 .then(r=>r.json()).finally(()=>clearTimeout(timer));
}

function send(url){return get(url).catch(()=>null)}

function say(message){
 $('msg').textContent=message||'';
}

function setMode(mode){
 send('/mode?m='+mode).then(r=>{
  if(r&&!r.ok)say(r.msg);
  poll();
 });
}

function stopAll(retries){
 send('/mode?m=stop').then(r=>{
  if(!r&&retries>0)setTimeout(()=>stopAll(retries-1),300);
  else poll();
 });
}

let holdTimer=null,holdCmd='';

function hold(command){
 holdCmd=command;
 send('/cmd?c='+command);
 clearInterval(holdTimer);
 holdTimer=setInterval(()=>send('/cmd?c='+command),200);
}

function release(){
 if(!holdCmd)return;
 clearInterval(holdTimer);
 holdTimer=null;
 holdCmd='';
 send('/cmd?c=S');
}

document.querySelectorAll('.pad button').forEach(button=>{
 const command=button.dataset.c;

 if(command==='S'){
  button.addEventListener('pointerdown',e=>{
   e.preventDefault();
   send('/cmd?c=S');
  });
  return;
 }

 button.addEventListener('pointerdown',e=>{
  e.preventDefault();
  if(button.setPointerCapture)button.setPointerCapture(e.pointerId);
  hold(command);
 });

 ['pointerup','pointercancel','pointerleave','lostpointercapture']
 .forEach(name=>button.addEventListener(name,release));
});

window.addEventListener('blur',release);
document.addEventListener('visibilitychange',()=>{
 if(document.hidden)release();
});

let lastNets='',scanMode=false;

function render(data){

 scanMode=data.mode==='SCAN';

 $('conn').textContent='connected';
 $('conn').style.color='#7ee787';

 $('vMode').textContent=data.mode;
 $('vMotion').textContent=data.motion;

 if(data.dist>=0){
  $('vDist').textContent=data.dist.toFixed(1)+' cm';
  $('vDist').className=data.dist<=25?'danger':'';
 }else{
  $('vDist').textContent='no valid reading';
  $('vDist').className='danger';
 }

 const isAuto=data.mode==='AUTO';

 ['lrLabel','vLR','autoLabel','vAuto'].forEach(id=>{
  $(id).style.display=isAuto?'':'none';
 });

 if(isAuto){
  $('vLR').textContent=
   (data.dl>=0?data.dl.toFixed(0):'--')+' / '+
   (data.dr>=0?data.dr.toFixed(0):'--')+' cm';
  $('vAuto').textContent=data.auto;
 }

 $('bManual').className=data.mode==='MANUAL'?'active':'';
 $('bAuto').className=isAuto?'active':'';
 $('bScan').className=data.mode==='SCAN'?'active':'';

 document.querySelectorAll('.pad button').forEach(b=>{
  b.disabled=data.mode!=='MANUAL';
 });

 const networks=data.nets||[];
 const show=data.scanning||networks.length>0;

 $('scanCard').style.display=show?'':'none';

 if(show){
  $('scanTitle').textContent=
   (data.scanning?'Scanning...':'Scan completed')+
   ' - '+data.count+' network(s)';

  const key=JSON.stringify(networks);

  if(key!==lastNets){
   lastNets=key;
   const body=$('nets');
   body.textContent='';

   networks.slice().sort((a,b)=>b.r-a.r).forEach(n=>{
    const row=document.createElement('tr');

    [n.s||'(hidden)',n.r+' dBm',n.c,n.e].forEach((v,i)=>{
     const cell=document.createElement('td');
     cell.textContent=v;
     if(i===3&&n.e==='Open')cell.className='danger';
     row.appendChild(cell);
    });

    body.appendChild(row);
   });
  }
 }
}

let busy=false,lost=0;

function poll(){
 if(busy)return;
 busy=true;

 get('/status',1500).then(data=>{
  lost=0;
  render(data);
 }).catch(()=>{
  lost++;
  if(lost>=2){
   $('conn').textContent='connection lost';
   $('conn').style.color='#ff7b72';
  }
 }).finally(()=>busy=false);
}

// Vision
const LAPTOP_PORT=5000;
let streamOn=false,laptopHost='',visionBusy=false;

function setStream(on){
 const image=$('camStream');
 if(!image||on===streamOn)return;

 streamOn=on&&!!laptopHost;

 if(streamOn){
  image.src='http://'+laptopHost+':'+LAPTOP_PORT+'/video?t='+Date.now();
 }else{
  image.removeAttribute('src');
 }
}

function registerPerson(){

 const name=$('rName').value.trim();

 if(!name){
  $('rMsg').textContent='Name is required';
  return;
 }

 if(!laptopHost){
  $('rMsg').textContent='Laptop not connected';
  return;
 }

 if(!$('rConsent').checked){
  $('rMsg').textContent='Consent is required';
  return;
 }

 $('rBtn').disabled=true;
 $('rMsg').textContent='Registering...';

 fetch('http://'+laptopHost+':'+LAPTOP_PORT+'/api/register',{
  method:'POST',
  headers:{
   'Content-Type':'application/json',
   'X-Pin':$('rPin').value
  },
  body:JSON.stringify({
   consent:true,
   name:name,
   id:$('rId').value.trim(),
   department:$('rDept').value.trim(),
   role:$('rRole').value.trim()
  })
 })
 .then(r=>r.json())
 .then(data=>{
  $('rMsg').textContent=data.message||(data.ok?'Saved':'Failed');

  if(data.ok){
   $('rConsent').checked=false;
   $('rPin').value='';
   $('rName').value='';
   $('rId').value='';
   $('rDept').value='';
   $('rRole').value='';
  }
 })
 .catch(()=>{
  $('rMsg').textContent='Cannot reach laptop app.py';
 })
 .finally(()=>{
  $('rBtn').disabled=!$('rConsent').checked;
 });
}

function loadPeople(){

 if(!laptopHost){
  $('dMsg').textContent='Laptop not connected';
  return;
 }

 fetch('http://'+laptopHost+':'+LAPTOP_PORT+'/api/people')
 .then(r=>r.json())
 .then(data=>{
  const box=$('people');
  box.textContent='';

  (data.people||[]).forEach(person=>{
   const row=document.createElement('div');
   row.style.cssText='display:flex;justify-content:space-between;margin:6px 0';

   const label=document.createElement('span');
   label.textContent=person.name;

   const button=document.createElement('button');
   button.textContent='Delete';
   button.style.minHeight='36px';
   button.onclick=()=>deletePerson(person.face_id,person.name);

   row.appendChild(label);
   row.appendChild(button);
   box.appendChild(row);
  });

  if(!(data.people||[]).length)box.textContent='No one registered';
 })
 .catch(()=>{$('dMsg').textContent='Cannot reach laptop app.py';});
}

function deletePerson(faceId,name){

 if(!confirm('Delete '+name+' and their face photos?'))return;

 fetch('http://'+laptopHost+':'+LAPTOP_PORT+'/api/people/'+faceId,{
  method:'DELETE',
  headers:{'X-Pin':$('dPin').value}
 })
 .then(r=>r.json())
 .then(data=>{
  $('dMsg').textContent=data.message||(data.ok?'Deleted':'Failed');
  loadPeople();
 })
 .catch(()=>{$('dMsg').textContent='Cannot reach laptop';});
}

function pollVision(){

 if(visionBusy)return;
 visionBusy=true;

 get('/api/vision',1500).then(data=>{

  if(data.host)laptopHost=data.host;

  if(scanMode){
   setStream(false);
   $('vCam').textContent='paused during Wi-Fi Scan';
   $('vName').textContent='paused';
   $('vId').textContent='-';
   $('vDept').textContent='-';
   $('vRole').textContent='-';
   $('vStatus').textContent='paused';
   $('regBox').style.display='none';
   return;
  }

  const fresh=data.age<=5;

  setStream(fresh);

  $('vCam').textContent=!fresh?'no data':
   (data.status==='Camera offline'?'camera offline':'streaming');

  $('vName').textContent=data.name||'Unknown Person';
  $('vId').textContent=data.id==null?'-':data.id;
  $('vDept').textContent=data.department||'-';
  $('vRole').textContent=data.role||'-';

  $('vStatus').textContent=data.status||'No Face Detected';
  $('vStatus').className=data.status==='Unknown'?'danger':'';

  $('regBox').style.display=data.status==='Unknown'?'':'none';

 }).catch(()=>{
  setStream(false);
  $('vCam').textContent='disconnected';
  $('regBox').style.display='none';
 }).finally(()=>visionBusy=false);
}

setInterval(pollVision,1000);
setInterval(poll,500);

poll();
pollVision();
</script>
</body>
</html>
)rawliteral";

// ============================================================
// HTTP RESPONSE
// ============================================================

void sendJson(int code, bool ok, const char* message) {

  String json = "{\"ok\":";

  json += ok ? "true" : "false";
  json += ",\"msg\":\"";
  json += message;
  json += "\"}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", json);
}

void handleRoot() {

  server.send_P(200, "text/html", PAGE);
}

// ============================================================
// MANUAL CONTROL
// ============================================================

void handleCmd() {

  if (!server.hasArg("c") || server.arg("c").length() == 0) {
    sendJson(400, false, "missing command");
    return;
  }

  if (roverMode != M_MANUAL) {
    sendJson(409, false, "Select Manual mode first");
    return;
  }

  char command = server.arg("c")[0];

  switch (command) {

    case 'F': setMotion(MO_FWD); break;
    case 'B': setMotion(MO_BACK); break;
    case 'L': setMotion(MO_LEFT); break;
    case 'R': setMotion(MO_RIGHT); break;
    case 'S': stopMotors(); break;

    default:
      sendJson(400, false, "unknown command");
      return;
  }

  lastManualCmd = millis();

  sendJson(200, true, "");
}

// ============================================================
// MODE HANDLER
// ============================================================

void handleMode() {

  if (!server.hasArg("m")) {
    sendJson(400, false, "missing mode");
    return;
  }

  String mode = server.arg("m");

  if (mode == "stop") {

    setRoverMode(M_IDLE);
    sendJson(200, true, "Stopped");

    return;
  }

  if (
    (mode == "manual" || mode == "auto") &&
    scanInProgress
  ) {

    sendJson(409, false, "WiFi scan is still running");
    return;
  }

  if (mode == "scan" && scanInProgress) {
    sendJson(409, false, "Previous scan is still running");
    return;
  }

  if (mode == "manual") {

    setRoverMode(M_MANUAL);
    sendJson(200, true, "Manual mode");

  }

  else if (mode == "auto") {

    setRoverMode(M_AUTO);
    sendJson(200, true, "Auto mode");

  }

  else if (mode == "scan") {

    if (roverMode == M_AUTO) {

      sendJson(409, false, "Stop Auto mode first");

    }

    else if (roverMode == M_MANUAL && motion != MO_STOP) {

      sendJson(409, false, "Stop the car first");

    }

    else if (roverMode == M_SCAN && scanRunning) {

      sendJson(200, true, "Scan already running");

    }

    else {

      setRoverMode(M_SCAN);
      sendJson(200, true, "Scanning");
    }
  }

  else {

    sendJson(400, false, "unknown mode");
  }
}

// ============================================================
// STATUS
// ============================================================

void handleStatus() {

  String json;
  json.reserve(300 + scanJson.length());

  json += "{\"mode\":\"";
  json += modeName();
  json += "\"";

  json += ",\"motion\":\"";
  json += motionName();
  json += "\"";

  json += ",\"dist\":";
  json += String(lastDistance, 1);

  json += ",\"dl\":";
  json += String(distLeft, 1);

  json += ",\"dr\":";
  json += String(distRight, 1);

  json += ",\"auto\":\"";
  json += (roverMode == M_AUTO ? autoText() : "");
  json += "\"";

  json += ",\"scanning\":";
  json += (scanRunning ? "true" : "false");

  json += ",\"count\":";
  json += String(scanCount);

  json += ",\"nets\":";
  json += scanJson;

  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// ============================================================
// VISION AGENT
// ============================================================

bool jsonGetString(
  const String& source,
  const char* key,
  String& out
) {

  String pattern = "\"";
  pattern += key;
  pattern += "\":";

  int start = source.indexOf(pattern);

  if (start < 0) return false;

  start += pattern.length();

  while (
    start < (int)source.length() &&
    (source[start] == ' ' || source[start] == '\t')
  ) {
    start++;
  }

  if (start >= (int)source.length()) return false;

  if (source[start] == '"') {

    start++;

    String value;

    while (
      start < (int)source.length() &&
      source[start] != '"'
    ) {

      if (source[start] == '\\' && start + 1 < (int)source.length()) {
        start++;
      }

      value += source[start];
      start++;
    }

    out = value;
    return true;
  }

  int end = start;

  while (
    end < (int)source.length() &&
    source[end] != ',' &&
    source[end] != '}'
  ) {
    end++;
  }

  out = source.substring(start, end);
  out.trim();

  if (out == "null") out = "";

  return true;
}

void handleVisionPost() {

  if (!server.hasArg("plain")) {
    sendJson(400, false, "empty body");
    return;
  }

  String body = server.arg("plain");

  String name, dept, role, status, idText;

  jsonGetString(body, "name", name);
  jsonGetString(body, "department", dept);
  jsonGetString(body, "role", role);
  jsonGetString(body, "status", status);
  jsonGetString(body, "id", idText);

  if (status.length() == 0) {
    sendJson(400, false, "missing status");
    return;
  }

  if (name.length() > 60) name = name.substring(0, 60);
  if (dept.length() > 60) dept = dept.substring(0, 60);
  if (role.length() > 60) role = role.substring(0, 60);
  if (status.length() > 30) status = status.substring(0, 30);

  visionHost = server.client().remoteIP().toString();

  visionStatus = status;

  if (status == "Recognized") {

    visionName = name.length() > 0 ? name : "Unknown Person";

    visionDept = dept;
    visionRole = role;

    visionId = idText.length() > 0 ? idText.toInt() : -1;

    if (visionId <= 0) visionId = -1;

  } else {

    visionName = status == "Unknown" ? "Unknown Person" : "-";

    visionDept = "";
    visionRole = "";
    visionId = -1;
  }

  visionUpdatedAt = millis();

  sendJson(200, true, "ok");
}

void handleVisionGet() {

  String json;
  json.reserve(300);

  json += "{\"name\":\"";
  json += jsonEscape(visionName);

  json += "\",\"id\":";
  json += (visionId > 0 ? String(visionId) : String("null"));

  json += ",\"department\":\"";
  json += jsonEscape(visionDept);

  json += "\",\"role\":\"";
  json += jsonEscape(visionRole);

  json += "\",\"status\":\"";
  json += jsonEscape(visionStatus);

  json += "\",\"host\":\"";
  json += jsonEscape(visionHost);

  json += "\",\"age\":";
  json += String(
    visionUpdatedAt > 0
      ? (millis() - visionUpdatedAt) / 1000UL
      : 9999UL
  );

  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void handleNotFound() {

  server.send(404, "text/plain", "Not found");
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  stopMotors();

  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);

  pinMode(PIN_ECHO, INPUT);

  Serial.begin(115200);
  delay(100);

  Serial.println();
  Serial.println("==============================");
  Serial.println("CyberRover V2 Fixed Starting");
  Serial.println("==============================");

  WiFi.mode(WIFI_AP_STA);

  bool apStarted = WiFi.softAP(AP_SSID, AP_PASS);

  Serial.println(
    apStarted ? "Access Point started" : "Access Point FAILED"
  );

  Serial.print("SSID: ");
  Serial.println(AP_SSID);

  Serial.print("Dashboard: http://");
  Serial.println(WiFi.softAPIP());

  servoBegin();
  servoWriteAngle(SERVO_CENTER);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/cmd", HTTP_GET, handleCmd);
  server.on("/mode", HTTP_GET, handleMode);
  server.on("/status", HTTP_GET, handleStatus);

  server.on("/api/vision", HTTP_POST, handleVisionPost);
  server.on("/api/vision", HTTP_GET, handleVisionGet);

  server.onNotFound(handleNotFound);

  server.begin();

  roverMode = M_IDLE;

  scanRunning = false;
  scanInProgress = false;

  stopMotors();

  Serial.println();
  Serial.println("CyberRover ready.");
  Serial.println("Robot is STOPPED.");
  Serial.println("==============================");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  server.handleClient();

  unsigned long now = millis();

  switch (roverMode) {

    case M_AUTO:

      updateAuto(now);

      break;

    case M_MANUAL:

      if (
        motion != MO_STOP &&
        now - lastManualCmd > MANUAL_TIMEOUT_MS
      ) {
        stopMotors();
      }

      break;

    default:
      break;
  }

  if (
    roverMode != M_AUTO &&
    now - lastIdleSense >= IDLE_SENSE_INTERVAL_MS
  ) {

    lastIdleSense = now;

    lastDistance = readDistanceCm();
  }

  scanTick();

  delay(1);
}
