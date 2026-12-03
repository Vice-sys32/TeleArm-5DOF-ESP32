#include <ESP32Servo.h>
#include <WebServer.h>
#include <WiFi.h>

// ===================== SETTINGS YOU CAN TUNE =====================
const char *WIFI_SSID = "VICE"; // must be 2.4 GHz
const char *WIFI_PASS = "vice1234";

const int NUM_J = 5; // Updated to 5 servos
const char *NAMES[NUM_J] = {"Base", "Shoulder", "Elbow", "Claw", "Gripper"};
const int PINS[NUM_J] = {
    14, 27, 25, 33,
    32}; // Added pin 32 for the Gripper (change if wired elsewhere)

// Safe range per joint based on your new limits
const float LIM_MIN[NUM_J] = {0, 0, 0, 60, 20};
const float LIM_MAX[NUM_J] = {180, 180, 180, 160,
                              135}; // Fixed missing '}' syntax error here

// Flip a joint's direction here if it moves the wrong way
const bool INVERT[NUM_J] = {false, false, false, false, false};

float maxSpeed = 120.0;
float accelAmount =
    450.0; // ADDED: Changed from 'const float ACCEL' so it can be updated
bool useAccel = true; // ADDED: Toggle to turn acceleration on and off
// =================================================================

Servo servos[NUM_J];
float cur[NUM_J], tgt[NUM_J], vel[NUM_J];
int lastUs[NUM_J];
bool killed = false;

WebServer server(80);
unsigned long lastUpdateMicros = 0;

// Lets the hand-tracking page (running on your laptop) talk to the ESP32
void cors() { server.sendHeader("Access-Control-Allow-Origin", "*"); }

void writeJoint(int j, float angle) {
  angle = constrain(angle, LIM_MIN[j], LIM_MAX[j]);
  float a = INVERT[j] ? 180.0f - angle : angle;
  int us = 600 + (int)((a / 180.0f) * 1700.0f); // 600-2300 us
  if (us != lastUs[j]) {
    servos[j].writeMicroseconds(us);
    lastUs[j] = us;
  }
}

// Attach servos one at a time (avoids a power surge) and go to 90 degrees
void attachAll(int staggerMs) {
  for (int i = 0; i < NUM_J; i++) {
    cur[i] = tgt[i] = constrain(90.0f, LIM_MIN[i], LIM_MAX[i]);
    vel[i] = 0;
    lastUs[i] = -1;
    servos[i].setPeriodHertz(50);
    servos[i].attach(PINS[i], 500, 2400);
    writeJoint(i, cur[i]);
    delay(staggerMs);
  }
}

// Stops the PWM signal: servos go limp, stop pushing and stop buzzing
void detachAll() {
  for (int i = 0; i < NUM_J; i++) {
    servos[i].detach();
    lastUs[i] = -1;
  }
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Robot Arm</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #0f172a; color: #f8fafc; max-width: 480px; margin: 20px auto; padding: 16px; }
    .card { background: #1e293b; padding: 18px; border-radius: 12px; margin-bottom: 16px; }
    h2 { margin-top: 0; color: #38bdf8; font-size: 1.3rem; }
    label { display: block; margin: 14px 0 4px; font-size: 0.9rem; color: #cbd5e1; }
    input[type=range] { width: 100%; accent-color: #38bdf8; }
    button { width: 100%; padding: 12px; border: none; border-radius: 8px; font-weight: bold; cursor: pointer; margin-top: 14px; font-size: 1rem; background: #22c55e; color: #052e16; }
    button.stop { background: #ef4444; color: #fff; }
    #state { font-family: monospace; }
  </style>
</head>
<body>
  <div class="card">
    <h2>Arm Joints (manual)</h2>
    <div id="joints"></div>
    <button onclick="goHome()">Home (90&deg; all)</button>
  </div>
  <div class="card">
    <!-- ADDED: Updated heading to include Acceleration -->
    <h2>Speed & Acceleration</h2>
    
    <label>Max speed: <span id="speedVal">120</span> &deg;/s</label>
    <input type="range" id="speedSlider" min="10" max="600" value="120" oninput="onMove()">

    <!-- ADDED: Acceleration Slider UI -->
    <label>Acceleration: <span id="accelVal">450</span></label>
    <input type="range" id="accelSlider" min="50" max="1000" value="450" oninput="onMove()">

    <!-- ADDED: Acceleration Toggle Button UI -->
    <button id="accelBtn" onclick="toggleAccel()">Acceleration: ON</button>
  </div>
  <div class="card">
    <h2>Safety</h2>
    <div id="state">Servos: ON</div>
    <button class="stop" onclick="cmd('/kill')">STOP - servos off</button>
    <button onclick="cmd('/enable')">Enable servos (go home)</button>
  </div>

  <script>
    let N = 0, lastSend = 0, pending = null;
    let accelOn = true; // ADDED: Variable to track acceleration state

    // ADDED: Function to toggle acceleration state and update button style
    function toggleAccel() {
      accelOn = !accelOn;
      document.getElementById('accelBtn').innerText = 'Acceleration: ' + (accelOn ? 'ON' : 'OFF');
      document.getElementById('accelBtn').style.background = accelOn ? '#22c55e' : '#ef4444';
      send(true); // Send update to ESP32 immediately
    }

    fetch('/info').then(r => r.json()).then(d => {
      N = d.names.length;
      const box = document.getElementById('joints');
      d.names.forEach((nm, i) => {
        box.insertAdjacentHTML('beforeend',
          '<label>' + nm + ': <span id="v' + i + '">90</span>&deg; (actual <span id="l' + i + '">90</span>&deg;)</label>' +
          '<input type="range" id="s' + i + '" min="' + d.min[i] + '" max="' + d.max[i] + '" value="90" oninput="onMove()">');
      });
    });

    function cmd(p) { fetch(p).catch(() => {}); }

    function onMove() {
      for (let i = 0; i < N; i++) document.getElementById('v' + i).innerText = document.getElementById('s' + i).value;
      document.getElementById('speedVal').innerText = document.getElementById('speedSlider').value;
      
      // ADDED: Update the numeric text for acceleration slider
      document.getElementById('accelVal').innerText = document.getElementById('accelSlider').value;
      
      send();
    }

    function goHome() {
      for (let i = 0; i < N; i++) document.getElementById('s' + i).value = 90;
      onMove();
      send(true);
    }

    function send(force) {
      const now = Date.now();
      if (!force && now - lastSend < 80) {
        clearTimeout(pending);
        pending = setTimeout(() => send(true), 90);
        return;
      }
      lastSend = now;
      let q = 'speed=' + document.getElementById('speedSlider').value;
      
      // ADDED: Add acceleration properties to the URL query string sent to the ESP32
      q += '&accel=' + document.getElementById('accelSlider').value;
      q += '&useAccel=' + (accelOn ? '1' : '0'); 
      
      for (let i = 0; i < N; i++) q += '&a' + i + '=' + document.getElementById('s' + i).value;
      fetch('/set?' + q).catch(() => {});
    }

    setInterval(() => {
      if (!N) return;
      fetch('/status').then(r => r.json()).then(d => {
        d.angles.forEach((a, i) => document.getElementById('l' + i).innerText = Math.round(a));
        document.getElementById('state').innerText = 'Servos: ' + (d.killed ? 'OFF' : 'ON');
      }).catch(() => {});
    }, 400);
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  cors();
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleInfo() {
  String j = "{\"names\":[";
  for (int i = 0; i < NUM_J; i++) {
    j += "\"" + String(NAMES[i]) + "\"";
    if (i < NUM_J - 1)
      j += ",";
  }
  j += "],\"min\":[";
  for (int i = 0; i < NUM_J; i++) {
    j += String((int)LIM_MIN[i]);
    if (i < NUM_J - 1)
      j += ",";
  }
  j += "],\"max\":[";
  for (int i = 0; i < NUM_J; i++) {
    j += String((int)LIM_MAX[i]);
    if (i < NUM_J - 1)
      j += ",";
  }
  j += "]}";
  cors();
  server.send(200, "application/json", j);
}

void handleSet() {
  cors();
  if (killed) {
    server.send(200, "text/plain", "KILLED");
    return;
  }

  if (server.hasArg("speed"))
    maxSpeed = constrain(server.arg("speed").toFloat(), 5.0f, 600.0f);

  // ADDED: Parse the newly sent acceleration variables from the web app
  if (server.hasArg("accel"))
    accelAmount = constrain(server.arg("accel").toFloat(), 10.0f, 2000.0f);
  if (server.hasArg("useAccel"))
    useAccel = (server.arg("useAccel") == "1");

  for (int i = 0; i < NUM_J; i++) {
    String key = "a" + String(i);
    if (server.hasArg(key))
      tgt[i] = constrain(server.arg(key).toFloat(), LIM_MIN[i], LIM_MAX[i]);
  }
  server.send(200, "text/plain", "OK");
}

void handleStatus() {
  String j = "{\"angles\":[";
  for (int i = 0; i < NUM_J; i++) {
    j += String(cur[i], 1);
    if (i < NUM_J - 1)
      j += ",";
  }
  j += "],\"killed\":";
  j += killed ? "true" : "false";
  j += "}";
  cors();
  server.send(200, "application/json", j);
}

void handleKill() {
  killed = true;
  detachAll();
  cors();
  server.send(200, "text/plain", "KILLED");
}

void handleEnable() {
  if (killed) {
    attachAll(100); // goes back to 90 degrees on every joint
    killed = false;
  }
  cors();
  server.send(200, "text/plain", "OK");
}

void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  attachAll(250);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to Wi-Fi");
  unsigned long startMs = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startMs < 20000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nESP32 IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println(
        "\nWi-Fi failed. Check name/password and that it is 2.4 GHz.");
  }

  server.on("/", handleRoot);
  server.on("/info", handleInfo);
  server.on("/set", handleSet);
  server.on("/status", handleStatus);
  server.on("/kill", handleKill);
  server.on("/enable", handleEnable);
  server.begin();

  lastUpdateMicros = micros();
}

void loop() {
  server.handleClient();

  if (killed)
    return; // servos are off, nothing to move

  unsigned long now = micros();
  float dt = (now - lastUpdateMicros) / 1000000.0f;

  if (dt >= 0.005f) { // ~200 updates per second
    lastUpdateMicros = now;

    for (int i = 0; i < NUM_J; i++) {
      float dist = tgt[i] - cur[i];

      if (fabs(dist) < 0.05f && fabs(vel[i]) < 1.0f) {
        cur[i] = tgt[i];
        vel[i] = 0;
        writeJoint(i, cur[i]);
        continue;
      }

      // ADDED: Logic to check if acceleration is enabled
      if (useAccel) {
        // Speed is capped by max speed AND by distance left (smooth braking)
        float brakeSpeed = sqrtf(2.0f * accelAmount * fabs(dist));
        float desired = min(maxSpeed, brakeSpeed) * (dist > 0 ? 1.0f : -1.0f);

        // Change velocity gradually (acceleration limit) = no jerks
        float dv = accelAmount * dt;
        if (vel[i] < desired - dv)
          vel[i] += dv;
        else if (vel[i] > desired + dv)
          vel[i] -= dv;
        else
          vel[i] = desired;
      } else {
        // ADDED: If acceleration is off, snap instantly to max speed towards
        // the target
        vel[i] = maxSpeed * (dist > 0 ? 1.0f : -1.0f);
      }

      cur[i] += vel[i] * dt;

      // Don't overshoot the target
      if ((tgt[i] - cur[i]) * dist <= 0) {
        cur[i] = tgt[i];
        vel[i] = 0;
      }

      writeJoint(i, cur[i]);
    }
  }
}