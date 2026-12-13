#include "secrets.h"
#include <WiFi.h>
#include <WebServer.h>

// Motor 1 and 2 Pins
const int m1Pins[4] = {13, 12, 14, 27};
const int m2Pins[4] = {26, 25, 33, 32};

// Double-phase full-step sequence
const int stepSequence[4][4] = {
  {1, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 1},
  {1, 0, 0, 1}
};

int stepIndex1 = 0;
int stepIndex2 = 0;
const int stepDelay = 4; 

// Virtual Joystick state
int vJoyX = 0;
int vJoyY = 0;
const int deadzone = 20; // Ignore small movements near the centre

WebServer server(80);

// The HTML, CSS, and JavaScript for the web page
const char* htmlPage = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
  <title>Arm Controller</title>
  <style>
    body { background: #222; color: #fff; font-family: sans-serif; text-align: center; touch-action: none; margin: 0; padding: 20px; }
    #joystick-container { position: relative; width: 240px; height: 240px; background: #444; border-radius: 50%; margin: 40px auto; touch-action: none; }
    #knob { position: absolute; width: 80px; height: 80px; background: #888; border-radius: 50%; top: 80px; left: 80px; pointer-events: none; }
  </style>
</head>
<body>
  <h2>EEZYbotARM MK3</h2>
  <div id="joystick-container">
    <div id="knob"></div>
  </div>
  <script>
    const zone = document.getElementById('joystick-container');
    const knob = document.getElementById('knob');
    let active = false;
    let origin = {x: 120, y: 120}; 
    let lastSend = 0;

    function update(clientX, clientY) {
      const rect = zone.getBoundingClientRect();
      let dx = clientX - rect.left - origin.x;
      let dy = clientY - rect.top - origin.y;
      const dist = Math.sqrt(dx*dx + dy*dy);
      const maxDist = 80; // Limit knob movement
      
      if (dist > maxDist) {
        dx = (dx / dist) * maxDist;
        dy = (dy / dist) * maxDist;
      }
      
      knob.style.transform = `translate(${dx}px, ${dy}px)`;

      // Throttle HTTP requests to every 50ms to prevent overwhelming the ESP32
      const now = Date.now();
      if (now - lastSend > 50) {
        fetch(`/move?x=${Math.round(dx)}&y=${Math.round(dy)}`);
        lastSend = now;
      }
    }

    function resetKnob() {
      active = false;
      knob.style.transform = 'translate(0px, 0px)';
      fetch('/move?x=0&y=0');
    }

    // Touch events for mobile
    zone.addEventListener('touchstart', e => { active = true; update(e.touches[0].clientX, e.touches[0].clientY); });
    zone.addEventListener('touchmove', e => { e.preventDefault(); if(active) update(e.touches[0].clientX, e.touches[0].clientY); }, {passive: false});
    zone.addEventListener('touchend', resetKnob);

    // Mouse events for desktop testing
    zone.addEventListener('mousedown', e => { active = true; update(e.clientX, e.clientY); });
    document.addEventListener('mousemove', e => { if(active) update(e.clientX, e.clientY); });
    document.addEventListener('mouseup', () => { if(active) resetKnob(); });
  </script>
</body>
</html>
)rawliteral";

void setup() {
  Serial.begin(115200);
  
  for(int i = 0; i < 4; i++) {
    pinMode(m1Pins[i], OUTPUT);
    pinMode(m2Pins[i], OUTPUT);
  }
  
  // Configure the ESP32 as a Wi-Fi Access Point
  WiFi.softAP(SECRET_WIFI_SSID, SECRET_WIFI_PASSWORD);
  
  Serial.println("System Ready.");
  Serial.print("Connect to Wi-Fi: " SECRET_WIFI_SSID);
  Serial.print("Open browser and go to IP: ");
  Serial.println(WiFi.softAPIP());

  // Serve the main webpage
  server.on("/", []() {
    server.send(200, "text/html", htmlPage);
  });

  // Handle incoming joystick coordinates
  server.on("/move", []() {
    if (server.hasArg("x") && server.hasArg("y")) {
      vJoyX = server.arg("x").toInt();
      vJoyY = server.arg("y").toInt();
    }
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

void stepMotor(int motor, int direction) {
  if (motor == 1) {
    stepIndex1 = (stepIndex1 + direction + 4) % 4;
    for (int i = 0; i < 4; i++) {
      digitalWrite(m1Pins[i], stepSequence[stepIndex1][i]);
    }
  } else if (motor == 2) {
    stepIndex2 = (stepIndex2 + direction + 4) % 4;
    for (int i = 0; i < 4; i++) {
      digitalWrite(m2Pins[i], stepSequence[stepIndex2][i]);
    }
  }
  delay(stepDelay); 
}

void loop() {
  server.handleClient(); // Keep the web server responsive

  bool motorMoved = false;

  // Evaluate X-axis (Shoulder)
  if (vJoyX < -deadzone) {
    stepMotor(1, 1); 
    motorMoved = true;
  } else if (vJoyX > deadzone) {
    stepMotor(1, -1);
    motorMoved = true;
  }

  // Evaluate Y-axis (Forearm)
  if (vJoyY < -deadzone) {
    stepMotor(2, 1);
    motorMoved = true;
  } else if (vJoyY > deadzone) {
    stepMotor(2, -1);
    motorMoved = true;
  }

  // Small delay to stabilise loop if motors are idle
  if (!motorMoved) {
    delay(1);
  }
}