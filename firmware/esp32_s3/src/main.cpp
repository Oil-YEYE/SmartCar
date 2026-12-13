#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>

#include "DriveController.h"
#include "scan.h"

#include "esp_system.h"


// Web Server


WebServer server(80);


// Web Debug Terminal


String webLog = "";

const int MAX_LOG_LENGTH = 4000;

void addWebLog(const String& message) {

    webLog += message;
    webLog += "\n";

    if (webLog.length() > MAX_LOG_LENGTH) {
        webLog.remove(0, webLog.length() - MAX_LOG_LENGTH);
    }
}


// Webpage


const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <title>ESP32 Debug Terminal</title>
</head>

<body>

<h2>ESP32 Debug Terminal</h2>

<pre id="terminal"
style="
background:#101820;
color:#86efac;
padding:15px;
height:300px;
overflow-y:auto;
font-size:13px;
font-family:monospace;
border-radius:8px;
">Waiting for logs...</pre>

<script>

async function updateTerminal() {

    try {

        const response = await fetch("/logs", {
            cache: "no-store"
        });

        const logs = await response.text();

        const terminal = document.getElementById("terminal");

        terminal.textContent = logs;

        terminal.scrollTop = terminal.scrollHeight;

    }
    catch (error) {

        console.log("Terminal connection failed");

    }

}

updateTerminal();

setInterval(updateTerminal, 500);

</script>

</body>
</html>
)rawliteral";


// Wi-Fi Configuration
const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";


unsigned long previousMillis = 0;


// Function Declaration


void setupWebServer();



// SETUP


void setup() {

    Serial.begin(115200);

    // Initialize Drive Controller
    setupDriveController();

    // Wi-Fi Station Mode
    WiFi.mode(WIFI_STA);

    WiFi.begin(ssid, password);

    Serial.print("Connecting to WiFi");

    while (WiFi.status() != WL_CONNECTED) {

        delay(500);

        Serial.println("Waiting...");
    }

    Serial.println("Connected to WiFi!");

    Serial.println(
        "IP Address: " + WiFi.localIP().toString()
    );

    // OTA
    ArduinoOTA.setHostname("ESP32-Robot");

    ArduinoOTA.begin();

    // Web Server
    setupWebServer();

    // Initialize LiDAR UART
    setupLidarUart();

    // LiDAR TCP Server
    setupLidarTcp();

    Serial.println("OTA Ready!");
    addWebLog("Reset reason: " + String(esp_reset_reason()));
}



// LOOP


void loop() {

    ArduinoOTA.handle();

    server.handleClient();

    // Update Drive Controller
    updateDriveController();

    // Handle LiDAR TCP Client
    handleLidarTcp();

    // Process LiDAR data
    readLidarUart();

    sendLidarTcpData();

}



// WEB SERVER ROUTES


void setupWebServer() {

    // Debug Logs
    server.on("/logs", HTTP_GET, []() {

        server.sendHeader(
            "Cache-Control",
            "no-store"
        );

        server.send(
            200,
            "text/plain",
            webLog
        );
    });


    server.on("/encoder",HTTP_GET, []() {
        int64_t leftCount = getCurrentLeftCount();
        int64_t rightCount = getCurrentRightCount();

        String json = "{";
        json += "\"left\":" + String((long long)leftCount) + ",";
        json += "\"right\":" + String((long long)rightCount);
        json += "}";

        server.send(
            200,
            "application/json",
            json
        );
    });
    // ROS2 Drive Command
    server.on("/drive", HTTP_GET, []() {

        if (!server.hasArg("left") ||
            !server.hasArg("right")) {

            server.send(
                400,
                "text/plain",
                "Missing wheel speed"
            );

            return;
        }

        float left = server.arg("left").toFloat();

        float right = server.arg("right").toFloat();

        // Send target speed to DriveController
        setTargetAngular(left, right);
        
        server.send(
            200,
            "text/plain",
            "OK"
        );
    });


    // Homepage
    server.on("/", HTTP_GET, []() {

        server.send_P(
            200,
            "text/html",
            webpage
        );
    });


    server.begin();

    Serial.println("WebServer Ready!");
}