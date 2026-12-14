#include "comms.h"
#include "config.h"

#include <ArduinoJson.h>
#include <WebServer.h>
#include <WiFi.h>

namespace {
WebServer server(HTTP_SERVER_PORT);
SystemState* gState = nullptr;
SemaphoreHandle_t gMutex = nullptr;

void sendCorsHeaders() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void handleOptions() {
    sendCorsHeaders();
    server.send(204);
}

void handleStatus() {
    sendCorsHeaders();
    JsonDocument doc;

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        doc["mode"] = (gState->mode == ControlMode::AUTO_PID) ? "AUTO" : "MANUAL";
        doc["current_angle_deg"] = gState->currentAngleDeg;
        doc["target_angle_deg"] = gState->targetAngleDeg;
        doc["current_steps"] = gState->currentSteps;
        doc["as5600_motor_deg"] = gState->as5600MotorDeg;
        doc["as5600_connected"] = gState->as5600Connected;
        doc["is_moving"] = gState->isMoving;
        doc["is_homing"] = gState->isHoming;
        doc["target_luminance"] = gState->targetLuminance;
        doc["measured_luminance"] = gState->measuredLuminance;
        doc["uptime_ms"] = millis();
        xSemaphoreGive(gMutex);
    }

    String response;
    serializeJson(doc, response);
    server.send(200, "application/json", response);
}

void handleTarget() {
    sendCorsHeaders();
    if (!server.hasArg("plain")) {
        server.send(400, "application/json", "{\"error\":\"Missing JSON body\"}");
        return;
    }

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, server.arg("plain"));
    if (err) {
        server.send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (doc["angle_deg"].is<float>()) {
            gState->requestedAngleDeg = doc["angle_deg"].as<float>();
            gState->hasNewAngleCmd = true;
        }
        if (doc["target_luminance"].is<float>()) {
            gState->targetLuminance = doc["target_luminance"].as<float>();
        }
        if (doc["measured_luminance"].is<float>()) {
            gState->measuredLuminance = doc["measured_luminance"].as<float>();
        }
        xSemaphoreGive(gMutex);
    }

    server.send(200, "application/json", "{\"ok\":true}");
}

void handleMode() {
    sendCorsHeaders();
    if (!server.hasArg("plain")) {
        server.send(400, "application/json", "{\"error\":\"Missing JSON body\"}");
        return;
    }

    JsonDocument doc;
    if (deserializeJson(doc, server.arg("plain"))) {
        server.send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
        return;
    }

    String modeStr = doc["mode"] | "";
    modeStr.toUpperCase();
    if (modeStr != "AUTO" && modeStr != "MANUAL") {
        server.send(400, "application/json", "{\"error\":\"mode must be AUTO or MANUAL\"}");
        return;
    }

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        gState->mode = (modeStr == "AUTO") ? ControlMode::AUTO_PID : ControlMode::MANUAL;
        xSemaphoreGive(gMutex);
    }

    server.send(200, "application/json", "{\"ok\":true}");
}

void handleHome() {
    sendCorsHeaders();
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        gState->requestHome = true;
        xSemaphoreGive(gMutex);
    }
    server.send(200, "application/json", "{\"ok\":true,\"status\":\"homing_started\"}");
}

void handleStop() {
    sendCorsHeaders();
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        gState->requestStop = true;
        xSemaphoreGive(gMutex);
    }
    server.send(200, "application/json", "{\"ok\":true,\"status\":\"stopped\"}");
}
}  // namespace

void commsInit(SystemState* sharedState, SemaphoreHandle_t stateMutex) {
    gState = sharedState;
    gMutex = stateMutex;

#if WIFI_AP_MODE
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("[COMMS] WiFi AP aktif. SSID: ");
    Serial.print(WIFI_SSID);
    Serial.print(" | IP: ");
    Serial.println(WiFi.softAPIP());
#else
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("[COMMS] Menghubungkan WiFi");
    uint32_t startMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - startMs < 15000)) {
        delay(250);
        Serial.print(".");
    }
    Serial.println();
    Serial.print("[COMMS] IP: ");
    Serial.println(WiFi.localIP());
#endif

    server.on("/api/status", HTTP_GET, handleStatus);
    server.on("/api/target", HTTP_POST, handleTarget);
    server.on("/api/mode", HTTP_POST, handleMode);
    server.on("/api/home", HTTP_POST, handleHome);
    server.on("/api/stop", HTTP_POST, handleStop);

    server.on("/api/status", HTTP_OPTIONS, handleOptions);
    server.on("/api/target", HTTP_OPTIONS, handleOptions);
    server.on("/api/mode", HTTP_OPTIONS, handleOptions);
    server.on("/api/home", HTTP_OPTIONS, handleOptions);
    server.on("/api/stop", HTTP_OPTIONS, handleOptions);

    server.begin();
    Serial.println("[COMMS] HTTP API server berjalan di Core 0.");
}

void commsLoop() {
    server.handleClient();
}
