#include "scan.h"
#include <Arduino.h>
#include <WiFi.h>

// LDS library
#include "lds_all_models.h"

// LDS driver object
LDS* lidar = nullptr;

HardwareSerial LidarSerial(1);

WiFiServer lidarTcpServer(9000);
WiFiClient lidarTcpClient;

// LiDAR TCP transmit buffer
char lidarTxBuffer[2048];

size_t lidarTxLength = 0;

unsigned long lastLidarTxFlush = 0;

#define LIDAR_RX_PIN 1


void lidarScanPointCallback(
    float angle_deg,
    float distance_mm,
    float quality,
    bool scan_completed
) {

    // Only collect data when TCP client is connected
    if (!lidarTcpClient.connected()) {
        return;
    }

    // Format one scan point as CSV
    char line[80];

    int lineLength = snprintf(
        line,
        sizeof(line),
        "%.2f,%.2f,%.0f,%u\n",
        angle_deg,
        distance_mm,
        quality,
        scan_completed ? 1 : 0
    );

    // Check formatted data
    if (lineLength <= 0 || lineLength >= sizeof(line)) {
        return;
    }

    // Check buffer capacity
    if (lidarTxLength + lineLength > sizeof(lidarTxBuffer)) {
        return;
    }

    // Copy data into transmit buffer
    memcpy(
        lidarTxBuffer + lidarTxLength,
        line,
        lineLength
    );

    lidarTxLength += lineLength;

}



// LDS UART read callback

int lidarSerialReadCallback() {

    return LidarSerial.read();

}


// Initialize LiDAR UART
void setupLidarUart() {

    // Create Delta-2A 115200 driver
    lidar = new LDS_DELTA_2A_115200();

    // Register UART read callback
    lidar->setSerialReadCallback(
        lidarSerialReadCallback
    );

    // Register scan point callback
    lidar->setScanPointCallback(
        lidarScanPointCallback
    );

    // Set UART buffer size
    LidarSerial.setRxBufferSize(1024);

    // Initialize UART
    LidarSerial.begin(
        lidar->getSerialBaudRate(),
        SERIAL_8N1,
        LIDAR_RX_PIN,
        -1
    );

    // Initialize LDS
    lidar->init();

    // Start LiDAR
    LDS::result_t result = lidar->start();

    addWebLog("LDS Start: ");
    addWebLog(lidar->resultCodeToString(result));
}

// Initialize LiDAR TCP
void setupLidarTcp() {
    
    lidarTcpServer.begin();
    addWebLog("LiDAR TCP Server started on port 9000");
}

void handleLidarTcp() {

    // If lidarTcpClient.connected() returns false, it means the client has disconnected. 
    // We need to accept a new client connection.
    if (!lidarTcpClient.connected()) {

        WiFiClient newClient = lidarTcpServer.accept();

        if (newClient) {

            lidarTcpClient = newClient;

            addWebLog("LiDAR TCP Client connected");
        }
    }
}


void sendLidarTcpData() {

    // Check TCP connection
    if (!lidarTcpClient.connected()) {
        lidarTxLength = 0;
        return;
    }

    // Check whether there is data
    if (lidarTxLength == 0) {
        return;
    }

    // Wait until enough data is buffered
    if (lidarTxLength < 256 &&
        millis() - lastLidarTxFlush < 20) {
        return;
    }

    // Send at most 512 bytes
    size_t sendLength =
        lidarTxLength > 512 ? 512 : lidarTxLength;

    // Send data
    size_t sent = lidarTcpClient.write(
        (const uint8_t*)lidarTxBuffer,
        sendLength
    );

    // Remove successfully sent bytes
    if (sent > 0) {

        memmove(
            lidarTxBuffer,
            lidarTxBuffer + sent,
            lidarTxLength - sent
        );

        lidarTxLength -= sent;
    }

    lastLidarTxFlush = millis();
}


void readLidarUart() {

    if (lidar != nullptr) {
        lidar->loop();
    }
}
