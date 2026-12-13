#pragma once

#include <Arduino.h>

void setupLidarUart();

void readLidarUart();

void setupLidarTcp();

void handleLidarTcp();

void sendLidarTcpData();


void addWebLog(const String& message);