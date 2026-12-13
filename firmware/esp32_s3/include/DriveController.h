
#pragma once

// Initialize Drive Controller
void setupDriveController();

// Set target angular velocity
void setTargetAngular(float left, float right);

// Update encoder and drive controller
void updateDriveController();

// Get actual wheel angular velocity
float getActualRightAngular();
float getActualLeftAngular();
// Get current encoder counts
int64_t getCurrentRightCount();
int64_t getCurrentLeftCount();
void addWebLog(const String& message);