AI Smart Helmet – Accident Detection and Health Monitoring System

Project Overview

The AI Smart Helmet is an accident detection and health monitoring system designed to improve rider safety.

The system uses sensors and a microcontroller to monitor helmet movement, detect possible accidents, measure heart rate and SpO2, and send emergency alerts with GPS location.

Hardware Components

- ESP8266 NodeMCU V3
- MPU6050 Accelerometer and Gyroscope
- MAX30102 Heart Rate and SpO2 Sensor
- NEO-6M GPS Module
- SIM800A GSM Module
- Buzzer
- LED
- Push Button

Working Principle

1. The MPU6050 continuously monitors helmet movement.
2. The system checks for possible accident conditions.
3. When an accident is detected, a confirmation period is started.
4. If the rider does not cancel the alert, the system proceeds with emergency notification.
5. GPS provides the location coordinates.
6. SIM900A sends an emergency SMS.
7. MAX30102 monitors heart rate and SpO2.

Technologies Used

- Arduino IDE
- Embedded C/C++
- ESP8266
- Sensor Interfacing
- GPS and GSM Communication

Future Improvements

- Improve accident detection accuracy.
- Add a mobile application.
- Improve GPS tracking reliability.
- Enhance health monitoring features.
