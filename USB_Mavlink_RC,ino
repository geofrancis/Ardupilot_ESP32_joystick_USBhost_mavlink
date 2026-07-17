#include <Arduino.h>
#include "EspUsbHost.h"
#include "mavlink/common/mavlink.h"
#include "mavlink/development/mavlink_msg_radio_rc_channels.h"

// UART2 Pins for MAVLink Output
#define RXD2 7
#define TXD2 6
#define MAV_BAUD 57600

// MAVLink System/Component IDs
const uint8_t TARGET_SYSTEM = 1;    
const uint8_t TARGET_COMPONENT = 1; 
const uint8_t MY_SYSTEM_ID = 255;   
const uint8_t MY_COMPONENT_ID = 190; 

unsigned long lastHeartbeatTime = 0;
unsigned long lastOverrideTime = 0;

// Global array to store the latest converted PWM values (1000-2000 range)
// Defaults: Roll, Pitch, Yaw at 1500 (Center), Throttle at 1000 (Min). Buttons at 1000.
uint16_t rc_pwm[11] = {1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000, 1000, 1000, 1500};

EspUsbHost usb;

// Helper function to convert standard PWM (1000-2000) to 13-bit centered scale (-4096 to 4096)
int16_t pwm_to_radio_scale(uint16_t pwm) {
    // Center is 1500. Formula: (PWM - 1500) * 32 / 5
    int32_t centered = (int32_t)pwm - 1500;
    int32_t scaled = (centered * 32) / 5;
    
    // Constrain to strict 13-bit bounds
    if (scaled > 4096) scaled = 4096;
    if (scaled < -4096) scaled = -4096;
    
    return (int16_t)scaled;
}

void send_gcs_heartbeat() {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];

  mavlink_msg_heartbeat_pack(
    MY_SYSTEM_ID, MY_COMPONENT_ID, &msg, 
    MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 0
  );

  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial2.write(buf, len);
}

// Function sending the RADIO_RC_CHANNELS (#420) message
void send_radio_rc_channels() {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];

  // Initialize all 32 channels to 0 (which means center/neutral in this format)
  int16_t channels[32] = {0};

  // Convert the current global PWM state to MAVLink scaling
  uint8_t channel_count = 11; // We are sending 11 mapped channels
  for(int i = 0; i < channel_count; i++) {
    channels[i] = pwm_to_radio_scale(rc_pwm[i]);
  }

  uint16_t status_flags = 0; // Standard status flags (0 for normal operations)
  uint32_t boot_time_ms = millis();

  // Pack the RADIO_RC_CHANNELS message
  mavlink_msg_radio_rc_channels_pack(
    MY_SYSTEM_ID, MY_COMPONENT_ID, &msg,
    TARGET_SYSTEM, TARGET_COMPONENT,
    boot_time_ms, status_flags, channel_count, channels
  );

  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial2.write(buf, len);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(MAV_BAUD, SERIAL_8N1, RXD2, TXD2);
  
  delay(500);
  Serial.println("ESP32 USB Host to MAVLink RC Bridge Initialized.");

  usb.onDeviceConnected([](const EspUsbHostDeviceInfo &device) {
    Serial.println("Joystick Connected.");
  });

  usb.onDeviceDisconnected([](const EspUsbHostDeviceInfo &device) {
    Serial.println("Joystick Disconnected. Resetting RC values to safe default.");
    // Safe values on disconnect
    rc_pwm[0] = 1500; // Roll
    rc_pwm[1] = 1500; // Pitch
    rc_pwm[2] = 1000; // Throttle
    rc_pwm[3] = 1500; // Yaw
  });

  usb.onHIDInput([](const EspUsbHostHIDInput &event)
  {
    if (event.length < 8) return; 

    // --- ANALOG DECODING & PWM MAPPING ---
    
    // X-Axis (Roll): 10-bit (0 to 1023)
    uint16_t ch0 = event.data[0] | ((event.data[1] & 0x03) << 8);
    rc_pwm[0] = map(ch0, 0, 1023, 1000, 2000);

    // Y-Axis (Pitch): 10-bit (0 to 1023)
    uint16_t ch1 = (event.data[1] >> 2) | ((event.data[2] & 0x0F) << 6);
    rc_pwm[1] = map(ch1, 0, 1023, 1000, 2000);
    
    // Throttle: 11-bit (0 to 2047)
    // Map to Ch 3 (Index 2) standard RC layout
    uint16_t ch3 = (event.data[3] >> 5) | (event.data[4] << 3);
    rc_pwm[2] = map(ch3, 0, 2047, 1000, 2000);

    // Twist (Yaw): 9-bit (0 to 511)
    // Map to Ch 4 (Index 3)
    uint16_t ch2 = (event.data[2] >> 4) | ((event.data[3] & 0x1F) << 4);
    rc_pwm[3] = map(ch2, 0, 511, 1000, 2000);

    // --- BUTTON DECODING & PWM MAPPING ---
    uint8_t physicalButtons = event.data[6]; 
    for (int bit = 0; bit < 6; bit++) {
      uint8_t btnState = (physicalButtons >> bit) & 0x01;
      // Assign buttons to channels 5 through 10 (Indices 4 to 9)
      rc_pwm[4 + bit] = (btnState == 1) ? 2000 : 1000;
    }

    // --- POV HAT DECODING ---
    uint8_t hatVal = event.data[5] & 0x0F;
    if (hatVal == 15 || hatVal == 8) {
        rc_pwm[10] = 1500; // Centered/Idle
    } else {
        // Map hat angles (0 to 7) to 1000-2000 PWM on Channel 11 (Index 10)
        rc_pwm[10] = map(hatVal, 0, 7, 1000, 2000);
    }
  });

  if (!usb.begin()) {
    Serial.println("usb.begin() failed!");
  }
}

void loop() {
  unsigned long currentTime = millis();

  // 1Hz Heartbeat loop
  if (currentTime - lastHeartbeatTime >= 1000) {
    send_gcs_heartbeat();
    lastHeartbeatTime = currentTime;
  }

  // 50Hz RC stream loop
  if (currentTime - lastOverrideTime >= 20) {
    // Transmit the global RC values populated by the USB callback
    send_radio_rc_channels();
    lastOverrideTime = currentTime;
  }
  
  // Necessary to yield loop for USB Host tasks
  delay(1); 
}
