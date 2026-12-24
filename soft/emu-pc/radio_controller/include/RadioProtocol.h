/* Simple NRF24L01 protocol definitions for command & telemetry + optional ACK payloads. */
#pragma once
#include "PacketTag.h"

#include <stdint.h>

/*
 * 5-byte addresses (nRF24 treats them as char arrays; keep 5 chars + null for readability).
 * NOTE: nRF24 uses fixed 5-byte addresses. We provide a 6-byte array only so the
 * trailing null makes them readable when printed as C strings. Do NOT use strlen
 * on these; always transmit the full 5 bytes.
 * Use 5 non-null bytes (no embedded 0) for robust addressing. Last element of the 6-byte array
 * is unused/for readability only; RF24 uses first 5 bytes.
 */
/* Telemetry: fits into 32 byte payload (nRF24 max). It carries the
 * PacketTag::Telemetry byte so the box can tell it from a program or a log
 * fragment with a single comparison; err is gone (the receiver recomputes
 * targetYaw - yaw) because the tag needed its byte. */
struct __attribute__((packed)) TelemetryPacket {
    uint8_t tag; /* 1 - PacketTag::Telemetry, stamped by RadioController::sendTelemetry */
    float targetYaw; /* 4 - Target yaw angle. */
    float yaw; /* 4 - Current yaw angle. */
    float pwmFreq; /* 4 - Current PWM frequency. */
    float kp; /* 4 - Current Kp parameter. */
    float ki; /* 4 - Current Ki parameter. */
    float kd; /* 4 - Current Kd parameter. */
    uint8_t imuOk; /* 1 - IMU status (0/1). */
    uint8_t state; /* 1 - 0=IDLE, 1=STRAIGHT, 2=TURNING */
    uint8_t speed; /* 1 - baseSpeed (0-100). */
    int8_t trim; /* 1 - trimOffset (-100 to 100). */
    uint8_t reserved[3]; /* 3 - pad the packet to the fixed 32 byte payload */
    /* ======= 32 bytes*/
};

static_assert(sizeof(TelemetryPacket) == 32, "TelemetryPacket must be exactly 32 bytes");

/* On-demand car state for the box's `state` USB command: unlike the periodic
 * telemetry it carries the application FSM and queue sizes, and it answers
 * even when the car is idle */
struct __attribute__((packed)) CarStatusPacket {
    uint8_t tag; /* 1 - PacketTag::Status, or StatusRequest to ask */
    uint8_t state; /* 1 - GCar StateId (0=IDLE, 1=PROCESSING) */
    uint8_t movement; /* 1 - 0=IDLE, 3=TURN_RIGHT, 4=TURN_LEFT, 1/2 straight */
    uint8_t speed; /* 1 - baseSpeed (0-255) */
    int8_t trim; /* 1 - trimOffset (-100 to 100) */
    uint8_t mainQueue; /* 1 - normal application queue size */
    uint8_t priorityQueue; /* 1 - urgent application queue size */
    uint8_t reserved[25]; /* pad the packet to the fixed 32 byte payload */
};

static_assert(sizeof(CarStatusPacket) == 32, "CarStatusPacket must be exactly 32 bytes");

/* Device identity, asked on demand: the running firmware answers with the
 * build it was compiled from, so a bench or a box can tell which image is
 * really inside instead of reading a boot log that may already be gone. It
 * fits one payload, so no session is needed */
struct __attribute__((packed)) VersionPacket {
    uint8_t tag; /* 1 - PacketTag::Version, or VersionRequest to ask */
    uint8_t wire; /* 1 - kWireProtocolVersion of the sender */
    uint16_t build; /* 2 - commit count the binary was compiled from */
    uint8_t busy; /* 1 - 1 while the sender still has a program to run */
    char version[27]; /* 27 - short revision, "-dirty" included when it was */
};

static_assert(sizeof(VersionPacket) == 32, "VersionPacket must be exactly 32 bytes");

/* ACK payload returned with every received command (if enabled). Helps debug link. */
struct __attribute__((packed)) AckPayload {
    char text[12]; /* E.g. "ACK:f" or truncated command. */
};
static_assert(sizeof(AckPayload) <= 32, "AckPayload too large");
