#pragma once

constexpr double DRIVE_KP                 = 1.52;
constexpr double DRIVE_KI                 = 0.0;
constexpr double DRIVE_KD                 = 11.5;
constexpr double DRIVE_KS                 = 1.8;
constexpr double DRIVE_SLEW_ACCEL         = 0.65;
constexpr double DRIVE_SLEW_DECEL         = 1.50;

constexpr double TURN_KP                  = 0.155;
constexpr double TURN_KI                  = 0.0;
constexpr double TURN_KI_ZONE             = 8.0;
constexpr double TURN_KD                  = 0.78;
constexpr double TURN_KS                  = 2.1;
constexpr double TURN_SLEW_ACCEL          = 1.15;
constexpr double TURN_SLEW_DECEL          = 1.80;
constexpr double TURN_SETTLE_DEG          = 0.9;
constexpr double TURN_SETTLE_RATE         = 0.20;
constexpr double TURN_SETTLE_MS           = 60.0;

constexpr double HEADING_KP               = 0.28;
constexpr double HEADING_KI               = 0.0;
constexpr double HEADING_KD               = 0.08;

constexpr double BOOMERANG_KP_DIST        = 1.32;
constexpr double BOOMERANG_KD_DIST        = 8.5;
constexpr double BOOMERANG_KP_TURN        = 0.16;
constexpr double BOOMERANG_KD_TURN        = 0.55;
constexpr double DRIFT_K                  = 0.035;
