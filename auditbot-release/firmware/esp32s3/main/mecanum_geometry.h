#pragma once

/* Shared by odometry and motor control; units are metres and counts/revolution. */
/* Measured tyre outside diameter: 60 mm (2026-10-11). */
#define WHEEL_RADIUS_M 0.030
/* Chassis measurements: axle spacing 144 mm, track 145 mm (2026-10-11). */
#define HALF_LENGTH_M 0.072
#define HALF_WIDTH_M 0.0725
/* Supplied 310 motor specifications: 13 lines, 20:1 gearbox, x4 decoding. */
#define COUNTS_PER_REV 1040.0
/* Measured with positive motor commands: raw M1/M2 decrease, M3/M4 increase. */
#define MECANUM_ENCODER_SIGNS {-1, -1, +1, +1}
