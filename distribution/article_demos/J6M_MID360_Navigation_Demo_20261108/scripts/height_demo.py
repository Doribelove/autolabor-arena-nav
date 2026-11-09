#!/usr/bin/env python3
"""Article illustration: synthetic points, fixed installation translation."""
BASE_ABOVE_GROUND = 0.25
LIDAR_ABOVE_GROUND = 0.90
SENSOR_Z = LIDAR_ABOVE_GROUND - BASE_ABOVE_GROUND
MIN_HEIGHT, MAX_HEIGHT = 0.40, 0.80

def classify(z_lidar):
    z_base = z_lidar + SENSOR_Z
    # Launch threshold includes both boundaries; allow round-off in illustration.
    keep = MIN_HEIGHT - 1e-12 <= z_base <= MAX_HEIGHT + 1e-12
    return z_base, z_base + BASE_ABOVE_GROUND, keep

def main():
    print("Synthetic points, metres; sensor Z in base_link = %.2f" % SENSOR_Z)
    print("lidar_z   base_z   ground_height   kept_by_height_filter")
    for z in [-0.90, -0.70, -0.25, 0.0, 0.15, 0.40]:
        base, ground, keep = classify(z)
        print("%7.2f   %6.2f   %13.2f   %s" % (z, base, ground, keep))
    print("Ground-height interval: [%.2f, %.2f] m" %
          (MIN_HEIGHT + BASE_ABOVE_GROUND, MAX_HEIGHT + BASE_ABOVE_GROUND))

if __name__ == "__main__":
    main()
