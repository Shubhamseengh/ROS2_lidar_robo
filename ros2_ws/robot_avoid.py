import serial
import time

# --- Ports ---
LIDAR_PORT   = "/dev/arduino"
ARDUINO_PORT = "/dev/lidar"
BAUD_LIDAR   = 115200
BAUD_ARDUINO = 9600

# --- Thresholds ---
OBSTACLE_DIST = 400   # mm - 40cm
STUCK_TIMEOUT = 5     # seconds

# --- Setup ---
lidar   = serial.Serial(LIDAR_PORT,   BAUD_LIDAR,   timeout=1)
arduino = serial.Serial(ARDUINO_PORT, BAUD_ARDUINO, timeout=2)
time.sleep(2)
print("Arduino:", arduino.readline().decode().strip())

def send_motor(c):
    arduino.write((c + "\n").encode())
    print(f"Motor >> {c}")

def get_scan():
    points = {}
    scan_start = time.time()

    while time.time() - scan_start < 0.5:
        b = lidar.read(1)
        if b != b'\xaa':
            continue
        if lidar.read(1) != b'\x55':
            continue

        header = lidar.read(8)
        if len(header) < 8:
            continue

        sample_count = header[1]
        start_angle  = ((header[2] | (header[3] << 8)) >> 1) / 64.0
        end_angle    = ((header[4] | (header[5] << 8)) >> 1) / 64.0

        raw = lidar.read(sample_count * 2)
        if len(raw) < sample_count * 2:
            continue

        step = (end_angle - start_angle) / max(sample_count - 1, 1)

        for i in range(sample_count):
            dist  = (raw[i*2] | (raw[i*2+1] << 8)) / 4.0
            angle = start_angle + i * step
            if dist > 50:
                points[angle] = dist

        if end_angle >= 358:
            break

    return points

def analyze(points):
    front = []
    left  = []
    right = []

    for angle, dist in points.items():
        if angle < 90 or angle > 270:
            front.append(dist)
        if angle > 270:
            left.append(dist)
        if angle < 90:
            right.append(dist)

    closest_front = min(front)            if front  else 9999
    avg_left      = sum(left)  / len(left)   if left   else 0
    avg_right     = sum(right) / len(right)  if right  else 0

    return closest_front, avg_left, avg_right

# --- Main Loop ---
print("Robot starting... press Ctrl+C to stop")
time.sleep(1)

try:
    while True:
        points = get_scan()

        if not points:
            print("No scan data - waiting...")
            continue

        closest_front, avg_left, avg_right = analyze(points)

        print(f"Front: {closest_front:.0f}mm | "
              f"Left: {avg_left:.0f}mm | "
              f"Right: {avg_right:.0f}mm")

        if closest_front < OBSTACLE_DIST:
            print("OBSTACLE DETECTED!")
            send_motor("STOP")
            time.sleep(0.3)

            # decide turn direction
            turn_dir = "TURN_LEFT 50" if avg_left > avg_right else "TURN_RIGHT 60"
            print(f"Turning: {turn_dir}")

            # keep turning until clear OR timeout
            turn_start = time.time()
            while closest_front < OBSTACLE_DIST:
                if time.time() - turn_start > STUCK_TIMEOUT:
                    print("STUCK! Cannot find clear path.")
                    send_motor("STOP")
                    break

                send_motor(turn_dir)
                points = get_scan()
                closest_front, avg_left, avg_right = analyze(points)

        else:
            send_motor("FORWARD 80")

        time.sleep(0.1)

except KeyboardInterrupt:
    print("\nStopping robot...")
    send_motor("STOP")
    lidar.close()
    arduino.close()
