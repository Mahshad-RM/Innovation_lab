import threading
import serial
import serial.tools.list_ports
import time

_stop_event = threading.Event()


def stop_sensor():
    """
    Signal the detection loop to exit cleanly.
    Calling this will set the internal stop flag, causing run_detection_loop to break out.
    """
    _stop_event.set()


def run_detection_loop(callback=None,
                       detection_keyword="White",
                       detections_needed=15,
                       window_duration=2,
                       cooldown_duration=10,
                       baudrate=115200,
                       timeout=1):
    """
    Continuously read from the Arduino serial port and detect keyword occurrences.

    Whenever the status changes, invoke callback(msg) if provided;
    otherwise, print(msg) to stdout.

    :param callback: Optional function(msg: str) to receive status updates.
    :param detection_keyword: The substring to look for in each incoming line.
    :param detections_needed: Number of matches within window_duration to consider “WORK IN PROGRESS”.
    :param window_duration: Sliding window (in seconds) to count keyword occurrences.
    :param cooldown_duration: Minimum time (in seconds) to wait before allowing the next status change.
    :param baudrate: Serial baud rate for Arduino connection.
    :param timeout: Serial read timeout (in seconds).
    """
    # 1) Find Arduino port automatically
    ports = list(serial.tools.list_ports.comports())
    arduino_port = None
    for port in ports:
        if any(keyword in port.description for keyword in ["Arduino", "CH340", "USB Serial Device", "USB-SERIAL"]):
            arduino_port = port.device
            break

    if arduino_port is None:
        msg = "Arduino not found. Please check the connection."
        if callback:
            callback(msg)
        else:
            print(msg)
        return

    # 2) Open serial connection
    try:
        arduino = serial.Serial(port=arduino_port, baudrate=baudrate, timeout=timeout)
    except Exception as e:
        msg = f"Error opening serial port: {e}"
        if callback:
            callback(msg)
        else:
            print(msg)
        return

    # Give Arduino a moment to boot
    time.sleep(2)
    start_msg = f"Connected to {arduino_port}. Monitoring status...\n"
    if callback:
        callback(start_msg)
    else:
        print(start_msg)

    status = "UNKNOWN"
    white_count = 0
    window_start = time.time()
    cooldown = False
    last_toggle_time = 0

    try:
        # 3) Main detection loop
        while not _stop_event.is_set():
            line = arduino.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue

            now = time.time()

            # Enforce cooldown period
            if cooldown:
                if (now - last_toggle_time) >= cooldown_duration:
                    cooldown = False
                    window_start = now
                    white_count = 0
                else:
                    continue

            # Count keyword occurrences
            if detection_keyword in line:
                white_count += 1

            # Check if the window_duration has passed
            if (now - window_start) >= window_duration:
                # Decide new status based on count
                new_status = "WORK IN PROGRESS" if white_count >= detections_needed else "ERROR"
                if new_status != status:
                    status = new_status
                    status_msg = f"*** STATUS CHANGED: {status} ***"
                    if callback:
                        callback(status_msg)
                    else:
                        print(status_msg)
                    cooldown = True
                    last_toggle_time = now

                # Reset the window
                window_start = now
                white_count = 0

    except KeyboardInterrupt:
        # If user presses Ctrl+C, break loop
        if callback:
            callback("Detection loop stopped by user.")
        else:
            print("Detection loop stopped by user.")
    finally:
        # Always close serial port and clear stop flag
        arduino.close()
        if callback:
            callback("Serial connection closed.")
        else:
            print("Serial connection closed.")
        _stop_event.clear()
