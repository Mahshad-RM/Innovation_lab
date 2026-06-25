# Code

This folder contains the control software for the Innovation Laboratory project.

## Main Components

- `interface.py`: graphical HMI for selecting helmet size, cycle count, and running the robot workflow.
- `techman_trajectory.py`: TM12X trajectory and task sequence implementation.
- `tm_packet.py`: packet-level communication utilities for TM robot interfaces.
- `tm_motion_functions_V1_80.py`: helper functions for TM motion commands.
- `DynamixerControl.py`: Dynamixel AX-18A gripper servo control.
- `color_sensor.py`: Python serial listener for color detection.
- `WhiteReader.ino`: Arduino color-sensor acquisition sketch.
- `rich_logging_format.py`: shared rich logger setup.

## Dependencies

Install the Python dependencies from the repository root:

```bash
pip install -r requirements.txt
```

The Arduino sketch must be uploaded separately to the Arduino Nano used for the color sensor.
