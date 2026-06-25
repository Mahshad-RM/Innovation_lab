# Innovation Laboratory Coursework

Coursework repository for the Innovation Laboratory / Lab - Innovative Applications of Industrial Robotics master course at Politecnico di Milano, A.Y. 2024/2025.

The project uses a TM Omron collaborative robot for automated operations on Nolan helmets. The work focuses on a flexible helmet support and a custom end-effector/gripper able to interact with helmet components.

## Project Overview

- Designed a flexible holding mechanism for Nolan helmets of different sizes.
- Designed a custom end-effector with a fixed finger, movable gripper finger, color sensor mount, Arduino Nano, Dynamixel AX-18A servo, and power/control hardware.
- Implemented robot motion and control software for the TM12X robot.
- Added color-based detection to support position/alignment checks.
- Built a Python HMI for cycle execution and robot/end-effector control.

## Repository Structure

```text
slides/
  Introduction.pdf
exam_presentation/
  Group_4_exam_presentation.pptx
final_report/
  code/
  design/
    gripper/
    holder/
  submission_archive/
```

## Contents

- `slides/Introduction.pdf`: course/project introduction slides describing the laboratory task.
- `exam_presentation/Group_4_exam_presentation.pptx`: final Group 4 exam presentation.
- `final_report/code/`: Python and Arduino code for robot communication, HMI, gripper actuation, and color sensing.
- `final_report/design/gripper/`: SolidWorks CAD files and supporting assets for the end-effector/gripper.
- `final_report/design/holder/`: SolidWorks CAD files and drawing for the helmet support/holder.
- `final_report/submission_archive/GROUP4.zip`: original final submission archive.

## Code Notes

- `interface.py`: PyQt-based HMI for the robot workflow.
- `techman_trajectory.py`: TM12X robot motion logic and trajectory sequence control.
- `tm_packet.py` and `tm_motion_functions_V1_80.py`: TM robot packet and motion command helpers.
- `DynamixerControl.py`: Dynamixel AX-18A servo control for the gripper.
- `color_sensor.py`: serial color-sensor detection loop.
- `WhiteReader.ino`: Arduino sketch for reading the color sensor.

Python dependencies are listed in `requirements.txt`.

## Large Files

The exam presentation is tracked with Git LFS because it is larger than GitHub's normal file-size limit.
