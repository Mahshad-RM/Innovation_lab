import tm_packet 
import tm_motion_functions_V1_80
from pymodbus.client import ModbusTcpClient
from rich_logging_format import rich_logger
from color_sensor import run_detection_loop, stop_sensor
from DynamixerControl import DynamixelController
from typing import Dict, List
import time
import sys
import threading


log = rich_logger()

class TM12X:
    HOME_POSITION = [134.910, 24.583, 100.997, 10.266, 40.712, 144.977]
    def __init__(self, ip, table_name="Default"):
        self.TMSCT = None
        self.ip = ip
        self.modbus = ModbusTcpClient(host=ip, port=502)
        self.modbus.connect()
        self.TMSVR = tm_packet.TMSVR(ip, table_name)
        log.info("Successfully connected to robot Ethernet Slave and Modbus.")
        self.motion_functions = tm_motion_functions_V1_80.TM_Motion_Functions()
        self._tcp_coord = [0.0] * 6
        self._joints = [0.0] * 6
    def connect_listen_node(self, ip=None):
        if ip:
            self.ip = ip
        self.TMSCT = tm_packet.TMSCT(self.ip)
        log.info("Connected to Listen Node")
        return self.TMSCT is not None

    def close_connection(self):
        self.modbus.close()
        self.TMSVR.close()
        if self.TMSCT is not None:
            self.TMSCT.close()

    @property
    def tcp_coord(self):
        try:
            x_response = self.modbus.read_input_registers(7025, count=12)
            if not x_response or not hasattr(x_response, 'registers'):
                raise ValueError("Invalid Modbus response.")
            self._tcp_coord = self.modbus.convert_from_registers(
                x_response.registers, self.modbus.DATATYPE.FLOAT32, "big")
        except Exception as e:
            log.warning(f"Failed to read TCP coordinates: {e}")
        return self._tcp_coord

    @property
    def joints(self):
        x_response = self.modbus.read_input_registers(7013, count=12)
        self._joints = self.modbus.convert_from_registers(x_response.registers, self.modbus.DATATYPE.FLOAT32, "big")
        return self._joints

    def svr_write(self, item, value):
        self.TMSVR.send(item, value)

    def listen_svr_write(self, item, value):
        self.TMSCT.send(f"svr_write({item},{value})")

    def path(self, poses, speed):
        self.line(poses, speed)
        print("Path in execution")

    def go_home(self, speed):
        if self.TMSCT is None:
            log.error("TMSCT (Listen Node) not connected. Cannot execute go_home.")
            raise RuntimeError("TMSCT not connected")

        log.info("Initiating return to home position.")
        self.ptp(self.HOME_POSITION, speed, data_format="JPP")
        time.sleep(10)
        log.info("Robot successfully returned to home position.")
        time.sleep(2)

    def wait(self, milli_sec):
        self.TMSCT.send([f"WaitFor({milli_sec})"])
        # not supported by the TMFlow 1.80

    def wait_queue_tag(self, tag, queue=False):
        self.TMSCT.send(f"WaitQueueTag({tag})", queue=queue)

    def queue_tag(self, tag_number):
        self.TMSCT.send(f"QueueTag({tag_number}, 1)", queue=False)
        print("Waiting for queue tag")

    def stop(self, mode=''):
        self.TMSCT.send(f"StopAndClearBuffer({mode})", queue=False)
        print("Stopped")

    def exit(self, mode=''):
        # print(f"ScriptExit({mode})")
        self.TMSCT.send(f"ScriptExit({mode})", queue=False)
        print("Exiting")

    # **kwargs allows passing extra named arguments as a dictionary.
    def ptp(self, poses, speed, queue=False, **kwargs):
        self.TMSCT.send(self.motion_functions.ptp(poses, speed, **kwargs), queue=queue)

    def move_ptp(self, poses, speed, queue=False, **kwargs):
        self.TMSCT.send(self.motion_functions.move_ptp(poses, speed, **kwargs), queue=queue)

    def line(self, poses, speed, queue=False, **kwargs):
        self.TMSCT.send(self.motion_functions.line(poses, speed, **kwargs), queue=queue)

    def pline(self, poses, speed, queue=False, **kwargs):
        self.TMSCT.send(self.motion_functions.pline(poses, speed, **kwargs), queue=queue)

    def move_line(self, poses, speed, queue=False, **kwargs):
        self.TMSCT.send(self.motion_functions.move_line(poses, speed, **kwargs), queue=queue)

    def circle(self, mid_point, end_point, speed, queue=False, **kwargs):
        self.TMSCT.send(self.motion_functions.circle(mid_point, end_point, speed, **kwargs), queue=queue)


    def open_visor(self, points: Dict[str, List[float]], motor: DynamixelController,
                grip_position: int = 30, grip_speed: int = 300,
                approach_speed: float = 40, return_speed: float = 20):

        log.info("Starting visor open routine.")

        # Step 1: Move to safe position
        log.info("Moving to visor safe positions: psv1 → psv2.")
        self.ptp(points["psv1"], speed=approach_speed, data_format="CPP", queue=True)
        self.ptp(points["psv2"], speed=approach_speed, data_format="CPP", queue=True)
        time.sleep(6)

        # Step 2: Open gripper
        log.info(f"Opening gripper to position {grip_position} at speed {grip_speed}.")
        motor.open_gripper(grip_position, grip_speed)
        time.sleep(2)

        # Step 3: Move through visor points pv1 to pv10
        log.info("Executing visor opening path from pv1 to pv10.")
        for i in range(1, 11):
            name = f"pv{i}"
            fmt = "JPP" if name == "pv1" else "CPP"
            self.ptp(points[name], speed=approach_speed, data_format=fmt, queue=True)
        time.sleep(11)  # Adjust based on actual time needed for these motions

        # Step 4: Final retreat
        log.info("Retreating to pv11 and returning to safe point psv2.")
        self.ptp(points["pv11"], speed=return_speed, data_format="CPP", queue=True)
        self.ptp(points["psv2"], speed=return_speed, data_format="CPP", queue=True)
        time.sleep(10)

        log.info("Visor opening sequence complete.")

    def open_chinguard(
        self,
        points: Dict[str, List[float]],
        motor: DynamixelController):

        log.info("Starting chinguard open sequence.")
        time.sleep(1)
        log.info("Opening gripper to position 30 at speed 300.")
        motor.open_gripper(30, 300)
        time.sleep(1)

        # Step 1: Move through ph2 to ph6
        log.info("Moving through chinguard path: ph2 → ph6.")
        for name, speed, fmt in [
            ("ph2", 40, "JPP"),
            ("ph3", 40, "JPP"),
            ("ph4", 40, "JPP"),
            ("ph5", 20, "JPP"),
            ("ph6", 20, "CPP"),
        ]:
            self.ptp(points[name], speed=speed, data_format=fmt, queue=True)
        time.sleep(15)  

        # Step 2: Move motor and reach ph7
        log.info("Moving motor to 150 and adjusting")
        motor.move_motor(150, 300)
        self.ptp(points["ph7"], speed=20, data_format="CPP", queue=True)
        time.sleep(6)

        # Step 3: Raise structure to ph9
        log.info("Raising helmet chinguard")
        motor.move_motor(250, 300)
        self.ptp(points["ph8"], speed=20, data_format="CPP", queue=True)
        self.ptp(points["ph9"], speed=20, data_format="CPP", queue=True)
        time.sleep(15)

        # Step 4: Arc open helmet
        log.info("Executing helmet chinguard opening.")
        motor.move_motor(150, 300)
        time.sleep(1)
        for mid, end in [("p1", "p2"), ("p3", "p4")]:
            self.circle(points[mid], points[end], speed=90, queue=True)
        time.sleep(60)

        log.info("Chinguard opening sequence complete.")
        time.sleep(5)

    def close_chinguard( 
        self,
        points: Dict[str, List[float]],
        motor: DynamixelController):

        log.info("Starting chinguard close sequence.")
        time.sleep(1)
        log.info("Executing return")
        for mid, end, spd in [("p3", "p2", 50), ("p1", "ph9", 10)]:
            self.circle(points[mid], points[end], speed=spd, queue=True)
        time.sleep(60)

        log.info("Retracting helmet structure.")
        time.sleep(1)
        motor.move_motor(150, 300)
        time.sleep(1)
        motor.move_motor(250, 300)
        for name in ["ph8", "ph7"]:
            self.ptp(points[name], speed=25, data_format="CPP", queue=True)
        time.sleep(30)

        # Step 3: Close gripper
        log.info("Closing gripper to secure chinguard.")
        time.sleep(1)
        motor.move_motor(60, 300)
        time.sleep(1)

        # Step 4: Return to standby
        log.info("Returning to standby positions")
        self.ptp(points["pf1"], speed=25, data_format="JPP", queue=True)
        self.ptp(points["ph3"], speed=25, data_format="JPP", queue=True)
        time.sleep(25)
        log.info("Chinguard closing sequence complete.")
        time.sleep(5)

     
    def close_visor(self, points: Dict[str, List[float]], motor: DynamixelController, speed: float = 40):
        log.info("Starting visor close sequence.")
        # Step 1: Open gripper to clear before path
        log.info("Opening gripper to position 30 at speed 300.")
        time.sleep(1)
        motor.open_gripper(30, 300)
        time.sleep(1)

        # Step 2: Execute visor closing motion path
        log.info("Executing visor closing path from psv1 through pv11–pv23 and returning to psv1.")
        sequence = ["psv1", "psv2"] + [f"pv{i}" for i in range(11, 24)] + ["psv2", "psv1"]

        for name in sequence:
            self.ptp(points[name], speed=speed, data_format="CPP", queue=True)
        time.sleep(20)  # Adjust based on actual execution duration

        log.info("Visor closed and robot returned to safe positions.")
        time.sleep(5)

    def load_points(self, size: str = "M") -> Dict[str, List[float]]:
        if size == "M":
            return {
            # Helmet initial grip points
            'ph1': [132.673, 24.584, 100.989, -33.516, 89.194, 136.482],  # vertical down
            'ph2': [134.910, 24.583, 100.997, 10.266, 40.712, 144.977],  # Horizontal
            'ph3': [132.286, 44.951, 81.496, 90.416, 51.709, 208.224],  # Angle
            'ph4': [130.524, 43.612, 83.793, 90.318, 50.309, 209.598],  # Up
            'ph5': [130.524, 42.419, 83.320, 91.984, 50.309, 209.597],  # hook
            'ph6': [-321.937, 716.59, 277.93, 61.96, -2.95, 88.56],
            'ph7': [-321.94, 710.83, 277.93, 61.89, -0.21, 88.56],
            'ph8': [-330.45, 711.07, 302.56, 67.75, -0.64, 88.37],
            'ph9': [-367.94, 716.58, 374.62, 81.51, 0.08, 87.57],

            # Arc points
            'p1': [-358.62, 719.82, 628.34, 120.16, 0.71, 87.82],
            'p2': [-196.48, 718.25, 806.20, 155.51, 0.42, 82.07],
            'p3': [243.18, 687.45, 723.56, -126.76, 0.33, 87.04],
            'p4': [327.35, 675.79, 555.22, -95.76, -1.28, 86.63],

            # Final Points
            'pf1': [129.06, 43.72, 82.16, 88.94, 50.91, 208.73],
            'pf2': [137.75, 43.72, 82.14, 87.37, 50.76, 208.68],

            #Visor Points
            'pv1': [134.44, 24.45, 78.02, 60.37, 45.66, 167.86],  # Joint
            'pv2': [-364.74, 711.96, 506.69, 102.28, -0.12, 90.13],
            'pv3': [-363.29, 711.94, 519.46, 102.27, -0.12, 90.13],
            'pv4': [-364.70, 710.20, 544.01, 104.56, -0.12, 90.12],
            'pv5': [-356.08, 712.08, 572.80, 110.23, -0.13, 90.11],
            'pv6': [-346.88, 712.08, 600.97, 114.76, -0.14, 90.10],
            'pv7': [-335.88, 712.07, 623.51, 119.29, -0.15, 90.09],
            'pv8': [-318.79, 712.07, 657.35, 123.71, -0.16, 90.08],
            'pv9': [-287.00, 712.07, 696.28, 132.23, -0.17, 90.05],
            'pv10': [-257.59, 712.07, 724.69, 138.21, -0.17, 90.04],
            #Visor safe points and turn
            'pv11': [-280.81, 712.07, 724.68, 138.21, -0.17, 90.04],
            'pv12': [-280.81, 712.07, 823.12, 138.21, -0.17, 90.04],
            'pv13': [-60.84, 712.06, 847.28, 175.43, -0.16, 89.93],
            'pv14': [-60.85, 712.06, 847.27, 175.43, -0.16, -92.76],  # turn
            'pv15': [-144.32, 712.06, 782.91, -156.92, 1.14, -92.52],
            
            #Visor comeback
            'pv16': [-169.57, 712.06, 775.02, -156.92, 1.14, -92.52],
            'pv17': [-202.02, 712.05, 756.05, -151.81, 1.36, -92.40],
            'pv18': [-263.77, 712.04, 702.97, -137.10, 1.92, -91.98],
            'pv19': [-312.12, 712.04, 624.62, -116.95, 2.49, -91.20],
            'pv20': [-315.99, 712.03, 617.19, -119.44, 2.43, -91.30],
            'pv21': [-323.77, 712.02, 600.72, -115.03, 2.53, -91.11],
            'pv22': [-323.78, 712.02, 688.74, -115.03, 2.52, -91.11],
            'pv23': [-472.53, 685.97, 606.90, 119.46, -1.66, 92.06],

            #Visor safe points
            'psv1': [-413.29, 708.46, 372.83, 102.27, -0.12, 90.13],
            'psv2': [-413.29, 708.47, 491.18, 102.27, -0.12, 90.13]
        }
        elif size == "XXL":
            return {
            # Helmet initial grip points
            'ph1': [134.910, 24.583, 100.997, 10.266, 40.712, 144.977],   # vertical down
            'ph2': [134.910, 24.583, 100.997, 10.266, 40.712, 144.977],    # Horizontal
            'ph3': [132.286, 44.951, 81.496, 90.416, 51.709, 208.224],     # Angle
            'ph4': [130.524, 43.612, 83.793, 90.318, 50.309, 209.598],     # Up
            'ph5': [131.21,  43.08,  82.54,  91.77,  50.85,  209.06],      # hook
            'ph6': [-339.34, 716.59, 273.57, 61.96,  -2.96,  88.56],
            'ph7': [-338.28, 716.59, 282.57, 65.78,  -2.86,  88.37],
            'ph8': [-344.92, 713.07, 301.62, 67.52,   0.41,  88.59],
            'ph9': [-368.49, 713.19, 347.40, 77.50,   0.44,  88.33],

            # Arc points
            'p1':  [-391.32, 710.38, 558.61, 108.70, -1.33, 91.85],
            'p2':  [-205.27, 709.04, 813.96, 160.48,  0.72, 89.65],
            'p3':  [226.99,  690.76, 747.90, -129.33, 1.39, 87.30],
            'p4':  [331.63,  684.86, 550.53, -93.94,  1.17, 88.51],

            # Final Points
            'pf1': [129.06,  43.72,  82.16,  88.94,  50.91, 208.73],
            'pf2': [137.75,  43.72,  82.14,  87.37,  50.76, 208.68],

            # Visor Points
            'pv1':  [134.92,  24.53,  78.00,  57.60,  45.66, 167.86],     # Joint
            'pv2':  [-374.40, 710.25, 514.41, 106.77, -4.01,  89.16],
            'pv3':  [-375.22, 708.12, 527.90, 107.70, -3.99,  89.09],
            'pv4':  [-369.31, 712.55, 558.39, 112.12, -2.12,  88.79],
            'pv5':  [-357.79, 712.55, 595.29, 118.88, -1.97,  88.55],
            'pv6':  [-347.39, 712.55, 622.70, 122.59, -1.87,  88.42],
            'pv7':  [-335.36, 712.55, 648.99, 124.93, -1.80,  88.35],
            'pv8':  [-322.88, 712.55, 674.41, 127.24, -1.74,  88.28],
            'pv9':  [-306.36, 712.55, 694.67, 131.08, -1.61,  88.47],
            'pv10': [-306.36, 712.55, 694.67, 131.08, -1.61,  88.47],

            # Visor safe points and turn
            'pv11': [-329.55, 712.54, 726.09, 140.24, -1.35,  88.24],
            'pv12': [-329.56, 712.54, 839.94, 140.25, -1.35,  88.24],
            'pv13': [-63.16,  712.53, 839.96, 174.28, -0.13,  87.78],
            'pv14': [-63.16,  712.54, 839.97, 174.28, -0.13, -89.12],    # turn

            # Visor comeback
            'pv15': [-73.37,  708.59, 815.79, 175.62, -0.16, -89.12],
            'pv16': [-109.09, 708.59, 808.98, -177.98,-0.25, -89.14],
            'pv17': [-153.54, 708.59, 793.55, -169.65,-0.38, -89.19],
            'pv18': [-170.62, 708.57, 782.28, -169.65,-0.38, -89.19],
            'pv19': [-207.92, 708.79, 749.71, -170.84,-0.36, -89.18],
            'pv20': [-273.06, 708.80, 707.12, -149.36,-0.64, -89.37],
            'pv21': [-278.31, 708.80, 698.38, -149.36,-0.64, -89.37],
            'pv22': [-311.00, 708.80, 660.06, -136.69,-0.76, -89.52],
            'pv23': [-308.91, 701.23, 782.60, -140.81, 1.34, -90.61],

            # Visor safe points
            'psv1': [-413.29, 708.46, 372.83,  102.27, -0.12,  90.13],
            'psv2': [-413.29, 708.47, 491.18,  102.27, -0.12,  90.13],
        }
        else:
            raise ValueError(f"Unknown helmet size: {size!r}")
        

if __name__ == "__main__":

    log.info("Initializing TM12X robot and Dynamixel motor.")
    robot = TM12X("127.0.0.1")
    motor = DynamixelController(device_name="COM7", dxl_id=1)

    try:
        log.info("Connecting to listen node...")
        if not robot.connect_listen_node():
            raise RuntimeError("Failed to connect listen node")

        # Helmet size selection
        while True:
            size = input("Enter helmet size (M or XXL): ").strip().upper()
            if size in {"M", "XXL"}:
                break
            print("Invalid size. Please enter 'M' or 'XXL'.")
        log.info(f"Loading helmet points for size {size}.")
        points = robot.load_points(size=size)

        # Cycle repetition input
        while True:
            try:
                reps = int(input("How many helmet‐open/close cycles? "))
                if reps < 1:
                    raise ValueError
                break
            except ValueError:
                print("Please enter a positive integer.")

        log.info(f"Beginning {reps} open/close helmet cycle(s).")
        for cycle in range(1, reps + 1):
            log.info(f"=== Starting cycle {cycle} of {reps} ===")

            # robot.go_home(80)
            # robot.wait(2000)
            # print("home")
    
            robot.go_home(80)
            robot.open_visor(points, motor)
            robot.open_chinguard(points, motor)
            robot.close_chinguard(points, motor)
            robot.close_visor(points, motor)

        log.info("All helmet cycles completed successfully.")

    except Exception as e:
        log.error(f"Error during operation: {e}")
        sys.exit(1)

    finally:
        robot.close_connection()
        log.info("Disconnected from robot and Modbus.")