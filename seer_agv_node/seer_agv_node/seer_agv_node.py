# sudo bash -c "source /opt/ros/humble/setup.bash && source /home/flexiv_intern/flexiv_ros2_ws/install/setup.bash && ros2 launch amr_launch bringup.launch.py" 

import rclpy
from rclpy.node import Node
import threading
import time
import select
import psycopg2
from geometry_msgs.msg import Pose, Point, Quaternion
from std_srvs.srv import Trigger
from std_msgs.msg import Float64MultiArray, Bool

from .commands import (
    SeerAGVCommands_Status,
    #SeerAGVCommands_Control,
    SeerAGVCommands_Nav,
    SeerAGVCommands_Config,
    SeerAGVCommands_Other,
)

from .conversion_helpers import (
    tcp_base_to_world_frame,
    world_frame_to_tcp_base,
    get_xy_angle
)

from seer_agv_node import auto_start, db_orders, camera_transform, ai_detection #type: ignore
from custom_interfaces.srv import GetTcpPose, IKSolution, SendTcpTarget, MoveToSlot, PickDirection #type: ignore

CLASS_NAMES = ["__background__", "100_plus", "sprite", "ice_water", "ayataka", "coke", "ice_lemon"]

LOCATION_MAP = {
    "Mun Seng's Desk": {
        "loc": "LM14",
        "side": "left"
    },
    "Conference Room": {
        "loc": "LM15",
        "side": "right"
    },
    "Guillaume's Desk": {
        "loc": "LM17",
        "side": "left"
    }
}


FRIDGE_ID = "LM7"
CHARGER_ID = "CP1"

# Robot states
IDLE = "idle"
NAVIGATING = "navigating"
LOADING = "loading"
DELIVERING = "delivering"
RETURNING = "returning"

def resolve_robot_location(readable_location: str) -> dict:
    if readable_location in LOCATION_MAP:
        return LOCATION_MAP[readable_location]
    raise ValueError(f"Unknown location: {readable_location}")

class SeerAGVNode(Node):
    def __init__(self):
        super().__init__('seer_agv_node')

        self.new_order_event = threading.Event()
        self.stop_listener_event = threading.Event()

        if self.new_order_event.is_set():
                self.new_order_event.clear()

        # Initialize robot clients
        self.client_status = SeerAGVCommands_Status("192.168.79.197")
        # self.client_control = SeerAGVCommands_Control("192.168.79.197")
        self.client_navigation = SeerAGVCommands_Nav("192.168.79.197")
        self.client_configuration = SeerAGVCommands_Config("192.168.79.197")
        self.client_other = SeerAGVCommands_Other("192.168.79.197")

        self.state = IDLE
        self.running = True
        self.nav_complete = True
        self.nav_status = None
        self.robot_busy = True
        self.current_joint_positions = None
        self.robot_busy_lock = threading.Lock()
        self.robot_current_pose_lock = threading.Lock()
        self.scheduler_ready = False
        
        self.connect_clients()
        self.client_configuration.seize_lock_config()

        # Start PostgreSQL LISTEN thread for new orders
        self.listener_thread = threading.Thread(target=self.listen_for_new_orders_signal, daemon=True)
        self.listener_thread.start()

        self.get_tcp_pose_client = self.create_client(GetTcpPose, 'get_tcp_pose')
        self.get_tcp_pose_client.wait_for_service()

        self.open_fridge_client = self.create_client(Trigger, 'open_fridge')
        self.open_fridge_client.wait_for_service()

        self.hold_door_when_leaving_pos_client = self.create_client(Trigger, 'hold_door_when_leaving_pos')
        self.hold_door_when_leaving_pos_client.wait_for_service()

        self.close_fridge_client = self.create_client(Trigger, 'close_fridge')
        self.close_fridge_client.wait_for_service()

        self.go_to_picking_pos_client = self.create_client(Trigger, 'go_to_picking_pos')
        self.go_to_picking_pos_client.wait_for_service()

        self.go_to_camera_pos_client = self.create_client(Trigger, 'go_to_camera_pos')
        self.go_to_camera_pos_client.wait_for_service()

        self.ik_solver_client = self.create_client(IKSolution, 'ik_solver')
        self.ik_solver_client.wait_for_service()

        self.pick_drink_client = self.create_client(SendTcpTarget, 'pick_drink')
        self.pick_drink_client.wait_for_service()

        self.place_in_slot_client = self.create_client(MoveToSlot, 'place_in_slot')
        self.place_in_slot_client.wait_for_service()

        self.pick_from_slot_client = self.create_client(MoveToSlot, 'pick_from_slot')
        self.pick_from_slot_client.wait_for_service()

        self.handover_drink_client = self.create_client(PickDirection, 'handover_drink')
        self.handover_drink_client.wait_for_service()

        self.pose_pub = self.create_publisher(Float64MultiArray, 'desired_arm_pose', 10)

        self.should_stream_new_joints_pub = self.create_publisher(Bool, 'stream_new_joints_enable', 10)

        self.should_stream_current_joints_pub = self.create_publisher(Bool, 'stream_current_joints_enable', 10)

        self.busy_sub = self.create_subscription(Bool, 'robot_busy', self.busy_callback, 10)

        self.scheduler_sub = self.create_subscription(Bool, 'scheduler_ready', self.scheduler_ready_callback, 10)

        self.current_joint_pose_sub = self.create_subscription(Float64MultiArray, 
                                                                        'current_joint_pose', 
                                                                        self.joint_pose_callback, 
                                                                        10)

        self.get_logger().info("SeerAGVNode initialized and running.")

    def connect_clients(self):
        if not self.client_status.connect():
            self.get_logger().error(f"Failed to connect status client: {self.client_status.last_error}")
        # if not self.client_control.connect():
        #     self.get_logger().error(f"Failed to connect control client: {self.client_control.last_error}")
        if not self.client_navigation.connect():
            self.get_logger().error(f"Failed to connect navigation client: {self.client_navigation.last_error}")
        if not self.client_configuration.connect():
            self.get_logger().error(f"Failed to connect configuration client: {self.client_configuration.last_error}")
        if not self.client_other.connect():
            self.get_logger().error(f"Failed to connect other client: {self.client_other.last_error}")

    def call_service(self, client, request, description="", timeout=60.0):
        with self.robot_busy_lock:
            self.robot_busy = True
        future = client.call_async(request)
        start_time = time.time()
        while not future.done():
            if time.time() - start_time > timeout:
                self.get_logger().error(f"{description} service call timed out")
                return False
            rclpy.spin_once(self, timeout_sec=0.01)
        result = future.result()
        if result is not None:
            self.get_logger().info(f"{description} succeeded")
            return getattr(result, "success", True)
        else:
            self.get_logger().error(f"{description} failed")
            return False

    def call_pick_drink(self, target_position):
        if len(target_position) != 3:
            self.get_logger().error("Target position must be a list of 3 floats (x, y, z)")
            return False
        request = SendTcpTarget.Request()
        request.target_position = target_position
        return self.call_service(self.pick_drink_client, request, "Pick drink")

    def call_open_fridge(self):
        request = Trigger.Request()
        return self.call_service(self.open_fridge_client, request, "Open fridge")

    def call_hold_door_when_leaving_pos(self):
        request = Trigger.Request()
        return self.call_service(self.hold_door_when_leaving_pos_client, request, "Hold door")

    def call_close_fridge(self):
        request = Trigger.Request()
        return self.call_service(self.close_fridge_client, request, "Close fridge")

    def call_go_to_camera_pos(self):
        request = Trigger.Request()
        return self.call_service(self.go_to_camera_pos_client, request, "Go to camera pos")

    def call_go_to_picking_pos(self):
        request = Trigger.Request()
        return self.call_service(self.go_to_picking_pos_client, request, "Go to pick pos")

    def call_place_in_slot(self, slot_num: int):
        request = MoveToSlot.Request()
        request.slot_num = slot_num
        return self.call_service(self.place_in_slot_client, request, f"Place in slot {slot_num}"), ""

    def call_pick_from_slot(self, slot_num: int):
        request = MoveToSlot.Request()
        request.slot_num = slot_num
        return self.call_service(self.pick_from_slot_client, request, f"Pick from slot {slot_num}"), ""

    def call_handover_drink(self, direction: str):
        request = PickDirection.Request()
        request.direction = direction
        return self.call_service(self.handover_drink_client, request, f"Handover drink {direction}"), ""

    def busy_callback(self, msg):
        with self.robot_busy_lock:
            self.robot_busy = msg.data

    def joint_pose_callback(self, msg):
        with self.robot_current_pose_lock:
            self.current_joint_positions = msg.data

    def scheduler_ready_callback(self, msg):
        self.scheduler_ready = msg.data
        if self.scheduler_ready:
            self.get_logger().info("Scheduler is ready.")

    def set_stream_tcp_pose(self, state: bool):
        msg = Bool()
        msg.data = state
        self.should_stream_new_joints_pub.publish(msg)
        self.get_logger().info(f"Published new joints enable state: {state}")

    def set_current_joint_streaming(self, state: bool):
        msg = Bool()
        msg.data = state
        self.should_stream_current_joints_pub.publish(msg)
        self.get_logger().info(f"Published current joints enable state: {state}")

    def publish_pose(self, joint_values):
        msg = Float64MultiArray()
        msg.data = joint_values
        self.pose_pub.publish(msg)

    def wait_until_idle(self, check_period=0.1):
        while rclpy.ok():
            with self.robot_busy_lock:
                busy = self.robot_busy
            if not busy:
                break
            rclpy.spin_once(self, timeout_sec=check_period)
        self.get_logger().info("Robot is now idle.")

    def wait_for_joint_seed(self, timeout_sec=10.0):
        start_time = time.time()
        while time.time() - start_time < timeout_sec:
            with self.robot_current_pose_lock:
                if self.current_joint_positions is not None:  
                    return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False
    
    def wait_for_scheduler_ready(self, timeout=10.0):
        start = self.get_clock().now().seconds_nanoseconds()[0]
        while rclpy.ok():
            if self.scheduler_ready:
                return True
            now = self.get_clock().now().seconds_nanoseconds()[0]
            if now - start > timeout:
                self.get_logger().warn("Timeout waiting for scheduler to be ready")
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

    def listen_for_new_orders_signal(self):
        try:
            conn = psycopg2.connect("dbname=orders_db user=orders_user password=database host=localhost")
            conn.set_isolation_level(psycopg2.extensions.ISOLATION_LEVEL_AUTOCOMMIT)
            cur = conn.cursor()
            cur.execute("LISTEN orders_channel;")
            self.get_logger().info("Listening for NOTIFY on 'orders_channel'...")

            while not self.stop_listener_event.is_set():
                if select.select([conn], [], [], 1) == ([], [], []):
                    continue
                conn.poll()
                while conn.notifies:
                    notify = conn.notifies.pop(0)
                    payload = notify.payload
                    if isinstance(payload, bytes):
                        try:
                            payload = payload.decode("utf-8")
                        except UnicodeDecodeError:
                            self.get_logger().warn("Received non-decodable payload; skipping.")
                            continue
                    if isinstance(payload, str) and payload.startswith("order_added:"):
                        self.new_order_event.set()
                        self.get_logger().info("New order signal received via DB notification.")
        except Exception as e:
            self.get_logger().error(f"Listener thread error: {e}")
        finally:
            try:
                cur.close()
                conn.close()
            except Exception:
                pass
            self.get_logger().info("Listener thread exiting cleanly.")

    def query_navigation_complete(self, poll_interval=1, timeout=200, listen_for_new_order=False):
        start_time = time.time()
        while True:
            if listen_for_new_order and self.new_order_event.is_set():
                self.get_logger().warn("New order detected during navigation wait; aborting.")
                return False

            if time.time() - start_time > timeout:
                self.get_logger().warn("Timeout waiting for navigation completion.")
                return False

            response = self.client_status.get_robot_navigation_status()
            if not response:
                time.sleep(poll_interval)
                continue

            status = response.get("status", {})
            task_status = status.get("task_status", None)

            if task_status == 4:
                return True
            elif task_status in [5, 6]:
                self.get_logger().warn(f"Navigation failed or canceled. Status code: {task_status}")
                return False
            else:
                time.sleep(poll_interval)

    def move_and_confirm(self, target, max_retries=3, poll_interval=1, listen_for_new_order=False):
        attempts = 0
        while attempts < max_retries:
            self.get_logger().info(f"Navigating to {target} (Attempt {attempts + 1})")
            self.client_configuration.seize_lock_config()
            self.client_navigation.move_to_target(target)
            success = self.query_navigation_complete(poll_interval=poll_interval, listen_for_new_order=listen_for_new_order)

            if listen_for_new_order and self.new_order_event.is_set():
                self.get_logger().info("Navigation interrupted due to new order.")
                return False

            if success:
                return True

            self.get_logger().warn(f"Navigation to {target} failed. Retrying...")
            self.client_navigation.cancel_nav()
            self.client_configuration.seize_lock_config()
            attempts += 1

        self.get_logger().error(f"Failed to reach {target} after {max_retries} attempts.")
        return False

    def call_ik_solver(self, pose: Pose):
        if not self.ik_solver_client.service_is_ready():
            self.get_logger().error("IK solver service not available")
            return None

        req = IKSolution.Request()
        req.target_pose = pose

        future = self.ik_solver_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if not future.done():
            self.get_logger().error("IK solver timeout")
            return None

        if future.result() is not None:
            if future.result().success:
                return future.result().joint_values
            else:
                self.get_logger().warn(f"IK solver failed: {future.result().message}")
                return None
        else:
            self.get_logger().error("Failed to call IK solver service")
            return None

    def poll_nav_status(self):
        response = self.client_status.get_robot_navigation_status()
        if not response:
            return
        status = response.get("status", {})
        task_status = status.get("task_status", None)
        self.nav_status = task_status
        self.nav_complete = (task_status == 4)

    def deliver_slots(self):
        with db_orders.SessionLocal() as session:
            slots = db_orders.get_all_slots(session)
            for slot_id, data in slots.items():
                readable_destination = data.get("destination", None)
                if not readable_destination:
                    self.get_logger().warn(f"Slot {slot_id} missing destination field; skipping.")
                    continue
                try:
                    loc_info = resolve_robot_location(readable_destination)
                    robot_destination = loc_info["loc"]
                    side = loc_info["side"]
                except ValueError as e:
                    self.get_logger().error(f"{e} Skipping slot {slot_id}.")
                    continue

                self.get_logger().info(f"Delivering slot {slot_id} to {readable_destination} ({robot_destination})")
                self.move_and_confirm(robot_destination)

                self.call_pick_from_slot(slot_id)
                self.wait_until_idle()
                self.call_handover_drink(side)
                self.wait_until_idle()

                db_orders.update_order_status(session, data["order_id"], "done")
                db_orders.clear_slot(session, slot_id)
        self.get_logger().info("Finished delivering all slots.")

    def load_orders_to_slots(self):
        self.get_logger().info("Pending orders found. Going to fridge to load.")
        self.move_and_confirm("LM7")

        self.call_open_fridge()
        self.wait_until_idle()
        self.maintain_arm_pos("PP9")

        camera_transform.init_camera()
        intrinsics = camera_transform.get_camera_intrinsics()
        pose_array = None
        last_action_was_fail = False

        with db_orders.SessionLocal() as session:
            pending = db_orders.get_pending_orders(session)
            slot_id = 1

            for order in pending:
                item = order["items"][0]  # One item per order
                self.get_logger().info(f"Attempting to pick '{item}' for order {order['id']}.")

                if last_action_was_fail == False:
                    self.call_go_to_camera_pos()
                self.wait_until_idle()

                # Capture TCP pose once for first slot
                if slot_id == 1:
                    tcp_pose = self.get_tcp_pose()
                    pose_array = [
                        tcp_pose.position.x,
                        tcp_pose.position.y,
                        tcp_pose.position.z,
                        tcp_pose.orientation.w,
                        tcp_pose.orientation.x,
                        tcp_pose.orientation.y,
                        tcp_pose.orientation.z
                    ]

                # Pass item to AI detection so it only looks for that drink
                robot_coords = ai_detection.run_full_detection_and_get_pick(
                    intrinsics, pose_array, order['id']
                )

                if robot_coords is None:
                    last_action_was_fail = True
                    self.get_logger().warn(f"Could not find '{item}' for order {order['id']}. Marking as failed.")
                    db_orders.update_order_status(session, order["id"], "failed")
                else:
                    last_action_was_fail = False
                    self.get_logger().info(f"Pick target at {robot_coords}")
                    self.call_go_to_picking_pos()
                    self.wait_until_idle()
                    self.call_pick_drink(robot_coords)
                    self.call_place_in_slot(slot_id)
                    self.wait_until_idle()

                    db_orders.set_slot_content(
                        session, slot_id, order_id=order["id"],
                        item=item, destination=order["destination"]
                    )
                    db_orders.update_order_status(session, order["id"], "delivering")

                    slot_id += 1
                    if slot_id > 3:  # All slots filled
                        break

        camera_transform.stop_camera()

        self.call_hold_door_when_leaving_pos()
        self.wait_until_idle()
        self.maintain_arm_pos("LM7")
        self.call_close_fridge()
        self.wait_until_idle()

        self.get_logger().info("Finished loading slots from pending orders.")


    def get_tcp_pose(self):
        req = GetTcpPose.Request()
        future = self.get_tcp_pose_client.call_async(req)

        done_event = threading.Event()
        result_holder = {}

        def callback(fut):
            result = fut.result()
            if result is not None and len(result.tcp_pose) == 7:
                tcp_pose_list = result.tcp_pose

                pose = Pose()
                pose.position.x = tcp_pose_list[0]
                pose.position.y = tcp_pose_list[1]
                pose.position.z = tcp_pose_list[2]
                pose.orientation.x = tcp_pose_list[3]
                pose.orientation.y = tcp_pose_list[4]
                pose.orientation.z = tcp_pose_list[5]
                pose.orientation.w = tcp_pose_list[6]

                result_holder["pose"] = pose
            else:
                self.get_logger().error("Failed to get valid TCP pose from service")
                result_holder["pose"] = None

            done_event.set()

        future.add_done_callback(callback)

        done_event.wait()

        return result_holder["pose"]
    
    def maintain_arm_pos(self, location: str):
        publish_interval = 0.2  

        self.set_current_joint_streaming(True)

        # Wait until joint pose is available
        if not self.wait_for_joint_seed():
            self.get_logger().error("Timed out waiting for joint pose seed.")
            return
        
        self.set_stream_tcp_pose(True)

        initial_pose = self.get_tcp_pose()
        if initial_pose is None:
            self.get_logger().error("Initial TCP pose could not be retrieved.")
            return

        agv_x, agv_y, agv_angle = get_xy_angle(self.client_status, self.get_logger())
        if None in (agv_x, agv_y, agv_angle):
            self.get_logger().error("Initial AGV pose could not be retrieved.")
            return

        fixed_world_pose = tcp_base_to_world_frame(initial_pose, agv_x, agv_y, agv_angle)

        self.get_logger().info(f"Maintaining TCP pose at world position: "
                            f"x={fixed_world_pose.position.x:.3f}, y={fixed_world_pose.position.y:.3f}, "
                            f"z={fixed_world_pose.position.z:.3f}")

        if not self.wait_for_scheduler_ready(timeout=5.0):
            self.get_logger().error("Cannot move AGV — scheduler not ready.")
            return
        
        self.nav_complete = False
        self.client_configuration.seize_lock_config()
        self.client_navigation.move_to_target(location, max_speed = 0.05, max_wspeed= 0.1, max_acc = 0.02, max_wacc=0.02)
        
        while not self.nav_complete and rclpy.ok():
            self.poll_nav_status()
            agv_x, agv_y, agv_angle = get_xy_angle(self.client_status, self.get_logger())
            if None in (agv_x, agv_y, agv_angle):
                self.get_logger().warn("AGV pose could not be retrieved. Skipping this iteration.")
                time.sleep(publish_interval)
                continue

            target_pose_base = world_frame_to_tcp_base(fixed_world_pose, agv_x, agv_y, agv_angle)

            joint_values = self.call_ik_solver(target_pose_base)
            if joint_values is None:
                self.get_logger().warn("Skipping publish due to IK failure.")
                time.sleep(publish_interval)
                continue

            self.publish_pose(joint_values=joint_values)

            time.sleep(publish_interval)

        # Step 6: Disable streaming after AGV stops
        self.set_current_joint_streaming(False)
        self.set_stream_tcp_pose(False)
        self.get_logger().info("AGV stopped. Streaming disabled.")
        return
    
    def shutdown(self):
        self.get_logger().info("Shutting down node...")
        self.running = False
        self.stop_listener_event.set()
        self.listener_thread.join()
        self.main_thread.join()
        camera_transform.stop_camera()

        self.client_status.disconnect()
        # self.client_control.disconnect()
        self.client_navigation.disconnect()
        self.client_configuration.disconnect()
        self.client_other.disconnect()

        self.get_logger().info("All clients disconnected. Node shutdown complete.")
    
def main_loop(node: SeerAGVNode):
    while node.running and rclpy.ok():
        if node.state == IDLE:
            with db_orders.SessionLocal() as session:
                if db_orders.has_any_drink_in_slots(session):
                    node.get_logger().info("Slots have drinks. Delivering before loading new orders.")
                    node.state = DELIVERING
                    node.get_logger().info("ROBOT STATE: DELIVERING")
                elif node.new_order_event.wait(timeout=0):
                    node.new_order_event.clear()
                    node.state = LOADING
                    node.get_logger().info("ROBOT STATE: LOADING")

        elif node.state == LOADING:
            node.load_orders_to_slots()
            node.state = DELIVERING
            node.get_logger().info("ROBOT STATE: DELIVERING")

        elif node.state == DELIVERING:
            node.deliver_slots()
            with db_orders.SessionLocal() as session:
                if db_orders.has_pending_orders(session):
                    node.state = LOADING
                    node.get_logger().info("ROBOT STATE: LOADING")
                else:
                    node.state = RETURNING
                    node.get_logger().info("ROBOT STATE: RETURNING")

        elif node.state == RETURNING:
            if node.new_order_event.is_set():
                node.new_order_event.clear()
            node.move_and_confirm(CHARGER_ID, listen_for_new_order=True)
            if node.new_order_event.is_set():
                node.new_order_event.clear()
                node.state = LOADING
                node.get_logger().info("ROBOT STATE: LOADING")
            else:
                node.state = IDLE
                node.get_logger().info("ROBOT STATE: IDLE")

        time.sleep(0.5)

def main(args=None):
    rclpy.init(args=args)
    node = SeerAGVNode()
    auto_start.start_servers()

    def test_pick_drink():
        # Sleep a bit to make sure node and clients are fully initialized
        time.sleep(2)

        #node.move_and_confirm(FRIDGE_ID)
        #node.call_open_fridge()
        node.wait_until_idle()
        node.maintain_arm_pos("LM18")
        '''
        camera_transform.init_camera()
        intrinsics = camera_transform.get_camera_intrinsics()
        pose_array = None
        last_action_was_fail = False

        with db_orders.SessionLocal() as session:
            pending = db_orders.get_pending_orders(session)
            slot_id = 1

            for order in pending:
                item = order["items"][0]  # One item per order
                node.get_logger().info(f"Attempting to pick '{item}' for order {order['id']}.")

                if last_action_was_fail == False:
                    node.call_go_to_camera_pos()
                node.wait_until_idle()

                # Capture TCP pose once for first slot
                if slot_id == 1:
                    tcp_pose = node.get_tcp_pose()
                    pose_array = [
                        tcp_pose.position.x,
                        tcp_pose.position.y,
                        tcp_pose.position.z,
                        tcp_pose.orientation.w,
                        tcp_pose.orientation.x,
                        tcp_pose.orientation.y,
                        tcp_pose.orientation.z
                    ]

                # Pass item to AI detection so it only looks for that drink
                robot_coords = ai_detection.run_full_detection_and_get_pick(
                    intrinsics, pose_array, order['id']
                )

                if robot_coords is None:
                    last_action_was_fail = True
                    node.get_logger().warn(f"Could not find '{item}' for order {order['id']}. Marking as failed.")
                    db_orders.update_order_status(session, order["id"], "failed")
                else:
                    last_action_was_fail = False
                    node.get_logger().info(f"Pick target at {robot_coords}")
                    node.call_go_to_picking_pos()
                    node.wait_until_idle()
                    node.call_pick_drink(robot_coords)
                    node.call_place_in_slot(slot_id)
                    node.wait_until_idle()

                    db_orders.set_slot_content(
                        session, slot_id, order_id=order["id"],
                        item=item, destination=order["destination"]
                    )
                    db_orders.update_order_status(session, order["id"], "delivering")

                    slot_id += 1
                    if slot_id > 3:  # All slots filled
                        break

        camera_transform.stop_camera()

        node.call_hold_door_when_leaving_pos()
        node.wait_until_idle()
        node.maintain_arm_pos("LM7")
        node.call_close_fridge()
        node.wait_until_idle()
        '''

    # Start maintain_arm_pos in a background thread
    #threading.Thread(target=test_pick_drink, daemon=True).start()

    threading.Thread(target=main_loop, args=(node,), daemon=True).start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received. Exiting...")
    finally:
        node.shutdown()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
