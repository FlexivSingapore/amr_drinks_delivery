from seer_agv_node.client import SeerAGVClient # type: ignore
import os
import struct

class SeerAGVCommands_Status(SeerAGVClient):
    """API Command Wrapper Class (inherits core communication class)"""
    def __init__(self, ip, timeout=5):
        super().__init__(ip, port=19204, timeout=timeout)

    # ---- Basic Info API ----
    def get_robot_info(self):
        """Query robot basic info (command 0x03E8)"""
        response = self.send_command(0x03E8)
        if response:
            print("\n🤖 Robot Basic Info:")
            print(f"Model: {response['status'].get('model', 'N/A')}")
            print(f"Version: {response['status'].get('version', 'N/A')}")
        return response

    # ---- Run Status API ----
    def get_run_status(self):
        """Query running status (command 0x03EA)"""
        response = self.send_command(0x03EA)
        if response:
            print("\n🏃 Running Status:")
            print(f"Odometer: {response['status'].get('odo', 'N/A')} m")
            print(f"Run time: {response['status'].get('time', 'N/A')} ms")
        return response

    # ---- Battery Status API ----
    def get_battery_status(self):
        """Query robot battery status (command 0x03EF)"""
        response = self.send_command(0x03EF)
        if response:
            status = response['status']
            print("\n🔋 Battery Status:")
            battery_level = status.get('battery_level', 'N/A')
            if isinstance(battery_level, (int, float)):
                battery_level = battery_level * 100
            print(f"Charge Level: {battery_level:.1f}%" if isinstance(battery_level, float) else f"Charge Level: {battery_level}")
            print(f"Voltage: {status.get('voltage', 'N/A')} V")
            print(f"Charging: {'Yes' if status.get('charging', False) else 'No'}")
        return response

    # ---- Robot Location API ----
    def get_robot_location(self):
        """Query robot location info (command 0x03EC)"""
        response = self.send_command(0x03EC)
        if not response:
            return None

        status = response['status']
        x = status.get('x')
        y = status.get('y')
        angle = status.get('angle')
        confidence = status.get('confidence')
        current_station = status.get('current_station')
        last_station = status.get('last_station')

        '''
        # Optional print for debugging
        print("\n📍 Robot Location Info:")
        print(f"Coordinates: ({x:.4f}, {y:.4f})")
        print(f"Angle: {angle:.4f} rad")
        print(f"Confidence: {confidence:.3f}")
        print(f"Current Station: {current_station}")
        print(f"Last Station: {last_station}")
        '''

        return {
            "x": x,
            "y": y,
            "angle": angle,
            "confidence": confidence,
            "current_station": current_station,
            "last_station": last_station
        }
    
    # ---- Robot Block Status API ----
    def get_robot_block_status(self):
        """Query if robot is blocked (command 0x03EE)"""
        response = self.send_command(0x03EE)
        if response:
            status = response['status']
            print("\n🚧 Robot Block Status:")
            print(f"Blocked: {'Yes' if status.get('blocked', False) else 'No'}")
            print(f"Slowed: {'Yes' if status.get('slowed', False) else 'No'}")
            print(f"Block Position: ({status.get('block_x', 'N/A'):.4f}, {status.get('block_y', 'N/A'):.4f})")
            print(f"Return Code: {status.get('ret_code', 'N/A')}")
        return response

    # ---- Robot SLAM Status API ----
    def get_robot_slam_status(self):
        """Query robot SLAM status (command 0x0401)"""
        response = self.send_command(0x0401)
        if response:
            status = response['status']
            print("\n🗺️ Robot SLAM Status:")
            print(f"SLAM Status: {status.get('slam_status', 'N/A')}")
        return response

    # ---- Robot Emergency Status API ----
    def get_robot_emergency_status(self):
        """Query emergency stop button status (command 0x03F4)"""
        response = self.send_command(0x03F4)
        if response:
            status = response['status']
            print("\n🛑 Robot Emergency Status:")
            print(f"Emergency Button (Hardware): {'Pressed' if status.get('emergency', False) else 'Not Pressed'}")
            print(f"Driver Emergency: {'Triggered' if status.get('driver_emc', False) else 'Not Triggered'}")
            print(f"Electrical Emergency: {'Triggered' if status.get('electric', False) else 'Not Triggered'}")
            print(f"Soft Emergency: {'Triggered' if status.get('soft_emc', False) else 'Not Triggered'}")
            print(f"Return Code: {status.get('ret_code', 'N/A')}")
        return response

    # ---- Robot Navigation Status API ----
    def get_robot_navigation_status(self):
        """Query navigation status, navigation stations, paths (command 0x03FC)"""
        response = self.send_command(0x03FC)
        if response:
            status = response['status']
            # print("\n🧭 Robot Navigation Status:")
            task_status_map = {
                0: "No Task",
                1: "Waiting",  # currently unused
                2: "Running",
                3: "Paused",
                4: "Completed",
                5: "Failed",
                6: "Canceled"
            }
            task_type_map = {
                0: "No Navigation",
                1: "Free navigation to any point",
                2: "Free navigation to station",
                3: "Path navigation to station",
                7: "Translation and rotation",
                100: "Other"
            }
            task_status = status.get('task_status', 'N/A')
            task_type = status.get('task_type', 'N/A')
            # print(f"Task Status: {task_status_map.get(task_status, task_status)} ({task_status})")
            # print(f"Task Type: {task_type_map.get(task_type, task_type)} ({task_type})")
            # print(f"Target Station: {status.get('target_id', 'N/A')}")
            # print("Finished Path Stations:")
            finished_path = status.get('finished_path', [])
            # print("  " + " -> ".join(str(s) for s in finished_path) if finished_path else "  None")
            # print("Unfinished Path Stations:")
            unfinished_path = status.get('unfinished_path', [])
            # print("  " + " -> ".join(str(s) for s in unfinished_path) if unfinished_path else "  None")
            containers = status.get('containers', [])
            # print("Container Info (only relevant for container robots):")
            if containers:
                for c in containers:
                    pass
                    # print(f"  - Container: {c.get('container_name', 'N/A')}")
                    # print(f"    Description: {c.get('desc', '')}")
                    # print(f"    Goods ID: {c.get('goods_id', '')}")
                    # print(f"    Has Goods: {'Yes' if c.get('has_goods', False) else 'No'}")
            else:
                pass
                # print("  None")
        return response


    # ---- Robot Task Status Package API ----
    def get_task_status_package(self, task_id=None):
        """Query robot task status package (command 0x0456)"""
        response = self.send_command(0x0456)
        if response:
            status = response['status']
            print("\n📦 Robot Task Status Package:")
            print(f"Return Code: {status.get('ret_code', 'N/A')}")
            task_package = status.get('task_status_package', {})
            if task_package:
                print(f"Closest Target: {task_package.get('closest_target', 'N/A')}")
                print(f"Source Station: {task_package.get('source_name', 'N/A')}")
                print(f"Target Station: {task_package.get('target_name', 'N/A')}")
                print(f"Completion: {task_package.get('percentage', 0):.2%}")
                print(f"Projected Distance: {task_package.get('distance', 'N/A')}")
                print(f"Info: {task_package.get('info', 'N/A')}")

                task_list = task_package.get('task_status_list', [])
                if task_list:
                    print("\nTask Status List:")
                    status_map = {
                        0: "No Status",
                        1: "Waiting",
                        2: "Running",
                        3: "Paused",
                        4: "Completed",
                        5: "Failed",
                        6: "Canceled",
                        7: "Timeout",
                        404: "Not Found"
                    }
                    type_map = {
                        0: "No Type",
                        1: "Free navigation to any point",
                        2: "Free navigation to station",
                        3: "Path navigation to station",
                        7: "Translation and rotation",
                        100: "Other"
                    }
                    for task in task_list:
                        tid = task.get('task_id', 'N/A')
                        if task_id and tid != task_id:
                            continue
                        print(f"  - Task ID: {tid}")
                        print(f"    Status: {status_map.get(task.get('status', 'N/A'), task.get('status', 'N/A'))} ({task.get('status', 'N/A')})")
                        print(f"    Type: {type_map.get(task.get('type', 'N/A'), task.get('type', 'N/A'))} ({task.get('type', 'N/A')})")
                else:
                    print("Task Status List: None")
            else:
                print("Task Status Package: No data")
        return response

    # ---- Robot Relocation Status API ----
    def get_robot_reloc_status(self):
        """
        Query robot relocation status (command 0x03FD)
        Returns JSON example: {"reloc_status": 1}
        0 = RELOC_INIT (initializing relocation)
        1 = RELOC_SUCCESS (relocation success)
        2 = RELOC_RELOCING (relocating)
        """
        response = self.send_command(0x03FD)
        if response:
            reloc_status = response.get('status', {}).get('reloc_status', 'N/A')
            status_map = {
                0: "Relocation Initializing (RELOC_INIT)",
                1: "Relocation Success (RELOC_SUCCESS)",
                2: "Relocating (RELOC_RELOCING)"
            }
            print("\n🗺️ Robot Relocation Status:")
            print(f"Status: {status_map.get(reloc_status, reloc_status)} ({reloc_status})")
        return response

    # ---- Robot Load Map Status API ----
    def get_robot_loadmap_status(self):
        """
        Query map load status (command 0x03FE)
        Returns JSON example: {"loadmap_status": 1}
        0 = FAILED (load failed)
        1 = SUCCESS (load success)
        2 = LOADING (loading in progress)
        """
        response = self.send_command(0x03FE)
        if response:
            loadmap_status = response.get('status', {}).get('loadmap_status', 'N/A')
            status_map = {
                0: "Load Map Failed (FAILED)",
                1: "Load Map Success (SUCCESS)",
                2: "Loading Map (LOADING)"
            }
            print("\n🗺️ Robot Map Load Status:")
            print(f"Map Load Status: {status_map.get(loadmap_status, loadmap_status)} ({loadmap_status})")
        return response

    # ---- Robot Maps Info API ----
    def get_robot_status_map(self):
        """
        Query loaded and stored maps (command 0x0514)

        Example JSON:
        {
            "create_on": "2024-02-01T13:45:25.905+0800",
            "current_map": "CDD14-2",
            "current_map_md5": "164e4c8a36448afa2250bc2fd2da041f",
            "map_files_info": [
                {
                    "modified": "2023-10-17 14:01:53",
                    "name": "CDD14-2.smap",
                    "size": 4830450
                },
                ...
            ],
            "maps": ["CDD14-2", ...],
            "ret_code": 0,
            "err_msg": ""
        }
        """
        response = self.send_command(0x0514)
        if response:
            status = response.get('status', {})
            print("\n🗺️ Robot Maps Info:")
            print(f"Current Loaded Map: {status.get('current_map', 'N/A')}")
            print(f"Current Map MD5: {status.get('current_map_md5', 'N/A')}")
            print(f"All Maps: {', '.join(status.get('maps', [])) if status.get('maps') else 'None'}")
            print(f"API Upload Time: {status.get('create_on', 'N/A')}")
            if 'ret_code' in status:
                print(f"API Return Code: {status.get('ret_code')}")
            if status.get('err_msg'):
                print(f"Error Message: {status.get('err_msg')}")
            map_files_info = status.get('map_files_info', [])
            if map_files_info:
                print("Map Files Info:")
                for info in map_files_info:
                    print(f"  - Name: {info.get('name', 'N/A')}, Size: {info.get('size', 'N/A')} bytes, Modified: {info.get('modified', 'N/A')}")
            else:
                print("Map Files Info: None")
        return response

    # ---- Robot Station Info API ----
    def get_robot_status_station(self):
        """
        Query stations info in current loaded map (command 0x0515)

        Example response:
        {
            "stations": [
                {
                    "id": "LM1",
                    "type": "LocationMark",
                    "x": 1.23,
                    "y": 4.56,
                    "r": 1.57,
                    "desc": "xxxxx"
                },
                ...
            ],
            "ret_code": 0
        }
        """
        response = self.send_command(0x0515)
        if response:
            status = response.get('status', {})
            stations = status.get('stations', [])
            print("\n🏷️ Robot Map Stations Info:")
            if stations:
                for idx, station in enumerate(stations, 1):
                    print(f"  [{idx}] Station ID: {station.get('id', 'N/A')}")
                    print(f"      Type: {station.get('type', 'N/A')}")
                    print(f"      Coordinates: ({station.get('x', 'N/A')}, {station.get('y', 'N/A')})")
                    print(f"      Orientation: {station.get('r', 'N/A')} rad")
                    desc = station.get('desc', '')
                    try:
                        desc = bytes(desc, "utf-8").decode("unicode_escape")
                    except Exception:
                        pass
                    print(f"      Notes: {desc if desc else 'None'}")
                    for key in ['executor', 'prepoint', 'recfile', 'spin', 'use_down_pgv']:
                        if key in station:
                            print(f"      {key}: {station[key]}")
            else:
                print("No stations info")
            if 'ret_code' in status:
                print(f"API Return Code: {status.get('ret_code')}")
            if status.get('err_msg'):
                print(f"Error Message: {status.get('err_msg')}")
        return response

    # ---- Robot Path Query API ----
    def get_robot_status_path(self, source_id, target_id):
        """
        Query path between any two points (command 0x0517)

        Args:
            source_id (str): Start point ID (e.g. "LM1" or "SELF_POSITION")
            target_id (str): End point ID (e.g. "LM10")

        Example response:
        {
            "create_on":"2023-08-21T18:12:05.305-0700",
            "list":["LM954","LM953","LM952","LM951"],
            "ret_code":0
        }
        """
        data = {
            "source_id": source_id,
            "target_id": target_id
        }
        response = None
        try:
            print(f"[DEBUG] get_robot_status_path data: {data}")
            response = self.send_command(0x0517, data=data)
        except Exception as e:
            print(f"❌ Failed to send path query command: {e}")
            import traceback
            traceback.print_exc()
            return None

        if response:
            print(f"[DEBUG] get_robot_status_path response: {response}")
            status = response.get('status', {})
            print("\n🛣️ Path Query Result:")
            if 'list' in status and isinstance(status['list'], list):
                path_list = status['list']
                if path_list:
                    print("Path Stations Sequence:")
                    print("  " + " -> ".join(str(s) for s in path_list))
                else:
                    print("No path found")
            if 'ret_code' in status:
                print(f"API Return Code: {status.get('ret_code')}")
            if status.get('err_msg'):
                print(f"Error Message: {status.get('err_msg')}")
        else:
            print("❌ No valid response received")
        return response

    def is_robot_in_turning_area(self):
        """
        Check if the robot is currently in any designated area (e.g., turning zone).
        Returns True if in an area, False otherwise.
        """
        try:
            response = self.send_command(0x03F3)
        except Exception as e:
            print(f"❌ Failed to send area query command: {e}")
            import traceback
            traceback.print_exc()
            return False

        if response:
            status = response.get('status', {})
            area_ids = status.get('area_ids', [])
            ret_code = status.get('ret_code', None)
            err_msg = status.get('err_msg', '')

            print("\n📍 Robot Current Area Info:")
            if ret_code != 0:
                print(f"Error retrieving areas: {err_msg} (Code {ret_code})")
                return False

            if isinstance(area_ids, list) and area_ids:
                print(f"✅ Robot is currently in areas: {', '.join(area_ids)}")
                return True
            else:
                print("⚠️ Robot is currently not inside any defined area.")
                return False
        else:
            print("❌ No response received for area query")
            return False

'''
class SeerAGVCommands_Control(SeerAGVClient):
    """API Command Wrapper Class (inherits core communication class)"""
    def __init__(self, ip, timeout=5):
        super().__init__(ip, port=19205, timeout=timeout)
'''

class SeerAGVCommands_Nav(SeerAGVClient):
    """API Command Wrapper Class (inherits core communication class)"""
    def __init__(self, ip, timeout=5):
        super().__init__(ip, port=19206, timeout=timeout)

    def move_to_target(self, destination_id: str, max_speed=None, max_wspeed=None, max_acc=None, max_wacc=None) -> bool:
        # If no parameters were provided, use the simple packet
        if max_speed is None and max_wspeed is None and max_acc is None and max_wacc is None:
            data = {
                "source_id": "SELF_POSITION",
                "id": destination_id,
                "max_speed": 0.5,
                "max_acc": 0.2
            }
        else:
            # Use full packet with only provided values
            data = {
                "source_id": "SELF_POSITION",
                "id": destination_id
            }
            if max_speed is not None:
                data["max_speed"] = max_speed
            if max_wspeed is not None:
                data["max_wspeed"] = max_wspeed
            if max_acc is not None:
                data["max_acc"] = max_acc
            if max_wacc is not None:
                data["max_wacc"] = max_wacc

        try:
            response = self.send_command(0x0BEB, data=data)
        except Exception:
            import traceback
            traceback.print_exc()
            return False

        if not response:
            return False

        status = response.get("status", {})
        ret_code = status.get("ret_code", None)

        return ret_code == 0
    
    def pause_nav(self):
        """
        Pause the current robot navigation (command 0x0BB9).
        """
        response = self.send_command(0x0BB9)
        if response:
            status = response.get("status", {})
            print("\n⏸️ Pause Navigation Task:")
            print(f"Return Code: {status.get('ret_code', 'N/A')}")
            if status.get("err_msg"):
                print(f"Error Message: {status['err_msg']}")
            else:
                print("✅ Navigation paused successfully")
        else:
            print("❌ No response received for pause command")
        return response

    def resume_nav(self):
        """
        Resume the current paused robot navigation (command 0x0BBA).
        """
        response = self.send_command(0x0BBA)
        if response:
            status = response.get("status", {})
            print("\n▶️ Resume Navigation Task:")
            print(f"Return Code: {status.get('ret_code', 'N/A')}")
            if status.get("err_msg"):
                print(f"Error Message: {status['err_msg']}")
            else:
                print("✅ Navigation resumed successfully")
        else:
            print("❌ No response received for resume command")
        return response

    def cancel_nav(self):
        """
        Cancel the current robot navigation (command 0x0BBB).
        """
        response = self.send_command(0x0BBB, data=None)
        if response:
            status = response.get("status", {})
            print("\n🛑 Cancel Navigation Task:")
            print(f"Return Code: {status.get('ret_code', 'N/A')}")
            if status.get("err_msg"):
                print(f"Error Message: {status['err_msg']}")
            else:
                print("✅ Navigation cancelled successfully")
        return response
    
        # ---- Assign Path Navigation API ----
    def assign_path_navigation(self, move_task_list):
        """
        Assign path navigation task (command 0x0BFA)
        :param move_task_list: List[dict], each dict with keys id, source_id, task_id, and optional operation/params
        :return: response result

        Typical usage:
          1. Send assign_path_navigation task
          2. Query task status with get_task_status_package
        """
        if not isinstance(move_task_list, list) or not move_task_list:
            print("❌ move_task_list must be a non-empty list")
            return None
        task_ids = set()
        for idx, task in enumerate(move_task_list):
            for key in ['id', 'source_id', 'task_id']:
                if key not in task:
                    print(f"❌ Task #{idx+1} missing key {key}")
                    return None
            if task['task_id'] in task_ids:
                print(f"❌ Duplicate task_id: {task['task_id']}")
                return None
            task_ids.add(task['task_id'])
            if task['id'] != "SELF_POSITION" and task['source_id'] == "SELF_POSITION":
                print("❌ source_id cannot be SELF_POSITION if id is not SELF_POSITION")
                return None

        response = self.send_command(0x0BFA, data={"move_task_list": move_task_list})
        if response:
            print(f"\n🚩 Assign Path Navigation Result: {response}")
        return response

    def translate_nav(self, distance, speed):   
        print(f"\n➡️ Starting translate navigation: distance={distance}, speed={speed}")
        try:
            data = {"dist": distance, "vx": speed, "vy": 0.0}
            response = self.send_command(0x0BEF, data=data)
        except Exception as e:
            print(f"❌ Exception while sending translate_nav command: {e}")
            import traceback
            traceback.print_exc()
            return None

        if response:
            status = response.get("status", {})
            ret_code = status.get("ret_code", "N/A")
            err_msg = status.get("err_msg", "")
            print("↪️ Translate Navigation Response:")
            print(f"Return Code: {ret_code}")
            if err_msg:
                print(f"Error Message: {err_msg}")
            else:
                print("✅ Translate navigation command accepted")
        else:
            print("❌ No response received for translate_nav command")

        return response
        
class SeerAGVCommands_Config(SeerAGVClient):
    """API Command Wrapper Class (inherits core communication class)"""
    def __init__(self, ip, timeout=5):
        super().__init__(ip, port=19207, timeout=timeout)

    def seize_lock_config(self):
        response = self.send_command(0x0FA5, data={"nick_name": 'guillaume'})
        if response:
            status = response.get("status", {})
            ret_code = status.get("ret_code", None)
            err_msg = status.get("err_msg", "")
            #print(f"\n🔒 Seize Control Response:")
            #print(f"Return Code: {ret_code}")
            if err_msg:
                print(f"Error Message: {err_msg}")
            #else:
                #print("✅ Control seized successfully" if ret_code == 0 else "❌ Failed to seize control")
            return response
        
        print("❌ No response received for seize_control command")
        return None
    
    def clear_errors_config(self):
        """
        Clear all current robot errors (command 0x0FA9).
        Only clears 'error'-level alarms, not warnings.
        """
        response = self.send_command(0x0FA9)
        if response:
            status = response.get("status", {})
            ret_code = status.get("ret_code", None)
            err_msg = status.get("err_msg", "")
            print("\n🧹 Clear All Errors Response:")
            print(f"Return Code: {ret_code}")
            if err_msg:
                print(f"Error Message: {err_msg}")
            else:
                print("✅ All robot errors cleared" if ret_code == 0 else "❌ Failed to clear errors")
            return response
        else:
            print("❌ No response received for clear_all_errors command")
            return None
        
    def clear_warnings_config(self):
        """
        Clear all current robot warnings (command 0x12C3).
        Clears 'warning'-level alarms.
        """
        response = self.send_command(0x12C3)
        if response:
            status = response.get("status", {})
            ret_code = status.get("ret_code", None)
            err_msg = status.get("err_msg", "")
            print("\n🧹 Clear All Warnings Response:")
            print(f"Return Code: {ret_code}")
            if err_msg:
                print(f"Warning Message: {err_msg}")
            else:
                if ret_code == 0:
                    print("✅ All robot warnings cleared")
                else:
                    print("❌ Failed to clear warnings")
            return response
        else:
            print("❌ No response received for clear_all_warnings command")
            return None

class SeerAGVCommands_Other(SeerAGVClient):
    """API Command Wrapper Class (inherits core communication class)"""
    def __init__(self, ip, timeout=5):
        super().__init__(ip, port=19210, timeout=timeout)

    def stop_audio_other(self):
        """
        Stop any currently playing audio on the robot.
        """
        response = self.send_command(0x177C)
        if response:
            print(f"🛑 Audio stop response: {response}")
        else:
            print(f"❌ Failed to stop audio: {self.last_error}")
        return response

    def upload_audio_other(self, filename, name_without_ext):
        """
        Upload an audio file (in same dir as script) to the robot.

        Args:
            filename (str): Audio file name with extension (e.g., 'silent.mp3').
            name_without_ext (str): File name to store on robot (no extension, <=20 chars).
        """
        if not self.socket:
            self.last_error = "Not connected"
            return None

        try:
            # Get absolute path of audio file (assumes same dir as script)
            file_path = os.path.join(os.path.dirname(__file__), filename)

            # Read audio binary
            with open(file_path, 'rb') as f:
                audio_data = f.read()

            # Prepare 20-byte file name
            if len(name_without_ext) > 20:
                raise ValueError("Robot audio name must be ≤ 20 characters (no extension).")
            name_bytes = name_without_ext.encode('utf-8')
            name_bytes = name_bytes.ljust(20, b' ')  # pad with spaces to 20 bytes

            # Final payload: audio + filename
            payload = audio_data + name_bytes

            # Send packet
            command_id = 0x178E  # robot_other_upload_audio_req
            header = struct.pack(">BBHIH6B", 0x5A, 0x01, 1, len(payload), command_id, 0, 0, 0, 0, 0, 0)
            self.socket.sendall(header + payload)

            print(f"📤 Uploading audio file '{filename}' as '{name_without_ext}'...")

            # Receive and parse response
            response = self._receive_response()
            parsed = self._parse_response(response)
            print("✅ Audio upload response:", parsed)
            return parsed

        except Exception as e:
            self.last_error = f"Audio upload failed: {str(e)}"
            print("❌", self.last_error)
            return None

    def play_audio_other(self, name_without_ext, loop=False):
        """
        Play an audio file stored on the robot by name.

        Args:
            name_without_ext (str): Audio file name without extension.
            loop (bool): Whether to loop playback (default False).
        """
        data = {
            "name": name_without_ext,
            "loop": loop
        }

        response = self.send_command(0x1770, data=data)
        if response:
            status = response.get("status", {})
            ret_code = status.get("ret_code", None)
            err_msg = status.get("err_msg", "")
            if ret_code == 0:
                print(f"▶️ Playing audio '{name_without_ext}'{' in loop' if loop else ''} succeeded.")
            else:
                print(f"⚠️ Failed to play audio: {err_msg} (Code {ret_code})")
        else:
            print("❌ No response received for play_audio command")
        return response
    
    def set_motor_enable_other(self, motor_name: str, enable: bool):
        """
        Enable or disable a specific motor.

        Parameters:
        - motor_name (str): Name of the motor ("left", "right", etc.)
        - enable (bool): True to enable, False to disable

        Returns:
        - dict or None: Full response with ret_code and message
        """
        payload = {
            "motor_name": motor_name,
            "enable": enable
        }

        response = self.send_command(0x1839, data=payload)
        if response:
            status = response.get("status", {})
            ret_code = status.get("ret_code", None)
            err_msg = status.get("err_msg", "")

            state_str = "enabled" if enable else "disabled"
            print(f"\n⚙️ Motor '{motor_name}' {state_str} response:")
            print(f"Return Code: {ret_code}")
            if err_msg:
                print(f"Error Message: {err_msg}")
            else:
                print(f"✅ Motor '{motor_name}' {state_str}" if ret_code == 0 else f"❌ Failed to {state_str} motor")
            return response
        else:
            print(f"❌ No response received for motor '{motor_name}'")
            return None
        
    def soft_emergency_other(self, status=False):
        """
        Send a soft emergency control signal to the robot (command 0x1774).
        
        Parameters:
            status (bool): 
                True  => triggers emergency stop (急停)
                False => clears emergency stop (解除急停)
        """
        data = {"status": status}
        response = self.send_command(0x1774, data=data)

        if response:
            status = response.get("status", {})
            ret_code = status.get("ret_code", None)
            err_msg = status.get("err_msg", "")

            print(f"\n🛑 Soft Emergency {'Triggered' if status else 'Cleared'} Response:")
            print(f"Return Code: {ret_code}")
            if err_msg:
                print(f"Error Message: {err_msg}")
            else:
                print("✅ Success" if ret_code == 0 else "❌ Failed to change soft emergency state")
            return response
        else:
            print("❌ No response received for soft_emergency_clear command")
            return None
            





    

