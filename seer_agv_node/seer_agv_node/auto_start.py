import subprocess
import threading
import time
from seer_agv_node import db_orders # type: ignore
import signal
import os

def clear_orders():
    session = db_orders.SessionLocal()
    db_orders.reset_db(session)
    session.close()
    #print("✅ Cleared non-in-progress orders from database.")

def kill_process_on_port(port):
    """Kills any process using the given port."""
    try:
        result = subprocess.run(
            ["lsof", "-t", f"-i:{port}"],
            capture_output=True,
            text=True
        )
        pids = result.stdout.strip().split("\n")
        for pid in pids:
            if pid:
                print(f"🛑 Killing process on port {port} (PID {pid})")
                os.kill(int(pid), signal.SIGKILL)
    except Exception as e:
        print(f"⚠️ Failed to kill process on port {port}: {e}")

def run_fastapi():
    subprocess.run(["uvicorn", "order_api:app", "--host", "0.0.0.0", "--port", "8000", "--reload"], 
                   cwd="/home/flexiv_intern/flexiv_ros2_ws/src/flexiv_ros2/seer_agv_node/seer_agv_node")

def run_react():
    kill_process_on_port(3000)
    subprocess.run(
        ["npm", "start", "--", "--host", "192.168.79.30", "--port", "3000"],
        cwd="/home/flexiv_intern/flexiv_ros2_ws/src/flexiv_ros2/seer_agv_node/seer_agv_node/agv-order-ui"  
    )

def start_servers():
    db_orders.init_db()
    clear_orders()
    threading.Thread(target=run_fastapi, daemon=True).start()
    threading.Thread(target=run_react, daemon=True).start()
    time.sleep(5)  

if __name__ == "__main__":
    start_servers()
