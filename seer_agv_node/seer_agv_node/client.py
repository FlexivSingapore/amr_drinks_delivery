import socket
import struct
import json
import time
from datetime import datetime


class SeerAGVClient:
    def __init__(self, ip, port, timeout=5):
        self.ip = ip                  # IP address of the AGV device
        self.port = port              # Port number for communication
        self.timeout = timeout        # Timeout in seconds for socket operations
        self.socket = None            # TCP socket object, initially None
        self.last_error = ""          # To store last error message

    def connect(self):
        """Connect to the AGV device"""
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)  # Create TCP socket
            self.socket.settimeout(self.timeout)                             # Set timeout for socket
            self.socket.connect((self.ip, self.port))                        # Connect to device
            #print(f"✅ Connected to {self.ip}:{self.port}")
            return True
        except Exception as e:
            self.last_error = f"Connection failed: {str(e)}"
            return False

    def disconnect(self):
        """Disconnect the socket"""
        if self.socket:
            self.socket.close()     # Close socket connection
            self.socket = None      # Clear socket reference
            print("🔌 Disconnected")

    def send_command(self, command, number=1, data=None):
        """Send a command to the AGV and receive the response (core method)"""
        if not self.socket:
            self.last_error = "Not connected"
            return None

        try:
            # Prepare JSON payload as bytes if provided
            json_bytes = json.dumps(data).encode("utf-8") if data not in (None, {}) else b''
            data_length = len(json_bytes)  # Length of the JSON data
            
            # Pack the header: ">BBHIH6B" means
            # >  : big-endian
            # BB : two unsigned bytes
            # H  : unsigned short (2 bytes)
            # I  : unsigned int (4 bytes)
            # H  : unsigned short (2 bytes)
            # 6B : six unsigned bytes (6 bytes)
            packet = struct.pack(
                ">BBHIH6B",
                0x5A,       # Start byte (fixed header)
                0x01,       # Version or type (fixed)
                number,     # Command sequence number
                data_length,# Length of JSON data
                command,    # Command code (int)
                0, 0, 0, 0, 0, 0   # Padding zeros (reserved)
            )
            packet += json_bytes         # Append JSON payload bytes

            self.socket.sendall(packet)  # Send full packet over TCP
            #print(f"\U0001F4E4 Sent command: 0x{command:04X}")

            # Receive the response
            response = self._receive_response()
            return self._parse_response(response)

        except Exception as e:
            self.last_error = f"Command 0x{command:04X} failed: {str(e)}"
            return None

    def _receive_response(self):
        """Receive complete response data from the AGV"""
        data = bytearray()
        start_time = time.time()

        while True:
            try:
                chunk = self.socket.recv(4096)  # Receive up to 4096 bytes
                if not chunk:
                    break
                data.extend(chunk)

                # Check if the packet is complete
                if len(data) >= 16 and data[0] == 0x5A:
                    # data_length is stored in bytes 4 to 7 (4 bytes, big-endian)
                    data_length = struct.unpack(">I", data[4:8])[0]
                    if len(data) >= 16 + data_length:  # Full packet length check
                        break

                # Timeout if waiting too long
                if time.time() - start_time > self.timeout:
                    raise TimeoutError("Response timeout")
            except socket.timeout:
                raise TimeoutError("Socket read timeout")

        return data

    def _parse_response(self, data):
        """Parse the received response data"""
        if len(data) < 16 or data[0] != 0x5A:
            raise ValueError("Invalid header")

        # Parse header fields
        command = struct.unpack(">H", data[8:10])[0]     # Command code (2 bytes)
        data_length = struct.unpack(">I", data[4:8])[0]  # JSON data length (4 bytes)
        
        # Extract JSON data from payload section
        json_data = data[16:16 + data_length].decode('utf-8', errors='ignore')

        try:
            status = json.loads(json_data)   # Convert JSON string to dict
        except json.JSONDecodeError:
            status = {"raw_data": json_data} # If parsing fails, keep raw data

        # Return parsed info with timestamp
        return {
            "command": f"0x{command:04X}",
            "status": status,
            "timestamp": datetime.now().strftime("%Y%m%d|%H:%M:%S")
        }
