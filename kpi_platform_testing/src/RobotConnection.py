import json
import socket
import ssl
import time
import threading
from queue import Queue
import statistics

class RobotConnection:
    def __init__(self, ip, auth_port, tcp_port, ssl_cert, username, password):
        self.ip = ip
        self.auth_port = auth_port
        self.tcp_port = tcp_port
        self.ssl_cert = ssl_cert
        self.username = username
        self.password = password
        self.token = None
        self.session_id = None
        self.client_socket = None
        self.connected = False
        self.buffer = ""
        self.data_queue = Queue()
        self.latencies = []
        self.last_request_time = 0
        # Rate limiting
        self.max_requests_per_second = None
        self.request_times = []
        self.latest_aio_01 = None  # Store the latest AIO 01 value

        
    def authenticate(self):
        """Authenticate and get a new token and session ID."""
        print("[INFO] Authenticating with the robot...")
        request = {
            "request": "authentication",
            "action": "login",
            "data": {"username": self.username, "password": self.password}
        }
        
        ssl_context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        ssl_context.load_verify_locations(self.ssl_cert)
        ssl_context.check_hostname = False
        ssl_context.verify_mode = ssl.CERT_NONE
        
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            with ssl_context.wrap_socket(sock, server_hostname=self.ip) as ssock:
                ssock.connect((self.ip, self.auth_port))
                message = json.dumps(request) + "\x03"
                ssock.send(message.encode("UTF-8"))
                response = ssock.recv(1024).decode("UTF-8")
                answer = json.loads(response.split("\x03")[0])
                self.token = answer["response"]["data"]["token"]
                self.session_id = answer["response"]["data"]["session_id"]
                print(f"[INFO] Authentication successful!")
                
    def connect(self):
        """Establish a persistent TCP connection."""
        self.client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # Set socket options for faster communications
        self.client_socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.client_socket.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        # Increase buffer sizes for better performance
        self.client_socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)  # 256KB
        self.client_socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 262144)  # 256KB
        self.client_socket.connect((self.ip, self.tcp_port))
        print("[INFO] Connected to TCP server.")
        
        # Send token login
        request = {
            "action": "token_login",
            "bridge": "core",
            "arguments": {"token": self.token, "session_id": self.session_id}
        }
        
        message = json.dumps(request) + "\x03"
        self.client_socket.sendall(message.encode("UTF-8"))
        self.connected = True
        
    def start_receiver(self):
        """Start a background thread to receive data."""
        self.receiver_thread = threading.Thread(target=self._receive_data, daemon=True)
        self.receiver_thread.start()
        
    def _receive_data(self):
        """Background thread to continuously receive and process data."""
        while self.connected:
            try:
                data = self.client_socket.recv(1024)
                if not data:
                    continue
                    
                self.buffer += data.decode("UTF-8")
                
                while "\x03" in self.buffer:
                    raw_message, self.buffer = self.buffer.split("\x03", 1)
 
                    if not raw_message.strip():
                        continue  # skip empty messages
                        
                    try:
                        response = json.loads(raw_message)
                        if 'signal_values' in response:
                            analog_ios = response['signal_values'].get('analog_tool_ios', {})
                            if 'AIO 01' in analog_ios:
                                self.latest_aio_01 = analog_ios['AIO 01']
                        if response.get('state_group_data') is not None:
                            if response.get('state_group_data').get('id') == "pose":
                                # Calculate latency
                                now = time.time()
                                latency = now - self.last_request_time
                                self.latencies.append(latency)
                                # Create combined data with pose + AIO 01
                                combined_data = response.copy()
                                combined_data['aio_01'] = self.latest_aio_01
                                # Add timestamp to response and put in queue
                                timestamped_response = {
                                    'timestamp': now,
                                    'data': combined_data
                                }
                                self.data_queue.put(timestamped_response)
                                # print(combined_data)
                                
                    except json.JSONDecodeError:
                        pass  # Skip invalid JSON
                        
            except Exception as e:
                print(f"[ERROR] Receiver error: {e}")
                break
    def get_aio_01_value(self):
        """Get the current AIO 01 value."""
        return self.latest_aio_01
                
                
    def set_rate_limit(self, max_requests_per_second):
        """Set maximum requests per second limit.
        
        Args:
            max_requests_per_second: Maximum number of requests per second (None = no limit)
        """
        self.max_requests_per_second = max_requests_per_second
        self.request_times = []
        
    def _can_send_request(self):
        """Check if we can send a request based on rate limiting."""
        if self.max_requests_per_second is None:
            return True
            
        now = time.time()
        
        # Remove requests older than 1 second
        self.request_times = [t for t in self.request_times if now - t < 1.0]
        
        # Check if we're under the limit
        return len(self.request_times) < self.max_requests_per_second
        
    def _record_request(self):
        """Record that a request was sent for rate limiting."""
        if self.max_requests_per_second is not None:
            self.request_times.append(time.time())

    def request_data(self):
        """Send a request_data command without waiting for response."""
        # Check rate limiting
        if not self._can_send_request():
            return False
            
        request_data_msg = {
            "action": "request_data",
            "bridge": "core",
            "arguments": {}
        }
        
        message = json.dumps(request_data_msg) + "\x03"
        try:
            self.last_request_time = time.time()
            self.client_socket.sendall(message.encode("UTF-8"))
            self._record_request()
            return True
        except Exception as e:
            print(f"[ERROR] Failed to send request: {e}")
            return False
            
    def get_next_data(self, timeout=0.1):
        """Get the next available data with timeout."""
        try:
            return self.data_queue.get(timeout=timeout)
        except:
            return None
            
    def close(self):
        """Close the connection."""
        self.connected = False
        if self.client_socket:
            self.client_socket.close()
            
    def collect_pose_data(self, duration=5, max_samples=None, delay=0.001, output_file=None, 
                         max_requests_per_second=None):
        """Collect pose data with a specific delay between requests.
        
        Args:
            duration: Duration in seconds to collect data
            max_samples: Maximum number of samples to collect (None = unlimited)
            delay: Delay between requests in seconds
            output_file: Filename to save the collected data (None = don't save)
            max_requests_per_second: Maximum requests per second (None = no limit)
            
        Returns:
            List of collected pose data
        """
        print(f"\n[INFO] Collecting pose data for {duration} seconds with {delay}s delay...")
        
        # Set rate limiting for this collection session
        if max_requests_per_second is not None:
            self.set_rate_limit(max_requests_per_second)
            print(f"[INFO] Rate limiting: max {max_requests_per_second} requests/second")
        
        # Reset latencies
        self.latencies = []
        
        # Clear any existing data in queue
        while not self.data_queue.empty():
            try:
                self.data_queue.get_nowait()
            except:
                break
        
        # Counter variables
        requests_sent = 0
        requests_blocked = 0
        collected_data = []
        start_time = time.time()
        end_time = start_time + duration
        
        while time.time() < end_time:
            if max_samples and len(collected_data) >= max_samples:
                break
                
            # Send request (with rate limiting)
            if self.request_data():
                requests_sent += 1
            else:
                requests_blocked += 1
                
            # Get data from queue (non-blocking)
            data = self.get_next_data(timeout=0.001)
            if data:
                collected_data.append(data)
                
            # Apply the specified delay between requests
            if delay > 0:
                time.sleep(delay)
            
        elapsed = time.time() - start_time
        
        # Print collection summary
        print(f"\n=== DATA COLLECTION SUMMARY ===")
        print(f"Duration: {elapsed:.2f} seconds")
        print(f"Requests sent: {requests_sent}")
        if requests_blocked > 0:
            print(f"Requests blocked by rate limiting: {requests_blocked}")
        print(f"Responses received: {len(collected_data)}")
        print(f"Collection frequency: {len(collected_data) / elapsed:.2f} Hz")
        if max_requests_per_second:
            print(f"Rate limit: {max_requests_per_second} req/s")
        
        # Save data to file if requested
        if output_file and collected_data:
            self.save_pose_data(collected_data, output_file)
            print(f"[INFO] Saved {len(collected_data)} pose data records to {output_file}")
            
        return collected_data
        
    def save_pose_data(self, pose_data, filename):
        """Save collected pose data to a file.
        
        Args:
            pose_data: List of pose data to save
            filename: Name of the file to save data to
        """
        try:
            with open(filename, 'w') as f:
                # Write header
                f.write("timestamp,")
                
                # Check if we have data to determine the structure
                if pose_data:
                    # Get the first pose data to extract structure
                    first_pose = pose_data[0]['data']
                    if 'state_group_data' in first_pose and 'data' in first_pose['state_group_data']:
                        pose_fields = first_pose['state_group_data']['data']
                        # Write header based on available fields
                        headers = []
                        for key in pose_fields.keys():
                            if isinstance(pose_fields[key], dict):
                                # Handle nested dictionaries
                                for subkey in pose_fields[key].keys():
                                    headers.append(f"{key}_{subkey}")
                            else:
                                headers.append(key)
                         # Add AIO 01 header
                        headers.append("aio_01")
                        f.write(",".join(headers) + "\n")
                        
                        # Write all data rows
                        for entry in pose_data:
                            timestamp = entry['timestamp']
                            pose = entry['data']['state_group_data']['data']
                            row = [str(timestamp)]
                            
                            for key in pose_fields.keys():
                                if isinstance(pose[key], dict):
                                    # Handle nested dictionaries
                                    for subkey in pose[key].keys():
                                        row.append(str(pose[key][subkey]))
                                else:
                                    row.append(str(pose[key]))
                            # Add AIO 01 value
                            aio_01_value = entry['data'].get('aio_01', 'N/A')
                            row.append(str(aio_01_value))
                                    
                            f.write(",".join(row) + "\n")
                            
            return True
        except Exception as e:
            print(f"[ERROR] Failed to save pose data: {e}")
            return False