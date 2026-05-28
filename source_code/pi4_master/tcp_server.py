import socket
import threading


class TCPCommandServer:
    def __init__(self, host, port, response_timeout):
        self.host = host
        self.port = port
        self.response_timeout = response_timeout
        self.running = False
        self.conn = None
        self.server_socket = None
        self.rx_buffer = ""
        self.lock = threading.Lock()

    def start(self):
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_socket.bind((self.host, self.port))
        self.server_socket.listen(1)
        self.running = True
        threading.Thread(target=self._accept_loop, daemon=True).start()

    def _accept_loop(self):
        while self.running:
            try:
                self.server_socket.settimeout(1.0)
                conn, _ = self.server_socket.accept()
                conn.settimeout(0.01)

                with self.lock:
                    if self.conn is not None:
                        try:
                            self.conn.close()
                        except Exception:
                            pass
                    self.conn = conn
                    self.rx_buffer = ""
            except Exception:
                pass

    def is_connected(self):
        with self.lock:
            return self.conn is not None

    def send_cmd(self, cmd_type, m_id, x, y, z):
        line = "{},{},{:.1f},{:.1f},{:.1f}\n".format(cmd_type, m_id, x, y, z)

        with self.lock:
            conn = self.conn

        if conn is None:
            return False, "Arm chua ket noi"

        try:
            conn.sendall(line.encode("utf-8"))
            return True, "OK"
        except Exception as e:
            with self.lock:
                try:
                    if self.conn:
                        self.conn.close()
                except Exception:
                    pass
                self.conn = None
                self.rx_buffer = ""
            return False, str(e)

    def _pop_line_from_buffer(self):
        if "\n" not in self.rx_buffer:
            return None
        line, self.rx_buffer = self.rx_buffer.split("\n", 1)
        line = line.strip()
        return line if line else ""

    def read_message(self):
        """Tra ve tung dong phan hoi tu Pico Arm: LOG,... / DONE,... / ERROR,..."""
        with self.lock:
            conn = self.conn

        if conn is None:
            return None

        line = self._pop_line_from_buffer()
        if line is not None:
            return line if line else None

        try:
            data = conn.recv(1024)
            if not data:
                with self.lock:
                    try:
                        if self.conn:
                            self.conn.close()
                    except Exception:
                        pass
                    self.conn = None
                    self.rx_buffer = ""
                return None

            self.rx_buffer += data.decode("utf-8", errors="ignore")
            if len(self.rx_buffer) > 4096:
                self.rx_buffer = self.rx_buffer[-4096:]

            line = self._pop_line_from_buffer()
            return line if line else None

        except socket.timeout:
            return None
        except BlockingIOError:
            return None
        except Exception:
            return None

    def stop(self):
        self.running = False
        with self.lock:
            if self.conn:
                try:
                    self.conn.close()
                except Exception:
                    pass
                self.conn = None

            if self.server_socket:
                try:
                    self.server_socket.close()
                except Exception:
                    pass
                self.server_socket = None

            self.rx_buffer = ""