import asyncio
import json
import threading

import websockets


class KetNoiWebSocket:
    def __init__(self, ung_dung_gui, ham_xu_ly_vi_tri, ham_in_log, ham_cap_nhat_trang_thai):
        # Đối tượng cửa sổ Tkinter/CustomTkinter, dùng .after() để cập nhật GUI an toàn từ thread mạng.
        self.ung_dung_gui = ung_dung_gui

        # Callback cập nhật vị trí xe AGV trên bản đồ.
        self.ham_xu_ly_vi_tri = ham_xu_ly_vi_tri

        # Callback in log ra màn hình GUI.
        self.ham_in_log = ham_in_log

        # Callback cập nhật trạng thái ESP32 đã kết nối TCP với Pi4 hay chưa.
        self.ham_cap_nhat_trang_thai = ham_cap_nhat_trang_thai

        self.loop = None
        self.thread = None
        self.websocket = None
        self.dang_chay = False
        self.dia_chi = None

    def _goi_gui_an_toan(self, ham, *args):
        """Đưa callback về main thread của Tkinter để tránh lỗi cập nhật GUI từ thread phụ."""
        try:
            self.ung_dung_gui.after(0, lambda: ham(*args))
        except Exception:
            pass

    def _log(self, noi_dung):
        self._goi_gui_an_toan(self.ham_in_log, noi_dung)

    def bat_dau_ket_noi(self, ip_pi4):
        """Bắt đầu kết nối WebSocket tới Pi4 master."""
        self.ngat_ket_noi()
        self.dia_chi = "ws://{}:8765".format(ip_pi4.strip())
        self.dang_chay = True
        self.thread = threading.Thread(target=self._thread_chay_mang, daemon=True)
        self.thread.start()

    def ngat_ket_noi(self):
        """Ngắt kết nối WebSocket hiện tại nếu có."""
        self.dang_chay = False

        if self.loop is not None and self.websocket is not None:
            try:
                asyncio.run_coroutine_threadsafe(self.websocket.close(), self.loop)
            except Exception:
                pass

        self.websocket = None
        self._goi_gui_an_toan(self.ham_cap_nhat_trang_thai, False)

    def gui_tin_nhan(self, du_lieu):
        """Gửi dictionary JSON sang Pi4 master."""
        if self.loop is None or self.websocket is None:
            self._log("⚠️ Chưa kết nối Pi4 WebSocket.")
            return False

        try:
            text = json.dumps(du_lieu, ensure_ascii=False)
            asyncio.run_coroutine_threadsafe(self.websocket.send(text), self.loop)
            return True
        except Exception as e:
            self._log("⚠️ Lỗi gửi WebSocket: {}".format(e))
            return False

    def _thread_chay_mang(self):
        """Tạo event loop riêng để WebSocket không làm đứng giao diện."""
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(self._vong_lap_websocket())
        finally:
            try:
                self.loop.close()
            except Exception:
                pass
            self.loop = None

    async def _vong_lap_websocket(self):
        """Kết nối và đọc liên tục các gói JSON từ Pi4."""
        try:
            async with websockets.connect(self.dia_chi) as ws:
                self.websocket = ws
                self._log("✅ Đã kết nối Pi4 WebSocket: {}".format(self.dia_chi))

                async for message in ws:
                    if not self.dang_chay:
                        break
                    self._xu_ly_tin_nhan(message)
        except Exception as e:
            if self.dang_chay:
                self._log("⚠️ Mất kết nối WebSocket: {}".format(e))
        finally:
            self.websocket = None
            self._goi_gui_an_toan(self.ham_cap_nhat_trang_thai, False)

    def _xu_ly_tin_nhan(self, message):
        """Phân tích tin nhắn JSON do master_pi4.py gửi về."""
        try:
            data = json.loads(message)
        except Exception:
            self._log("⚠️ Gói WebSocket không phải JSON: {}".format(message))
            return

        loai = data.get("type")

        if loai == "pose":
            x = data.get("x")
            y = data.get("y")
            yaw = data.get("yaw")
            source = data.get("source", "esp")
            self._goi_gui_an_toan(self.ham_xu_ly_vi_tri, x, y, yaw, source)

        elif loai == "esp_status":
            connected = bool(data.get("connected", False))
            self._goi_gui_an_toan(self.ham_cap_nhat_trang_thai, connected)
            self._log("ESP32 AGV: {}".format("ĐÃ KẾT NỐI" if connected else "CHƯA KẾT NỐI"))

        elif loai == "log":
            self._log(str(data.get("message", "")))

        elif loai == "mission_echo":
            self._log("Pi4 đã nhận mission từ GUI.")

        else:
            self._log("Pi4: {}".format(data))
