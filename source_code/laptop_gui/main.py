import customtkinter as ctk
import tkinter as tk
import math
import heapq

from quan_ly_du_lieu import DuLieuAGV
from ket_noi_mang import KetNoiWebSocket


MAP_SIZE_M = 5.0
MAP_HALF_M = MAP_SIZE_M / 2.0

# Kích thước mỗi ô lưới. Code gốc đang dùng 0.05m = 5cm/ô.
# Nếu muốn quay lại lưới 20cm/ô thì đổi thành 0.20; phần tính thân xe bên dưới tự thích nghi.
CELL_SIZE_M = 0.05
GRID_SIZE = int(MAP_SIZE_M / CELL_SIZE_M)  # số ô vật cản 5cm trên mỗi chiều
NODE_GRID_SIZE = GRID_SIZE + 1              # số vị trí TÂM XE theo nút lưới 5cm
EPS = 1e-9

# Kích thước thật của xe AGV/mobile manipulator.
ROBOT_LENGTH_M = 0.30
ROBOT_WIDTH_M = 0.30
ROBOT_SAFETY_MARGIN_M = 0.00

# Kích thước thật của mỗi vật cản do người dùng đặt trên bản đồ.
# Với CELL_SIZE_M = 0.05, một vật cản đúng bằng 1 ô lưới: 5cm x 5cm.
# Chiều cao 5cm được lưu để đúng mô hình thật, nhưng UCS 2D chỉ dùng dài/rộng.
OBSTACLE_LENGTH_M = 0.05
OBSTACLE_WIDTH_M = 0.05
OBSTACLE_HEIGHT_M = 0.05

# UCS tìm đường cho TÂM XE.
# Vật cản thật vẫn chỉ là 5x5cm; vùng cấm chỉ là nơi TÂM XE không được vào
# vì thân xe 30x30cm sẽ chạm vật cản.
# Theo trục X/Y, khoảng cấm quanh tâm vật cản = nửa xe + nửa vật cản.
CENTER_BLOCK_X_M = ROBOT_LENGTH_M / 2.0 + OBSTACLE_LENGTH_M / 2.0 + ROBOT_SAFETY_MARGIN_M
CENTER_BLOCK_Y_M = ROBOT_WIDTH_M / 2.0 + OBSTACLE_WIDTH_M / 2.0 + ROBOT_SAFETY_MARGIN_M

# Phạt đổi hướng để UCS ưu tiên đường ít cua/ít ziczac hơn khi có nhiều đường cùng độ dài.
# Đơn vị phạt tính theo "số ô". Với CELL_SIZE_M=0.05, 0.75 tương đương ưu tiên
# bớt một lần cua hơn khoảng 3.75cm đường vòng.
TURN_PENALTY_COST = 0.75

# Làm mượt đường sau UCS: nếu nối thẳng giữa 2 waypoint mà không cắt vùng cấm
# thì bỏ các waypoint trung gian. Đặt False nếu bộ điều khiển chỉ cho phép đi theo 4 hướng lưới.
LINE_SMOOTHING_ENABLED = True

# Hiển thị vùng cấm thật sự mà UCS đang dùng cho tâm xe.
# Vùng này gồm vật cản đã phình theo thân xe + vùng sát biên map.
DRAW_UCS_FORBIDDEN_ZONE = True



class UngDungChinh:
    def __init__(self):
        self.du_lieu = DuLieuAGV()
        # Chế độ click mặc định là AUTO để nhập nhanh bằng chuột:
        # click lần lượt START -> GẮP -> THẢ -> VỀ, sau đó click để thêm vật cản.
        self.che_do_click = "auto"  # auto | start | pickup | drop | return | obstacle | erase
        self.cell_keo_chuot_cuoi = None
        self.grid_ucs_debug = None

        self.cua_so = ctk.CTk()
        self.cua_so.title("ĐIỀU KHIỂN MOBILE MANIPULATOR - GUI UCS XE 30cm - VẬT CẢN 5cm")
        self.cua_so.geometry("1500x960")
        self.cua_so.rowconfigure(0, weight=1)
        self.cua_so.columnconfigure(0, weight=0, minsize=500)
        self.cua_so.columnconfigure(1, weight=1)

        self.mang = KetNoiWebSocket(
            ung_dung_gui=self.cua_so,
            ham_xu_ly_vi_tri=self.cap_nhat_toa_do_robot,
            ham_in_log=self.in_ra_man_hinh_log,
            ham_cap_nhat_trang_thai=self.cap_nhat_trang_thai_esp,
        )

        self.thiet_lap_giao_dien()

    # =========================================================
    # GIAO DIỆN
    # =========================================================
    def thiet_lap_giao_dien(self):
        self.thanh_ben = ctk.CTkScrollableFrame(self.cua_so, width=480)
        self.thanh_ben.grid(row=0, column=0, padx=10, pady=10, sticky="nsew")

        ctk.CTkLabel(self.thanh_ben, text="KẾT NỐI MÁY CHỦ PI 4", font=("Arial", 14, "bold")).pack(pady=(10, 5))
        self.o_nhap_ip = self.tao_o_nhap_lieu("")
        self.o_nhap_ip.insert(0, "")

        khung_nut_ket_noi = ctk.CTkFrame(self.thanh_ben, fg_color="transparent")
        khung_nut_ket_noi.pack(pady=5)
        ctk.CTkButton(khung_nut_ket_noi, text="Kết nối", width=120, command=self.bam_nut_ket_noi).pack(side="left", padx=5)
        ctk.CTkButton(khung_nut_ket_noi, text="Ngắt", width=120, fg_color="#dc3545", command=self.bam_nut_ngat_ket_noi).pack(side="left", padx=5)

        self.tao_tieu_de("BẢN ĐỒ & QUY ƯỚC", "#ffd166")
        ctk.CTkLabel(
            self.thanh_ben,
            text=(
                "Map thật: 5m × 5m\n"
                f"Lưới: {GRID_SIZE} × {GRID_SIZE} ô, mỗi ô {CELL_SIZE_M * 100:.0f}cm × {CELL_SIZE_M * 100:.0f}cm\n"
                f"Xe: {ROBOT_LENGTH_M * 100:.0f}cm × {ROBOT_WIDTH_M * 100:.0f}cm | Vật cản: 1 ô = {OBSTACLE_LENGTH_M * 100:.0f}×{OBSTACLE_WIDTH_M * 100:.0f}×{OBSTACLE_HEIGHT_M * 100:.0f}cm\n"
                f"UCS: vật cản thật 1 ô 5cm; vùng nâu chỉ là vùng cấm cho TÂM XE\n"
                "Gốc tọa độ cố định ở tâm map\n"
                "↑ +X: tiến | ← +Y: sang trái\n"
                "Điểm đặt xe lúc đầu = START, không phải gốc tọa độ."
            ),
            justify="left",
            text_color="#bbbbbb",
            font=("Arial", 12),
        ).pack(fill="x", padx=10, pady=5)

        self.tao_tieu_de("CHỌN CHẾ ĐỘ CLICK TRÊN MAP", "#80ffdb")
        self.nhan_che_do = ctk.CTkLabel(self.thanh_ben, text="", text_color="#80ffdb", font=("Arial", 12, "bold"))
        self.nhan_che_do.pack(anchor="w", padx=10, pady=(0, 2))
        ctk.CTkLabel(
            self.thanh_ben,
            text=(
                "AUTO: click trái lần lượt START → GẮP → THẢ → VỀ.\n"
                "Sau khi đủ điểm, click/giữ chuột phải để thêm vật cản.\n"
                "Phím tắt: A Auto, S Start, G Gắp, T Thả, V Về, O Cản, E Xóa, U UCS."
            ),
            justify="left",
            text_color="#aaaaaa",
            font=("Arial", 11),
        ).pack(fill="x", padx=10, pady=(0, 5))

        khung_mode_1 = ctk.CTkFrame(self.thanh_ben, fg_color="transparent")
        khung_mode_1.pack(fill="x", padx=10, pady=2)
        ctk.CTkButton(khung_mode_1, text="START", fg_color="#ffd166", text_color="black", command=lambda: self.dat_che_do_click("start")).pack(side="left", expand=True, fill="x", padx=2)
        ctk.CTkButton(khung_mode_1, text="GẮP", fg_color="#ff4d4d", command=lambda: self.dat_che_do_click("pickup")).pack(side="left", expand=True, fill="x", padx=2)
        ctk.CTkButton(khung_mode_1, text="THẢ", fg_color="#1e90ff", command=lambda: self.dat_che_do_click("drop")).pack(side="left", expand=True, fill="x", padx=2)
        ctk.CTkButton(khung_mode_1, text="VỀ", fg_color="#bb66ff", command=lambda: self.dat_che_do_click("return")).pack(side="left", expand=True, fill="x", padx=2)

        khung_mode_2 = ctk.CTkFrame(self.thanh_ben, fg_color="transparent")
        khung_mode_2.pack(fill="x", padx=10, pady=2)
        ctk.CTkButton(khung_mode_2, text="AUTO", fg_color="#00a896", command=lambda: self.dat_che_do_click("auto")).pack(side="left", expand=True, fill="x", padx=2)
        ctk.CTkButton(khung_mode_2, text="+ VẬT CẢN", fg_color="#6c757d", command=lambda: self.dat_che_do_click("obstacle")).pack(side="left", expand=True, fill="x", padx=2)
        ctk.CTkButton(khung_mode_2, text="XÓA VẬT CẢN", fg_color="#495057", command=lambda: self.dat_che_do_click("erase")).pack(side="left", expand=True, fill="x", padx=2)

        self.tao_tieu_de("ĐIỂM NHIỆM VỤ", "#ffffff")
        self.o_start = self.tao_o_nhap_lieu("START x,y")
        self.o_lay = self.tao_o_nhap_lieu("Điểm gắp hàng x,y")
        self.o_goc_lay_hang = self.tao_o_nhap_lieu("Góc cuối điểm gắp hàng, để trống = tự tính")
        self.o_tha = self.tao_o_nhap_lieu("Điểm thả hàng x,y")
        self.o_goc_chia_hang = self.tao_o_nhap_lieu("Góc cuối điểm thả hàng, để trống = tự tính")
        self.o_ve = self.tao_o_nhap_lieu("Điểm quay về x,y")
        self.o_goc_quay_ve = self.tao_o_nhap_lieu("Góc cuối điểm quay về, để trống = tự tính")

        for entry in [self.o_start, self.o_lay, self.o_tha, self.o_ve]:
            entry.bind("<KeyRelease>", lambda e: self.cap_nhat_diem_tu_o_nhap(ve_lai=True))
        for entry in [self.o_goc_lay_hang, self.o_goc_chia_hang, self.o_goc_quay_ve]:
            entry.bind("<KeyRelease>", lambda e: self.cap_nhat_goc_tu_o_nhap(ve_lai=True))

        khung_nut_diem = ctk.CTkFrame(self.thanh_ben, fg_color="transparent")
        khung_nut_diem.pack(fill="x", padx=10, pady=5)
        ctk.CTkButton(khung_nut_diem, text="📍 CẬP NHẬT ĐIỂM", fg_color="#198754", command=lambda: self.cap_nhat_diem_tu_o_nhap(ve_lai=True, log=True)).pack(side="left", expand=True, fill="x", padx=(0, 4))
        ctk.CTkButton(khung_nut_diem, text="🧱 XÓA VẬT CẢN", fg_color="#6c757d", command=self.xoa_tat_ca_vat_can).pack(side="left", expand=True, fill="x", padx=(4, 0))

        ctk.CTkFrame(self.thanh_ben, height=2, fg_color="#555").pack(fill="x", pady=12)

        ctk.CTkButton(
            self.thanh_ben,
            text="🧠 TÍNH ĐƯỜNG UCS",
            fg_color="#00a896",
            font=("Arial", 14, "bold"),
            command=self.tinh_duong_ucs_va_cap_nhat_mission,
        ).pack(fill="x", padx=10, pady=5)

        khung_dieu_khien = ctk.CTkFrame(self.thanh_ben, fg_color="transparent")
        khung_dieu_khien.pack(fill="x", padx=10, pady=5)
        ctk.CTkButton(khung_dieu_khien, text="🛑 DỪNG", fg_color="#b22222", font=("Arial", 13, "bold"), command=self.gui_lenh_dung_xe).pack(side="left", expand=True, fill="x", padx=3)
        ctk.CTkButton(khung_dieu_khien, text="▶️ TIẾP", fg_color="#d99b18", font=("Arial", 13, "bold"), command=self.gui_lenh_tiep_tuc).pack(side="left", expand=True, fill="x", padx=3)
        ctk.CTkButton(khung_dieu_khien, text="🚀 GỬI/BẮT ĐẦU", fg_color="#28a745", font=("Arial", 13, "bold"), command=self.gui_lenh_chay_xe).pack(side="left", expand=True, fill="x", padx=3)

        ctk.CTkButton(self.thanh_ben, text="🧹 XÓA VỆT XE DI CHUYỂN", fg_color="#7c7c7c", command=self.xoa_vet_xe).pack(fill="x", padx=10, pady=5)
        ctk.CTkButton(self.thanh_ben, text="🧽 XÓA ĐƯỜNG UCS", fg_color="#777777", command=self.xoa_duong_ucs).pack(fill="x", padx=10, pady=5)
        ctk.CTkButton(self.thanh_ben, text="🗑️ XÓA BẢN ĐỒ LÀM LẠI", fg_color="#6c757d", command=self.xoa_lam_lai_tu_dau).pack(fill="x", padx=10, pady=5)

        self.hop_thong_tin = ctk.CTkTextbox(self.thanh_ben, height=220, font=("Consolas", 12))
        self.hop_thong_tin.pack(fill="x", padx=10, pady=8)
        self.lam_moi_hop_thong_tin()

        self.hop_log = ctk.CTkTextbox(self.thanh_ben, height=260, font=("Consolas", 12))
        self.hop_log.pack(fill="x", padx=10, pady=10)

        self.ban_do = tk.Canvas(self.cua_so, bg="#111111", highlightthickness=0)
        self.ban_do.grid(row=0, column=1, sticky="nsew", padx=10, pady=10)
        self.ban_do.bind("<Configure>", self.ve_lai_toan_bo_truc_toa_do)
        self.ban_do.bind("<Button-1>", self.xu_ly_click_trai_ban_do)
        self.ban_do.bind("<ButtonRelease-1>", self.xoa_cell_keo_chuot_cuoi)
        self.ban_do.bind("<B1-Motion>", self.xu_ly_keo_chuot_trai_ban_do)
        self.ban_do.bind("<Button-3>", self.xu_ly_click_phai_ban_do)
        self.ban_do.bind("<ButtonRelease-3>", self.xoa_cell_keo_chuot_cuoi)
        self.ban_do.bind("<B3-Motion>", self.xu_ly_keo_chuot_phai_ban_do)
        self.ban_do.bind("<Double-Button-1>", self.xu_ly_double_click_ban_do)
        self.ban_do.bind("<Motion>", self.cap_nhat_toa_do_chuot)
        self.cua_so.bind("<Key>", self.xu_ly_phim_tat)

        self.nhan_toa_do_chuot = ctk.CTkLabel(self.cua_so, text="", text_color="#cccccc", font=("Consolas", 12))
        self.nhan_toa_do_chuot.grid(row=1, column=1, sticky="ew", padx=10, pady=(0, 5))
        self.cap_nhat_nhan_che_do()

    def tao_tieu_de(self, chu, mau):
        ctk.CTkLabel(self.thanh_ben, text=chu, text_color=mau, font=("Arial", 13, "bold")).pack(anchor="nw", padx=10, pady=(15, 0))

    def tao_o_nhap_lieu(self, chu_goi_y, trang_thai="normal"):
        o_nhap = ctk.CTkEntry(self.thanh_ben, placeholder_text=chu_goi_y, state=trang_thai)
        o_nhap.pack(fill="x", padx=10, pady=2)
        return o_nhap

    def in_ra_man_hinh_log(self, chu):
        self.hop_log.insert("end", str(chu) + "\n")
        self.hop_log.see("end")

    # =========================================================
    # TỌA ĐỘ BẢN ĐỒ 5m x 5m, GRID 20cm
    # =========================================================
    def lay_khung_ban_do(self):
        w = max(1, self.ban_do.winfo_width())
        h = max(1, self.ban_do.winfo_height())
        margin = 32
        size = min(w - 2 * margin, h - 2 * margin)
        if size < 100:
            size = min(w, h)
            margin = 0
        left = (w - size) / 2
        top = (h - size) / 2
        right = left + size
        bottom = top + size
        return left, top, right, bottom, size

    def diem_nam_trong_map_pixel(self, px, py):
        left, top, right, bottom, _ = self.lay_khung_ban_do()
        return left <= px <= right and top <= py <= bottom

    def chuyen_toa_do_sang_pixel(self, x, y):
        """Tọa độ thật trên map -> pixel.

        Quy ước:
        +X hướng lên, +Y sang trái, gốc tọa độ ở tâm map.
        """
        left, top, right, bottom, size = self.lay_khung_ban_do()
        cx = (left + right) / 2
        cy = (top + bottom) / 2
        scale = size / MAP_SIZE_M
        px = cx - float(y) * scale
        py = cy - float(x) * scale
        return px, py

    def chuyen_pixel_sang_toa_do(self, px, py):
        left, top, right, bottom, size = self.lay_khung_ban_do()
        cx = (left + right) / 2
        cy = (top + bottom) / 2
        scale = size / MAP_SIZE_M
        if scale == 0:
            return 0.0, 0.0
        x = (cy - py) / scale
        y = (cx - px) / scale
        return round(float(x), 3), round(float(y), 3)

    def chuyen_pixel_sang_cell(self, px, py):
        if not self.diem_nam_trong_map_pixel(px, py):
            return None
        left, top, _, _, size = self.lay_khung_ban_do()
        cell_px = size / GRID_SIZE
        col = int((px - left) / cell_px)
        row = int((py - top) / cell_px)
        row = max(0, min(GRID_SIZE - 1, row))
        col = max(0, min(GRID_SIZE - 1, col))
        return row, col

    def chuyen_toa_do_sang_cell(self, x, y):
        row = int((MAP_HALF_M - float(x)) / CELL_SIZE_M)
        col = int((MAP_HALF_M - float(y)) / CELL_SIZE_M)
        row = max(0, min(GRID_SIZE - 1, row))
        col = max(0, min(GRID_SIZE - 1, col))
        return row, col

    def chuyen_cell_sang_toa_do_tam_o(self, row, col):
        x = MAP_HALF_M - (float(row) + 0.5) * CELL_SIZE_M
        y = MAP_HALF_M - (float(col) + 0.5) * CELL_SIZE_M
        return round(x, 3), round(y, 3)

    def chuyen_cell_sang_pixel_tam_o(self, row, col):
        x, y = self.chuyen_cell_sang_toa_do_tam_o(row, col)
        return self.chuyen_toa_do_sang_pixel(x, y)

    def toa_do_hop_le_trong_map(self, x, y):
        if x is None or y is None:
            return False
        return -MAP_HALF_M <= float(x) <= MAP_HALF_M and -MAP_HALF_M <= float(y) <= MAP_HALF_M

    def dinh_dang_toa_do(self, x, y):
        return "{:.3f},{:.3f}".format(float(x), float(y))

    def tach_chuoi_toa_do_text(self, text):
        try:
            gia_tri = str(text).split(",")
            if len(gia_tri) < 2:
                return None
            x = float(gia_tri[0].strip())
            y = float(gia_tri[1].strip())
            if not self.toa_do_hop_le_trong_map(x, y):
                return None
            return [round(x, 3), round(y, 3)]
        except Exception:
            return None

    def tach_chuoi_toa_do(self, o_nhap_lieu):
        return self.tach_chuoi_toa_do_text(o_nhap_lieu.get())

    def tach_chuoi_goc(self, o_nhap_goc):
        try:
            txt = o_nhap_goc.get().strip()
            if txt == "":
                return None
            return round(float(txt), 3)
        except Exception:
            return None

    # =========================================================
    # CẬP NHẬT ĐIỂM / VẬT CẢN
    # =========================================================
    def ten_che_do_click(self, che_do):
        return {
            "auto": "AUTO",
            "start": "START",
            "pickup": "GẮP HÀNG",
            "drop": "THẢ HÀNG",
            "return": "QUAY VỀ",
            "obstacle": "THÊM VẬT CẢN",
            "erase": "XÓA VẬT CẢN",
        }.get(che_do, che_do)

    def lay_che_do_auto_tiep_theo(self):
        """Trong chế độ AUTO, xác định lần click trái kế tiếp sẽ nhập gì."""
        if self.du_lieu.diem_bat_dau is None:
            return "start"
        if self.du_lieu.diem_lay_hang is None:
            return "pickup"
        if self.du_lieu.diem_chia_hang is None:
            return "drop"
        if self.du_lieu.diem_quay_ve is None:
            return "return"
        return "obstacle"

    def cap_nhat_nhan_che_do(self):
        if self.che_do_click == "auto":
            tiep_theo = self.ten_che_do_click(self.lay_che_do_auto_tiep_theo())
            self.nhan_che_do.configure(text="Chế độ hiện tại: AUTO | Click trái kế tiếp: " + tiep_theo)
        else:
            self.nhan_che_do.configure(text="Chế độ hiện tại: " + self.ten_che_do_click(self.che_do_click))

    def dat_che_do_click(self, che_do):
        self.che_do_click = che_do
        self.cell_keo_chuot_cuoi = None
        self.cap_nhat_nhan_che_do()
        self.in_ra_man_hinh_log("🖱️ Chế độ click: " + self.ten_che_do_click(che_do))

    def gan_diem_theo_che_do(self, che_do, x, y):
        diem = [round(float(x), 3), round(float(y), 3)]
        if che_do == "start":
            self.du_lieu.diem_bat_dau = diem
            self.cap_nhat_entry_toa_do(self.o_start, diem)
            self.in_ra_man_hinh_log("📍 Đã đặt START = {},{}".format(diem[0], diem[1]))
        elif che_do == "pickup":
            self.du_lieu.diem_lay_hang = diem
            self.cap_nhat_entry_toa_do(self.o_lay, diem)
            self.in_ra_man_hinh_log("🔴 Đã đặt điểm GẮP = {},{}".format(diem[0], diem[1]))
        elif che_do == "drop":
            self.du_lieu.diem_chia_hang = diem
            self.cap_nhat_entry_toa_do(self.o_tha, diem)
            self.in_ra_man_hinh_log("🔵 Đã đặt điểm THẢ = {},{}".format(diem[0], diem[1]))
        elif che_do == "return":
            self.du_lieu.diem_quay_ve = diem
            self.cap_nhat_entry_toa_do(self.o_ve, diem)
            self.in_ra_man_hinh_log("🟣 Đã đặt điểm QUAY VỀ = {},{}".format(diem[0], diem[1]))
        self.du_lieu.xoa_duong_ucs_giu_diem_va_vat_can()
        self.cap_nhat_nhan_che_do()
        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()

    def cap_nhat_entry_toa_do(self, entry, diem):
        entry.delete(0, "end")
        entry.insert(0, self.dinh_dang_toa_do(diem[0], diem[1]))

    def cap_nhat_diem_tu_o_nhap(self, ve_lai=False, log=False):
        start = self.tach_chuoi_toa_do(self.o_start)
        lay = self.tach_chuoi_toa_do(self.o_lay)
        tha = self.tach_chuoi_toa_do(self.o_tha)
        ve = self.tach_chuoi_toa_do(self.o_ve)
        if start is not None:
            self.du_lieu.diem_bat_dau = start
        if lay is not None:
            self.du_lieu.diem_lay_hang = lay
        if tha is not None:
            self.du_lieu.diem_chia_hang = tha
        if ve is not None:
            self.du_lieu.diem_quay_ve = ve
        self.du_lieu.goc_lay_hang = self.tach_chuoi_goc(self.o_goc_lay_hang)
        self.du_lieu.goc_chia_hang = self.tach_chuoi_goc(self.o_goc_chia_hang)
        self.du_lieu.goc_quay_ve = self.tach_chuoi_goc(self.o_goc_quay_ve)
        self.du_lieu.xoa_duong_ucs_giu_diem_va_vat_can()
        if log:
            self.in_ra_man_hinh_log("📍 Đã cập nhật điểm từ ô nhập. Bấm TÍNH ĐƯỜNG UCS để tạo mission.")
        if ve_lai:
            self.lam_moi_hop_thong_tin()
            self.lam_moi_ban_do()


    def cap_nhat_goc_tu_o_nhap(self, ve_lai=False):
        self.du_lieu.goc_lay_hang = self.tach_chuoi_goc(self.o_goc_lay_hang)
        self.du_lieu.goc_chia_hang = self.tach_chuoi_goc(self.o_goc_chia_hang)
        self.du_lieu.goc_quay_ve = self.tach_chuoi_goc(self.o_goc_quay_ve)
        if ve_lai:
            self.lam_moi_hop_thong_tin()
            self.lam_moi_ban_do()

    def xu_ly_click_trai_ban_do(self, su_kien):
        if not self.diem_nam_trong_map_pixel(su_kien.x, su_kien.y):
            self.in_ra_man_hinh_log("⚠️ Click ngoài vùng map 5m × 5m.")
            return

        cell = self.chuyen_pixel_sang_cell(su_kien.x, su_kien.y)
        if cell is None:
            return
        x, y = self.chuyen_pixel_sang_toa_do(su_kien.x, su_kien.y)

        che_do_thuc_te = self.che_do_click
        if che_do_thuc_te == "auto":
            che_do_thuc_te = self.lay_che_do_auto_tiep_theo()

        if che_do_thuc_te in ["start", "pickup", "drop", "return"]:
            self.gan_diem_theo_che_do(che_do_thuc_te, x, y)
        elif che_do_thuc_te == "obstacle":
            self.them_vat_can(cell)
        elif che_do_thuc_te == "erase":
            self.xoa_vat_can(cell)

    def xu_ly_click_phai_ban_do(self, su_kien):
        """Chuột phải: toggle vật cản nhanh, không cần đổi mode."""
        cell = self.chuyen_pixel_sang_cell(su_kien.x, su_kien.y)
        if cell is None:
            return
        if cell in self.du_lieu.vat_can_cells:
            self.xoa_vat_can(cell)
        else:
            self.them_vat_can(cell)
        self.cell_keo_chuot_cuoi = tuple(cell)

    def xu_ly_keo_chuot_trai_ban_do(self, su_kien):
        """Giữ và kéo chuột trái để quét vật cản/xóa vật cản khi đang ở mode tương ứng."""
        cell = self.chuyen_pixel_sang_cell(su_kien.x, su_kien.y)
        if cell is None:
            return
        cell = tuple(cell)
        if cell == self.cell_keo_chuot_cuoi:
            return
        self.cell_keo_chuot_cuoi = cell

        che_do_thuc_te = self.che_do_click
        if che_do_thuc_te == "auto" and self.lay_che_do_auto_tiep_theo() == "obstacle":
            che_do_thuc_te = "obstacle"

        if che_do_thuc_te == "obstacle":
            self.them_vat_can(cell, log=False)
        elif che_do_thuc_te == "erase":
            self.xoa_vat_can(cell, log=False)

    def xu_ly_keo_chuot_phai_ban_do(self, su_kien):
        """Giữ và kéo chuột phải để tô vật cản thật nhanh, không cần chọn mode."""
        cell = self.chuyen_pixel_sang_cell(su_kien.x, su_kien.y)
        if cell is None:
            return
        cell = tuple(cell)
        if cell == self.cell_keo_chuot_cuoi:
            return
        self.cell_keo_chuot_cuoi = cell
        self.them_vat_can(cell, log=False)

    def xoa_cell_keo_chuot_cuoi(self, su_kien=None):
        self.cell_keo_chuot_cuoi = None

    def xu_ly_double_click_ban_do(self, su_kien):
        """Double click trái: nếu đã đủ 4 điểm thì tính UCS ngay."""
        if all([self.du_lieu.diem_bat_dau, self.du_lieu.diem_lay_hang, self.du_lieu.diem_chia_hang, self.du_lieu.diem_quay_ve]):
            self.tinh_duong_ucs_va_cap_nhat_mission()

    def xu_ly_phim_tat(self, su_kien):
        # Không bắt phím khi người dùng đang gõ trong ô nhập hoặc textbox.
        try:
            lop_widget = self.cua_so.focus_get().winfo_class()
            if lop_widget in ["Entry", "Text"]:
                return
        except Exception:
            pass

        phim = str(su_kien.keysym).lower()
        bang_phim = {
            "a": "auto",
            "s": "start",
            "g": "pickup",
            "t": "drop",
            "v": "return",
            "r": "return",
            "o": "obstacle",
            "e": "erase",
        }
        if phim in bang_phim:
            self.dat_che_do_click(bang_phim[phim])
        elif phim == "u":
            self.tinh_duong_ucs_va_cap_nhat_mission()

    def them_vat_can(self, cell, log=True):
        cell = tuple(cell)
        if cell in self.du_lieu.vat_can_cells:
            return
        if self.cell_trung_diem_nhiem_vu(cell):
            if log:
                self.in_ra_man_hinh_log("⚠️ Không thể đặt vật cản trùng START/GẮP/THẢ/VỀ.")
            return
        self.du_lieu.vat_can_cells.add(cell)
        self.du_lieu.xoa_duong_ucs_giu_diem_va_vat_can()
        self.grid_ucs_debug = None
        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()

    def xoa_vat_can(self, cell, log=True):
        cell = tuple(cell)
        if cell not in self.du_lieu.vat_can_cells:
            return
        self.du_lieu.vat_can_cells.discard(cell)
        self.du_lieu.xoa_duong_ucs_giu_diem_va_vat_can()
        self.grid_ucs_debug = None
        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()

    def xoa_tat_ca_vat_can(self):
        self.du_lieu.vat_can_cells.clear()
        self.du_lieu.xoa_duong_ucs_giu_diem_va_vat_can()
        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()
        self.in_ra_man_hinh_log("🧱 Đã xóa toàn bộ vật cản.")

    def cell_trung_diem_nhiem_vu(self, cell):
        for diem in [self.du_lieu.diem_bat_dau, self.du_lieu.diem_lay_hang, self.du_lieu.diem_chia_hang, self.du_lieu.diem_quay_ve]:
            if diem is None:
                continue
            if self.chuyen_toa_do_sang_cell(diem[0], diem[1]) == tuple(cell):
                return True
        return False

    # =========================================================
    # UCS PATH PLANNING
    # =========================================================
    def chuyen_toa_do_sang_node(self, x, y):
        """
        Chuyển đổi từ tọa độ thực tế (mét) sang chỉ số node (hàng, cột) trên lưới thuật toán.
        - Khác với cell vật cản (ô 5x5cm dùng để vẽ), node là vị trí có thể đặt TÂM XE.
        - Giúp thuật toán chạy trên không gian rời rạc (ma trận) thay vì không gian liên tục.
        """
        # quy đổi tọa độ thật ra vị trí trên map ( ví dụ map 5mx5m mỗi ô là 5cmx5cm thì map sẽ là 100 hàng và 100 cột)
        # từ 2 công thức trên sẽ đổi tọa độ thật sang vị tri theo hàng và cột
        row = int(round((MAP_HALF_M - float(x)) / CELL_SIZE_M))
        
        # Trục Y mét hướng sang trái, gốc ở giữa. Mảng col hướng sang phải, gốc ở mép trái cùng.
        # Phép tính (MAP_HALF_M - y) dời gốc từ giữa về mép trái cùng.
        col = int(round((MAP_HALF_M - float(y)) / CELL_SIZE_M))
        
        # Kẹp (Clamp) giá trị row, col nằm trong khoảng [0, GRID_SIZE] an toàn.
        # Ngăn chặn lỗi IndexError (index âm hoặc văng ra khỏi mảng) nếu tọa độ lọt ra ngoài map.
        row = max(0, min(GRID_SIZE, row))
        col = max(0, min(GRID_SIZE, col))
        return row, col

    def chuyen_node_sang_toa_do(self, row, col):
        """
        Ngược lại, chuyển từ chỉ số node (hàng, cột) trên lưới về tọa độ thực tế (mét) của TÂM XE.
        Dùng để sau khi UCS chạy xong, ta có thể quy đổi mảng chỉ số thành mảng tọa độ mét gửi cho AGV.
        """
        x = MAP_HALF_M - float(row) * CELL_SIZE_M
        y = MAP_HALF_M - float(col) * CELL_SIZE_M
        return round(x, 3), round(y, 3)

    def lay_hop_vat_can_cell(self, row, col):
        """
        Trả về tọa độ bounding box (hộp bao ngoài) của một vật cản cell 5x5cm: x_min, x_max, y_min, y_max.
        Được dùng để phát hiện va chạm.
        """
        x_max = MAP_HALF_M - float(row) * CELL_SIZE_M
        x_min = x_max - CELL_SIZE_M
        y_max = MAP_HALF_M - float(col) * CELL_SIZE_M
        y_min = y_max - CELL_SIZE_M
        return x_min, x_max, y_min, y_max

    def lay_hop_than_xe_tai_toa_do(self, x, y):
        """
        Tạo ra một bounding box (hộp bao ngoài) đại diện cho thân xe kích thước 30x30cm 
        nhận tọa độ (x,y) làm tâm. Dùng để check xem thân xe có đè lên vật cản hay không.
        """
        nua_x = ROBOT_LENGTH_M / 2.0 + ROBOT_SAFETY_MARGIN_M
        nua_y = ROBOT_WIDTH_M / 2.0 + ROBOT_SAFETY_MARGIN_M
        return float(x) - nua_x, float(x) + nua_x, float(y) - nua_y, float(y) + nua_y

    def hai_hop_chong_len_duong(self, hop_a, hop_b):
        """
        Thuật toán AABB Collision Detection (Kiểm tra va chạm hộp bao dọc trục).
        Kiểm tra xem hai hình chữ nhật (hop_a và hop_b) có đè lên nhau không.
        
        Để 2 đoạn thẳng [a_min, a_max] và [b_min, b_max] đè lên nhau, thì đoạn giao nhau 
        của chúng (bắt đầu từ điểm max của 2 điểm min, kết thúc ở điểm min của 2 điểm max) 
        phải là một đoạn hợp lệ (điểm bắt đầu < điểm kết thúc).
        """
        ax1, ax2, ay1, ay2 = hop_a # ax1: x_min, ax2: x_max của hộp A
        bx1, bx2, by1, by2 = hop_b
        
        # 1. Kiểm tra chồng lấn trên trục X (Tiến/lùi)
        # max(ax1, bx1): lấy điểm bắt đầu lớn hơn. min(ax2, bx2): lấy điểm kết thúc nhỏ hơn.
        # Ví dụ đè nhau: A[0, 5], B[3, 8] -> max(0,3)=3, min(5,8)=5 -> 3 < 5 (Đúng -> Có đè X) ( điểm chung giữa 2 đường thẳng)
        # Ví dụ hụt nhau: A[0, 5], B[6, 9] -> max(0,6)=6, min(5,9)=5 -> 6 < 5 (Sai -> Không đè X)
        # Trừ đi EPS (số cực nhỏ 1e-9) để nếu mép xe và tường chỉ vừa chạm nhau (vd 3 < 3 - EPS là Sai),
        # điều này cho phép AGV lọt qua được khe hẹp có kích thước bằng đúng thân nó.
        chong_x = max(ax1, bx1) < min(ax2, bx2) - EPS
        
        # 2. Kiểm tra chồng lấn trên trục Y (Trái/phải)
        chong_y = max(ay1, by1) < min(ay2, by2) - EPS
        
        # 3. Kết luận: Hai hộp chỉ đâm nhau khi chúng chồng lên nhau ở CẢ trục X VÀ trục Y (dùng 'and')
        # - Chỉ chồng X (không chồng Y): Giống 2 xe song song ngang hàng nhưng khác làn đường -> Không đâm.
        # - Chỉ chồng Y (không chồng X): Giống 2 xe đi cùng làn đường nhưng cách xa nhau -> Không đâm.
        # - Chồng cả X và Y: Đang cố chiếm cùng 1 vị trí trên cùng 1 làn đường -> Va chạm (True).
        return chong_x and chong_y

    def tam_xe_o_toa_do_hop_le(self, x, y):
        """
        Hàm quan trọng nhất: Kiểm tra xem TÂM XE đặt tại (x,y) có hợp lệ không.
        - Tạo bounding box 30x30cm của xe tại (x,y).
        - Đảm bảo thân xe không lọt ra khỏi ranh giới bản đồ.
        - Duyệt qua TẤT CẢ vật cản trên map. Nếu thân xe đè lên bất kỳ vật cản nào -> False.
        """
        xe = self.lay_hop_than_xe_tai_toa_do(x, y)
        x_min, x_max, y_min, y_max = xe

        # Không cho thân xe lòi ra khỏi map. Chạm đúng biên map thì vẫn cho phép.
        if x_min < -MAP_HALF_M - EPS or x_max > MAP_HALF_M + EPS:
            return False
        if y_min < -MAP_HALF_M - EPS or y_max > MAP_HALF_M + EPS:
            return False

        for row_vc, col_vc in self.du_lieu.vat_can_cells:
            if not (0 <= row_vc < GRID_SIZE and 0 <= col_vc < GRID_SIZE):
                continue
            vat_can = self.lay_hop_vat_can_cell(row_vc, col_vc)
            if self.hai_hop_chong_len_duong(xe, vat_can):
                return False
        return True

    def node_tam_xe_hop_le(self, row, col):
        x, y = self.chuyen_node_sang_toa_do(row, col)
        return self.tam_xe_o_toa_do_hop_le(x, y)

    def tao_grid_ucs(self):
        """
        Khởi tạo lưới cho thuật toán UCS.
        - Quét toàn bộ điểm có thể đặt tâm xe trên bản đồ.
        - Gọi hàm tam_xe_o_toa_do_hop_le, nếu điểm nào làm thân xe đụng tường, đánh dấu là 1 (vùng cấm).
        - Nếu an toàn, đánh dấu là 0. Lưới này giúp UCS chạy nhanh mà không cần check box overlap ở mỗi bước loang.
        """
        grid = [[0 for _ in range(NODE_GRID_SIZE)] for _ in range(NODE_GRID_SIZE)]
        # tạo map trắng toàn 0 sau đó mới xét xem chỗ nào có vật cản thì là 1
        for row in range(NODE_GRID_SIZE):
            for col in range(NODE_GRID_SIZE):
                if not self.node_tam_xe_hop_le(row, col):
                    grid[row][col] = 1
        self.grid_ucs_debug = grid
        return grid

    def ucs(self, grid, start, goal):
        """
        Thuật toán tìm đường cốt lõi Uniform Cost Search (UCS).
        - start, goal: Node chỉ số nguyên (hàng, cột) của điểm đầu và đích.
        - Sử dụng heapq (Hàng đợi ưu tiên) để luôn ưu tiên mở rộng các hướng đi có chi phí nhỏ nhất trước.
        - Công thức tính chi phí: Chi phí mới = Chi phí cũ + Bước đi + TURN_PENALTY_COST (nếu rẽ).
        - Việc phạt rẽ hướng ép thuật toán ưu tiên tạo ra các đường thẳng ít ziczac nhất.
        """
        start = tuple(start)
        goal = tuple(goal)
        # nếu là 1 thì bỏ qua không trả về gì
        if grid[start[0]][start[1]] == 1 or grid[goal[0]][goal[1]] == 1:
            return None

        # Khai báo 4 hướng di chuyển có thể của robot trên ma trận grid (lưới 2D).
        # Mỗi tuple gồm 3 giá trị: (delta_row, delta_col, chi_phi_di_chuyen_co_ban)
        # delta_row: thay đổi theo chiều dọc (hàng của ma trận).
        # delta_col: thay đổi theo chiều ngang (cột của ma trận).
        # Trong hệ tọa độ của ma trận hiển thị trên màn hình:
        # - Trục Y màn hình đi xuống (tăng row), nhưng trong hệ tọa độ AGV quy ước:
        #   + Hàng giảm (đi lên trên màn hình) tương ứng với robot tiến tới (+X)
        #   + Hàng tăng (đi xuống dưới màn hình) tương ứng với robot lùi lại (-X)
        #   + Cột giảm (đi sang trái màn hình) tương ứng với robot sang trái (+Y)
        #   + Cột tăng (đi sang phải màn hình) tương ứng với robot sang phải (-Y)
        # Mức chi phí cơ bản cho 1 bước đi thẳng luôn là 1.0
        huong_di = [
            (-1, 0, 1.0),  # Tiến tới (+X): Di chuyển lên 1 hàng (row - 1), giữ nguyên cột.
            (1, 0, 1.0),   # Lùi lại (-X): Di chuyển xuống 1 hàng (row + 1), giữ nguyên cột.
            (0, -1, 1.0),  # Sang trái (+Y): Giữ nguyên hàng, lùi 1 cột (col - 1).
            (0, 1, 1.0),   # Sang phải (-Y): Giữ nguyên hàng, tiến 1 cột (col + 1).
        ]

        # 1. KHỞI TẠO CÁC BIẾN CHO THUẬT TOÁN
        # state_hien_tai lưu 3 thông tin: (tọa độ row, tọa độ col, hướng đi trước đó)
        # Hướng ban đầu bằng -1 (chưa có hướng) để không bị phạt rẽ ở bước đầu tiên.
        start_state = (start[0], start[1], -1)
        
        hang_doi = [] # Hàng đợi ưu tiên (Priority Queue) dùng để duyệt các điểm gần nhất trước.
        bo_dem = 0    # Biến đếm thứ tự đưa vào hàng đợi, dùng để phá vỡ thế bí (tie-breaker) nếu chi phí bằng nhau.
        
        # Đẩy trạng thái ban đầu vào hàng đợi ưu tiên (Priority Queue).
        # Thư viện heapq sẽ tự động sắp xếp các phần tử từ bé đến lớn dựa trên giá trị đầu tiên của tuple.
        # Nghĩa là ô nào có "Chi phí đã đi" nhỏ nhất sẽ nổi lên đầu tiên để được rút ra duyệt trước!
        # Tuple truyền vào gồm 4 giá trị theo đúng thứ tự:
        # 1. 0.0          : Chi phí đã đi (Mới xuất phát chưa tốn xăng nên = 0)
        # 2. 0            : Khoảng cách ước lượng đến đích (Tạm để 0 vì chưa tính)
        # 3. bo_dem       : Số thứ tự (Dùng để quyết định ưu tiên nếu 2 ô có chung mức chi phí)
        # 4. start_state  : Trạng thái hiện tại (Tọa độ xuất phát và hướng đi)
        heapq.heappush(hang_doi, (0.0, 0, bo_dem, start_state))
        
        chi_phi = {start_state: 0.0} # Dictionary lưu chi phí nhỏ nhất để đi từ start đến 1 state bất kỳ.
        cha = {start_state: None}    # Dictionary lưu dấu vết: Điểm hiện tại đi đến từ điểm nào (dùng để vẽ lại đường).
        goal_state = None            # Biến lưu trạng thái cuối cùng khi chạm đích.

        # 2. VÒNG LẶP DUYỆT ĐƯỜNG CHÍNH
        while hang_doi:
            # Rút ra điểm có Chi phí đã đi (cost_hien_tai) nhỏ nhất từ hàng đợi
            cost_hien_tai, _, _, state_hien_tai = heapq.heappop(hang_doi)
            r, c, huong_truoc = state_hien_tai

            # Nếu tọa độ hiện tại (r, c) trùng với đích (goal) -> Đã tìm thấy đường ngắn nhất!
            if (r, c) == goal:
                goal_state = state_hien_tai
                break

            # Nếu chi phí của đường đi rút ra lớn hơn chi phí tốt nhất đã từng biết -> Bỏ qua (vì đường này tệ hơn)
            if cost_hien_tai > chi_phi.get(state_hien_tai, float("inf")):
                continue

            # Thử di chuyển ra 4 hướng xung quanh từ điểm hiện tại
            for huong_moi in range(len(huong_di)):
                phan_tu = huong_di[huong_moi]
                dr = phan_tu[0]        # Mức thay đổi hàng
                dc = phan_tu[1]        # Mức thay đổi cột
                step_cost = phan_tu[2] # Chi phí cơ bản của bước đi
                
                # -------------------------------------------------------------------------
                # LƯU Ý VỀ TỌA ĐỘ LƯỚI (GRID) VÀ TỌA ĐỘ THỰC TẾ:
                # Việc cộng trừ ở đây (dr, dc bằng 1 hoặc -1) có nghĩa là thuật toán đang 
                # "nhảy" từ tâm của ô vuông này sang tâm của ô vuông kề cạnh. Thuật toán 
                # UCS coi bản đồ không gian liên tục như một cái bàn cờ (Grid) để tính cho nhanh.
                # 
                # Nếu người dùng nhập tọa độ lẻ (VD: 2.15m), tọa độ này sẽ bị làm tròn 
                # để rơi vào 1 ô nguyên trên lưới trước khi đưa vào hàm ucs() này.
                # Nhưng đừng lo, sau khi hàm ucs() nhả ra mảng các "tâm ô" cần đi qua,
                # phần code vẽ đường bên ngoài sẽ thực hiện "Nắn đường": Nó thay thế 
                # tọa độ của điểm cuối cùng bằng đúng con số lẻ 2.15m thực tế.
                # Nhờ vậy, lúc xuất mảng tọa độ xuống cho xe chạy, xe sẽ bám theo điểm lẻ
                # và dừng chính xác từng milimet!
                # -------------------------------------------------------------------------
                nr = r + dr # Tọa độ hàng mới
                nc = c + dc # Tọa độ cột mới
                
                # Kiểm tra tọa độ mới có nằm trong phạm vi bản đồ không
                if not (0 <= nr < NODE_GRID_SIZE and 0 <= nc < NODE_GRID_SIZE):
                    continue
                
                # Kiểm tra tọa độ mới có phải là vật cản không (1 = vật cản)
                if grid[nr][nc] == 1:
                    continue

                # 3. TÍNH CHI PHÍ VÀ PHẠT RẼ
                phat_cua = 0.0
                # Nếu không phải bước đầu tiên (huong_truoc != -1) và hướng đi mới khác hướng cũ
                # -> Xe bị bẻ lái (rẽ). Cộng thêm chi phí rẽ để ép thuật toán tìm đường thẳng hơn.
                if huong_truoc != -1 and huong_moi != huong_truoc:
                    phat_cua = TURN_PENALTY_COST

                state_ke = (nr, nc, huong_moi) # Tạo trạng thái cho bước tiếp theo
                cost_moi = cost_hien_tai + step_cost + phat_cua # Tổng chi phí đến điểm tiếp theo

                # Nếu đường đi mới đến state_ke có chi phí rẻ hơn những đường cũ từng đi qua
                if cost_moi < chi_phi.get(state_ke, float("inf")):
                    chi_phi[state_ke] = cost_moi           # Cập nhật chi phí tốt nhất mới
                    cha[state_ke] = state_hien_tai         # Ghi nhớ bước cha để sau này dò ngược lại
                    bo_dem += 1
                    
                    # Tính khoảng cách Manhattan từ điểm mới đến đích (dùng làm heuristic thứ cấp để điều hướng nhanh hơn)
                    uoc_luong_con_lai = abs(nr - goal[0]) + abs(nc - goal[1])
                    
                    # Đưa điểm mới vào hàng đợi chờ duyệt
                    heapq.heappush(hang_doi, (cost_moi, uoc_luong_con_lai, bo_dem, state_ke))

        # Nếu hàng đợi trống trơn mà vẫn chưa tới goal -> Không có đường nào đi tới đích
        if goal_state is None:
            return None

        # 4. DÒ NGƯỢC (BACKTRACKING) LẤY ĐƯỜNG ĐI
        duong = []
        node = goal_state
        # Đi ngược từ đích về start thông qua mảng cha (giống như lần theo mảnh vụn bánh mì)
        while node is not None:
            duong.append((node[0], node[1]))
            node = cha[node] # Nhảy ngược về ô trước đó
            
        # Đường hiện tại đang đi ngược từ đích về xuất phát, nên cần đảo ngược (reverse) lại
        duong.reverse()
        
        # Hàm xoa_node_trung_lien_tiep dọn dẹp các tọa độ trùng lặp thừa thãi để đường đi mượt mà hơn
        return self.xoa_node_trung_lien_tiep(duong)

    def xoa_node_trung_lien_tiep(self, nodes):
        ket_qua = []
        for node in nodes:
            if not ket_qua or ket_qua[-1] != node:
                ket_qua.append(node)
        return ket_qua

    def duong_thang_node_hop_le(self, node_a, node_b):
        """
        Kiểm tra xem nếu TÂM XE đi trượt trên một đoạn thẳng từ node_a đến node_b 
        thì thân xe có bị quệt vào vật cản nào dọc đường hay không.
        Được dùng để hậu xử lý (làm mượt đường).
        """
        r1, c1 = node_a
        r2, c2 = node_b
        x1, y1 = self.chuyen_node_sang_toa_do(r1, c1)
        x2, y2 = self.chuyen_node_sang_toa_do(r2, c2)
        do_dai = math.hypot(x2 - x1, y2 - y1)
        so_mau = max(1, int(math.ceil(do_dai / (CELL_SIZE_M / 3.0))))

        for i in range(so_mau + 1):
            t = i / so_mau
            x = x1 + (x2 - x1) * t
            y = y1 + (y2 - y1) * t
            if not self.tam_xe_o_toa_do_hop_le(x, y):
                return False
        return True

    def lam_muot_path_node_theo_duong_thang(self, path_nodes):
        """
        Làm mượt đường đi. Do UCS chạy trên ma trận nên sinh ra đường hình bậc thang.
        Hàm này thử nối thẳng từ điểm hiện tại tới các điểm thật xa phía trước, 
        nếu đường nối thẳng an toàn (dùng hàm duong_thang_node_hop_le) thì nó sẽ xóa bỏ 
        các điểm ziczac trung gian, giúp quỹ đạo thực tế bay vút qua các bãi trống thẳng tắp.
        """
        if not LINE_SMOOTHING_ENABLED or not path_nodes or len(path_nodes) <= 2:
            return path_nodes[:] if path_nodes else []

        path_nodes = self.xoa_node_trung_lien_tiep(path_nodes)
        ket_qua = [path_nodes[0]]
        i = 0
        while i < len(path_nodes) - 1:
            j = len(path_nodes) - 1
            while j > i + 1:
                if self.duong_thang_node_hop_le(path_nodes[i], path_nodes[j]):
                    break
                j -= 1
            ket_qua.append(path_nodes[j])
            i = j
        return ket_qua

    def rut_gon_path_node(self, path_nodes):
        """
        Lọc bỏ những node thẳng hàng liên tiếp không cần thiết.
        Ví dụ xe đi thẳng hàng từ A -> B -> C -> D, hàm này sẽ chỉ giữ lại điểm A và điểm D 
        để giảm tối đa số lượng waypoint cần truyền xuống bộ điều khiển (ESP32/Pi4).
        """
        if not path_nodes or len(path_nodes) <= 2:
            return path_nodes[:]

        rut_gon = [path_nodes[0]]
        dr_truoc = path_nodes[1][0] - path_nodes[0][0]
        dc_truoc = path_nodes[1][1] - path_nodes[0][1]

        for i in range(1, len(path_nodes) - 1):
            dr = path_nodes[i + 1][0] - path_nodes[i][0]
            dc = path_nodes[i + 1][1] - path_nodes[i][1]
            if (dr, dc) != (dr_truoc, dc_truoc):
                rut_gon.append(path_nodes[i])
            dr_truoc, dc_truoc = dr, dc

        rut_gon.append(path_nodes[-1])
        return rut_gon

    def doi_path_node_sang_toa_do(self, path_nodes, diem_dau, diem_cuoi):
        path_nodes = self.rut_gon_path_node(path_nodes)
        if not path_nodes:
            return []
        if len(path_nodes) == 1:
            return [self.lam_tron_diem(diem_dau)]

        duong = [self.lam_tron_diem(diem_dau)]
        for node in path_nodes[1:-1]:
            x, y = self.chuyen_node_sang_toa_do(node[0], node[1])
            duong.append([x, y])
        duong.append(self.lam_tron_diem(diem_cuoi))
        return self.xoa_diem_trung_lien_tiep(duong)

    def lam_tron_diem(self, diem):
        return [round(float(diem[0]), 3), round(float(diem[1]), 3)]

    def xoa_diem_trung_lien_tiep(self, duong):
        ket_qua = []
        for p in duong:
            if len(ket_qua) == 0 or ket_qua[-1] != p:
                ket_qua.append(p)
        return ket_qua

    def tinh_goc_cuoi_duong(self, duong):
        if len(duong) < 2:
            return 0.0
        x1, y1 = duong[-2]
        x2, y2 = duong[-1]
        return round(math.degrees(math.atan2(float(y2) - float(y1), float(x2) - float(x1))), 3)

    def lay_goc_hoac_tu_duong(self, entry, duong):
        goc = self.tach_chuoi_goc(entry)
        if goc is None:
            goc = self.tinh_goc_cuoi_duong(duong)
            entry.delete(0, "end")
            entry.insert(0, str(goc))
        return goc

    def tinh_duong_ucs_va_cap_nhat_mission(self):
        self.cap_nhat_diem_tu_o_nhap(ve_lai=False)

        start = self.du_lieu.diem_bat_dau
        pickup = self.du_lieu.diem_lay_hang
        drop = self.du_lieu.diem_chia_hang
        ret = self.du_lieu.diem_quay_ve

        if start is None or pickup is None or drop is None or ret is None:
            self.in_ra_man_hinh_log("⚠️ Cần đặt đủ START, GẮP, THẢ, QUAY VỀ trước khi tính UCS.")
            return False

        grid = self.tao_grid_ucs()
        self.lam_moi_ban_do()
        self.in_ra_man_hinh_log(
            "ℹ️ UCS: 1 ô vật cản = 5x5x5cm. Xe 30x30cm. Điểm GUI là TÂM XE. Khe 6 ô trống = 30cm được cho đi lọt."
        )

        # Kiểm tra trực tiếp điểm GUI vì đây chính là tâm xe thật, không phải mép xe.
        for ten, diem in [("START", start), ("GẮP", pickup), ("THẢ", drop), ("QUAY VỀ", ret)]:
            if not self.tam_xe_o_toa_do_hop_le(diem[0], diem[1]):
                self.in_ra_man_hinh_log("⚠️ Điểm {} không hợp lệ cho tâm xe: thân xe 30x30cm đang chạm vật cản 5cm hoặc vượt biên map.".format(ten))
                return False

        # UCS chạy trên NODE lưới 5cm của tâm xe, không chạy trên tâm cell vật cản.
        start_node = self.chuyen_toa_do_sang_node(start[0], start[1])
        pickup_node = self.chuyen_toa_do_sang_node(pickup[0], pickup[1])
        drop_node = self.chuyen_toa_do_sang_node(drop[0], drop[1])
        ret_node = self.chuyen_toa_do_sang_node(ret[0], ret[1])

        for ten, node in [("START", start_node), ("GẮP", pickup_node), ("THẢ", drop_node), ("QUAY VỀ", ret_node)]:
            if grid[node[0]][node[1]] == 1:
                self.in_ra_man_hinh_log("⚠️ Node gần điểm {} bị cấm cho tâm xe. Hãy đặt điểm cách vật cản/biên map thêm một chút.".format(ten))
                return False

        nodes_lay = self.ucs(grid, start_node, pickup_node)
        nodes_chia = self.ucs(grid, pickup_node, drop_node)
        nodes_ve = self.ucs(grid, drop_node, ret_node)

        if nodes_lay is None:
            self.in_ra_man_hinh_log("⚠️ UCS không tìm được đường từ START đến GẮP.")
            return False
        if nodes_chia is None:
            self.in_ra_man_hinh_log("⚠️ UCS không tìm được đường từ GẮP đến THẢ.")
            return False
        if nodes_ve is None:
            self.in_ra_man_hinh_log("⚠️ UCS không tìm được đường từ THẢ đến QUAY VỀ.")
            return False

        # Làm mượt đường: bỏ ziczac/waypoint trung gian nếu nối thẳng vẫn an toàn.
        nodes_lay = self.lam_muot_path_node_theo_duong_thang(nodes_lay)
        nodes_chia = self.lam_muot_path_node_theo_duong_thang(nodes_chia)
        nodes_ve = self.lam_muot_path_node_theo_duong_thang(nodes_ve)

        self.du_lieu.duong_di_lay_hang = self.doi_path_node_sang_toa_do(nodes_lay, start, pickup)
        self.du_lieu.duong_di_chia_hang = self.doi_path_node_sang_toa_do(nodes_chia, pickup, drop)
        self.du_lieu.duong_di_quay_ve = self.doi_path_node_sang_toa_do(nodes_ve, drop, ret)

        self.du_lieu.duong_di_tam_lay_hang = self.du_lieu.duong_di_lay_hang[:]
        self.du_lieu.duong_di_tam_chia_hang = self.du_lieu.duong_di_chia_hang[:]
        self.du_lieu.duong_di_tam_quay_ve = self.du_lieu.duong_di_quay_ve[:]

        self.du_lieu.goc_lay_hang = self.lay_goc_hoac_tu_duong(self.o_goc_lay_hang, self.du_lieu.duong_di_lay_hang)
        self.du_lieu.goc_chia_hang = self.lay_goc_hoac_tu_duong(self.o_goc_chia_hang, self.du_lieu.duong_di_chia_hang)
        self.du_lieu.goc_quay_ve = self.lay_goc_hoac_tu_duong(self.o_goc_quay_ve, self.du_lieu.duong_di_quay_ve)

        tong_o = len(nodes_lay) + len(nodes_chia) + len(nodes_ve) - 3
        tong_m = tong_o * CELL_SIZE_M
        self.in_ra_man_hinh_log(
            "✅ UCS đã tính xong: pickup={} waypoint, split={} waypoint, return={} waypoint | khoảng {:.2f} m".format(
                len(self.du_lieu.duong_di_lay_hang),
                len(self.du_lieu.duong_di_chia_hang),
                len(self.du_lieu.duong_di_quay_ve),
                tong_m,
            )
        )
        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()
        return True

    # =========================================================
    # VẼ CANVAS
    # =========================================================
    def ve_lai_toan_bo_truc_toa_do(self, event=None):
        self.lam_moi_ban_do()

    def lam_moi_ban_do(self):
        self.ban_do.delete("all")
        self.ve_nen_luoi_va_truc()
        self.ve_vung_cam_tam_xe()
        self.ve_vat_can()
        self.ve_mang_duong_di(self.du_lieu.duong_di_lay_hang, "#ff4d4d", "PICK")
        self.ve_mang_duong_di(self.du_lieu.duong_di_chia_hang, "#1e90ff", "DROP")
        self.ve_mang_duong_di(self.du_lieu.duong_di_quay_ve, "#bb66ff", "RET")
        self.ve_vet_xe()
        self.ve_cac_diem_nhiem_vu()
        self.ve_mui_ten_goc_cac_diem()
        self.ve_xe_robot()

    def ve_nen_luoi_va_truc(self):
        w = self.ban_do.winfo_width()
        h = self.ban_do.winfo_height()
        if w <= 1 or h <= 1:
            return
        left, top, right, bottom, size = self.lay_khung_ban_do()
        cell_px = size / GRID_SIZE
        cx = (left + right) / 2
        cy = (top + bottom) / 2

        self.ban_do.create_rectangle(0, 0, w, h, fill="#101010", outline="", tags="nen")
        self.ban_do.create_rectangle(left, top, right, bottom, fill="#111111", outline="#707070", width=2, tags="grid")

        for i in range(GRID_SIZE + 1):
            mau = "#444444" if i % 5 == 0 else "#2b2b2b"
            rong = 2 if i % 5 == 0 else 1
            x = left + i * cell_px
            y = top + i * cell_px
            self.ban_do.create_line(x, top, x, bottom, fill=mau, width=rong, tags="grid")
            self.ban_do.create_line(left, y, right, y, fill=mau, width=rong, tags="grid")

        # Trục tọa độ cố định ở tâm map.
        self.ban_do.create_line(left, cy, right, cy, fill="#333333", width=1, tags="truc_toa_do")
        self.ban_do.create_line(cx, top, cx, bottom, fill="#333333", width=1, tags="truc_toa_do")
        self.ban_do.create_line(cx, cy, cx, top + 20, fill="#aaaaaa", width=2, arrow=tk.LAST, tags="truc_toa_do")
        self.ban_do.create_text(cx + 25, top + 22, text="+X", fill="#ffaa00", font=("Arial", 13, "bold"), tags="truc_toa_do")
        self.ban_do.create_line(cx, cy, left + 20, cy, fill="#aaaaaa", width=2, arrow=tk.LAST, tags="truc_toa_do")
        self.ban_do.create_text(left + 30, cy - 22, text="+Y", fill="#ffaa00", font=("Arial", 13, "bold"), tags="truc_toa_do")

        self.ban_do.create_text(
            right - 125,
            top + 32,
            text=f"Map 5m × 5m\n{GRID_SIZE} × {GRID_SIZE} ô, {CELL_SIZE_M * 100:.0f}cm/ô\nTâm xe đi theo {NODE_GRID_SIZE}×{NODE_GRID_SIZE} node\nXe {ROBOT_WIDTH_M * 100:.0f}×{ROBOT_LENGTH_M * 100:.0f}cm\nVật cản 1 ô = {OBSTACLE_WIDTH_M * 100:.0f}×{OBSTACLE_LENGTH_M * 100:.0f}×{OBSTACLE_HEIGHT_M * 100:.0f}cm\n↑ +X | ← +Y",
            fill="#999999",
            font=("Arial", 10),
            justify="right",
            tags="truc_toa_do",
        )
        self.ban_do.create_text(cx + 20, cy + 16, text="0,0", fill="#777777", font=("Arial", 9), tags="truc_toa_do")
        self.ban_do.create_text(left + 38, top + 12, text="X=+2.5, Y=+2.5", fill="#666666", font=("Arial", 8), tags="truc_toa_do")
        self.ban_do.create_text(right - 42, bottom - 12, text="X=-2.5, Y=-2.5", fill="#666666", font=("Arial", 8), tags="truc_toa_do")

    def ve_vat_can(self):
        left, top, _, _, size = self.lay_khung_ban_do()
        cell_px = size / GRID_SIZE
        for row, col in sorted(self.du_lieu.vat_can_cells):
            x1 = left + col * cell_px
            y1 = top + row * cell_px
            x2 = x1 + cell_px
            y2 = y1 + cell_px
            self.ban_do.create_rectangle(x1, y1, x2, y2, fill="#8b1e1e", outline="#ff7777", width=1, tags="vat_can")

    def ve_vung_cam_tam_xe(self):
        """Vẽ các vị trí node mà tâm xe không được đứng.

        Ô đỏ đậm là vật cản thật 5x5cm. Các chấm nâu/xám là node tâm xe bị cấm
        vì thân xe 30x30cm sẽ chồng lấn vật cản hoặc vượt biên map.
        """
        if not DRAW_UCS_FORBIDDEN_ZONE or self.grid_ucs_debug is None:
            return
        left, top, _, _, size = self.lay_khung_ban_do()
        cell_px = size / GRID_SIZE
        r = max(1.0, cell_px * 0.18)
        for row in range(NODE_GRID_SIZE):
            for col in range(NODE_GRID_SIZE):
                if self.grid_ucs_debug[row][col] != 1:
                    continue
                x, y = self.chuyen_node_sang_toa_do(row, col)
                px, py = self.chuyen_toa_do_sang_pixel(x, y)
                self.ban_do.create_rectangle(px - r, py - r, px + r, py + r, fill="#2c1f1f", outline="", tags="vung_cam_tam_xe")

    def ve_mang_duong_di(self, mang_duong_di, mau_sac, ten_tag):
        if len(mang_duong_di) == 0:
            return
        diem_pixel = []
        for diem in mang_duong_di:
            x, y = diem
            diem_pixel.append(self.chuyen_toa_do_sang_pixel(x, y))
        if len(diem_pixel) >= 2:
            for i in range(len(diem_pixel) - 1):
                self.ban_do.create_line(diem_pixel[i], diem_pixel[i + 1], fill=mau_sac, width=3, tags="duong_di")
        for i, (px, py) in enumerate(diem_pixel):
            r = 4 if i not in [0, len(diem_pixel) - 1] else 6
            self.ban_do.create_oval(px - r, py - r, px + r, py + r, fill=mau_sac, outline="white", width=1, tags="diem_nhan")

    def ve_diem(self, diem, mau, ten, ban_kinh=8):
        if diem is None:
            return
        x, y = diem
        px, py = self.chuyen_toa_do_sang_pixel(x, y)
        self.ban_do.create_oval(px - ban_kinh, py - ban_kinh, px + ban_kinh, py + ban_kinh, fill=mau, outline="white", width=2, tags="diem_nhan")
        self.ban_do.create_text(px + 16, py - 14, text=ten, fill="white", font=("Arial", 10, "bold"), tags="diem_nhan")
        self.ban_do.create_text(px + 34, py + 5, text=self.dinh_dang_toa_do(x, y), fill="#d0d0d0", font=("Arial", 8), tags="diem_nhan", anchor="w")

    def ve_cac_diem_nhiem_vu(self):
        self.ve_diem(self.du_lieu.diem_bat_dau, "#ffd166", "START")
        self.ve_diem(self.du_lieu.diem_lay_hang, "#ff4d4d", "GẮP")
        self.ve_diem(self.du_lieu.diem_chia_hang, "#1e90ff", "THẢ")
        self.ve_diem(self.du_lieu.diem_quay_ve, "#bb66ff", "VỀ")

    def ve_vet_xe(self):
        vet = self.du_lieu.vet_xe_di_qua
        if len(vet) < 2:
            return
        for i in range(len(vet) - 1):
            x1, y1 = vet[i]
            x2, y2 = vet[i + 1]
            p1 = self.chuyen_toa_do_sang_pixel(x1, y1)
            p2 = self.chuyen_toa_do_sang_pixel(x2, y2)
            self.ban_do.create_line(p1, p2, fill="#ffd166", width=2, tags="vet_xe")

    def ve_mui_ten_theo_goc(self, x, y, goc_do, mau_sac, tag="mui_ten_goc", do_dai=0.25):
        if x is None or y is None or goc_do is None:
            return
        try:
            goc_rad = math.radians(float(goc_do))
        except Exception:
            return
        x2 = float(x) + do_dai * math.cos(goc_rad)
        y2 = float(y) + do_dai * math.sin(goc_rad)
        px1, py1 = self.chuyen_toa_do_sang_pixel(x, y)
        px2, py2 = self.chuyen_toa_do_sang_pixel(x2, y2)
        self.ban_do.create_line(px1, py1, px2, py2, fill=mau_sac, width=4, arrow=tk.LAST, tags=tag)

    def ve_mui_ten_goc_cac_diem(self):
        if self.du_lieu.diem_lay_hang is not None:
            x, y = self.du_lieu.diem_lay_hang
            goc = self.tach_chuoi_goc(self.o_goc_lay_hang)
            if goc is None:
                goc = self.du_lieu.goc_lay_hang
            self.ve_mui_ten_theo_goc(x, y, goc, "#ff4d4d")
        if self.du_lieu.diem_chia_hang is not None:
            x, y = self.du_lieu.diem_chia_hang
            goc = self.tach_chuoi_goc(self.o_goc_chia_hang)
            if goc is None:
                goc = self.du_lieu.goc_chia_hang
            self.ve_mui_ten_theo_goc(x, y, goc, "#1e90ff")
        if self.du_lieu.diem_quay_ve is not None:
            x, y = self.du_lieu.diem_quay_ve
            goc = self.tach_chuoi_goc(self.o_goc_quay_ve)
            if goc is None:
                goc = self.du_lieu.goc_quay_ve
            self.ve_mui_ten_theo_goc(x, y, goc, "#bb66ff")

    def ve_xe_robot(self):
        if self.du_lieu.toa_do_x is None or self.du_lieu.toa_do_y is None:
            return
        try:
            x = float(self.du_lieu.toa_do_x)
            y = float(self.du_lieu.toa_do_y)
        except Exception:
            return
        px, py = self.chuyen_toa_do_sang_pixel(x, y)
        self.ban_do.create_oval(px - 8, py - 8, px + 8, py + 8, fill="#ffd166", outline="white", tags="xe_robot")
        if self.du_lieu.goc_xoay_hien_tai is not None:
            self.ve_mui_ten_theo_goc(x, y, self.du_lieu.goc_xoay_hien_tai, "#ffd166", tag="xe_robot", do_dai=0.20)

    def cap_nhat_toa_do_chuot(self, su_kien):
        if not self.diem_nam_trong_map_pixel(su_kien.x, su_kien.y):
            self.nhan_toa_do_chuot.configure(text="Ngoài map")
            return
        x, y = self.chuyen_pixel_sang_toa_do(su_kien.x, su_kien.y)
        cell = self.chuyen_pixel_sang_cell(su_kien.x, su_kien.y)
        if cell is None:
            return
        row, col = cell
        self.nhan_toa_do_chuot.configure(text="Chuột: X={:.3f} m, Y={:.3f} m | cell row={}, col={} | 1 ô = {:.0f}cm".format(x, y, row, col, CELL_SIZE_M * 100))

    # =========================================================
    # THÔNG TIN, MẠNG, CALLBACK
    # =========================================================
    def lam_moi_hop_thong_tin(self):
        chu_thich = "Đã kết nối" if self.du_lieu.da_ket_noi_esp else "Chưa kết nối"
        noi_dung = (
            "THÔNG TIN MAP/NHIỆM VỤ:\n"
            f"- Map: 5m x 5m | Grid: {GRID_SIZE}x{GRID_SIZE} | {CELL_SIZE_M * 100:.0f}cm/ô\n"
            f"- Xe: {ROBOT_LENGTH_M * 100:.0f}x{ROBOT_WIDTH_M * 100:.0f}cm | Vật cản: {OBSTACLE_LENGTH_M * 100:.0f}x{OBSTACLE_WIDTH_M * 100:.0f}x{OBSTACLE_HEIGHT_M * 100:.0f}cm\n"
            f"- Tâm xe bị cấm khi thân xe chồng lấn vật cản; không dùng bán kính ngoại tiếp 21.2cm\n"
            "- START: {}\n"
            "- GẮP HÀNG: {} | Góc: {}\n"
            "- THẢ HÀNG: {} | Góc: {}\n"
            "- QUAY VỀ: {} | Góc: {}\n"
            "- VẬT CẢN: {} ô\n"
            "- PATH UCS: pickup={} wp, split={} wp, return={} wp\n\n"
            "KẾT NỐI XE AGV: {}\n"
            "VỊ TRÍ ROBOT THẬT: x={}, y={}\n"
            "GÓC ROBOT: {}\n"
            "NGUỒN VỊ TRÍ: {}"
        ).format(
            self.du_lieu.diem_bat_dau,
            self.du_lieu.diem_lay_hang,
            self.du_lieu.goc_lay_hang,
            self.du_lieu.diem_chia_hang,
            self.du_lieu.goc_chia_hang,
            self.du_lieu.diem_quay_ve,
            self.du_lieu.goc_quay_ve,
            len(self.du_lieu.vat_can_cells),
            len(self.du_lieu.duong_di_lay_hang),
            len(self.du_lieu.duong_di_chia_hang),
            len(self.du_lieu.duong_di_quay_ve),
            chu_thich,
            self.du_lieu.toa_do_x,
            self.du_lieu.toa_do_y,
            self.du_lieu.goc_xoay_hien_tai,
            self.du_lieu.nguon_du_lieu_vitri,
        )
        self.hop_thong_tin.configure(state="normal")
        self.hop_thong_tin.delete("1.0", "end")
        self.hop_thong_tin.insert("end", noi_dung)
        self.hop_thong_tin.configure(state="disabled")

    def bam_nut_ket_noi(self):
        ip = self.o_nhap_ip.get()
        self.in_ra_man_hinh_log("Đang kết nối tới Pi4: {}".format(ip))
        self.mang.bat_dau_ket_noi(ip)

    def bam_nut_ngat_ket_noi(self):
        self.mang.ngat_ket_noi()
        self.in_ra_man_hinh_log("🔌 Đã ngắt kết nối.")

    def gui_lenh_chay_xe(self):
        if not (self.du_lieu.duong_di_lay_hang and self.du_lieu.duong_di_chia_hang and self.du_lieu.duong_di_quay_ve):
            ok = self.tinh_duong_ucs_va_cap_nhat_mission()
            if not ok:
                return
        goi_tin = self.du_lieu.tao_goi_tin_nhiem_vu()
        if goi_tin:
            self.in_ra_man_hinh_log("🚀 Đang gửi FULL_MISSION UCS xuống Pi4...")
            self.mang.gui_tin_nhan(goi_tin)
        else:
            self.in_ra_man_hinh_log("⚠️ Chưa đủ điểm/góc hoặc UCS chưa có đường hợp lệ.")

    def gui_lenh_dung_xe(self):
        self.mang.gui_tin_nhan({"type": "stop"})
        self.in_ra_man_hinh_log("🛑 ĐÃ GỬI LỆNH DỪNG/TẠM DỪNG TOÀN HỆ THỐNG!")

    def gui_lenh_tiep_tuc(self):
        self.mang.gui_tin_nhan({"type": "continue"})
        self.in_ra_man_hinh_log("▶️ ĐÃ GỬI LỆNH TIẾP TỤC TỪ TRẠNG THÁI TRƯỚC KHI DỪNG!")

    def cap_nhat_toa_do_robot(self, x, y, goc, nguon):
        self.du_lieu.toa_do_x = x
        self.du_lieu.toa_do_y = y
        self.du_lieu.goc_xoay_hien_tai = goc
        self.du_lieu.nguon_du_lieu_vitri = nguon

        if x is not None and y is not None:
            try:
                diem_moi = [round(float(x), 3), round(float(y), 3)]
                if len(self.du_lieu.vet_xe_di_qua) == 0:
                    self.du_lieu.vet_xe_di_qua.append(diem_moi)
                else:
                    x_cu, y_cu = self.du_lieu.vet_xe_di_qua[-1]
                    if math.hypot(float(x) - x_cu, float(y) - y_cu) >= 0.01:
                        self.du_lieu.vet_xe_di_qua.append(diem_moi)
                if len(self.du_lieu.vet_xe_di_qua) > 2000:
                    self.du_lieu.vet_xe_di_qua = self.du_lieu.vet_xe_di_qua[-2000:]
            except Exception:
                pass

        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()

    def cap_nhat_trang_thai_esp(self, trang_thai):
        self.du_lieu.da_ket_noi_esp = trang_thai
        self.lam_moi_hop_thong_tin()

    def xoa_vet_xe(self):
        self.du_lieu.vet_xe_di_qua.clear()
        self.lam_moi_ban_do()

    def xoa_duong_ucs(self):
        self.du_lieu.xoa_duong_ucs_giu_diem_va_vat_can()
        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()
        self.in_ra_man_hinh_log("🧽 Đã xóa đường UCS, giữ lại điểm và vật cản.")

    def xoa_lam_lai_tu_dau(self):
        self.du_lieu.xoa_toan_bo_du_lieu()
        for entry in [self.o_start, self.o_lay, self.o_tha, self.o_ve, self.o_goc_lay_hang, self.o_goc_chia_hang, self.o_goc_quay_ve]:
            entry.delete(0, "end")
        self.che_do_click = "auto"
        self.cap_nhat_nhan_che_do()
        self.lam_moi_hop_thong_tin()
        self.lam_moi_ban_do()
        self.in_ra_man_hinh_log("🗑️ Đã xóa bản đồ và toàn bộ dữ liệu nhiệm vụ.")


if __name__ == "__main__":
    ctk.set_appearance_mode("dark")
    ung_dung = UngDungChinh()
    ung_dung.cua_so.mainloop()
