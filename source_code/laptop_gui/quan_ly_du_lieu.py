import json


class DuLieuAGV:
    def __init__(self):
        # 0. Điểm bắt đầu
        self.diem_bat_dau = None
        self.vat_can_cells = set()

        # 1. Dữ liệu lấy hàng (Pickup)
        self.duong_di_lay_hang = []
        self.duong_di_tam_lay_hang = []
        self.diem_lay_hang = None
        self.goc_lay_hang = None

        # 2. Dữ liệu chia hàng (Split)
        self.duong_di_chia_hang = []
        self.duong_di_tam_chia_hang = []
        self.diem_chia_hang = None
        self.goc_chia_hang = None

        # 3. Dữ liệu quay về (Return)
        self.duong_di_quay_ve = []
        self.duong_di_tam_quay_ve = []
        self.diem_quay_ve = None
        self.goc_quay_ve = None

        # 4. Trạng thái thực tế của Robot
        self.toa_do_x = None
        self.toa_do_y = None
        self.goc_xoay_hien_tai = None
        self.vet_xe_di_qua = []
        self.nguon_du_lieu_vitri = "chua_ro"
        self.da_ket_noi_esp = False

    def xoa_toan_bo_du_lieu(self):
        """Reset toàn bộ biến về trạng thái ban đầu"""
        self.__init__()

    def xoa_duong_ucs_giu_diem_va_vat_can(self):
        self.duong_di_lay_hang = []
        self.duong_di_tam_lay_hang = []
        self.duong_di_chia_hang = []
        self.duong_di_tam_chia_hang = []
        self.duong_di_quay_ve = []
        self.duong_di_tam_quay_ve = []

    def tao_goi_tin_nhiem_vu(self):
        """Tạo gói JSON chứa 3 lộ trình để gửi cho Pi4"""
        if len(self.duong_di_lay_hang) < 2 or len(self.duong_di_chia_hang) < 2 or len(self.duong_di_quay_ve) < 2:
            return None

        if self.goc_lay_hang is None or self.goc_chia_hang is None or self.goc_quay_ve is None:
            return None

        nhiem_vu_lay_hang = {
            "type": "pickup",
            "path": self.duong_di_lay_hang,
            "final_yaw": self.goc_lay_hang
        }

        nhiem_vu_chia_hang = {
            "type": "split",
            "path": self.duong_di_chia_hang,
            "final_yaw": self.goc_chia_hang
        }

        nhiem_vu_quay_ve = {
            "type": "return",
            "path": self.duong_di_quay_ve,
            "final_yaw": self.goc_quay_ve
        }

        # Master Pi4 mới chỉ cần 3 mission template:
        # 1) pickup, 2) split, 3) return.
        # Pi4 sẽ tự lặp chu trình theo TARGET_IDS_PRIORITY = [0, 1, 2].
        return {
            "type": "full_mission",
            "missions": [
                nhiem_vu_lay_hang,
                nhiem_vu_chia_hang,
                nhiem_vu_quay_ve
            ]
        }

