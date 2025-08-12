import math
import time
from typing import List, Tuple, Optional, Dict
from dataclasses import dataclass
import numpy as np

# Constants - Tối ưu cho conveyor belt environment
D_THRESH = 18.0  # đủ nối qua ~4–5 frame mất detect (≈ 12–15 mm) (mm) - giảm để chính xác hơn 1.5× √(X_THRESH² + Y_THRESH²)
Y_THRESH = 8.0   # Y-axis threshold (mm) - tăng cho conveyor movement
X_THRESH = 0.3   # X-axis threshold (mm) - mới thêm cho X-stable environment
VELOCITY_ALPHA = 0.8  # bớt “lì” để dự đoán Y nhạy hơn (0.7–0.8 đều ổn)
TIMEOUT_SECONDS = 2   # giảm mạnh từ 2.0 s → tránh “bóng” object cũ đè object mới - tăng lên 2s để handle sent objects
SENT_OBJECT_GRACE_PERIOD = 0.8  # chỉ chặn duplicate tức thời, không nuốt vật kế tiếp (s) - giảm xuống để tránh hiển thị quá lâu

@dataclass   
class TrackedObject:
    """Đối tượng đang được theo dõi"""
    id: int
    cam_x_mm: float
    cam_y_mm: float
    shape: str
    shape_code: int  # 1: Vuông, 2: Tròn, 3: Lục giác
    robot_x: float = 0.0
    robot_y: float = 0.0
    robot_z: float = 108.0  # Default z value
    prev_position: Optional[Tuple[float, float]] = None
    velocity: Tuple[float, float] = (0.0, 0.0)
    timestamp_last_seen: float = 0.0
    timestamp_sent: Optional[float] = None  # Thời điểm được mark as sent
    status: str = "Not sent"  # "Not sent" hoặc "Sent"
    is_in_grace_period: bool = False  # Flag để track grace period
    
    @property
    def position(self) -> Tuple[float, float]:
        return (self.cam_x_mm, self.cam_y_mm)
    
    def get_predicted_position(self, dt: float) -> Tuple[float, float]:
        """Dự đoán vị trí mới dựa trên vận tốc"""
        pred_x = self.cam_x_mm + self.velocity[0] * dt
        pred_y = self.cam_y_mm + self.velocity[1] * dt
        return (pred_x, pred_y)

class ObjectTracker:
    """Theo dõi và quản lý các đối tượng trên băng tải"""
    
    def __init__(self):
        self.active_list: List[TrackedObject] = []
        self.history_list: List[TrackedObject] = []
        self.next_id = 1
        self.last_update_time = time.time()
        
    def update(self, detected_objects: List[Dict]) -> List[TrackedObject]:
        """Cập nhật tracking với các đối tượng mới phát hiện"""
        current_time = time.time()
        dt = current_time - self.last_update_time
        self.last_update_time = current_time
        
        # Danh sách các đối tượng trong frame hiện tại
        current_frame_objects = []
        
        for obj_info in detected_objects:
            cam_x_mm = obj_info.get('cam_x_mm', 0)
            cam_y_mm = obj_info.get('cam_y_mm', 0)
            shape = obj_info.get('shape', 0)
            shape_text = obj_info.get('shape_text', 'Unknown')
            robot_x = obj_info.get('robot_x', 0.0)
            robot_y = obj_info.get('robot_y', 0.0)
            robot_z = obj_info.get('robot_z', 108.0)
            
            # Chỉ theo dõi trong vùng quy định
            if not (26 < cam_y_mm < 38):
                continue
                
            # KHÔNG bỏ qua shape=0 để hiển thị cả vật thể chưa xác định
            # if shape == 0:
            #     continue
            
            # Tìm đối tượng khớp trong active_list
            matched_obj = self._find_matching_object(cam_x_mm, cam_y_mm, dt)
            
            if matched_obj:
                # Cập nhật đối tượng đã tồn tại
                self._update_existing_object(matched_obj, cam_x_mm, cam_y_mm, shape, shape_text, robot_x, robot_y, robot_z, dt)
                current_frame_objects.append(matched_obj)
            else:
                # Tạo đối tượng mới
                new_obj = self._create_new_object(cam_x_mm, cam_y_mm, shape, shape_text, robot_x, robot_y, robot_z)
                current_frame_objects.append(new_obj)
        
        # Loại bỏ các đối tượng không còn xuất hiện (timeout)
        self._prune_inactive_objects(current_time)
        
        return current_frame_objects
    
    def _find_matching_object(self, cam_x_mm: float, cam_y_mm: float, dt: float) -> Optional[TrackedObject]:
        """Tìm đối tượng khớp dựa trên vị trí dự đoán - Tối ưu cho conveyor belt"""
        best_match = None
        min_distance = float('inf')
        
        # Ưu tiên tìm trong sent objects trước để tránh duplicate
        sent_candidates = [obj for obj in self.active_list if obj.status == "Sent"]
        not_sent_candidates = [obj for obj in self.active_list if obj.status == "Not sent"]
        
        # Kiểm tra sent objects trước
        for obj in sent_candidates:
            if self._is_matching_object(obj, cam_x_mm, cam_y_mm, dt):
                pred_x, pred_y = obj.get_predicted_position(dt)
                dx = cam_x_mm - pred_x
                dy = cam_y_mm - pred_y
                distance = math.sqrt(dx**2 + dy**2)
                
                if distance < min_distance:
                    min_distance = distance
                    best_match = obj
        
        # Nếu không tìm thấy trong sent objects, tìm trong not sent objects
        if not best_match:
            for obj in not_sent_candidates:
                if self._is_matching_object(obj, cam_x_mm, cam_y_mm, dt):
                    pred_x, pred_y = obj.get_predicted_position(dt)
                    dx = cam_x_mm - pred_x
                    dy = cam_y_mm - pred_y
                    distance = math.sqrt(dx**2 + dy**2)
                    
                    if distance < min_distance:
                        min_distance = distance
                        best_match = obj
        
        return best_match
    
    def _is_matching_object(self, obj: TrackedObject, cam_x_mm: float, cam_y_mm: float, dt: float) -> bool:
        """Kiểm tra xem object có khớp với detection không - Conveyor-specific logic"""
        # Dự đoán vị trí mới
        pred_x, pred_y = obj.get_predicted_position(dt)
        
        # Tính khoảng cách
        dx = cam_x_mm - pred_x
        dy = cam_y_mm - pred_y
        distance = math.sqrt(dx**2 + dy**2)
        
        # Conveyor-specific matching: X gần như cố định, Y di chuyển
        x_stable = abs(dx) < X_THRESH  # X coordinate should be stable
        y_reasonable = abs(dy) < Y_THRESH  # Y can change more
        distance_ok = distance < D_THRESH
        
        return distance_ok and x_stable and y_reasonable
    
    def _update_existing_object(self, obj: TrackedObject, cam_x_mm: float, cam_y_mm: float, 
                              shape: int, shape_text: str, robot_x: float, robot_y: float, robot_z: float, dt: float):
        """Cập nhật thông tin đối tượng đã tồn tại"""
        # Lưu vị trí cũ
        obj.prev_position = (obj.cam_x_mm, obj.cam_y_mm)
        
        # Tính vận tốc mới (với smoothing)
        if obj.prev_position and dt > 0:
            vx = (cam_x_mm - obj.prev_position[0]) / dt
            vy = (cam_y_mm - obj.prev_position[1]) / dt
            
            # Smooth velocity
            obj.velocity = (
                VELOCITY_ALPHA * vx + (1 - VELOCITY_ALPHA) * obj.velocity[0],
                VELOCITY_ALPHA * vy + (1 - VELOCITY_ALPHA) * obj.velocity[1]
            )
        
        # Cập nhật vị trí và thông tin
        obj.cam_x_mm = cam_x_mm
        obj.cam_y_mm = cam_y_mm
        obj.shape = shape_text
        obj.shape_code = shape
        obj.robot_x = robot_x
        obj.robot_y = robot_y
        obj.robot_z = robot_z
        obj.timestamp_last_seen = time.time()
    
    def _create_new_object(self, cam_x_mm: float, cam_y_mm: float, 
                          shape: int, shape_text: str, robot_x: float = 0.0, 
                          robot_y: float = 0.0, robot_z: float = 108.0) -> TrackedObject:
        """Tạo đối tượng mới - Với kiểm tra sent objects để tránh duplicate"""
        
        # CRITICAL: Kiểm tra xem có object nào đã sent ở vị trí tương tự không
        current_time = time.time()
        for obj in self.active_list:
            if obj.status == "Sent":
                # Kiểm tra khoảng cách với sent objects
                dx = abs(cam_x_mm - obj.cam_x_mm)
                dy = abs(cam_y_mm - obj.cam_y_mm)
                
                # Nếu quá gần với sent object, không tạo object mới - Giảm ngưỡng để nghiêm ngặt hơn
                if dx < X_THRESH * 1.5 and dy < Y_THRESH * 1.5:
                    print(f"[TRACKER] Prevented duplicate: New detection too close to sent object ID {obj.id}")
                    return obj  # Trả về sent object thay vì tạo mới
        
        # Tạo object mới nếu không có conflict
        new_obj = TrackedObject(
            id=self.next_id,
            cam_x_mm=cam_x_mm,
            cam_y_mm=cam_y_mm,
            shape=shape_text,
            shape_code=shape,
            robot_x=robot_x,
            robot_y=robot_y,
            robot_z=robot_z,
            timestamp_last_seen=current_time,
            status="Not sent"
        )
        
        self.next_id += 1
        self.active_list.append(new_obj)
        self.history_list.append(new_obj)
        
        print(f"[TRACKER] Created new object ID {new_obj.id} at ({cam_x_mm:.1f}, {cam_y_mm:.1f})")
        return new_obj
    
    def _prune_inactive_objects(self, current_time: float):
        """Loại bỏ các đối tượng không còn xuất hiện - Với logic khác nhau cho sent/not sent"""
        objects_to_keep = []
        
        for obj in self.active_list:
            time_since_last_seen = current_time - obj.timestamp_last_seen
            
            if obj.status == "Sent":
                # Sent objects có grace period dài hơn để tránh duplicate
                if obj.timestamp_sent:
                    time_since_sent = current_time - obj.timestamp_sent
                    # Giữ sent objects trong grace period hoặc nếu vẫn được thấy
                    if time_since_sent < SENT_OBJECT_GRACE_PERIOD or time_since_last_seen < TIMEOUT_SECONDS:
                        objects_to_keep.append(obj)
                        obj.is_in_grace_period = time_since_sent < SENT_OBJECT_GRACE_PERIOD
                    else:
                        print(f"[TRACKER] Pruned sent object ID {obj.id} after grace period")
                else:
                    # Fallback nếu timestamp_sent không có
                    if time_since_last_seen < TIMEOUT_SECONDS:
                        objects_to_keep.append(obj)
            else:
                # Not sent objects sử dụng timeout thông thường
                if time_since_last_seen < TIMEOUT_SECONDS:
                    objects_to_keep.append(obj)
                else:
                    print(f"[TRACKER] Pruned not-sent object ID {obj.id} due to timeout")
        
        self.active_list = objects_to_keep
    
    def mark_as_sent(self, object_id: int) -> bool:
        """Đánh dấu đối tượng đã được gửi - KHÔNG remove khỏi active_list ngay lập tức"""
        current_time = time.time()
        found = False
        
        # Tìm và cập nhật trong active_list - KHÔNG remove
        for obj in self.active_list:
            if obj.id == object_id:
                obj.status = "Sent"
                obj.timestamp_sent = current_time
                obj.is_in_grace_period = True
                found = True
                print(f"[TRACKER] Marked object ID {object_id} as SENT at ({obj.cam_x_mm:.1f}, {obj.cam_y_mm:.1f})")
                break
        
        # Cập nhật trong history_list
        for obj in self.history_list:
            if obj.id == object_id:
                obj.status = "Sent"
                obj.timestamp_sent = current_time
                break
        
        if not found:
            print(f"[TRACKER] WARNING: Object ID {object_id} not found for marking as sent")
        
        return found
    
    def get_trackable_objects(self) -> List[TrackedObject]:
        """Lấy danh sách các đối tượng có thể gửi (chưa được gửi và trong vùng pick)"""
        trackable = []
        for obj in self.active_list:
            if (obj.status == "Not sent" and 
                obj.shape_code != 0 and  # Phải có shape xác định
                26 < obj.cam_y_mm < 38):  # Trong vùng pick
                trackable.append(obj)
        return trackable
    
    def get_objects_in_pick_zone(self) -> List[TrackedObject]:
        """Lấy tất cả objects trong vùng pick (bao gồm cả sent objects)"""
        return [obj for obj in self.active_list if 26 < obj.cam_y_mm < 38]
    
    def get_all_history(self) -> List[TrackedObject]:
        """Lấy toàn bộ lịch sử"""
        return self.history_list.copy()
    
    def reset(self):
        """Reset toàn bộ tracking"""
        self.active_list.clear()
        self.history_list.clear()
        self.next_id = 1
        self.last_update_time = time.time()
    
    def get_statistics(self) -> Dict[str, int]:
        """Lấy thống kê chi tiết cho Object Summary UI"""
        current_time = time.time()
        
        # Tính tổng các loại hình (bao gồm cả đã gửi và chưa gửi)
        square_total = sum(1 for obj in self.history_list if obj.shape_code == 1)  # Vuông
        circle_total = sum(1 for obj in self.history_list if obj.shape_code == 2)  # Tròn  
        hexagon_total = sum(1 for obj in self.history_list if obj.shape_code == 3)  # Lục giác
        unknown_total = sum(1 for obj in self.history_list if obj.shape_code == 0)  # Không xác định
        
        # Trả về định dạng mà UI mong đợi
        stats = {
            'square': square_total,
            'circle': circle_total,
            'hexagon': hexagon_total,
            'unknown': unknown_total,
            # Giữ lại các thống kê chi tiết khác
            'total': len(self.history_list),
            'active': len(self.active_list),
            'active_not_sent': len([obj for obj in self.active_list if obj.status == "Not sent"]),
            'active_sent': len([obj for obj in self.active_list if obj.status == "Sent"]),
            'in_grace_period': len([obj for obj in self.active_list if obj.is_in_grace_period]),
            'sent': sum(1 for obj in self.history_list if obj.status == "Sent"),
            'not_sent': sum(1 for obj in self.history_list if obj.status == "Not sent"),
            'square_sent': sum(1 for obj in self.history_list if obj.status == "Sent" and obj.shape_code == 1),
            'circle_sent': sum(1 for obj in self.history_list if obj.status == "Sent" and obj.shape_code == 2),
            'hexagon_sent': sum(1 for obj in self.history_list if obj.status == "Sent" and obj.shape_code == 3),
            'trackable': len(self.get_trackable_objects()),
            'in_pick_zone': len(self.get_objects_in_pick_zone())
        }
        return stats
    
    def debug_print_active_objects(self):
        """Debug: In ra thông tin các objects đang active"""
        current_time = time.time()
        print(f"\n=== ACTIVE OBJECTS DEBUG (Total: {len(self.active_list)}) ===")
        for obj in self.active_list:
            time_since_seen = current_time - obj.timestamp_last_seen
            time_since_sent = (current_time - obj.timestamp_sent) if obj.timestamp_sent else None
            grace_status = "GRACE" if obj.is_in_grace_period else "NORMAL"
            
            print(f"ID {obj.id}: ({obj.cam_x_mm:.1f}, {obj.cam_y_mm:.1f}) "
                  f"Status: {obj.status} | Shape: {obj.shape_code} | "
                  f"LastSeen: {time_since_seen:.2f}s | "
                  f"SentTime: {time_since_sent:.2f}s ago" if time_since_sent else "Never" + f" | {grace_status}")
        print("=" * 50)
    
    def find_object_by_id(self, object_id: int) -> Optional[TrackedObject]:
        """Tìm object theo ID trong active_list"""
        for obj in self.active_list:
            if obj.id == object_id:
                return obj
        return None
    
    def mark_as_lost(self, object_id: int) -> bool:
        """Đánh dấu đối tượng đã mất và xóa khỏi active_list"""
        found = False
        
        # Tìm và xóa trong active_list
        for i, obj in enumerate(self.active_list):
            if obj.id == object_id:
                print(f"[TRACKER] Marked object ID {object_id} as LOST at ({obj.cam_x_mm:.1f}, {obj.cam_y_mm:.1f})")
                self.active_list.pop(i)
                found = True
                break
        
        if not found:
            print(f"[TRACKER] WARNING: Object ID {object_id} not found for marking as lost")
        
        return found

