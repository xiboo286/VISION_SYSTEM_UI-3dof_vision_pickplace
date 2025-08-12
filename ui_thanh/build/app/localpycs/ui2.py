# ==============================================================================
# VISION SYSTEM UI - Hệ thống giao diện điều khiển robot và camera HIK
# ==============================================================================
# Mô tả: Ứng dụng PyQt5 điều khiển robot 3 trục và camera HIK để nhận dạng 
#        và phân loại vật thể (vuông, tròn, lục giác) trên băng tải
# Tác giả: [Tên tác giả]
# Ngày tạo: [Ngày tạo]
# Phiên bản: 2.0
# ==============================================================================

# Thư viện hệ thống và luồng xử lý
import sys
import time
import threading
import json
import os
from collections import deque
from queue import Queue, Empty

# Thư viện giao diện PyQt5
from PyQt5.QtWidgets import (QApplication, QDesktopWidget, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QGridLayout, QLabel, QPushButton, 
                             QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, 
                             QCheckBox, QTableWidget, QTableWidgetItem, QGroupBox, 
                             QTextEdit, QSplitter, QFrame, QTabWidget, QSizePolicy, 
                             QMessageBox, QHeaderView, QRadioButton, QScrollArea,
                             QStackedWidget, QProgressBar, QDialog, QDialogButtonBox)
from PyQt5.QtCore import QTimer, pyqtSignal, QThread, pyqtSlot, Qt, QSize, QPropertyAnimation, QRect
from PyQt5.QtGui import QPixmap, QImage, QFont, QPalette, QColor, QIcon

# Thư viện xử lý ảnh và tính toán
import cv2
import numpy as np
from math import sqrt, atan2, acos, sin, cos, pi

# Import các module tự tạo
from GT_HIK import HIKCamera, arduinoGT, ArduinoThread  # Điều khiển camera HIK và Arduino
from object_tracker import ObjectTracker, TrackedObject  # Theo dõi và quản lý đối tượng

# ==============================================================================
# SMART LOGGING SYSTEM - Hệ thống log thông minh giảm spam 80-90%
# ==============================================================================
# Mục đích: Giảm thiểu log spam bằng cách chỉ log khi có thay đổi ý nghĩa
#           và áp dụng throttling theo thời gian
class SmartLogger:
    def __init__(self):
        self.last_states = {}
        self.last_log_times = {}
        self.throttle_intervals = {
            'arduino_ready': 5.0,      # Log Arduino ready max once per 5 seconds
            'table_refresh': 2.0,      # Log table refresh max once per 2 seconds  
            'count_display': 3.0,      # Log count display max once per 3 seconds
            'system_idle': 10.0,       # Log system idle state max once per 10 seconds
        }
        self.change_detection = {
            'table_rows': -1,
            'count_values': None,
            'arduino_state': None,
        }
    
    def should_log(self, log_type, current_state=None, force_change_check=True):
        """
        Determine if a log message should be output based on:
        1. Time-based throttling
        2. State change detection
        3. Meaningful information filtering
        """
        current_time = time.time()
        
        # Check time-based throttling
        if log_type in self.last_log_times:
            time_since_last = current_time - self.last_log_times[log_type]
            if time_since_last < self.throttle_intervals.get(log_type, 1.0):
                return False
        
        # Check state change detection if enabled
        if force_change_check and current_state is not None:
            if log_type in self.last_states:
                if self.last_states[log_type] == current_state:
                    return False  # No change, don't log
            
            self.last_states[log_type] = current_state
        
        # Update last log time
        self.last_log_times[log_type] = current_time
        return True
    
    def format_smart_message(self, log_type, data):
        """Format optimized log messages with meaningful information"""
        timestamp = time.strftime("%H:%M:%S")
        
        if log_type == 'arduino_ready':
            return f"✅ Arduino system ready"
        
        elif log_type == 'table_refresh':
            row_count = data.get('rows', 0)
            if row_count == 0:
                return f"📋 Object table: No objects detected"
            else:
                return f"📋 Object table updated: {row_count} objects"
        
        elif log_type == 'count_display':
            square = data.get('square', 0)
            circle = data.get('circle', 0) 
            hexagon = data.get('hexagon', 0)
            total = data.get('total', 0)
            
            if total == 0:
                return f"📊 System idle: No objects processed"
            else:
                return f"📊 Count updated: ⬜{square} ⚪{circle} ⬢{hexagon} Total:{total}"
        
        elif log_type == 'system_idle':
            return f"💤 System idle: Arduino ready, no objects detected"
        
        return f"{data}"

# EMC Reset Dialog
class EMCResetDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("🚨 EMERGENCY STOP")
        self.setFixedSize(400, 200)
        self.setModal(True)
        self.setStyleSheet("""
            QDialog {
                background-color: #2b2b2b;
                border: 3px solid #ff4444;
                border-radius: 15px;
            }
            QLabel {
                color: #ffffff;
                font-size: 14px;
                font-weight: bold;
            }
            QPushButton {
                background-color: #ff4444;
                color: white;
                border: none;
                padding: 12px 24px;
                border-radius: 8px;
                font-weight: bold;
                font-size: 12px;
            }
            QPushButton:hover {
                background-color: #ff6666;
            }
        """)
        
        layout = QVBoxLayout()
        layout.setSpacing(15)
        
        # Emergency icon and title
        title_layout = QHBoxLayout()
        title_icon = QLabel("🚨")
        title_icon.setStyleSheet("font-size: 24px;")
        title_text = QLabel("EMERGENCY SYSTEM STOP!")
        title_text.setStyleSheet("color: #ff4444; font-size: 16px; font-weight: bold;")
        title_layout.addWidget(title_icon)
        title_layout.addWidget(title_text)
        title_layout.addStretch()
        layout.addLayout(title_layout)
        
        # Warning message
        warning_label = QLabel("⚠️ System has stopped due to emergency condition detected!")
        warning_label.setAlignment(Qt.AlignCenter)
        warning_label.setStyleSheet("color: #ffaa00; font-size: 12px;")
        layout.addWidget(warning_label)
        
        # Info message
        info_label = QLabel("🔧 Please check the system and reset robot to continue")
        info_label.setAlignment(Qt.AlignCenter)
        info_label.setStyleSheet("color: #ffffff; font-size: 11px;")
        layout.addWidget(info_label)
        
        # Button layout
        button_layout = QHBoxLayout()
        
        # Reset button
        reset_btn = QPushButton("🔄 RESET ROBOT")
        reset_btn.clicked.connect(self.accept)
        
        # Cancel button
        cancel_btn = QPushButton("❌ CANCEL")
        cancel_btn.setStyleSheet("""
            QPushButton {
                background-color: #666666;
                color: white;
                border: none;
                padding: 12px 24px;
                border-radius: 8px;
                font-weight: bold;
                font-size: 12px;
            }
            QPushButton:hover {
                background-color: #888888;
            }
        """)
        cancel_btn.clicked.connect(self.reject)
        
        button_layout.addWidget(cancel_btn)
        button_layout.addWidget(reset_btn)
        
        layout.addLayout(button_layout)
        
        self.setLayout(layout)
        
        # Add blinking effect
        self.blink_timer = QTimer()
        self.blink_timer.timeout.connect(self.toggle_border_color)
        self.blink_timer.start(500)  # Blink every 500ms
        self.blink_state = True
        
    def toggle_border_color(self):
        """Toggle border color for blinking effect"""
        if self.blink_state:
            border_color = "#ff0000"  # Bright red
        else:
            border_color = "#ff4444"  # Normal red
            
        self.setStyleSheet(f"""
            QDialog {{
                background-color: #2b2b2b;
                border: 3px solid {border_color};
                border-radius: 15px;
            }}
            QLabel {{
                color: #ffffff;
                font-size: 14px;
                font-weight: bold;
            }}
            QPushButton {{
                background-color: #ff4444;
                color: white;
                border: none;
                padding: 12px 24px;
                border-radius: 8px;
                font-weight: bold;
                font-size: 12px;
            }}
            QPushButton:hover {{
                background-color: #ff6666;
            }}
        """)
        
        self.blink_state = not self.blink_state
        
    def closeEvent(self, event):
        """Clean up timer when dialog closes"""
        if hasattr(self, 'blink_timer'):
            self.blink_timer.stop()
        event.accept()

class FrameCaptureThread(QThread):
    """Thread only for getting frames from camera - OPTIMIZED"""
    def __init__(self, camera, frame_queue):
        super().__init__()
        self.camera = camera
        self.frame_queue = frame_queue
        self.running = False
        
    def run(self):
        """Get frames at maximum speed, remove old frames"""
        self.running = True
        print("[FrameCaptureThread] Started - OPTIMIZED MODE")
        
        while self.running and self.camera:
            try:
                ret, frame = self.camera.get_frame()
                if ret and frame is not None:
                    # AGGRESSIVE FRAME DROPPING - chỉ giữ frame mới nhất
                    try:
                        # Xóa TẤT CẢ frame cũ trong queue
                        while not self.frame_queue.empty():
                            try:
                                self.frame_queue.get_nowait()
                            except:
                                break
                        
                        # Đưa frame mới nhất vào
                        self.frame_queue.put_nowait(frame)
                        
                    except:
                        # Queue operations failed, continue
                        pass
                else:
                    # Không có frame, sleep CỰC NGẮN
                    self.msleep(1)
            except Exception as e:
                print(f"[FrameCaptureThread] Error: {e}")
                self.msleep(2)
                
        print("[FrameCaptureThread] Stopped")
        
    def stop(self):
        """Stop thread"""
        self.running = False

class VisionThread(QThread):
    """Thread for vision processing (formerly ImageProcessingThread)"""
    frame_ready = pyqtSignal(np.ndarray)
    opening_ready = pyqtSignal(np.ndarray)
    object_detected = pyqtSignal(dict)
    stats_updated = pyqtSignal(dict)
    arduino_ready_signal = pyqtSignal()
    status_updated = pyqtSignal(int)  # object_id for status update
    emc_detected = pyqtSignal()
    conveyor_status_updated = pyqtSignal(str, float)  # status, speed
    system_status_changed = pyqtSignal(str)  # Emit khi system status thay đổi
    count_updated = pyqtSignal()  # NON-BLOCKING count update signal

    def __init__(self, frame_queue, cmd_queue):
        super().__init__()
        self.frame_queue = frame_queue  # Queue nhận frame từ FrameCaptureThread
        self.cmd_queue = cmd_queue      # Queue gửi lệnh đến ArduinoThread
        self.camera = None
        self.arduino = None
        self.running = False
        self.settings = {}
        self.fps_counter = 0
        self.last_fps_time = time.time()
        # REMOVED sent_objects - no longer tracking sent coordinates
        self.counted_objects = set()  # Thêm thuộc tính để theo dõi đối tượng đã đếm
        self.arduino_ready = False  # FIXED: Bắt đầu False, sẽ được set True bởi ready signal đầu tiên
        self.last_sent_coords = None
        self.last_sent_time = 0
        self.current_robot_position = [90.0, 72.679488, 155.69]  # READY position
        self.is_manual_mode = False
        self.emc_active = False
        self.conveyor_stable = False  # Track conveyor stability
        self.conveyor_speed = 0.0     # Track conveyor speed
        
        # Simplified tracking - removed complex object memory
        self.sent_coordinates = False  # Flag to track if we sent in current cycle
        
        # Retry mechanism for Arduino communication
        self.max_retries = 3
        
        # Track sent commands for status display
        self.sent_commands = []  # List of (cam_x_mm, cam_y_mm, shape_code) tuples
        
        # REMOVED: sent_objects_tracker và sent_coordinates_list - không cần thiết nữa
        
        # SMART TIMING CONTROL - Phase 1 Implementation
        self.RETRY_INTERVAL = 0.5  # Configurable retry interval (seconds)
        self.last_sent_time = 0.0  # Track last command send time
        self.last_sent_coords = None  # Track last sent coordinates for deduplication
        self.command_send_count = 0  # Track command frequency
        self.timing_stats = {
            'commands_sent': 0,
            'commands_filtered': 0,
            'avg_interval': 0.0
        }
        
        # READY signal debounce control - IMPROVED
        self.min_ready_delay = 0.15  # Increased from 0.1 to 0.15s for better debounce
        self.ready_message_received = True  # Initially ready to start
        self.last_ready_time = 0.0  # Track last ready signal time for additional debounce

        # Add system status tracking
        self.system_status = "STOPPED"  # STOPPED, RUNNING, EMERGENCY
        self.show_status_on_frame = False  # Only show in AUTO mode
        self.blink_state = False  # For blinking effect
        self.last_blink_time = time.time()
        
        # CRITICAL OPTIMIZATION: Frame processing control
        self.frame_skip_counter = 0
        self.process_every_n_frames = 1  # Process every frame initially
        self.last_process_time = time.time()
        
        # Arduino communication optimization
        self.arduino_comm_thread = None
        self.arduino_ready_event = threading.Event()
        self.arduino_ready_event.set()  # Initially ready
        
        # Serial message buffer for non-blocking reads
        self.serial_messages = deque(maxlen=50)

        # Constants from Arduino
        self.LINK1 = 116
        self.LINK2 = 135
        self.LINK3 = 160
        self.LINK4 = 70
        self.MICRO_STEP = 200 * 32
        self.TISO = 14.1
        self.HOME_ANGLE_Y = 90
        self.HOME_ANGLE_Z = 180
        self.MAX_SPEED = 10528
        self.MAX_ACCEL = 10528
        self.SPEED_RUN = 10528
        self.overhead_factor = 0.66
        self.FIXED_Z_VALUE = 108

        # Camera settings from xulyanh_done.py
        self.DISPLAY_WIDTH = 702
        self.DISPLAY_HEIGHT = 468
        
        # Pixel to mm conversion ratio from xulyanh_done.py
        self.x_gr = 108.5
        self.y_gr = 72.33
        self.x_pixel = 702
        self.y_pixel = 468
        self.ratio_x = self.x_gr / self.x_pixel
        self.ratio_y = self.y_gr / self.y_pixel
        
        # Area thresholds for contour detection from xulyanh_done.py
        self.min_area = 15000
        self.max_area = 92000
        # Additional area ranges that are valid (from xulyanh_done.py)
        self.area_ranges = [
            (620000, 655000),
            (715000, 755000)
        ]
        
        # Load calibration data
        self.load_calibration_data()
        
        # Load stop icon image
        self.stop_icon = None
        try:
            stop_icon_path = os.path.join(os.path.dirname(__file__), "stop.png")
            self.stop_icon = cv2.imread(stop_icon_path, cv2.IMREAD_UNCHANGED)
            if self.stop_icon is not None:
                # Resize stop icon to appropriate size (64x64 pixels)
                self.stop_icon = cv2.resize(self.stop_icon, (64, 64))
                print(f"[VisionThread] Loaded stop icon: {stop_icon_path}")
            else:
                print(f"[VisionThread] Warning: Could not load stop icon from {stop_icon_path}")
        except Exception as e:
            print(f"[VisionThread] Error loading stop icon: {e}")
            self.stop_icon = None
        
        # Initialize object tracker
        self.object_tracker = ObjectTracker()
    
    def configure_timing_parameters(self, retry_interval=0.5, min_command_interval=0.1):
        """Configure timing parameters for smart control"""
        self.RETRY_INTERVAL = retry_interval
        print(f"[TIMING_CONFIG] Retry interval set to {retry_interval}s")
        
        # Update ArduinoThread timing if it exists
        if hasattr(self, 'parent') and hasattr(self.parent, 'arduino_thread'):
            if self.parent.arduino_thread:
                self.parent.arduino_thread.min_command_interval = min_command_interval
                print(f"[TIMING_CONFIG] Arduino command interval set to {min_command_interval}s")
    
    def get_timing_stats(self):
        """Get current timing statistics"""
        if self.timing_stats['commands_sent'] > 0:
            self.timing_stats['avg_interval'] = (time.time() - self.last_sent_time) / self.timing_stats['commands_sent']
        return self.timing_stats.copy()
    
    def reset_timing_stats(self):
        """Reset timing statistics"""
        self.timing_stats = {
            'commands_sent': 0,
            'commands_filtered': 0,
            'avg_interval': 0.0
        }
        self.command_send_count = 0
        print("[TIMING_STATS] Statistics reset")

    def set_system_status(self, status):
        """Set system status for display on frame"""
        self.system_status = status
        # Emit signal when status changes
        self.system_status_changed.emit(status)
        
    def set_show_status_on_frame(self, show):
        """Control whether to show status on frame"""
        self.show_status_on_frame = show
        
    def draw_system_status(self, frame):
        """Draw system status overlay on frame"""
        if not self.show_status_on_frame:
            return frame
            
        h, w = frame.shape[:2]
        
        # Determine what to display based on system status
        if self.system_status == "EMERGENCY":
            # Blinking effect for emergency
            current_time = time.time()
            if current_time - self.last_blink_time > 0.5:  # Blink every 0.5 seconds
                self.blink_state = not self.blink_state
                self.last_blink_time = current_time
                
            if self.blink_state:
                # Draw emergency text in center (keep original emergency display)
                status_text = "HE THONG DUNG KHAN CAP"
                text_color = (0, 0, 255)  # Red
                bg_color = (0, 0, 255, 100)  # Red with alpha
                border_color = (0, 0, 255)  # Red
                
                # Create overlay
                overlay = frame.copy()
                
                font = cv2.FONT_HERSHEY_SIMPLEX
                font_scale = 1.2
                thickness = 2
                
                text_size = cv2.getTextSize(status_text, font, font_scale, thickness)[0]
                
                # Center position
                text_x = (w - text_size[0]) // 2
                text_y = (h + text_size[1]) // 2
                
                # Background rectangle
                padding = 20
                rect_x1 = text_x - padding
                rect_y1 = text_y - text_size[1] - padding
                rect_x2 = text_x + text_size[0] + padding
                rect_y2 = text_y + padding
                
                # Draw semi-transparent background
                cv2.rectangle(overlay, (rect_x1, rect_y1), (rect_x2, rect_y2), 
                             (bg_color[2], bg_color[1], bg_color[0]), -1)
                
                # Draw border
                cv2.rectangle(overlay, (rect_x1, rect_y1), (rect_x2, rect_y2), 
                             (border_color[2], border_color[1], border_color[0]), 3)
                
                # Blend overlay with original frame
                alpha = 0.7
                frame = cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0)
                
                # Draw text
                cv2.putText(frame, status_text, (text_x, text_y), 
                           font, font_scale, text_color, thickness, cv2.LINE_AA)
            
            return frame
                
        elif self.system_status == "STOPPED":
            # Show stop icon in top-right corner with blinking effect
            if self.stop_icon is not None:
                current_time = time.time()
                if current_time - self.last_blink_time > 0.8:  # Slower blink for stopped
                    self.blink_state = not self.blink_state
                    self.last_blink_time = current_time
                    
                if self.blink_state:
                    # Position stop icon in top-right corner
                    icon_h, icon_w = self.stop_icon.shape[:2]
                    margin = 20  # Distance from edge
                    
                    # Calculate position (top-right corner)
                    icon_x = w - icon_w - margin
                    icon_y = margin
                    
                    # Ensure icon fits within frame bounds
                    if icon_x >= 0 and icon_y >= 0 and (icon_x + icon_w) <= w and (icon_y + icon_h) <= h:
                        # Handle both RGBA and RGB images - KEEP ORIGINAL COLORS
                        if len(self.stop_icon.shape) == 3 and self.stop_icon.shape[2] == 4:
                            # RGBA image - blend with alpha channel (keep original BGR order)
                            icon_bgr = self.stop_icon[:, :, :3]  # Keep BGR order as loaded by cv2.imread
                            alpha_channel = self.stop_icon[:, :, 3] / 255.0
                            
                            # Create alpha mask
                            for c in range(3):
                                frame[icon_y:icon_y+icon_h, icon_x:icon_x+icon_w, c] = (
                                    alpha_channel * icon_bgr[:, :, c] + 
                                    (1 - alpha_channel) * frame[icon_y:icon_y+icon_h, icon_x:icon_x+icon_w, c]
                                )
                        else:
                            # RGB image - keep original BGR order (cv2.imread loads as BGR)
                            if len(self.stop_icon.shape) == 3:
                                # No color conversion - keep original BGR order from cv2.imread
                                frame[icon_y:icon_y+icon_h, icon_x:icon_x+icon_w] = self.stop_icon
                            else:
                                # Grayscale - convert to BGR
                                icon_bgr = cv2.cvtColor(self.stop_icon, cv2.COLOR_GRAY2BGR)
                                frame[icon_y:icon_y+icon_h, icon_x:icon_x+icon_w] = icon_bgr
            
            return frame
                
        elif self.system_status == "RUNNING":
            # Don't show anything for RUNNING state
            return frame
        else:
            return frame

    def load_calibration_data(self):
        """Load theta factor calibration data"""
        try:
            calib_path = os.path.join(os.path.dirname(__file__), "theta_factor.json")
            with open(calib_path, "r", encoding="utf8") as f:
                self.CALIB_DATA = json.load(f)
        except (FileNotFoundError, json.JSONDecodeError):
            self.CALIB_DATA = []
            print("Cannot find theta_factor.json - using default overhead_factor.")

    def set_camera(self, camera):
        self.camera = camera

    def set_arduino(self, arduino):
        self.arduino = arduino
        
    def set_parent(self, parent):
        """Set reference to parent UI object"""
        self.parent = parent

    def set_settings(self, settings):
        self.settings = settings
        # Update camera settings if provided
        if 'display_width' in settings:
            self.DISPLAY_WIDTH = settings['display_width']
        if 'display_height' in settings:
            self.DISPLAY_HEIGHT = settings['display_height']
        if 'x_gr' in settings:
            self.x_gr = settings['x_gr']
        if 'y_gr' in settings:
            self.y_gr = settings['y_gr']
        if 'x_pixel' in settings:
            self.x_pixel = settings['x_pixel']
        if 'y_pixel' in settings:
            self.y_pixel = settings['y_pixel']
        
        # Update area thresholds from settings
        if 'min_area' in settings:
            self.min_area = settings['min_area']
            # print(f"[DEBUG] Updated min_area to: {self.min_area}")
        if 'max_area' in settings:
            self.max_area = settings['max_area']
            # print(f"[DEBUG] Updated max_area to: {self.max_area}")
        
        # Recalculate ratios
        self.ratio_x = self.x_gr / self.x_pixel
        self.ratio_y = self.y_gr / self.y_pixel

    def set_manual_mode(self, is_manual):
        self.is_manual_mode = is_manual

    def clear_sent_objects(self):
        """Clear sent objects tracking - Using object_tracker"""
        if hasattr(self, 'object_tracker'):
            self.object_tracker.reset()
        if hasattr(self, 'sent_commands'):
            self.sent_commands.clear()
        print("[SENT_TRACKER] Cleared object tracker and sent commands")

    def reset_emc(self):
        self.emc_active = False
        
    def debug_log_state(self):
        """Log the current state of tracking variables for debugging"""
        print("\n=== DEBUG STATE ===")
        print(f"arduino_ready: {self.arduino_ready}")
        print(f"sent_coordinates: {self.sent_coordinates}")
        print(f"conveyor_stable: {self.conveyor_stable}")
        print(f"system_status: {self.system_status}")
        print("=================\n")
    
    def send_and_update(self, obj):
        """Wrapper function để gửi dữ liệu và cập nhật trạng thái - TÁCH BIỆT hoàn toàn"""
        try:
            # Tính toán inverse kinematics
            theta1, theta2, theta3 = self.invk_Parallelogram(obj.robot_x, obj.robot_y, obj.robot_z)
            
            if not (0 <= theta1 <= 180 and 0 <= theta2 <= 180 and 0 <= theta3 <= 180):
                print(f"[SEND_UPDATE] Invalid angles for object {obj.id}: theta1={theta1:.2f}, theta2={theta2:.2f}, theta3={theta3:.2f}")
                return False
            
            # Tính thời gian dự đoán
            predicted_time = self.Time_run_to_position(theta1, theta2, theta3)
            
            # Gửi dữ liệu đến Arduino
            success = self.arduino.send_theta_data(theta1, theta2, theta3, obj.shape_code, predicted_time)
            
            if success:
                # Cập nhật trạng thái trong object_tracker NGAY LẬP TỨC
                self.object_tracker.mark_as_sent(obj.id)
                
                # Emit signal với object_id để UI cập nhật
                self.status_updated.emit(obj.id)
                
                # Cập nhật vị trí robot hiện tại
                self.current_robot_position = [theta1, theta2, theta3]
                self.arduino_ready = False
                self.arduino_ready_event.clear()  # Clear event for next cycle
                self.sent_coordinates = True
                self.ready_message_received = False  # Reset ready message flag
                self.last_sent_time = time.time()  # Record send time for debounce
                
                # LOẠI BỎ: Bộ đếm trong send_and_update để tránh trùng lặp
                # Bộ đếm chỉ được cập nhật ở một nơi duy nhất (logic gửi chính)
                
                print(f"[SEND_UPDATE] ✅ Object {obj.id} sent successfully: ({obj.cam_x_mm:.1f}, {obj.cam_y_mm:.1f}) Shape:{obj.shape_code}")
                return True
            else:
                print(f"[SEND_UPDATE] ❌ Failed to send object {obj.id}")
                return False
                
        except Exception as e:
            print(f"[SEND_UPDATE] Error sending object {obj.id}: {e}")
            return False

    def send_with_retry(self, theta1, theta2, theta3, shape, predicted_time, coord_key=None):
        """Send data to Arduino with retry mechanism - DEPRECATED, use send_and_update instead"""
        for attempt in range(self.max_retries):
            try:
                success = self.arduino.send_theta_data(theta1, theta2, theta3, shape, predicted_time)
                if success:
                    # Chỉ emit signal cập nhật trạng thái sau khi gửi thành công
                    if coord_key is not None:
                        self.status_updated.emit(coord_key)
                    return True
                else:
                    print(f"Arduino send attempt {attempt + 1} failed")
            except Exception as e:
                print(f"Arduino send attempt {attempt + 1} error: {e}")
            
            if attempt < self.max_retries - 1:
                time.sleep(0.1)  # Short delay before retry
        
        print(f"Arduino send failed after {self.max_retries} attempts")
        return False

    def is_regular_hexagon(self, pts, side_tol=0.25, angle_tol=15):
        """
        Kiểm tra 6 điểm có tạo thành lục giác đều hay không.
        - side_tol: sai số tương đối chiều dài cạnh (default ±25%)
        - angle_tol: sai số cho góc ≈120° (default ±15°)
        """
        if len(pts) != 6 or not cv2.isContourConvex(pts.reshape(-1, 1, 2)):
            return False
        sides = [np.linalg.norm(pts[i] - pts[(i+1) % 6]) for i in range(6)]
        mean_side = np.mean(sides)
        if any(abs(s - mean_side) / mean_side > side_tol for s in sides):
            return False
        def _angle(p_prev, p, p_next):
            v1 = p_prev - p
            v2 = p_next - p
            cosang = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2))
            return np.degrees(np.arccos(np.clip(cosang, -1.0, 1.0)))
        angles = [_angle(pts[i-1], pts[i], pts[(i+1) % 6]) for i in range(6)]
        if not any(abs(a - 120) <= angle_tol for a in angles):
            return False
        return True

    def detect_shape(self, contour,
                     hex_eps_factor=0.02,
                     hex_side_tol=0.25,
                     hex_angle_tol=15,
                     square_tol=0.15,
                     circ_thresh=0.89,
                     radial_tol=0.14):
        peri = cv2.arcLength(contour, True)
        area = cv2.contourArea(contour)

        # 1) Check hexagon
        approx_hex = cv2.approxPolyDP(contour, hex_eps_factor * peri, True)
        v = len(approx_hex)
        pts = approx_hex.reshape(-1, 2)
        # ← use self.is_regular_hexagon here!
        if v == 6 and self.is_regular_hexagon(pts,
                                              side_tol=hex_side_tol,
                                              angle_tol=hex_angle_tol):
            return 3

        # 2) Check square
        approx_sq = cv2.approxPolyDP(contour, 0.01 * peri, True)
        if len(approx_sq) == 4:
            rect = cv2.minAreaRect(contour)
            box = cv2.boxPoints(rect).astype(int)
            if abs(area / cv2.contourArea(box) - 1) < square_tol:
                return 1

        # 3) Check circle
        (cx, cy), r = cv2.minEnclosingCircle(contour)
        circ = area / (np.pi * r * r) if r > 0 else 0

        if circ > circ_thresh and len(contour) > 8:
            pts2 = contour.reshape(-1, 2)
            dists = np.linalg.norm(pts2 - np.array([cx, cy]), axis=1)
            radial_error = np.max(np.abs(dists - r)) / r
            if radial_error < radial_tol:
                return 2

        # Unknown
        return 0

    def deg_to_step(self, deg):
        return deg / 360.0 * self.MICRO_STEP * self.TISO

    def invk_Parallelogram(self, x, y, z):
        """Inverse kinematics"""
        l1, l2, l3, l4 = self.LINK1, self.LINK2, self.LINK3, self.LINK4
        d = 29

        a = sqrt(x * x + y * y) - l4
        b = z + d - l1

        theta3_rad = acos((l2 * l2 + l3 * l3 - a * a - b * b) / (2 * l2 * l3))
        r = sqrt((l2 - l3 * cos(theta3_rad)) * (l2 - l3 * cos(theta3_rad)) + 
                 (l3 * sin(theta3_rad)) * (l3 * sin(theta3_rad)))

        theta1 = atan2(y, x) * 180.0 / pi
        theta2 = (acos(-b / r) - atan2((l2 - l3 * cos(theta3_rad)) / r, 
                                       l3 * sin(theta3_rad) / r)) * 180.0 / pi
        theta3 = theta3_rad * 180.0 / pi + theta2

        return theta1, theta2, theta3

    def compute_travel_time(self, current_pos, target_pos, max_speed, acceleration):
        """Tính thời gian di chuyển"""
        distance = abs(target_pos - current_pos)
        if distance == 0:
            return 0.0
        if max_speed <= 0 or acceleration <= 0:
            return 0.0

        accel_distance = (max_speed * max_speed) / (2.0 * acceleration)
        if distance <= 2 * accel_distance:
            peak_speed = sqrt(distance * acceleration)
            total_time = 2.0 * (peak_speed / acceleration)
        else:
            accel_time = max_speed / acceleration
            const_distance = distance - 2 * accel_distance
            const_time = const_distance / max_speed
            total_time = accel_time + const_time + accel_time

        return total_time

    def query_factor_weighted(self, theta1, theta2, theta3, default_factor, k=4):
        """Query overhead factor từ calibration data"""
        if not self.CALIB_DATA or len(self.CALIB_DATA) < k:
            return default_factor

        distances = []
        for rec in self.CALIB_DATA:
            dist = sqrt((rec[0] - theta1) ** 2 + (rec[1] - theta2) ** 2 + (rec[2] - theta3) ** 2)
            if dist == 0:
                return rec[3]
            distances.append((dist, rec[3]))

        distances.sort(key=lambda x: x[0])
        k_nearest = distances[:k]

        weights = []
        for dist, factor in k_nearest:
            weight = 1.0 / (dist ** 2)
            weights.append(weight)

        total_weight = sum(weights)
        weights = [w / total_weight for w in weights]

        weighted_factor = sum(w * k_nearest[i][1] for i, w in enumerate(weights))
        return weighted_factor

    def adjust_coordinates(self, cam_x_mm, cam_y_mm):
        """Điều chỉnh tọa độ camera để gửi đến Arduino - tách biệt khỏi TrackedObject"""
        cam_x_send = cam_x_mm
        cam_y_send = cam_y_mm

        if cam_x_mm < 21:
            cam_x_send = cam_x_mm - 9.0
            cam_y_send = cam_y_mm - 6.5
        elif 21 < cam_x_mm < 28:
            cam_x_send = cam_x_mm - 9.0 
            cam_y_send = cam_y_mm + 1.5
        elif 28 < cam_x_mm < 30:
            cam_x_send = cam_x_mm - 9.0 
            cam_y_send = cam_y_mm + 1.0
        elif 30 < cam_x_mm < 38:
            cam_x_send = cam_x_mm - 10.5
            cam_y_send = cam_y_mm + 3.5
        elif 38 < cam_x_mm < 41:
            cam_x_send = cam_x_mm - 10.5
            cam_y_send = cam_y_mm + 4.0
        elif 41 < cam_x_mm < 45:
            cam_x_send = cam_x_mm - 1.0 
            cam_y_send = cam_y_mm - 4.0
        elif 45 < cam_x_mm < 50:
            cam_x_send = cam_x_mm - 0.0 
            cam_y_send = cam_y_mm - 4.0
        elif 50 < cam_x_mm < 60:
            cam_x_send = cam_x_mm + 0.5
            cam_y_send = cam_y_mm + 1.0
        elif 60 < cam_x_mm < 70:
            cam_x_send = cam_x_mm + 1.0
            cam_y_send = cam_y_mm + 0.0
        elif 70 < cam_x_mm < 80:
            cam_x_send = cam_x_mm + 0.5
            cam_y_send = cam_y_mm + 1.0
        elif cam_x_mm > 80:
            cam_x_send = cam_x_mm + 1.0
            cam_y_send = cam_y_mm + 2.5

        return cam_x_send, cam_y_send

    def Time_run_to_position(self, target_theta1, target_theta2, target_theta3):
        """Tính thời gian dự đoán"""
        target_x_steps = self.deg_to_step(target_theta1)
        target_y_steps = self.deg_to_step(target_theta2)
        target_z_steps = self.deg_to_step(target_theta3)

        current_x_steps = self.deg_to_step(self.current_robot_position[0])
        current_y_steps = self.deg_to_step(self.current_robot_position[1])
        current_z_steps = self.deg_to_step(self.current_robot_position[2])

        y_1 = self.deg_to_step(self.HOME_ANGLE_Y)
        z_1 = self.deg_to_step(self.HOME_ANGLE_Z)

        target_pos_x = target_x_steps
        target_pos_y = -(y_1 - target_y_steps)
        target_pos_z = z_1 - target_z_steps

        current_pos_x = current_x_steps
        current_pos_y = -(y_1 - current_y_steps)
        current_pos_z = z_1 - current_z_steps

        time_x = self.compute_travel_time(current_pos_x, target_pos_x, self.SPEED_RUN, self.MAX_ACCEL)
        time_y = self.compute_travel_time(current_pos_y, target_pos_y, self.SPEED_RUN, self.MAX_ACCEL)
        time_z = self.compute_travel_time(current_pos_z, target_pos_z, self.SPEED_RUN, self.MAX_ACCEL)

        max_time = max(time_x, time_y, time_z)
        factor = self.query_factor_weighted(target_theta1, target_theta2, target_theta3, self.overhead_factor)
        estimated_overhead = max_time * factor
        predicted_time = max_time - estimated_overhead - 0.003  # Changed from +0.005 to -0.003 to match xulyanh_done.py

        return max(predicted_time, 0)

    def start_arduino_comm_thread(self):
        """Khởi động thread riêng cho Arduino communication"""
        if self.arduino_comm_thread is None or not self.arduino_comm_thread.is_alive():
            self.arduino_comm_thread = threading.Thread(
                target=self._arduino_comm_worker, 
                daemon=True
            )
            self.arduino_comm_thread.start()
            print("[VisionThread] Arduino communication thread started")
    
    def _arduino_comm_worker(self):
        """Worker thread cho Arduino communication - NON-BLOCKING"""
        while self.running:
            try:
                # Non-blocking serial read
                if self.arduino and self.arduino.ser and self.arduino.ser.in_waiting > 0:
                    try:
                        message = self.arduino.ser.readline().decode('utf-8', errors='ignore').strip()
                        if message:
                            self.serial_messages.append(message)
                            
                            # Process critical messages immediately - REMOVED generic READY/DONE handling
                            # Only specific ready keywords are processed in main message loop
                            if "BUSY" in message or "MOVING" in message:
                                self.arduino_ready_event.clear()
                                
                    except Exception as e:
                        print(f"Serial read error: {e}")
                
                # Very short sleep to maintain responsiveness
                time.sleep(0.001)
                
            except Exception as e:
                print(f"Arduino comm worker error: {e}")
                time.sleep(0.01)

    def run(self):
        """Main loop của VisionThread - ULTRA OPTIMIZED"""
        self.running = True
        frame_count = 0
        process_count = 0
        start_time = time.time()
        print("[VisionThread] Started running - ULTRA OPTIMIZED MODE")
        
        # Start Arduino communication thread
        self.start_arduino_comm_thread()
        
        while self.running:
            current_time = time.time()
            
            # Lấy frame từ frame_queue - ULTRA FAST
            try:
                # Timeout CỰC NGẮN để không block
                frame = self.frame_queue.get(timeout=0.002)  # Giảm từ 0.01 xuống 0.002
                frame_count += 1
                
                # FRAME SKIPPING for performance
                self.frame_skip_counter += 1
                
                # Adaptive frame processing based on queue size
                queue_size = self.frame_queue.qsize()
                if queue_size > 1:
                    # Queue đang đầy, skip nhiều frame hơn
                    self.process_every_n_frames = 3
                elif queue_size > 0:
                    self.process_every_n_frames = 2
                else:
                    self.process_every_n_frames = 1
                
                # Skip frame processing if needed
                if self.frame_skip_counter % self.process_every_n_frames != 0:
                    # Emit frame ngay mà không xử lý
                    self.frame_ready.emit(frame)
                    continue
                
                process_count += 1
                
            except:
                # Queue empty, continue immediately
                self.msleep(1)  # Giảm từ 5ms xuống 1ms
                continue
            # Process Arduino messages from buffer (non-blocking)
            while self.serial_messages:
                try:
                    message = self.serial_messages.popleft()
                    
                    # Update system status based on messages
                    if "HE THONG DANG CHAY" in message:
                        self.system_status = "RUNNING"
                        self.show_status_on_frame = False
                        self.system_status_changed.emit("RUNNING")
                    elif "HE THONG DANG STOP" in message:
                        self.system_status = "STOPPED"
                        self.show_status_on_frame = True
                        self.system_status_changed.emit("STOPPED")
                    elif "HE THONG DUNG KHAN CAP" in message or "EMERGENCY" in message:
                        self.system_status = "EMERGENCY"
                        self.show_status_on_frame = True
                        self.system_status_changed.emit("EMERGENCY")
                    
                    # Conveyor status - IMPROVED HANDLING
                    elif "CONV_UNSTABLE" in message:
                        self.conveyor_stable = False
                        # Extract speed if available
                        if ":" in message:
                            try:
                                speed_str = message.split(":")[1].strip()
                                self.conveyor_speed = float(speed_str)
                            except:
                                self.conveyor_speed = 0.0
                        print(f"[WARNING] Bang tai KHONG ON DINH! Speed: {self.conveyor_speed}")
                        # Emit conveyor status update
                        self.conveyor_status_updated.emit("UNSTABLE", self.conveyor_speed)
                    elif "CONV_STABLE" in message and "CONV_UNSTABLE" not in message:
                        self.conveyor_stable = True
                        print(f"[INFO] Bang tai da ON DINH tro lai")
                        # Emit conveyor status update
                        self.conveyor_status_updated.emit("STABLE", self.conveyor_speed)
                    # Handle conveyor speed updates
                    elif "Conveyor Speed:" in message:
                        try:
                            speed_str = message.split("Conveyor Speed:")[1].split("mm/s")[0].strip()
                            self.conveyor_speed = float(speed_str)
                            status = "STABLE" if self.conveyor_stable else "UNSTABLE"
                            self.conveyor_status_updated.emit(status, self.conveyor_speed)
                            print(f"[INFO] Conveyor speed updated: {self.conveyor_speed} mm/s")
                        except:
                            pass
                    
                    # Arduino ready signal - FIXED: Chỉ nhận tín hiệu READY chính xác, loại bỏ "gửi sớm"
                    msg_lower = message.lower()
                    # GIẢI PHÁP 1: Thu hẹp ready_keywords - chỉ giữ các cụm từ chính xác
                    ready_keywords = ("san sang toa do tiep theo", "ready_for_next_coord")
                    # Đã loại bỏ "ready" và "done" chung chung để tránh false positive
                    
                    if any(k in msg_lower for k in ready_keywords):
                        current_time = time.time()
                        time_since_send = current_time - self.last_sent_time
                        time_since_last_ready = current_time - self.last_ready_time
                        
                        # GIẢI PHÁP 2: Thêm lớp xác minh trạng thái nghiêm ngặt - FIXED DEADLOCK
                        # CHỈ coi là ready khi:
                        # 1. HOẶC chưa gửi lần nào (last_sent_time == 0) - cho phép khởi tạo
                        # 2. HOẶC đã gửi và đủ thời gian debounce (sent_coordinates == True)
                        # 3. Arduino chưa ready (tránh duplicate)
                        # 4. GIẢI PHÁP 3: Debounce thời gian nghiêm ngặt (≥ min_ready_delay)
                        # 5. GIẢI PHÁP 3b: Thêm debounce giữa các ready signal (tránh spam)
                        
                        # Điều kiện chấp nhận ready signal
                        is_initial_state = (self.last_sent_time == 0)  # Chưa gửi lần nào
                        is_after_send = (self.sent_coordinates and time_since_send >= self.min_ready_delay)
                        
                        if ((is_initial_state or is_after_send) and 
                            not self.arduino_ready and 
                            time_since_last_ready >= 0.05):  # Minimum 50ms between ready signals
                            
                            self.arduino_ready = True
                            self.arduino_ready_event.set()  # Set event for next cycle
                            self.sent_coordinates = False  # Reset flag for next cycle
                            self.ready_message_received = True  # Mark ready message received
                            self.last_ready_time = current_time  # Update last ready time
                            # RESET POSITION: Reset position to READY position when Arduino is ready
                            self.current_robot_position = [90.0, 72.679488, 155.69]  # READY position
                            self.arduino_ready_signal.emit()
                            print(f"[READY_SIGNAL] ✅ Arduino ready confirmed after {time_since_send:.3f}s")
                        else:
                            # IMPROVED: Detailed rejection reason for debugging - FIXED LOGIC
                            reason = []
                            is_initial_state = (self.last_sent_time == 0)
                            is_after_send = (self.sent_coordinates and time_since_send >= self.min_ready_delay)
                            
                            if not is_initial_state and not self.sent_coordinates:
                                reason.append("no_coords_sent")
                            if not is_initial_state and self.sent_coordinates and time_since_send < self.min_ready_delay:
                                reason.append(f"too_soon({time_since_send:.3f}s<{self.min_ready_delay}s)")
                            if self.arduino_ready:
                                reason.append("already_ready")
                            if time_since_last_ready < 0.05:
                                reason.append(f"ready_spam({time_since_last_ready:.3f}s<0.05s)")
                            
                            if not reason:  # If no specific reason
                                reason.append("unknown_condition")
                                
                            print(f"[READY_SIGNAL] Ignored ready signal: {', '.join(reason)} - Message: '{message.strip()}'")
                    # Smart logging: Removed spam print - handled by on_arduino_ready()
                    
                    # EMC detection
                    elif "EMC_ACTIVE" in message and not self.emc_active:
                            self.emc_active = True
                            self.system_status = "EMERGENCY"
                            self.emc_detected.emit()
                            
                except Exception as e:
                    print(f"Error reading serial: {e}")

            if self.emc_active:
                self.msleep(100)
                continue

            if self.is_manual_mode:
                # Manual mode - no camera processing
                self.msleep(33)
                continue

            # AUTO mode processing - frame đã được lấy ở trên

            # Xử lý ảnh
            display_width = self.settings.get('display_width', self.DISPLAY_WIDTH)
            display_height = self.settings.get('display_height', self.DISPLAY_HEIGHT)
            frame = cv2.resize(frame, (display_width, display_height))

            threshold_value = self.settings.get('threshold', 100)  # Changed from 85 to 100 to match xulyanh_done.py
            _, bw = cv2.threshold(frame, threshold_value, 255, cv2.THRESH_BINARY)

            kernel_size = self.settings.get('kernel_size', 7)
            kernel = np.ones((kernel_size, kernel_size), np.uint8)
            opening = cv2.morphologyEx(bw, cv2.MORPH_OPEN, kernel)

            # Tìm contours
            contours, _ = cv2.findContours(opening, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
            frame_color = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

            object_count = 0
            detected_objects = []
            
            show_info = self.settings.get('show_info_on_frame', True)

            # Update object tracker with current detections
            current_objects = []
            
            # Xử lý các đối tượng
            for i, c in enumerate(contours):
                area = cv2.contourArea(c)

               # Kiểm tra điều kiện diện tích - KHÔI PHỤC ĐIỀU KIỆN CHÍNH XÁC
                if not ((self.min_area <= area <= self.max_area)) :

                    continue
                                # Only draw contours if show_info is True
                if show_info:
                    cv2.drawContours(frame_color, contours, i, (0, 0, 255), 1)

                # Tính tọa độ trước để kiểm tra vùng pick
                sz = len(c) 
                data_pts = np.empty((sz, 2), dtype=np.float64)
                for j in range(data_pts.shape[0]):
                    data_pts[j, 0] = c[j, 0, 0]
                    data_pts[j, 1] = c[j, 0, 1]

                mean = np.empty((0))
                mean, eigenvectors, eigenvalues = cv2.PCACompute2(data_pts, mean)
                cntr = (int(mean[0, 0]), int(mean[0, 1]))
                
                # Tính tọa độ camera mm
                x_gr = self.settings.get('x_gr', self.x_gr)
                y_gr = self.settings.get('y_gr', self.y_gr)
                x_pixel = self.settings.get('x_pixel', self.x_pixel)
                y_pixel = self.settings.get('y_pixel', self.y_pixel)

                ratio_x = x_gr / x_pixel
                ratio_y = y_gr / y_pixel

                cam_x_mm = cntr[0] * ratio_x
                cam_y_mm = cntr[1] * ratio_y
                
                


                # Detect shape
                shape = self.detect_shape(c)
                shape_text = {0: "Unknown", 1: "Square", 2: "Circle", 3: "Hexagon"}.get(shape, "Unknown")
                
                cam_x_send = cam_x_mm
                cam_y_send = cam_y_mm

                # FIXED: Sử dụng logic điều chỉnh tọa độ CHÍNH XÁC từ xulyanh_done.py
                if cam_x_mm < 21:
                    cam_x_send = cam_x_mm - 9.0
                    cam_y_send = cam_y_mm - 5.0
                elif 21 < cam_x_mm < 28:
                    cam_x_send = cam_x_mm - 9.0 
                    cam_y_send = cam_y_mm + 2.5
                elif 28 < cam_x_mm < 30:
                    cam_x_send = cam_x_mm - 9.0 
                    cam_y_send = cam_y_mm + 2.0
                elif 30 < cam_x_mm < 38:
                    cam_x_send = cam_x_mm - 10.5
                    cam_y_send = cam_y_mm + 3.5
                elif 38 < cam_x_mm < 41:
                    cam_x_send = cam_x_mm - 11.0
                    cam_y_send = cam_y_mm + 4.0
                elif 41 < cam_x_mm < 45:
                    cam_x_send = cam_x_mm - 1.0
                    cam_y_send = cam_y_mm - 5.0 
                elif 45 < cam_x_mm < 50:
                    cam_x_send = cam_x_mm - 0.0 
                    cam_y_send = cam_y_mm - 4.0
                elif 50 < cam_x_mm < 60:
                    cam_x_send = cam_x_mm + 0.5
                    cam_y_send = cam_y_mm - 1.5
                elif 60 < cam_x_mm < 70:
                    cam_x_send = cam_x_mm + 1.0
                    cam_y_send = cam_y_mm - 1.0
                elif 70 < cam_x_mm < 80:
                    cam_x_send = cam_x_mm + 0.5
                    cam_y_send = cam_y_mm + 0.0
                elif cam_x_mm > 80:
                    cam_x_send = cam_x_mm + 0.5
                    cam_y_send = cam_y_mm + 2.0

                robot_x = 66.6 - cam_y_send
                robot_y = 305.5 - cam_x_send
                robot_z = self.FIXED_Z_VALUE

                # Đơn giản hóa logic kiểm tra đối tượng đã gửi
                # Vẫn giữ lại coord_key để dùng cho việc đếm thống kê
                coord_key = f"{robot_x:.1f},{robot_y:.1f},{shape}"
                
                # Đơn giản hóa kiểm tra đối tượng đã gửi
                # Kiểm tra nếu đối tượng nằm trong vùng có thể gắp (cam_y_mm < 42)
                # REMOVED sent_objects - now always treat as not sent for AUTO mode logic
                is_sent = False  # Always False since we removed sent_objects tracking

                # Vẽ thông tin lên frame chỉ khi show_info là True
                if show_info:
                    h, w = frame_color.shape[:2]
                    cv2.line(frame_color, (0, cntr[1]), (w, cntr[1]), (0, 165, 255), 1)
                    cv2.line(frame_color, (cntr[0], 0), (cntr[0], h), (0, 255, 0), 1)
                    
                    # Set circle color based on status
                    if shape == 0:
                        circle_color = (0, 0, 255)  # Red for unidentified
                    elif is_sent:
                        circle_color = (0, 255, 0)  # Green for sent
                    else:
                        circle_color = (0, 255, 255)  # Yellow for new
                        
                    cv2.circle(frame_color, cntr, 5, circle_color, -1)

                    # Set text color based on status
                    if shape == 0:
                        color = (0, 0, 255)  # Red for unidentified
                        status_text = "UNKNOWN"
                    elif is_sent:
                        color = (0, 255, 0)  # Green for sent
                        status_text = "SENT"
                    else:
                        color = (0, 255, 255)  # Yellow for new
                        status_text = "NEW"
                        
                    cv2.putText(frame_color, f"Cam X: {cam_x_mm:.2f}", (cntr[0] + 10, cntr[1] - 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
                    cv2.putText(frame_color, f"Cam Y: {cam_y_mm:.2f}", (cntr[0] + 10, cntr[1] - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
                    cv2.putText(frame_color, f"Robot X: {robot_x:.2f}", (cntr[0] + 10, cntr[1] + 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
                    cv2.putText(frame_color, f"Robot Y: {robot_y:.2f}", (cntr[0] + 10, cntr[1] + 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 165, 255), 1)
                    cv2.putText(frame_color, f"Area: {area:.0f}", (cntr[0] + 10, cntr[1] + 50),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1)
                    cv2.putText(frame_color, status_text, (cntr[0] + 10, cntr[1] + 70),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)

                # Create dict for object tracker update
                obj_dict = {
                    'cam_x_mm': cam_x_mm,
                    'cam_y_mm': cam_y_mm,
                    'shape': shape,
                    'shape_text': shape_text,
                    'robot_x': robot_x,
                    'robot_y': robot_y,
                    'robot_z': robot_z
                }
                current_objects.append(obj_dict)
        
                # Lưu thông tin đối tượng
                obj_info = {
                    'id': object_count + 1,  # Tạm thời sử dụng ID này, sẽ cập nhật sau
                    'cam_x': cam_x_mm,
                    'cam_y': cam_y_mm,
                    'robot_x': robot_x,
                    'robot_y': robot_y,
                    'robot_z': robot_z,
                    'area': area,
                    'shape': shape,
                    'shape_text': shape_text,
                    'is_sent': is_sent,
                    'coord_key': coord_key
                }
                
                # REMOVED: Logic gửi Arduino cũ - đã chuyển sang sử dụng object_tracker
                
                # Add object to detected objects list
                detected_objects.append(obj_info)
                object_count += 1

            # REMOVED: ULTRA FAST Arduino communication - đã thay thế bằng object_tracker logic

            # TÁCH BIỆT: Update object tracker
            tracked_objects = self.object_tracker.update(current_objects)
            
            # LOGIC MỚI: Gửi objects chỉ khi Arduino thực sự sẵn sàng
            if (self.arduino and self.settings.get('arduino_enabled', False) and 
                self.arduino_ready and not self.sent_coordinates and 
                self.ready_message_received and  # Đã nhận được ready message
                self.conveyor_stable and self.system_status == "RUNNING"):
                
                # Lấy danh sách objects có thể gửi từ tracker
                trackable_objects = self.object_tracker.get_trackable_objects()
                
                if trackable_objects:
                    # Chọn object đầu tiên để gửi (FIFO)
                    obj_to_send = trackable_objects[0]
                    
                    # ANTI-DUPLICATE: Kiểm tra object đã được gửi chưa
                    if obj_to_send.status == "Sent":
                        print(f"[DUPLICATE_PROTECTION] Object ID {obj_to_send.id} đã được gửi rồi - bỏ qua")
                        continue
                    
                    # Khởi tạo success = False
                    success = False
                    
                    # FIXED: Bảo hiểm thêm - kiểm tra object còn trong frame hiện tại
                    in_current_frame = any(
                        abs(o['cam_x_mm'] - obj_to_send.cam_x_mm) < 1.0 and
                        abs(o['cam_y_mm'] - obj_to_send.cam_y_mm) < 5.0
                        for o in current_objects
                    )
                    
                    if not in_current_frame:
                        print(f"[SKIP] Object ID {obj_to_send.id} không còn trong frame - bỏ qua gửi")
                        self.object_tracker.mark_as_lost(obj_to_send.id)
                        success = False  # Đảm bảo success = False khi không gửi
                    else:
                        print(f"[SENDING] Processing object ID {obj_to_send.id} - Status: {obj_to_send.status}")
                        # Sử dụng hàm send_and_update mới
                        success = self.send_and_update(obj_to_send)
                    
                    # CHỈ đếm khi thực sự gửi thành công
                    if success:
                        # ANTI-DUPLICATE: Kiểm tra xem object đã được đếm chưa
                        if hasattr(self, 'parent') and self.parent:
                            # Tạo unique key để kiểm tra duplicate
                            object_key = f"{obj_to_send.id}_{obj_to_send.shape_code}_{obj_to_send.cam_x_mm:.1f}_{obj_to_send.cam_y_mm:.1f}"
                            
                            # Khởi tạo counted_objects set nếu chưa có
                            if not hasattr(self.parent, 'counted_objects_set'):
                                self.parent.counted_objects_set = set()
                            
                            # Chỉ đếm nếu object chưa được đếm trước đó
                            if object_key not in self.parent.counted_objects_set:
                                # Debug logging để theo dõi duplicate counting
                                old_total = self.parent.total_sent_count
                                
                                if obj_to_send.shape_code == 1:  # Vuông
                                    self.parent.square_sent_count += 1
                                    print(f"[COUNT_DEBUG] Square +1: {self.parent.square_sent_count} (Object ID: {obj_to_send.id})")
                                elif obj_to_send.shape_code == 2:  # Tròn  
                                    self.parent.circle_sent_count += 1
                                    print(f"[COUNT_DEBUG] Circle +1: {self.parent.circle_sent_count} (Object ID: {obj_to_send.id})")
                                elif obj_to_send.shape_code == 3:  # Lục giác
                                    self.parent.hexagon_sent_count += 1
                                    print(f"[COUNT_DEBUG] Hexagon +1: {self.parent.hexagon_sent_count} (Object ID: {obj_to_send.id})")
                                
                                self.parent.total_sent_count = (
                                    self.parent.square_sent_count + 
                                    self.parent.circle_sent_count + 
                                    self.parent.hexagon_sent_count)
                                
                                # Thêm vào set đã đếm
                                self.parent.counted_objects_set.add(object_key)
                                
                                print(f"[COUNT_DEBUG] Total count: {old_total} -> {self.parent.total_sent_count} (Object ID: {obj_to_send.id}) - NEW COUNT")
                            else:
                                print(f"[COUNT_DEBUG] Object ID {obj_to_send.id} đã được đếm trước đó - bỏ qua duplicate count")
                        
                        # Emit signal cập nhật count
                        self.count_updated.emit()
                        
                        print(f"[TRACKER_SEND] ✅ Sent object {obj_to_send.id}: ({obj_to_send.cam_x_mm:.1f}, {obj_to_send.cam_y_mm:.1f}) Shape:{obj_to_send.shape_code}")
            
            # Tạo mapping giữa coordinate và object ID từ tracker (để tương thích với code cũ)
            coord_to_id_map = {}
            for tracked_obj in tracked_objects:
                coord_key = f"{tracked_obj.cam_x_mm:.1f},{tracked_obj.cam_y_mm:.1f}"
                coord_to_id_map[coord_key] = tracked_obj.id
            
            # Tính FPS và timing stats
            frame_count += 1
            current_time = time.time()
            if current_time - start_time >= 1.0:
                fps = frame_count / (current_time - start_time)
                frame_count = 0
                start_time = current_time

                # Enhanced stats with timing information
                stats = {
                    'fps': fps, 
                    'object_count': object_count,
                    'commands_sent': self.timing_stats['commands_sent'],
                    'commands_filtered': self.timing_stats['commands_filtered'],
                    'command_rate': self.command_send_count / max(1, current_time - self.last_sent_time) if self.last_sent_time > 0 else 0
                }
                self.stats_updated.emit(stats)
                
                # Log timing performance every 10 seconds
                if self.command_send_count > 0 and self.command_send_count % 10 == 0:
                    filter_ratio = self.timing_stats['commands_filtered'] / max(1, self.timing_stats['commands_sent'] + self.timing_stats['commands_filtered'])
                    print(f"[TIMING_STATS] Commands sent: {self.timing_stats['commands_sent']}, Filtered: {self.timing_stats['commands_filtered']} ({filter_ratio:.1%})")
                    print(f"[TIMING_STATS] Average command rate: {stats['command_rate']:.2f} cmd/s")

            # # Display conveyor status on frame
            # conveyor_status_text = f"Conveyor: {'STABLE' if self.conveyor_stable else 'UNSTABLE'}"
            # conveyor_color = (0, 255, 0) if self.conveyor_stable else (0, 0, 255)
            # cv2.putText(frame_color, conveyor_status_text, (10, 120), 
            #            cv2.FONT_HERSHEY_SIMPLEX, 0.6, conveyor_color, 2)

            # Remove the AUTO MODE text - commented out
            # cv2.putText(frame_color, "AUTO MODE", (10, 30), 
            #            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
            # Add system status overlay
            frame_color = self.draw_system_status(frame_color)

            # Phát tín hiệu
            self.frame_ready.emit(frame_color)
            if self.settings.get('show_opening', False):
                self.opening_ready.emit(opening)

            # Emit object detection signals
            for obj in detected_objects:
                self.object_detected.emit(obj)

            self.msleep(1)  # Giảm xuống 1ms để phản hồi nhanh hơn

    def clean_sent_objects(self):
        """Clean up sent tracking - Sử dụng object_tracker tự động cleanup"""
        # Object tracker tự động cleanup trong _prune_inactive_objects
        
        # Clean old entries from sent_commands (keep only last 50)
        if hasattr(self, 'sent_commands') and len(self.sent_commands) > 50:
            self.sent_commands = self.sent_commands[-50:]
            print("[CLEANUP] Trimmed sent_commands to last 50 entries")
        
        # RESET POSITION: Reset current_robot_position về READY position định kỳ
        self.current_robot_position = [90.0, 72.679488, 155.69]  # READY position
        print("[CLEANUP] Reset robot position to READY position")
            
    # REMOVED: find_best_match_for_object - không cần thiết với object_tracker

    def update_sent_status_in_table(self, robot_x, robot_y, shape):
        """Cập nhật trạng thái đã gửi của đối tượng trong bảng - Đơn giản hóa"""
        # Thêm debug để xác định vấn đề
        print(f"\n[DEBUG] update_sent_status_in_table được gọi với: robot_x={robot_x}, robot_y={robot_y}, shape={shape}")
        
        # Kiểm tra parent có tồn tại không
        if hasattr(self, 'parent'):
            print(f"[DEBUG] parent tồn tại: {self.parent}")
            
            # Kiểm tra các thuộc tính cần thiết
            has_square_label = hasattr(self.parent, 'square_count_label')
            has_circle_label = hasattr(self.parent, 'circle_count_label')
            has_hexagon_label = hasattr(self.parent, 'hexagon_count_label')
            has_total_label = hasattr(self.parent, 'total_count_label')
            
            print(f"[DEBUG] Các label có tồn tại: square={has_square_label}, circle={has_circle_label}, hexagon={has_hexagon_label}, total={has_total_label}")
            print(f"[DEBUG] Giá trị hiện tại: square={self.parent.square_sent_count}, circle={self.parent.circle_sent_count}, hexagon={self.parent.hexagon_sent_count}, total={self.parent.total_sent_count}")
            
            # Cập nhật UI một lần duy nhất để tránh duplicate counting
            try:
                # Chỉ gọi force_update_count_display MỘT LẦN duy nhất
                self.parent.force_update_count_display()
                print("[DEBUG] ✅ Đã cập nhật UI count display thành công")
            except Exception as e:
                print(f"[ERROR] Lỗi khi cập nhật UI: {e}")
        else:
            print("⚠️ WARNING: Không thể cập nhật bảng - không có tham chiếu đến parent")
        
    def update_count_labels(self):
        """Hàm riêng cho cập nhật UI đếm"""
        if hasattr(self, 'parent'):
            if hasattr(self.parent, 'square_count_label'):
                self.parent.square_count_label.setText(str(self.parent.square_sent_count))
                
            if hasattr(self.parent, 'circle_count_label'):
                self.parent.circle_count_label.setText(str(self.parent.circle_sent_count))
                
            if hasattr(self.parent, 'hexagon_count_label'):
                self.parent.hexagon_count_label.setText(str(self.parent.hexagon_sent_count))
                
            if hasattr(self.parent, 'total_count_label'):
                self.parent.total_count_label.setText(str(self.parent.total_sent_count))
                
            # Log để debug
            print(f"Thread update_count_labels: ⬜{self.parent.square_sent_count} ⚪{self.parent.circle_sent_count} ⬢{self.parent.hexagon_sent_count} Total:{self.parent.total_sent_count}")
            
            # Đảm bảo UI được cập nhật ngay lập tức
            QApplication.processEvents()

class VisionSystemUI(QMainWindow):
    def create_simple_object_tracker(self):
        """Create a simplified and elegant object tracker display"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setSpacing(10)
        layout.setContentsMargins(10, 10, 10, 10)

        # Header
        header_layout = QHBoxLayout()
        header_label = QLabel("📊 Object Tracker")
        header_label.setStyleSheet(f"""
            font-family: 'Segoe UI', Arial;
            font-size: 12px;
            font-weight: bold;
            color: {self.accent_color};
        """)
        header_layout.addWidget(header_label)
        layout.addLayout(header_layout)

        # Object Tracking Table
        self.object_table = QTableWidget()
        self.object_table.setColumnCount(4)
        self.object_table.setHorizontalHeaderLabels(["ID", "Position", "Shape", "Status"])

        font = self.object_table.font()
        font.setFamily("Segoe UI")
        font.setPointSize(10)
        self.object_table.setFont(font)

        header = self.object_table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.Stretch)

        # Style Table
        self.object_table.setStyleSheet(f"""
            QTableWidget {{
                background-color: {self.bg_color};
                color: {self.text_color};
                font-size: 12px;
                border-radius: 5px;
                gridline-color: #555;
            }}
            QHeaderView::section {{
                background: {self.panel_color};
                color: {self.text_color};
                font-size: 11px;
                border: none;
                padding: 5px;
            }}
            QTableWidget::item {{
                border: none;
                padding: 5px;
            }}
        """)

        self.object_table.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        layout.addWidget(self.object_table)

        return widget

    def __init__(self):
        super().__init__()
        self.camera = None
        self.arduino = None
        self.detected_objects = []
        self.current_fps = 0
        self.current_object_count = 0
        self.settings_file = "vision_settings.json"
        self.current_mode = "NONE"  # NONE, AUTO, MANUAL
        self.is_maximized = False
        
        # Initialize Smart Logger to reduce spam logs by 80-90%
        self.smart_logger = SmartLogger()
        
        # Add mode state tracking
        self.mode_running = False   # True when mode is running, False when stopped
        
        # Track objects that have been successfully picked by the robot - INDEPENDENT FROM OBJECT TRACKER
        self.sent_objects = set()  # Set to track unique objects that have been sent (coordinate keys)
        self.counted_objects = set()  # Set to track unique objects that have been picked
        self.square_sent_count = 0    # Counter for square objects picked
        self.circle_sent_count = 0    # Counter for circular objects picked
        self.hexagon_sent_count = 0   # Counter for hexagonal objects picked
        self.total_sent_count = 0     # Total count of all objects picked
        
        # Track conveyor status
        self.conveyor_status = "STOPPED"
        self.conveyor_speed = 0.0
        self.conveyor_stable = False
        
        # Initialize system status labels
        self.system_state_label_auto = None
        self.system_state_label_manual = None
        self.system_status = "UNKNOWN"
        
        # Dark theme colors
        self.bg_color = "#1e1e1e"
        self.panel_color = "#2d2d2d"
        self.accent_color = "#0d7377"
        self.text_color = "#ffffff"
        self.border_color = "#444444"
        
        # Initialize queues for multi-threading BEFORE creating threads
        from queue import Queue, Empty
        self.frame_queue = Queue(maxsize=1)  # Chỉ giữ 1 frame mới nhất
        self.cmd_queue = Queue()  # Queue để gửi lệnh đến Arduino
        
        # CRASH-PROOF: Rate limiting for log messages to prevent overflow
        self.last_log_time = 0
        self.log_message_count = 0
        self.log_rate_limit = 50  # Max 50 messages per second
        
        # Initialize threads (but don't start yet - camera/arduino not connected)
        self.frame_capture_thread = None
        self.arduino_thread = None

        # Initialize processing thread với queues
        self.processing_thread = VisionThread(self.frame_queue, self.cmd_queue)
        # Thiết lập mối quan hệ parent-child giữa UI và thread
        self.processing_thread.parent = self
        
        # Initialize stacked widgets first
        self.mode_stack = QStackedWidget()
        self.display_stack = QStackedWidget()
        
        # Settings panel state
        self.settings_panel_visible = False
        
        self.init_ui()
        self.setup_connections()
        self.apply_saved_settings()
        
        # Khởi tạo trạng thái system status ban đầu
        if hasattr(self, 'system_state_label_auto'):
            self.system_state_label_auto.setText("UNKNOWN")
            self.system_state_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #888888;")
        
        if hasattr(self, 'system_state_label_manual'):
            self.system_state_label_manual.setText("UNKNOWN")
            self.system_state_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #888888;")
        
        # Add timer for processing serial messages
        self.serial_timer = QTimer(self)
        self.serial_timer.timeout.connect(self.process_serial_messages)
        self.serial_timer.start(100)  # Check every 100ms
        
        # Add timer for connection monitoring
        self.connection_monitor_timer = QTimer(self)
        self.connection_monitor_timer.timeout.connect(self.monitor_connections)
        self.connection_monitor_timer.start(1000)  # Check every 1 second
        
        # Add timer for periodic statistics color update
        self.stats_color_timer = QTimer(self)
        self.stats_color_timer.timeout.connect(self.periodic_stats_update)
        self.stats_color_timer.start(2000)  # Update every 2 seconds
        
        # Connection status flags
        self.camera_was_connected = False
        self.arduino_was_connected = False
        self.camera_disconnect_warned = False
        self.arduino_disconnect_warned = False
        
        # Initialize frame capture and arduino threads (but don't start them yet)
        self.frame_capture_thread = None
        self.arduino_thread = None
        
        # Đảm bảo mode_running là False khi khởi tạo
        self.mode_running = False
        
        # Explicitly enable mode buttons at startup
        self.auto_mode_btn.setEnabled(True)
        self.manual_mode_btn.setEnabled(True)
        self.auto_mode_btn.setVisible(True)
        self.manual_mode_btn.setVisible(True)

    def init_ui(self):
        """Khởi tạo giao diện cho màn hình 1366x768"""
        # Initialize stacked widgets
        self.mode_stack = QStackedWidget()
        self.display_stack = QStackedWidget()
        
        # Initialize other variables
        self.detected_objects = []
        self.current_fps = 0
        self.current_object_count = 0
        self.settings_file = "vision_settings.json"
        self.is_maximized = False
        
        # Tối ưu cho màn hình 1366x768
        screen_geometry = QApplication.desktop().availableGeometry()
        if screen_geometry.width() <= 1366:
            self.setGeometry(10, 10, 1346, 728)  # Để lại 20px margin
        else:
            self.setGeometry(50, 50, 1300, 700)
        
        # Sử dụng native title bar với đầy đủ controls
        self.setWindowFlags(Qt.Window | Qt.WindowMinimizeButtonHint | 
                          Qt.WindowMaximizeButtonHint | Qt.WindowCloseButtonHint)
        self.setWindowTitle("Vision System UI - Restructured Layout")
        
        # Set window icon (logo)
        icon_path = os.path.join(os.path.dirname(__file__), "LOGO.png")
        if os.path.exists(icon_path):
            self.setWindowIcon(QIcon(icon_path))

        # Main widget and layout
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        # Main layout
        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(5, 5, 5, 5)
        main_layout.setSpacing(5)
        
        # Content area
        content_widget = QWidget()
        content_layout = QHBoxLayout(content_widget)
        content_layout.setContentsMargins(5, 5, 5, 5)
        content_layout.setSpacing(5)
        
        # Splitter chính với 3 panels: [Control] | [Settings] | [Display]
        self.main_splitter = QSplitter(Qt.Horizontal)
        content_layout.addWidget(self.main_splitter)
        
        # 1. Panel điều khiển (350px cố định)
        control_panel = self.create_control_panel()
        control_panel.setMinimumWidth(350)
        control_panel.setMaximumWidth(400)
        self.main_splitter.addWidget(control_panel)
        
        # 2. Settings Panel (150px khi hiện, 0px khi ẩn)
        self.settings_panel = self.create_settings_panel()
        self.main_splitter.addWidget(self.settings_panel)
        
        # 3. Panel hiển thị (phần còn lại)
        display_panel = self.create_display_panel()
        self.main_splitter.addWidget(display_panel)
        
        # Thiết lập tỷ lệ ban đầu: [350, 0, remaining] (Settings ẩn)
        total_width = 1300  # Chiều rộng mặc định
        self.main_splitter.setSizes([350, 0, total_width - 350])
        self.main_splitter.setStretchFactor(0, 0)  # Control panel không stretch
        self.main_splitter.setStretchFactor(1, 0)  # Settings panel không stretch
        self.main_splitter.setStretchFactor(2, 1)  # Display panel stretch
        
        # Đảm bảo Settings Panel ẩn ban đầu
        self.settings_panel.hide()
        self.settings_panel_visible = False
        
        main_layout.addWidget(content_widget)
        
        # Create and add pages to mode stack
        none_page = QWidget()  # Empty page for no mode selected
        auto_page = self.create_auto_mode_page()
        manual_page = self.create_manual_mode_page()
        
        self.mode_stack.addWidget(none_page)      # Index 0
        self.mode_stack.addWidget(auto_page)      # Index 1
        self.mode_stack.addWidget(manual_page)    # Index 2
        
        # Create and add pages to display stack
        auto_display = self.create_auto_display()
        manual_display = self.create_manual_display()
        
        self.display_stack.addWidget(auto_display)    # Index 0
        self.display_stack.addWidget(manual_display)  # Index 1
        
        # Set initial pages
        self.mode_stack.setCurrentIndex(0)
        self.display_stack.setCurrentIndex(0)
        
        # Explicitly enable mode buttons at startup
        self.auto_mode_btn.setEnabled(True)
        self.manual_mode_btn.setEnabled(True)

    def create_control_panel(self):
        """Tạo panel điều khiển với dark theme"""
        control_widget = QWidget()
        control_widget.setStyleSheet(f"""
            QWidget {{
                background-color: {self.panel_color};
                color: {self.text_color};
            }}
        """)
        control_layout = QVBoxLayout(control_widget)
        control_layout.setSpacing(3)

        # Connection Group
        connection_group = self.create_group_box("🔌 Device Connection")
        connection_layout = QGridLayout(connection_group)
        connection_layout.setSpacing(3)

        # Camera connection
        self.camera_status_label = QLabel("● Disconnected")
        self.camera_status_label.setStyleSheet("color: #ff4444; font-size: 10px;")
        connection_layout.addWidget(QLabel("📷 Camera:"), 0, 0)
        connection_layout.addWidget(self.camera_status_label, 0, 1)

        self.camera_connect_btn = self.create_button("Connect", "#4CAF50")
        self.camera_disconnect_btn = self.create_button("Disconnect", "#ff4444")
        self.camera_disconnect_btn.setEnabled(False)
        connection_layout.addWidget(self.camera_connect_btn, 0, 2)
        connection_layout.addWidget(self.camera_disconnect_btn, 0, 3)

        # Arduino connection
        self.arduino_status_label = QLabel("● Disconnected")
        self.arduino_status_label.setStyleSheet("color: #ff4444; font-size: 10px;")
        connection_layout.addWidget(QLabel("🤖 ARM:"), 1, 0)
        connection_layout.addWidget(self.arduino_status_label, 1, 1)

        self.com_port_combo = QComboBox()
        self.com_port_combo.addItems([f'COM{i}' for i in range(1, 16)])
        self.com_port_combo.setCurrentText('COM6')
        self.com_port_combo.setStyleSheet(self.get_combo_style())
        connection_layout.addWidget(self.com_port_combo, 1, 2)

        self.arduino_connect_btn = self.create_button("Connect", "#4CAF50")
        self.arduino_disconnect_btn = self.create_button("Disconnect", "#ff4444")
        self.arduino_disconnect_btn.setEnabled(False)
        connection_layout.addWidget(self.arduino_connect_btn, 1, 3)

        # Thiết lập size policy cho connection_group - KHÔNG stretch
        connection_group.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        control_layout.addWidget(connection_group)

        # Mode Selection Group
        mode_group = self.create_group_box("🕹️/🅰️ Operation Mode")
        mode_layout = QVBoxLayout(mode_group)

        mode_layout.setSpacing(3)

        # Mode buttons
        self.auto_mode_btn = self.create_button("🅰️ AUTO MODE", "#4CAF50")
        self.manual_mode_btn = self.create_button("🕹️ MANUAL MODE", "#FF9800")

        mode_layout.addWidget(self.auto_mode_btn)
        mode_layout.addWidget(self.manual_mode_btn)

        # Current mode status
        self.current_mode_label = QLabel("● NO MODE SELECTED")
        self.current_mode_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: #ff4444;
                padding: 5px;
                background-color: {self.bg_color};
                border: 1px solid #ff4444;
                border-radius: 3px;
            }}
        """)
        mode_layout.addWidget(self.current_mode_label)
        
        # Thiết lập size policy cho mode_group - KHÔNG stretch
        mode_group.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        control_layout.addWidget(mode_group)
        
        # Add mode stack to control panel - KHÔNG stretch
        self.mode_stack.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        control_layout.addWidget(self.mode_stack)

        # Settings Panel toggle button - NO stretch
        self.toggle_settings_btn = self.create_button("⚙️ System Settings ▶", "#666666")
        self.toggle_settings_btn.clicked.connect(self.toggle_settings_panel)
        self.toggle_settings_btn.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        control_layout.addWidget(self.toggle_settings_btn)

        # Log System - STRETCH để chiếm toàn bộ không gian còn lại
        log_group = self.create_group_box("📢 System Log")
        log_layout = QVBoxLayout(log_group)

        self.log_text = QTextEdit()
        self.log_text.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.log_text.setReadOnly(True)
        # REMOVE CONTENT LIMIT: Set to unlimited document size
        self.log_text.document().setMaximumBlockCount(0)  # 0 means unlimited - Không giới hạn số dòng
        self.log_text.setStyleSheet(f"""
            QTextEdit {{
                background-color: #1a1a1a;
                color: #00ff00;
                border: 1px solid {self.border_color};
                font-family: 'Consolas';
                font-size: 10px;
                padding: 2px;
            }}
        """)
        
        # Add a clear log button
        log_controls = QHBoxLayout()
        clear_log_btn = self.create_button("Clear Log", "#666666")
        clear_log_btn.setFixedHeight(30)
        clear_log_btn.clicked.connect(self.clear_log)
        
        # Add auto-scroll checkbox
        self.auto_scroll_check = QCheckBox("Auto-scroll")
        self.auto_scroll_check.setChecked(True)
        self.auto_scroll_check.setStyleSheet(f"color: {self.text_color}; font-size: 10px;")
        
        # Add EXIT button
        exit_btn = self.create_button("EXIT", "#ff4444")
        exit_btn.setFixedHeight(30)
        exit_btn.setFixedWidth(130)
        exit_btn.clicked.connect(self.exit_application)
        exit_btn.setStyleSheet("""
            QPushButton {
                background-color: #ff4444;
                color: white;
                border: none;
                border-radius: 3px;
                font-weight: bold;
                font-size: 10px;
            }
            QPushButton:hover {
                background-color: #ff6666;
            }
            QPushButton:pressed {
                background-color: #cc3333;
            }
        """)
        
        log_controls.addWidget(clear_log_btn)
        log_controls.addWidget(self.auto_scroll_check)
        log_controls.addWidget(exit_btn)
        log_controls.addStretch()
        
        log_layout.addWidget(self.log_text)
        log_layout.addLayout(log_controls)

        # Thiết lập size policy cho log_group - STRETCH để chiếm không gian còn lại
        log_group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        # Sử dụng stretch=1 để System Log luôn chiếm không gian còn lại
        control_layout.addWidget(log_group, stretch=1)

        return control_widget

    def create_settings_panel(self):
        """Tạo Settings Panel riêng biệt với scroll"""
        settings_panel = QWidget()
        settings_panel.setFixedWidth(300)
        settings_panel.setStyleSheet(f"""
            QWidget {{
                background-color: {self.panel_color};
                border-left: 1px solid {self.border_color};
                border-right: 1px solid {self.border_color};
            }}
        """)
        
        layout = QVBoxLayout(settings_panel)
        layout.setContentsMargins(5, 5, 5, 5)
        layout.setSpacing(3)
        
        # Header
        header = QLabel("⚙️ System Settings")
        header.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: {self.accent_color};
                padding: 6px;
                background-color: {self.bg_color};
                border: 1px solid {self.border_color};
                border-radius: 3px;
                margin-bottom: 3px;
            }}
        """)
        header.setAlignment(Qt.AlignCenter)
        layout.addWidget(header)
        
        # Scroll Area cho settings
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet(f"""
            QScrollArea {{
                background-color: {self.panel_color};
                border: none;
            }}
            QScrollBar:vertical {{
                background-color: {self.bg_color};
                width: 8px;
                border-radius: 4px;
            }}
            QScrollBar::handle:vertical {{
                background-color: {self.accent_color};
                border-radius: 4px;
                min-height: 15px;
            }}
        """)
        
        scroll_widget = QWidget()
        scroll_layout = QVBoxLayout(scroll_widget)
        scroll_layout.setSpacing(3)

        # Camera Settings
        camera_group = self.create_compact_group_box("📷 Camera Settings")
        camera_layout = QGridLayout(camera_group)
        camera_layout.setSpacing(2)

        # Zoom
        camera_layout.addWidget(QLabel("Zoom:"), 0, 0)
        self.zoom_factor_spin = QDoubleSpinBox()
        self.zoom_factor_spin.setRange(1.0, 5.0)
        self.zoom_factor_spin.setValue(1.84)
        self.zoom_factor_spin.setStyleSheet(self.get_compact_spin_style())
        camera_layout.addWidget(self.zoom_factor_spin, 0, 1)

        # Display size
        camera_layout.addWidget(QLabel("Width:"), 1, 0)
        self.display_width_spin = QSpinBox()
        self.display_width_spin.setRange(320, 1920)
        self.display_width_spin.setValue(702)
        self.display_width_spin.setStyleSheet(self.get_compact_spin_style())
        camera_layout.addWidget(self.display_width_spin, 1, 1)

        camera_layout.addWidget(QLabel("Height:"), 2, 0)
        self.display_height_spin = QSpinBox()
        self.display_height_spin.setRange(240, 1080)
        self.display_height_spin.setValue(468)
        self.display_height_spin.setStyleSheet(self.get_compact_spin_style())
        camera_layout.addWidget(self.display_height_spin, 2, 1)

        scroll_layout.addWidget(camera_group)

        # Image Processing
        image_group = self.create_compact_group_box("🖼️ Image Processing")
        image_layout = QGridLayout(image_group)
        image_layout.setSpacing(2)

        image_layout.addWidget(QLabel("Threshold:"), 0, 0)
        self.threshold_spin = QSpinBox()
        self.threshold_spin.setRange(0, 255)
        self.threshold_spin.setValue(100)
        self.threshold_spin.setStyleSheet(self.get_compact_spin_style())
        image_layout.addWidget(self.threshold_spin, 0, 1)

        image_layout.addWidget(QLabel("Kernel:"), 1, 0)
        self.kernel_size_spin = QSpinBox()
        self.kernel_size_spin.setRange(1, 15)
        self.kernel_size_spin.setValue(7)
        self.kernel_size_spin.setStyleSheet(self.get_compact_spin_style())
        image_layout.addWidget(self.kernel_size_spin, 1, 1)

        image_layout.addWidget(QLabel("Min Area:"), 2, 0)
        self.min_area_spin = QSpinBox()
        self.min_area_spin.setRange(10, 10000000)
        self.min_area_spin.setValue(7000)
        self.min_area_spin.setStyleSheet(self.get_compact_spin_style())
        image_layout.addWidget(self.min_area_spin, 2, 1)

        image_layout.addWidget(QLabel("Max Area:"), 3, 0)
        self.max_area_spin = QSpinBox()
        self.max_area_spin.setRange(10, 90000000)
        self.max_area_spin.setValue(92000)
        self.max_area_spin.setStyleSheet(self.get_compact_spin_style())
        image_layout.addWidget(self.max_area_spin, 3, 1)

        scroll_layout.addWidget(image_group)

        # Coordinate Settings
        coord_group = self.create_compact_group_box("📍 Coordinates")
        coord_layout = QGridLayout(coord_group)
        coord_layout.setSpacing(2)

        coord_layout.addWidget(QLabel("X_gr:"), 0, 0)
        self.x_gr_spin = QDoubleSpinBox()
        self.x_gr_spin.setRange(10.0, 500.0)
        self.x_gr_spin.setValue(108.5)
        self.x_gr_spin.setStyleSheet(self.get_compact_spin_style())
        coord_layout.addWidget(self.x_gr_spin, 0, 1)

        coord_layout.addWidget(QLabel("Y_gr:"), 1, 0)
        self.y_gr_spin = QDoubleSpinBox()
        self.y_gr_spin.setRange(10.0, 500.0)
        self.y_gr_spin.setValue(72.33)
        self.y_gr_spin.setStyleSheet(self.get_compact_spin_style())
        coord_layout.addWidget(self.y_gr_spin, 1, 1)

        coord_layout.addWidget(QLabel("X_pixel:"), 2, 0)
        self.x_pixel_spin = QSpinBox()
        self.x_pixel_spin.setRange(100, 2000)
        self.x_pixel_spin.setValue(702)
        self.x_pixel_spin.setStyleSheet(self.get_compact_spin_style())
        coord_layout.addWidget(self.x_pixel_spin, 2, 1)

        coord_layout.addWidget(QLabel("Y_pixel:"), 3, 0)
        self.y_pixel_spin = QSpinBox()
        self.y_pixel_spin.setRange(100, 2000)
        self.y_pixel_spin.setValue(468)
        self.y_pixel_spin.setStyleSheet(self.get_compact_spin_style())
        coord_layout.addWidget(self.y_pixel_spin, 3, 1)

        scroll_layout.addWidget(coord_group)

        # Display options
        options_group = self.create_compact_group_box("Display Options")
        options_layout = QVBoxLayout(options_group)
        options_layout.setSpacing(2)
        
        self.show_opening_check = QCheckBox("Show Opening Frame")
        self.show_opening_check.setStyleSheet(f"color: {self.text_color}; font-size: 8px;")
        self.show_info_on_frame_check = QCheckBox("Show Info on Frame")
        self.show_info_on_frame_check.setChecked(True)
        self.show_info_on_frame_check.setStyleSheet(f"color: {self.text_color}; font-size: 8px;")
        self.arduino_enable_check = QCheckBox("Enable Arduino Send")
        self.arduino_enable_check.setChecked(True)
        self.arduino_enable_check.setStyleSheet(f"color: {self.text_color}; font-size: 8px;")

        options_layout.addWidget(self.show_opening_check)
        options_layout.addWidget(self.show_info_on_frame_check)
        options_layout.addWidget(self.arduino_enable_check)
        
        scroll_layout.addWidget(options_group)

        # SMART TIMING CONTROL Settings
        timing_group = self.create_compact_group_box("⏱️ Timing Control")
        timing_layout = QGridLayout(timing_group)
        timing_layout.setSpacing(2)

        timing_layout.addWidget(QLabel("Retry Interval (s):"), 0, 0)
        self.retry_interval_spin = QDoubleSpinBox()
        self.retry_interval_spin.setRange(0.1, 5.0)
        self.retry_interval_spin.setValue(0.5)
        self.retry_interval_spin.setSingleStep(0.1)
        self.retry_interval_spin.setStyleSheet(self.get_compact_spin_style())
        timing_layout.addWidget(self.retry_interval_spin, 0, 1)

        timing_layout.addWidget(QLabel("Min Cmd Interval (s):"), 1, 0)
        self.min_cmd_interval_spin = QDoubleSpinBox()
        self.min_cmd_interval_spin.setRange(0.05, 1.0)
        self.min_cmd_interval_spin.setValue(0.1)
        self.min_cmd_interval_spin.setSingleStep(0.05)
        self.min_cmd_interval_spin.setStyleSheet(self.get_compact_spin_style())
        timing_layout.addWidget(self.min_cmd_interval_spin, 1, 1)

        scroll_layout.addWidget(timing_group)

        # Save button
        save_btn = self.create_button("💾 Save Settings", self.accent_color)
        save_btn.setFixedHeight(25)
        save_btn.clicked.connect(self.save_settings)
        scroll_layout.addWidget(save_btn)

        scroll.setWidget(scroll_widget)
        layout.addWidget(scroll)
        
        return settings_panel

    def create_compact_group_box(self, title):
        """Create compact styled group box for settings panel"""
        group = QGroupBox(title)
        group.setStyleSheet(f"""
            QGroupBox {{
                font-size: 9px;
                font-weight: bold;
                color: {self.accent_color};
                border: 1px solid {self.border_color};
                border-radius: 3px;
                margin-top: 6px;
                padding-top: 6px;
                background-color: {self.panel_color};
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                left: 6px;
                padding: 0 2px 0 2px;
                background-color: {self.panel_color};
            }}
            QLabel {{
                color: {self.text_color};
                font-size: 8px;
                padding: 1px;
            }}
        """)
        return group
    
    def get_compact_spin_style(self):
        """Get compact spin box style for settings panel"""
        return f"""
            QSpinBox, QDoubleSpinBox {{
                background-color: {self.bg_color};
                color: {self.text_color};
                border: 1px solid {self.border_color};
                padding: 1px;
                font-size: 8px;
                max-height: 18px;
            }}
            QSpinBox::up-button, QDoubleSpinBox::up-button {{
                background-color: {self.accent_color};
                border: none;
                width: 10px;
                max-height: 9px;
            }}
            QSpinBox::down-button, QDoubleSpinBox::down-button {{
                background-color: {self.accent_color};
                border: none;
                width: 10px;
                max-height: 9px;
            }}
        """

    def toggle_settings_panel(self):
        """Toggle hiển thị/ẩn Settings Panel với animation mượt mà"""
        if self.settings_panel_visible:
            # Ẩn Settings Panel với animation
            self.settings_panel_visible = False
            self.toggle_settings_btn.setText("⚙️ System Settings ▶")
            self.log_message("⚙️ Settings Panel hidden")
            
            # Animation ẩn panel
            self.animate_settings_panel(150, 0, lambda: self.settings_panel.hide())
            
        else:
            # Hiện Settings Panel với animation
            self.settings_panel.show()
            self.settings_panel_visible = True
            self.toggle_settings_btn.setText("⚙️ Hide Settings ◀")
            self.log_message("⚙️ Settings Panel shown")
            
            # Animation hiện panel
            self.animate_settings_panel(0, 150)

    def animate_settings_panel(self, start_width, end_width, callback=None):
        """Tạo animation mượt mà cho Settings Panel"""
        # Tạo animation cho splitter sizes
        total_width = self.main_splitter.width()
        
        # Tính toán sizes ban đầu và cuối
        start_remaining = total_width - 350 - start_width
        end_remaining = total_width - 350 - end_width
        
        # Đảm bảo kích thước tối thiểu cho display panel
        if end_remaining < 400:
            end_remaining = 400
            
        start_sizes = [350, start_width, start_remaining]
        end_sizes = [350, end_width, end_remaining]
        
        # Tạo animation với QPropertyAnimation
        if not hasattr(self, 'settings_animation'):
            self.settings_animation = QPropertyAnimation()
            self.settings_animation.setDuration(100)  # 300ms
            
        # Animate bằng cách thay đổi sizes từng bước
        self.animation_step = 0
        self.animation_steps = 10
        self.start_sizes = start_sizes
        self.end_sizes = end_sizes
        self.animation_callback = callback
        
        # Tạo timer để animate
        if not hasattr(self, 'animation_timer'):
            self.animation_timer = QTimer()
            self.animation_timer.timeout.connect(self.animate_step)
            
        self.animation_timer.start(10)  # 30ms per step = 300ms total
        
    def animate_step(self):
        """Thực hiện một bước animation"""
        if self.animation_step >= self.animation_steps:
            self.animation_timer.stop()
            if self.animation_callback:
                self.animation_callback()
            return
            
        # Tính toán sizes cho bước hiện tại
        progress = self.animation_step / self.animation_steps
        current_sizes = []
        
        for i in range(3):
            start_val = self.start_sizes[i]
            end_val = self.end_sizes[i]
            current_val = start_val + (end_val - start_val) * progress
            current_sizes.append(int(current_val))
            
        # Áp dụng sizes
        self.main_splitter.setSizes(current_sizes)
        self.animation_step += 1

    def highlight_unidentified_objects(self):
        for row in range(self.object_table.rowCount()):
            item = self.object_table.item(row, 3)  # Assuming status is in the fourth column
            if item and item.text() == "Không xác định":
                for col in range(self.object_table.columnCount()):
                    table_item = self.object_table.item(row, col)
                    if table_item:
                        table_item.setForeground(QColor(220, 50, 50))  # Red text for unidentified

    def create_group_box(self, title):
        """Create styled group box"""
        group = QGroupBox(title)
        group.setStyleSheet(f"""
            QGroupBox {{
                font-size: 13px;
                font-weight: bold;
                color: {self.accent_color};
                border: 1px solid {self.border_color};
                border-radius: 5px;
                margin-top: 12px;
                padding-top: 12px;
                background-color: {self.panel_color};
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px 0 5px;
                background-color: {self.panel_color};
            }}
            QLabel {{
                color: {self.text_color};
                font-size: 12px;
                padding: 4px;
            }}
        """)
        return group

    def create_button(self, text, color):
        """Create styled button"""
        btn = QPushButton(text)
        btn.setStyleSheet(f"""
            QPushButton {{
                background-color: {color};
                color: white;
                border: none;
                padding: 8px 16px;
                border-radius: 5px;
                font-size: 8px;
                font-weight: bold;
            }}
            QPushButton:hover {{
                background-color: {color}dd;
            }}
            QPushButton:pressed {{
                background-color: {color}aa;
            }}
            QPushButton:disabled {{
                background-color: #333333;
                color: #777777;
                border: 1px solid #444444;
            }}
        """)
        return btn

    def get_combo_style(self):
        """Get combo box style"""
        return f"""
            QComboBox {{
                background-color: {self.bg_color};
                color: {self.text_color};
                border: 1px solid {self.border_color};
                padding: 3px;
                font-size: 9px;
            }}
            QComboBox::drop-down {{
                border: none;
            }}
            QComboBox::down-arrow {{
                image: none;
                border-left: 4px solid transparent;
                border-right: 4px solid transparent;
                border-top: 4px solid {self.text_color};
                width: 0;
                height: 0;
                margin-right: 4px;
            }}
        """

    def get_spin_style(self):
        """Get spin box style"""
        return f"""
            QSpinBox, QDoubleSpinBox {{
                background-color: {self.bg_color};
                color: {self.text_color};
                border: 1px solid {self.border_color};
                padding: 3px;
                font-size: 9px;
            }}
            QSpinBox::up-button, QDoubleSpinBox::up-button {{
                background-color: {self.accent_color};
                border: none;
                width: 15px;
            }}
            QSpinBox::down-button, QDoubleSpinBox::down-button {{
                background-color: {self.accent_color};
                border: none;
                width: 15px;
            }}
        """


    def create_auto_mode_page(self):
        """Tạo trang AUTO mode"""
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setSpacing(3)

        # Auto Control
        auto_control_group = self.create_group_box("Control")
        auto_control_layout = QHBoxLayout(auto_control_group)

        self.start_auto_btn = self.create_button("▶ Start", "#4CAF50")
        self.stop_auto_btn = self.create_button("⏹ Stop", "#ff4444")
        self.stop_auto_btn.setEnabled(False)
        self.switch_to_manual_btn = self.create_button("🕹️ Switch to MANUAL", "#FF9800")

        auto_control_layout.addWidget(self.start_auto_btn)
        auto_control_layout.addWidget(self.stop_auto_btn)
        auto_control_layout.addWidget(self.switch_to_manual_btn)

        layout.addWidget(auto_control_group)

        layout.addStretch()

        return page

    def create_manual_mode_page(self):
        """Tạo trang MANUAL mode"""
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setSpacing(3)

        # Manual Control
        manual_control_group = self.create_group_box("Control")
        manual_control_layout = QHBoxLayout(manual_control_group)

        self.start_manual_btn = self.create_button("▶ Start", "#FF9800")
        self.stop_manual_btn = self.create_button("⏹ Stop", "#ff4444")
        self.stop_manual_btn.setEnabled(False)
        self.switch_to_auto_btn = self.create_button("🅰️ Switch to AUTO", "#4CAF50")

        manual_control_layout.addWidget(self.start_manual_btn)
        manual_control_layout.addWidget(self.stop_manual_btn)
        manual_control_layout.addWidget(self.switch_to_auto_btn)

        layout.addWidget(manual_control_group)

        layout.addStretch()

        return page

    def create_display_panel(self):
        """Tạo panel hiển thị"""
        display_widget = QWidget()
        display_widget.setStyleSheet(f"background-color: {self.panel_color};")
        display_layout = QVBoxLayout(display_widget)
        display_layout.setSpacing(5)
        
        # Add display stack to display panel
        display_layout.addWidget(self.display_stack)
        
        return display_widget

    def create_auto_display(self):
        """Create AUTO mode display"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setSpacing(5)

        # Main container for frame and object table
        main_container = QHBoxLayout()
        
        # Left side - Frame container
        left_side = QVBoxLayout()
        
        # Frame container
        self.frames_container = QWidget()
        self.frames_layout = QHBoxLayout(self.frames_container)
        self.frames_layout.setSpacing(5)

        # Main frame
        self.main_frame_label = QLabel("📷 Camera not connected")
        self.main_frame_label.setMinimumSize(640, 480)
        self.main_frame_label.setStyleSheet(f"""
            QLabel {{
                border: 2px solid {self.border_color};
                background-color: {self.bg_color};
                color: {self.text_color};
                font-size: 14px;
                border-radius: 5px;
            }}
        """)
        self.main_frame_label.setAlignment(Qt.AlignCenter)
        self.main_frame_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.main_frame_label.setScaledContents(True)
        self.frames_layout.addWidget(self.main_frame_label)

        # Opening frame
        self.opening_frame_label = QLabel("📊 Opening Frame")
        self.opening_frame_label.setMinimumSize(200, 150)
        self.opening_frame_label.setStyleSheet(f"""
            QLabel {{
                border: 2px solid {self.border_color};
                background-color: {self.bg_color};
                color: {self.text_color};
                font-size: 12px;
                border-radius: 5px;
            }}
        """)
        self.opening_frame_label.setAlignment(Qt.AlignCenter)
        self.opening_frame_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.opening_frame_label.setScaledContents(True)
        self.opening_frame_label.hide()
        self.frames_layout.addWidget(self.opening_frame_label)

        left_side.addWidget(self.frames_container)
        
        # Add left side to main container
        main_container.addLayout(left_side, 1)  # Phần lớn không gian cho camera display
        
        # Right side - Object Tracking Table (FLAT DESIGN - NO BORDERS)
        right_side = QVBoxLayout()
        right_side.setContentsMargins(0, 0, 0, 0)
        right_side.setSpacing(5)  # Tăng spacing để có khoảng cách giữa các phần tử
        
        # Add Logo at the top of right panel
        logo_label = QLabel()
        logo_pixmap = QPixmap(r"E:\DATN\xulyanh_no9\ui4.5\logohutech.png")
        if not logo_pixmap.isNull():
            # Scale logo to appropriate size
            scaled_logo = logo_pixmap.scaled(250, 80, Qt.KeepAspectRatio, Qt.SmoothTransformation)
            logo_label.setPixmap(scaled_logo)
        else:
            logo_label.setText("HUTECH LOGO")
            logo_label.setStyleSheet(f"""
                QLabel {{
                    color: {self.accent_color};
                    font-size: 14px;
                    font-weight: bold;
                    padding: 10px;
                    border: 1px solid {self.border_color};
                    border-radius: 5px;
                    background-color: {self.bg_color};
                }}
            """)
        logo_label.setAlignment(Qt.AlignCenter)
        logo_label.setFixedHeight(80)  # Cố định chiều cao cho logo
        right_side.addWidget(logo_label)
        
        # Tab buttons - positioned below logo
        tab_header_layout = QHBoxLayout()
        tab_header_layout.setContentsMargins(0, 0, 0, 0)
        tab_header_layout.setSpacing(5)
        
        # Tab toggle buttons - flat design
        self.tracker_btn = QPushButton("Tracker Object")
        self.list_btn = QPushButton("Object Summary")
        
        # Style tab buttons - flat and clean
        tab_style = f"""
            QPushButton {{
                background-color: {self.bg_color};
                color: {self.text_color};
                border: 1px solid {self.border_color};
                padding: 6px 12px;
                font-size: 10px;
                font-weight: bold;
                min-width: 80px;
                border-radius: 3px;
            }}
            QPushButton:checked {{
                background-color: {self.accent_color};
                color: white;
                border: 1px solid {self.accent_color};
            }}
            QPushButton:hover {{
                background-color: {self.accent_color}aa;
            }}
        """
        
        self.tracker_btn.setStyleSheet(tab_style)
        self.list_btn.setStyleSheet(tab_style)
        
        # Make buttons checkable
        self.tracker_btn.setCheckable(True)
        self.list_btn.setCheckable(True)
        self.tracker_btn.setChecked(True)  # Default selected
        
        # Add Tracker Object button on the left
        tab_header_layout.addWidget(self.tracker_btn)
        # Add stretch to push Object Summary button to the right
        tab_header_layout.addStretch()
        # Add Object Summary button on the right
        tab_header_layout.addWidget(self.list_btn)
        
        # Add Clear button on the right
        self.clear_object_table_btn = QPushButton("Clear")
        self.clear_object_table_btn.setFixedHeight(28)  # Tăng chiều cao từ 25 lên 32
        self.clear_object_table_btn.setFixedWidth(80)   # Tăng chiều rộng từ 80 lên 90
        self.clear_object_table_btn.setStyleSheet(f"""
            QPushButton {{
                background-color: #444444;
                color: white;
                border: none;
                border-radius: 5px;
                font-weight: bold;
                font-size: 11px;        /* Tăng font-size từ 8px lên 11px */
                font-family: 'Segoe UI'; /* Thêm font family rõ ràng */
                padding: 6px 12px;      /* Tăng padding từ 4px 8px lên 6px 12px */
            }}
            QPushButton:hover {{
                background-color: #555555;
            }}
            QPushButton:pressed {{
                background-color: #333333;
            }}
        """)
        self.clear_object_table_btn.clicked.connect(self.clear_object_table)
        tab_header_layout.addWidget(self.clear_object_table_btn)

        # Add tab header to right side
        right_side.addLayout(tab_header_layout)

        # Add spacing between tab buttons and content
        right_side.addSpacing(10)
        
        # Create stacked widget for switching views
        self.tracker_stack = QStackedWidget()
        
        # View 1: Tracker Object (detailed table)
        tracker_view = QWidget()
        tracker_view_layout = QVBoxLayout(tracker_view)
        tracker_view_layout.setContentsMargins(0, 0, 0, 0)

        # Object Tracking Table - Display all objects with scrolling
        self.object_table = QTableWidget()
        self.object_table.setColumnCount(4)  # Keep all 4 columns
        self.object_table.setHorizontalHeaderLabels(["ID", "Position", "Shape", "Time"])
        
        # Font lớn hơn để dễ đọc
        font = self.object_table.font()
        font.setFamily("Segoe UI")
        font.setPointSize(11)  # Tăng từ 8 lên 11
        self.object_table.setFont(font)
        
        # Ẩn header dọc (số dòng bên trái)
        self.object_table.verticalHeader().setVisible(False)
        
        # Tự động co giãn cột cho vừa khung - tối ưu cho 4 cột compact
        header = self.object_table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.Fixed)             # ID - cố định nhỏ
        header.setSectionResizeMode(1, QHeaderView.Stretch)           # Vị trí - co giãn
        header.setSectionResizeMode(2, QHeaderView.Fixed)             # Hình dạng - cố định nhỏ
        header.setSectionResizeMode(3, QHeaderView.Fixed)             # Trạng thái - cố định nhỏ
        
        # Đặt chiều rộng cố định cho các cột - tối ưu với tooltip
        header.resizeSection(0, 40)   # ID column - tăng từ 30 lên 40
        header.resizeSection(2, 60)   # Shape column - tăng từ 40 lên 60
        header.resizeSection(3, 80)   # Time column - giữ 80px, dùng tooltip cho thông tin đầy đủ
        
        # Style cho header - đẹp và hiện đại hơn
        header.setStyleSheet(f"""
            QHeaderView::section {{
                background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                    stop:0 #4a4a4a, stop:1 #3a3a3a);
                color: #ffffff;
                font-family: 'Segoe UI';
                font-size: 10px;
                font-weight: bold;
                padding: 4px 3px;
                border-bottom: 1px solid {self.accent_color};
            }}
        """)
        
        # Disable alternating row colors for cleaner look
        self.object_table.setAlternatingRowColors(False)

        # Apply new styling for simplicity and elegance
        self.object_table.setStyleSheet(f"""
            QTableWidget {{
                background-color: #1e1e1e;
                color: #ffffff;
                font-family: 'Segoe UI';
                font-size: 12px;
                border: 1px solid {self.border_color};
                border-radius: 5px;
                gridline-color: #3a3a3a;
                selection-background-color: {self.accent_color};
                selection-color: #000000;
            }}
            QTableWidget::item {{
                padding: 5px;
                border: none;
                /* Remove background override to allow custom colors */
            }}
            QTableWidget::item:selected {{
                /* Keep selection color but don't override custom background */
                border: 2px solid {self.accent_color};
            }}
            /* Remove alternate and hover background to allow custom colors */
        """)

        # Center the text in the columns
        self.object_table.setWordWrap(True)
        self.object_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.object_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.object_table.setShowGrid(False)  # Remove gridlines for a cleaner look

        # Set default row height to accommodate larger font
        self.object_table.verticalHeader().setDefaultSectionSize(36)

        # Adjust table size for new design
        self.object_table.setFixedWidth(300)  # Adjust width if needed
        
        # Đặt chiều cao tối đa cho bảng để hiển thị thanh cuộn khi cần
        self.object_table.setMaximumHeight(700)  # Giới hạn chiều cao để hiển thị thanh cuộn
        self.object_table.setMinimumHeight(300)  # Giảm chiều cao tối thiểu để thanh cuộn xuất hiện sớm hơn
        
        # SCROLL POLICY: Giống như system log - chỉ hiện khi cần thiết
        self.object_table.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)  # Chỉ hiện khi cần thiết
        self.object_table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)  # Luôn ẩn thanh cuộn ngang
        
        # Cho phép cuộn mượt mà theo pixel giống system log
        self.object_table.setVerticalScrollMode(QTableWidget.ScrollPerPixel)
        
        # Enable mouse tracking and wheel events
        self.object_table.setMouseTracking(True)
        self.object_table.setFocusPolicy(Qt.StrongFocus)
        
        # Style cho thanh cuộn - tối giản và đơn giản
        self.object_table.setStyleSheet(self.object_table.styleSheet() + f"""
            QScrollBar:vertical {{
                background-color: #2a2a2a;
                width: 12px;
                border: none;
                border-radius: 6px;
                margin: 0px;
            }}
            QScrollBar::handle:vertical {{
                background-color: #555555;
                border-radius: 6px;
                min-height: 20px;
                margin: 2px;
            }}
            QScrollBar::handle:vertical:hover {{
                background-color: #666666;
            }}
            QScrollBar::handle:vertical:pressed {{
                background-color: #777777;
            }}
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
                border: none;
                background: none;
                height: 0px;
            }}
            QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {{
                background: none;
            }}
        """)

        # Keep width and height fixed
        self.object_table.setFixedWidth(300)
        self.object_table.setMaximumHeight(700)  # Ensure scroll bar appears when needed
        self.object_table.setMinimumHeight(300)  # Minimum height for table
        
        # Add the table directly to tracker view layout
        tracker_view_layout.addWidget(self.object_table)
        
        # Highlight unidentified objects in red
        self.highlight_unidentified_objects()
        
        # Add tracker view to stacked widget
        self.tracker_stack.addWidget(tracker_view)  # index 0
        
        # View 2: List Object (statistics summary)
        list_view = QWidget()
        list_view_layout = QVBoxLayout(list_view)
        list_view_layout.setContentsMargins(10, 10, 10, 10)
        list_view_layout.setSpacing(15)
        
        # Create statistics labels with modern styling
        stats_style = f"""
            QLabel {{
                font-family: 'Segoe UI', Arial;
                font-size: 14px;
                font-weight: bold;
                padding: 10px;
                border-radius: 5px;
                background-color: {self.bg_color};
                border: 1px solid {self.border_color};
                min-height: 30px;
            }}
        """
        
        # Circle statistics - PURPLE like Picked Objects
        self.circle_stat_label = QLabel("⚪ Circle: 0")
        self.circle_stat_label.setStyleSheet(stats_style + f"color: #9C27B0; border-left: 4px solid #9C27B0;")
        self.circle_stat_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        list_view_layout.addWidget(self.circle_stat_label)
        
        # Square statistics - BLUE like Picked Objects
        self.square_stat_label = QLabel("⬜ Square: 0")
        self.square_stat_label.setStyleSheet(stats_style + f"color: #2196F3; border-left: 4px solid #2196F3;")
        self.square_stat_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        list_view_layout.addWidget(self.square_stat_label)
        
        # Hexagon statistics - ORANGE like Picked Objects
        self.hexagon_stat_label = QLabel("⬢ Hexagon: 0")
        self.hexagon_stat_label.setStyleSheet(stats_style + f"color: #FF5722; border-left: 4px solid #FF5722;")
        self.hexagon_stat_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        list_view_layout.addWidget(self.hexagon_stat_label)
        
        # Unknown statistics - RED like Picked Objects
        self.unknown_stat_label = QLabel("❓ Unknown: 0")
        self.unknown_stat_label.setStyleSheet(stats_style + f"color: #ff4444; border-left: 4px solid #ff4444;")
        self.unknown_stat_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter) 
        list_view_layout.addWidget(self.unknown_stat_label)
        
        # Add stretch to push everything to top
        list_view_layout.addStretch()
        
        # Add list view to stacked widget
        self.tracker_stack.addWidget(list_view)  # index 1
        
        # Add stacked widget to right side
        right_side.addWidget(self.tracker_stack)

        # Add right side to main container - tỷ lệ nhỏ cho object table compact
        main_container.addLayout(right_side, 0)  # Không co giãn để giữ kích thước cố định

        # Add main container to layout
        layout.addLayout(main_container)
        
        # Bottom container for System Info and Completed
        bottom_container = QHBoxLayout()
        
        # System Info Group - Modified to use two rows
        info_group = self.create_group_box("🔔 System Info  ")
        info_group.setAlignment(Qt.AlignHCenter | Qt.AlignVCenter)
        info_layout = QGridLayout(info_group)  # Changed to QGridLayout
        info_layout.setSpacing(5)
        info_layout.setContentsMargins(5, 5, 5, 5)

        # Row 1: Labels
        info_layout.addWidget(QLabel("FPS:"), 0, 0, Qt.AlignCenter)
        info_layout.addWidget(QLabel("Objects:"), 0, 1, Qt.AlignCenter)
        info_layout.addWidget(QLabel("State:"), 0, 2, Qt.AlignCenter)
        info_layout.addWidget(QLabel("Conveyor:"), 0, 3, Qt.AlignCenter)
        
        # Row 2: Values
        self.fps_label_auto = QLabel("0.0")
        self.fps_label_auto.setStyleSheet(f"font-size: 10px; font-weight: bold; color: {self.accent_color}; text-align: center;")
        self.fps_label_auto.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.fps_label_auto, 1, 0, Qt.AlignCenter)
        
        self.object_count_label_auto = QLabel("0")
        self.object_count_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #FF9800; text-align: center;")
        self.object_count_label_auto.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.object_count_label_auto, 1, 1, Qt.AlignCenter)
        
        self.system_state_label_auto = QLabel("STOPPED")
        self.system_state_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444; text-align: center;")
        self.system_state_label_auto.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.system_state_label_auto, 1, 2, Qt.AlignCenter)
        
        self.conveyor_state_label_auto = QLabel("STOPPED")
        self.conveyor_state_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444; text-align: center;")
        self.conveyor_state_label_auto.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.conveyor_state_label_auto, 1, 3, Qt.AlignCenter)
        
        # Set equal column widths
        for col in range(4):
            info_layout.setColumnStretch(col, 1)
        
        # Statistics Group for picked objects with reset button
        completed_group_container = QWidget()
        completed_group_main_layout = QVBoxLayout(completed_group_container)
        completed_group_main_layout.setContentsMargins(0, 0, 0, 0)
        completed_group_main_layout.setSpacing(0)
        
        # Header with title and reset button
        header_layout = QHBoxLayout()
        header_layout.setContentsMargins(10, 5, 10, 5)
        
        # Title
        title_label = QLabel("📝 Picked Objects")
        title_label.setStyleSheet(f"""
            font-size: 13px;
            font-weight: bold;
            color: {self.accent_color};
        """)
        header_layout.addWidget(title_label)
        
        # Reset button
        self.reset_count_btn = QPushButton("🔄 Reset")
        self.reset_count_btn.setFixedSize(60, 25)
        self.reset_count_btn.setStyleSheet(f"""
            QPushButton {{
                background-color: #FF5722;
                color: white;
                border: none;
                padding: 2px 8px;
                border-radius: 3px;
                font-size: 10px;
                font-weight: bold;
            }}
            QPushButton:hover {{
                background-color: #FF7043;
            }}
            QPushButton:pressed {{
                background-color: #E64A19;
            }}
        """)
        self.reset_count_btn.clicked.connect(self.reset_count_with_confirmation)
        header_layout.addWidget(self.reset_count_btn)
        
        completed_group_main_layout.addLayout(header_layout)
        
        # Statistics content
        completed_group = QWidget()
        completed_group.setStyleSheet(f"""
            QWidget {{
                background-color: {self.panel_color};
                border: 1px solid {self.border_color};
                border-radius: 5px;
                padding: 5px;
            }}
        """)
        completed_layout = QGridLayout(completed_group)
        completed_layout.setSpacing(2)
        completed_layout.setContentsMargins(5, 5, 5, 5)
        
        # Square count
        square_label = QLabel("⬜ Square:")
        square_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #2196F3;")  # Blue color for square
        completed_layout.addWidget(square_label, 0, 0, Qt.AlignRight)
        self.square_count_label = QLabel("0")
        self.square_count_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #2196F3;")
        completed_layout.addWidget(self.square_count_label, 0, 1, Qt.AlignLeft)
        
        # Circle count
        circle_label = QLabel("⚪ Circle:")
        circle_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #9C27B0;")  # Purple color for circle
        completed_layout.addWidget(circle_label, 1, 0, Qt.AlignRight)
        self.circle_count_label = QLabel("0")
        self.circle_count_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #9C27B0;")
        completed_layout.addWidget(self.circle_count_label, 1, 1, Qt.AlignLeft)
        
        # Hexagon count
        hexagon_label = QLabel("⬢ Hexagon:")
        hexagon_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #FF5722;")  # Orange color for hexagon
        completed_layout.addWidget(hexagon_label, 0, 2, Qt.AlignRight)
        self.hexagon_count_label = QLabel("0")
        self.hexagon_count_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #FF5722;")
        completed_layout.addWidget(self.hexagon_count_label, 0, 3, Qt.AlignLeft)
        
        # Total count
        total_label = QLabel("Total:")
        total_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #4CAF50;")  # Green color for total
        completed_layout.addWidget(total_label, 1, 2, Qt.AlignRight)
        self.total_count_label = QLabel("0")
        self.total_count_label.setStyleSheet("font-size: 10px; font-weight: bold; color: #4CAF50;")
        completed_layout.addWidget(self.total_count_label, 1, 3, Qt.AlignLeft)
        
        completed_group_main_layout.addWidget(completed_group)
        
        # Add System Info and Completed to bottom container
        bottom_container.addWidget(info_group, 7)  # 70% width
        bottom_container.addWidget(completed_group_container, 3)  # 30% width
        
        # Add bottom container to main layout
        layout.addLayout(bottom_container)
        
        # Initialize shape counters
        self.square_sent_count = 0
        self.circle_sent_count = 0
        self.hexagon_sent_count = 0
        self.total_sent_count = 0
        
        # Connect tab switching functionality
        self.tracker_btn.clicked.connect(self.switch_to_tracker_view)
        self.list_btn.clicked.connect(self.switch_to_list_view)
        
        # Set default view
        self.tracker_stack.setCurrentIndex(0)  # Show tracker view by default

        return widget

    def periodic_stats_update(self):
        """Cập nhật định kỳ bảng statistics với màu sắc đúng"""
        try:
            # Cập nhật statistics view nếu đang hiển thị
            if hasattr(self, 'tracker_stack') and self.tracker_stack.currentIndex() == 1:
                self.update_statistics_view()
            
            # Đảm bảo màu sắc được áp dụng đúng cho các label
            if hasattr(self, 'circle_stat_label'):
                self.circle_stat_label.setStyleSheet(f"""
                    QLabel {{
                        font-family: 'Segoe UI', Arial;
                        font-size: 14px;
                        font-weight: bold;
                        padding: 10px;
                        border-radius: 5px;
                        background-color: {self.bg_color};
                        border: 1px solid {self.border_color};
                        min-height: 30px;
                        color: #9C27B0; 
                        border-left: 4px solid #9C27B0;
                    }}
                """)
            
            if hasattr(self, 'square_stat_label'):
                self.square_stat_label.setStyleSheet(f"""
                    QLabel {{
                        font-family: 'Segoe UI', Arial;
                        font-size: 14px;
                        font-weight: bold;
                        padding: 10px;
                        border-radius: 5px;
                        background-color: {self.bg_color};
                        border: 1px solid {self.border_color};
                        min-height: 30px;
                        color: #2196F3; 
                        border-left: 4px solid #2196F3;
                    }}
                """)
            
            if hasattr(self, 'hexagon_stat_label'):
                self.hexagon_stat_label.setStyleSheet(f"""
                    QLabel {{
                        font-family: 'Segoe UI', Arial;
                        font-size: 14px;
                        font-weight: bold;
                        padding: 10px;
                        border-radius: 5px;
                        background-color: {self.bg_color};
                        border: 1px solid {self.border_color};
                        min-height: 30px;
                        color: #FF5722; 
                        border-left: 4px solid #FF5722;
                    }}
                """)
            
            if hasattr(self, 'unknown_stat_label'):
                self.unknown_stat_label.setStyleSheet(f"""
                    QLabel {{
                        font-family: 'Segoe UI', Arial;
                        font-size: 14px;
                        font-weight: bold;
                        padding: 10px;
                        border-radius: 5px;
                        background-color: {self.bg_color};
                        border: 1px solid {self.border_color};
                        min-height: 30px;
                        color: #ff4444; 
                        border-left: 4px solid #ff4444;
                    }}
                """)
            
            # Force UI update
            QApplication.processEvents()
            
        except Exception as e:
            self.log_message(f"❌ Error in periodic_stats_update: {e}")
    
    def reset_count_with_confirmation(self):
        """Reset count with confirmation dialog"""
        reply = QMessageBox.question(
            self, 
            'Confirm Reset', 
            '⚠️ Are you sure you want to reset all statistics?\n\n'
            'This action will:\n'
            '• Reset all counters to 0\n'
            '• Clear sent object history\n'
            '• Cannot be undone\n\n'
            'Continue?',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )

        if reply == QMessageBox.Yes:
            # Reset all counters
            self.square_sent_count = 0
            self.circle_sent_count = 0
            self.hexagon_sent_count = 0
            self.total_sent_count = 0
            
            # Reset sent_objects - hệ thống đếm độc lập
            self.sent_objects.clear()
            
            # Reset trong processing thread
            if hasattr(self, 'processing_thread'):
                self.processing_thread.counted_objects.clear()
                # IMPORTANT: Clear sent_commands list to reset status display
                self.processing_thread.sent_commands.clear()
                # Reset object tracker để đồng bộ với bộ đếm
                if hasattr(self.processing_thread, 'object_tracker'):
                    self.processing_thread.object_tracker.reset()
            
            # Cập nhật UI
            self.force_update_count_display()
            # Refresh object table to reflect reset status
            self.refresh_object_table()
            
            # Log message
            self.log_message("🔄 Successfully reset all counters and sent status")
            
            # Show success message
            QMessageBox.information(
                self, 
                'Reset Successful', 
                '✅ Successfully reset all statistics!'
            )
        else:
            self.log_message("❌ Reset statistics cancelled")

    def create_manual_display(self):
        """Create MANUAL mode display"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setSpacing(10)

        # Title
        title = QLabel("🕹️ MANUAL JOG CONTROL")
        title.setStyleSheet(f"""
            color: {self.accent_color};
            font-size: 16px;
            font-weight: bold;
            padding: 10px;
        """)
        title.setAlignment(Qt.AlignCenter)
        layout.addWidget(title)

        # JOG Control
        jog_group = self.create_group_box("🔧 Joint Control")
        jog_layout = QGridLayout(jog_group)
        jog_layout.setSpacing(10)

        # Joint controls
        joint_labels = ["Joint 1:", "Joint 2:", "Joint 3:"]
        self.joint_buttons = []
        
        for i, label in enumerate(joint_labels):
            lbl = QLabel(label)
            lbl.setStyleSheet(f"color: {self.text_color}; font-size: 12px; font-weight: bold;")
            jog_layout.addWidget(lbl, i, 0)
            
            minus_btn = self.create_button(f"➖J{i+1}", "#ff4444")
            minus_btn.setFixedSize(80, 40)
            plus_btn = self.create_button(f"J{i+1}➕", "#4CAF50")
            plus_btn.setFixedSize(80, 40)
            
            jog_layout.addWidget(minus_btn, i, 1)
            jog_layout.addWidget(plus_btn, i, 2)
            self.joint_buttons.append((minus_btn, plus_btn))

        layout.addWidget(jog_group)

        # Control buttons
        control_group = self.create_group_box("🎛️ System Control")
        control_layout = QGridLayout(control_group)
        control_layout.setSpacing(10)

        self.home_btn = self.create_button("🏠 HOME", "#2196F3")
        self.home_btn.setFixedHeight(40)
        self.ready_btn = self.create_button("📍 READY", "#795548")
        self.ready_btn.setFixedHeight(40)
        self.gripper_on_btn = self.create_button("✊ GRIPPER ON", "#9C27B0")
        self.gripper_on_btn.setFixedHeight(40)
        self.gripper_off_btn = self.create_button("✋ GRIPPER OFF", "#607D8B")
        self.gripper_off_btn.setFixedHeight(40)

        control_layout.addWidget(self.home_btn, 0, 0)
        control_layout.addWidget(self.ready_btn, 0, 1)
        control_layout.addWidget(self.gripper_on_btn, 1, 0)
        control_layout.addWidget(self.gripper_off_btn, 1, 1)

        layout.addWidget(control_group)
        
        # Conveyor Control Group
        conveyor_group = self.create_group_box("🔄 Conveyor Control")
        conveyor_layout = QGridLayout(conveyor_group)
        conveyor_layout.setSpacing(10)
        
        self.conveyor_on_btn = self.create_button("🔄 CONVEYOR ON", "#4CAF50")
        self.conveyor_on_btn.setFixedHeight(40)
        self.conveyor_off_btn = self.create_button("⏹ CONVEYOR OFF", "#F44336")
        self.conveyor_off_btn.setFixedHeight(40)
        
        # Speed label - moved to center column
        speed_label = QLabel("Speed:")
        speed_label.setStyleSheet(f"color: {self.text_color}; font-size: 12px; font-weight: bold;")
        speed_label.setAlignment(Qt.AlignCenter)
        
        self.conveyor_speed_label = QLabel("0.0 mm/s")
        self.conveyor_speed_label.setStyleSheet(f"""
            color: #4CAF50;
            font-size: 12px;
            font-weight: bold;
            background-color: {self.bg_color};
            border: 1px solid {self.border_color};
            border-radius: 3px;
            padding: 5px;
        """)
        self.conveyor_speed_label.setAlignment(Qt.AlignCenter)
        
        # Layout arrangement - buttons on sides, speed in middle
        conveyor_layout.addWidget(self.conveyor_on_btn, 0, 0)
        conveyor_layout.addWidget(speed_label, 0, 1)
        conveyor_layout.addWidget(self.conveyor_off_btn, 1, 0)
        conveyor_layout.addWidget(self.conveyor_speed_label, 1, 1)
        
        layout.addWidget(conveyor_group)
        
        # Create horizontal layout for System Info and History
        info_history_layout = QHBoxLayout()
        
        # System Info - Moved from control panel to replace history
        info_group = self.create_group_box("📊 System Info")
        info_layout = QGridLayout(info_group)
        info_layout.setSpacing(3)

        # Row 1: Titles
        info_layout.addWidget(QLabel("FPS"), 0, 0, Qt.AlignCenter)
        info_layout.addWidget(QLabel("Objects"), 0, 1, Qt.AlignCenter)
        info_layout.addWidget(QLabel("State"), 0, 2, Qt.AlignCenter)
        info_layout.addWidget(QLabel("Conveyor"), 0, 3, Qt.AlignCenter)

        # Row 2: Values
        self.fps_label_manual = QLabel("0.0")
        self.fps_label_manual.setStyleSheet(f"font-size: 10px; font-weight: bold; color: {self.accent_color}; text-align: center;")
        self.fps_label_manual.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.fps_label_manual, 1, 0, Qt.AlignCenter)

        self.object_count_label_manual = QLabel("0")
        self.object_count_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #FF9800; text-align: center;")
        self.object_count_label_manual.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.object_count_label_manual, 1, 1, Qt.AlignCenter)

        self.system_state_label_manual = QLabel("STOPPED")
        self.system_state_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444; text-align: center;")
        self.system_state_label_manual.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.system_state_label_manual, 1, 2, Qt.AlignCenter)

        self.conveyor_state_label_manual = QLabel("STOPPED")
        self.conveyor_state_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444; text-align: center;")
        self.conveyor_state_label_manual.setAlignment(Qt.AlignCenter)
        info_layout.addWidget(self.conveyor_state_label_manual, 1, 3, Qt.AlignCenter)

        # Set equal column widths
        for col in range(4):
            info_layout.setColumnStretch(col, 1)
        
        # Manual Log - Moved to right side
        manual_log_group = self.create_group_box("📋 Command History")
        manual_log_layout = QVBoxLayout(manual_log_group)
        
        self.manual_log_text = QTextEdit()
        self.manual_log_text.setMinimumHeight(120)
        self.manual_log_text.setReadOnly(True)
        self.manual_log_text.setStyleSheet(f"""
            QTextEdit {{
                background-color: #1a1a1a;
                color: #00ff00;
                border: 1px solid {self.border_color};
                font-family: 'Consolas';
                font-size: 10px;
                padding: 2px;
            }}
        """)
        
        # Add a clear log button
        manual_log_controls = QHBoxLayout()
        clear_manual_log_btn = self.create_button("Clear Log", "#666666")
        clear_manual_log_btn.setFixedHeight(25)
        clear_manual_log_btn.clicked.connect(self.clear_manual_log)

        manual_log_controls.addStretch()
        manual_log_controls.addWidget(clear_manual_log_btn)
        manual_log_controls.setContentsMargins(0, 0, 5, 0)
        
        manual_log_layout.addWidget(self.manual_log_text)
        manual_log_layout.addLayout(manual_log_controls)
        
        # Add both panels to the horizontal layout
        info_history_layout.addWidget(info_group)
        info_history_layout.addWidget(manual_log_group)
        
        # Add the horizontal layout to the main layout
        layout.addLayout(info_history_layout)

        # Disable all buttons initially
        for minus_btn, plus_btn in self.joint_buttons:
            minus_btn.setEnabled(False)
            plus_btn.setEnabled(False)
        
        for btn in [self.home_btn, self.ready_btn, self.gripper_on_btn, 
                    self.gripper_off_btn, self.conveyor_on_btn, self.conveyor_off_btn]:
            btn.setEnabled(False)

        layout.addStretch()

        return widget

    def setup_connections(self):
        """Thiáº¿t láº­p káº¿t ná»'i tÃ­n hiá»‡u"""
        # Connection buttons
        self.camera_connect_btn.clicked.connect(self.connect_camera)
        self.camera_disconnect_btn.clicked.connect(self.disconnect_camera)
        self.arduino_connect_btn.clicked.connect(self.connect_arduino)
        self.arduino_disconnect_btn.clicked.connect(self.disconnect_arduino)

        # Mode selection
        self.auto_mode_btn.clicked.connect(self.select_auto_mode)
        self.manual_mode_btn.clicked.connect(self.select_manual_mode)

        # AUTO mode
        self.start_auto_btn.clicked.connect(self.start_auto_processing)
        self.stop_auto_btn.clicked.connect(self.stop_auto_processing)
        self.switch_to_manual_btn.clicked.connect(self.switch_to_manual_mode)

        # MANUAL mode
        self.start_manual_btn.clicked.connect(self.start_manual_control)
        self.stop_manual_btn.clicked.connect(self.stop_manual_control)
        self.switch_to_auto_btn.clicked.connect(self.switch_to_auto_mode)

        # JOG buttons
        self.joint_buttons[0][0].clicked.connect(lambda: self.send_jog_command("J1-"))
        self.joint_buttons[0][1].clicked.connect(lambda: self.send_jog_command("J1+"))
        self.joint_buttons[1][0].clicked.connect(lambda: self.send_jog_command("J2-"))
        self.joint_buttons[1][1].clicked.connect(lambda: self.send_jog_command("J2+"))
        self.joint_buttons[2][0].clicked.connect(lambda: self.send_jog_command("J3-"))
        self.joint_buttons[2][1].clicked.connect(lambda: self.send_jog_command("J3+"))

        self.home_btn.clicked.connect(lambda: self.send_jog_command("HOME"))
        self.ready_btn.clicked.connect(lambda: self.send_jog_command("READY"))
        self.gripper_on_btn.clicked.connect(lambda: self.send_jog_command("GRIPPER_ON"))
        self.gripper_off_btn.clicked.connect(lambda: self.send_jog_command("GRIPPER_OFF"))
        self.conveyor_on_btn.clicked.connect(lambda: self.send_jog_command("CONVEYOR_ON"))
        self.conveyor_off_btn.clicked.connect(lambda: self.send_jog_command("CONVEYOR_OFF"))

        # Thiết lập tham chiếu parent cho processing thread
        self.processing_thread.set_parent(self)

        # Thread signals
        self.processing_thread.frame_ready.connect(self.update_main_frame)
        self.processing_thread.opening_ready.connect(self.update_opening_frame)
        self.processing_thread.object_detected.connect(self.add_detected_object)
        self.processing_thread.stats_updated.connect(self.update_stats)
        self.processing_thread.arduino_ready_signal.connect(self.on_arduino_ready)
        # REMOVED: Duplicate connection - force_update_count_display đã được gọi trong on_arduino_ready
        self.processing_thread.status_updated.connect(self.update_object_status)  # TÁCH BIỆT: Cập nhật trạng thái object
        self.processing_thread.emc_detected.connect(self.on_emc_detected)
        self.processing_thread.conveyor_status_updated.connect(self.update_conveyor_status)
        self.processing_thread.system_status_changed.connect(self.update_system_status_display)
        self.processing_thread.count_updated.connect(self.force_update_count_display)  # NON-BLOCKING count update

        # Settings - Kết nối các settings từ Settings Panel
        self.show_opening_check.stateChanged.connect(self.toggle_opening_frame)
        self.show_info_on_frame_check.stateChanged.connect(self.toggle_info_on_frame)
        self.threshold_spin.valueChanged.connect(self.update_processing_settings)
        self.kernel_size_spin.valueChanged.connect(self.update_processing_settings)
        self.min_area_spin.valueChanged.connect(self.update_processing_settings)
        self.max_area_spin.valueChanged.connect(self.update_processing_settings)
        self.display_width_spin.valueChanged.connect(self.update_processing_settings)
        self.display_height_spin.valueChanged.connect(self.update_processing_settings)
        self.x_gr_spin.valueChanged.connect(self.update_processing_settings)
        self.y_gr_spin.valueChanged.connect(self.update_processing_settings)
        self.x_pixel_spin.valueChanged.connect(self.update_processing_settings)
        self.y_pixel_spin.valueChanged.connect(self.update_processing_settings)
        # Manual conveyor button connections
        self.conveyor_on_btn.clicked.connect(self.manual_conveyor_on)
        self.conveyor_off_btn.clicked.connect(self.manual_conveyor_off)
        # Initialize button states
        self.update_mode_buttons()

    @pyqtSlot(str)
    def update_system_status_display(self, status):
        """Cập nhật hiển thị System Status dựa trên thông báo từ camera frame"""
        
        # QUAN TRỌNG: Cập nhật system_status
        self.system_status = status
        
        # Xác định màu sắc và text hiển thị
        if status == "RUNNING":
            display_text = "RUNNING"
            color_style = "font-size: 10px; font-weight: bold; color: #4CAF50;"  # Xanh lá
        elif status == "STOPPED":
            display_text = "STOPPED"
            color_style = "font-size: 10px; font-weight: bold; color: #ff4444;"  # Đỏ
            # FORCE conveyor status khi system STOPPED
            self.conveyor_status = "STOPPED"
            self.conveyor_speed = 0.0
            self.conveyor_stable = False
        elif status == "EMERGENCY":
            display_text = "EMERGENCY"
            color_style = "font-size: 10px; font-weight: bold; color: #FF0000;"  # Đỏ đậm
            # FORCE conveyor status khi system EMERGENCY
            self.conveyor_status = "STOPPED"
            self.conveyor_speed = 0.0
            self.conveyor_stable = False
        else:
            display_text = "UNKNOWN"
            color_style = "font-size: 10px; font-weight: bold; color: #888888;"  # Xám
        
        # Cập nhật label trong AUTO mode
        if hasattr(self, 'system_state_label_auto'):
            self.system_state_label_auto.setText(display_text)
            self.system_state_label_auto.setStyleSheet(color_style)
        
        # Cập nhật label trong MANUAL mode (nếu cần)
        if hasattr(self, 'system_state_label_manual'):
            self.system_state_label_manual.setText(display_text)
            self.system_state_label_manual.setStyleSheet(color_style)
        
        # QUAN TRỌNG: Force update conveyor UI ngay lập tức
        self.update_conveyor_ui_both_modes()
        
        # Log để debug
        # self.log_message(f"🔄 System Status updated from camera: {display_text}")
    
    def update_mode_buttons(self):
        """Cập nhật trạng thái các nút dựa vào mode hiện tại và trạng thái running"""
        # Đảm bảo nút chọn mode luôn hiển thị
        self.auto_mode_btn.setVisible(True)
        self.manual_mode_btn.setVisible(True)
        
        # Enable/disable based on current mode
        if self.current_mode == "NONE":
            self.auto_mode_btn.setEnabled(True)
            self.manual_mode_btn.setEnabled(True)
        elif self.current_mode == "AUTO":
            self.auto_mode_btn.setEnabled(False)
            self.manual_mode_btn.setEnabled(not self.mode_running)
        elif self.current_mode == "MANUAL":
            self.auto_mode_btn.setEnabled(not self.mode_running)
            self.manual_mode_btn.setEnabled(False)
        
        # System state affects operation buttons
        if self.current_mode == "NONE":
            # Disable switch buttons
            self.switch_to_auto_btn.setEnabled(False)
            self.switch_to_manual_btn.setEnabled(False)
            
            # Disable all control buttons
            self.start_auto_btn.setEnabled(False)
            self.stop_auto_btn.setEnabled(False)
            self.start_manual_btn.setEnabled(False)
            self.stop_manual_btn.setEnabled(False)
            
        elif self.current_mode == "AUTO":
            # Only enable manual switch when auto is stopped
            self.switch_to_manual_btn.setEnabled(not self.mode_running)
            self.switch_to_auto_btn.setEnabled(False)
            
            # Enable/disable control buttons based on running state
            self.start_auto_btn.setEnabled(not self.mode_running)
            self.stop_auto_btn.setEnabled(self.mode_running)
            self.start_manual_btn.setEnabled(False)
            self.stop_manual_btn.setEnabled(False)
            
        elif self.current_mode == "MANUAL":
            # Only enable auto switch when manual is stopped
            self.switch_to_auto_btn.setEnabled(not self.mode_running)
            self.switch_to_manual_btn.setEnabled(False)
            
            # Enable/disable control buttons based on running state
            self.start_manual_btn.setEnabled(not self.mode_running)
            self.stop_manual_btn.setEnabled(self.mode_running)
            self.start_auto_btn.setEnabled(False)
            self.stop_auto_btn.setEnabled(False)

    def start_auto_processing(self):
        """Bắt đầu xử lý AUTO"""
        # Check if EMC is active
        if hasattr(self, 'processing_thread') and self.processing_thread.emc_active:
            QMessageBox.warning(self, "⚠️ Cảnh báo EMC", 
                              "❌ Không thể khởi động hệ thống!\n\n"
                              "Hệ thống đang trong chế độ Dừng Khẩn Cấp (EMC).\n"
                              "Vui lòng kiểm tra và reset hệ thống trước khi tiếp tục.",
                              QMessageBox.Ok)
            self.log_message("❌ Không thể khởi động - Hệ thống đang trong chế độ EMC")
            return
            
        if not self.camera:
            self.log_message("🤖 Camera not connected")
            return
            
        if self.current_mode != "AUTO":
            self.log_message("🤖 Not in AUTO mode")
            return
        
        # Update settings before starting
        self.update_processing_settings()
        
        # Enable status display on frame for AUTO mode
        self.processing_thread.set_show_status_on_frame(True)
        # KHÔNG cập nhật trạng thái system ở đây, chỉ hiển thị trạng thái trên frame
        
        # Ensure Arduino's current_mode is set to AUTO
        if self.arduino:
            self.arduino.current_mode = "AUTO"
            # Initialize conveyor status
            self.conveyor_stable = False
            self.conveyor_status = "UNKNOWN"
            self.conveyor_speed = 0.0
            # Pass conveyor status to processing thread
            self.processing_thread.conveyor_stable = self.conveyor_stable
            self.processing_thread.conveyor_speed = self.conveyor_speed
        
        # Gửi lệnh SET_AUTO và START đến Arduino
        if self.arduino and self.arduino.ser:
            try:
                # Gửi lệnh SET_AUTO trước
                self.arduino.ser.write(b"SET_AUTO\n")
                self.arduino.ser.flush()
                self.log_message("Đã gửi lệnh SET_AUTO đến Arduino")
                
                # Đợi một chút để Arduino xử lý
                time.sleep(0.5)
                
                # Sau đó gửi lệnh START
                self.arduino.ser.write(b"START\n")
                self.arduino.ser.flush()
                self.log_message("Đã gửi lệnh START đến Arduino")
                self.log_message("Đang chờ phản hồi từ Arduino...")
            except Exception as e:
                self.log_message(f"Lỗi khi gửi lệnh: {e}")
        
        # Start processing thread - CRITICAL FIX
        self.processing_thread.running = True
        self.processing_thread.set_manual_mode(False)  # Ensure AUTO mode processing
        if not self.processing_thread.isRunning():
            self.log_message("🎬 Starting VisionThread for image processing")
            self.processing_thread.start()
        else:
            self.log_message("✅ VisionThread already running")
        
        # CRITICAL FIX: Ensure FrameCaptureThread is running
        if hasattr(self, 'frame_capture_thread') and self.frame_capture_thread is not None and self.camera:
            if not self.frame_capture_thread.isRunning():
                self.log_message("🎥 Starting FrameCaptureThread for AUTO mode")
                self.frame_capture_thread.start()
        elif self.camera and (not hasattr(self, 'frame_capture_thread') or self.frame_capture_thread is None):
            # Frame capture thread was not created yet (camera connected after init)
            self.log_message("🎥 Creating and starting FrameCaptureThread for AUTO mode")
            self.frame_capture_thread = FrameCaptureThread(self.camera, self.frame_queue)
            self.frame_capture_thread.start()
        
        # Update UI - chỉ cập nhật trạng thái nút, không cập nhật trạng thái hệ thống
        self.mode_running = True
        self.update_mode_buttons()
        self.start_auto_btn.setEnabled(False)
        self.stop_auto_btn.setEnabled(True)
        
        # Trạng thái hệ thống sẽ được cập nhật thông qua phản hồi từ Arduino
        # trong hàm process_serial_messages
        
        # Không cần set conveyor status ở đây nữa vì sẽ được xử lý trong process_serial_messages
        # dựa trên phản hồi từ Arduino
        
        self.update_mode_buttons()  # Make sure buttons are updated after system state change
        
        self.log_message("🅰️ AUTO processing started - Đang chờ phản hồi từ Arduino")

    def start_camera_display(self):
        """Start thread hiá»ƒn thá»‹ camera"""
        try:
            # Update main frame label to show camera feed
            if self.camera:
                self.main_frame_label.setText("📷 Camera Connected")
                # Update processing settings
                self.update_processing_settings()
            
        except Exception as e:
            self.log_message(f"🤖 Error starting camera display: {e}")

    def update_camera_display(self, frame):
        """Update camera display"""
        try:
            if frame is not None and hasattr(self, 'camera_label'):
                # Convert to QPixmap
                height, width, channel = frame.shape
                bytes_per_line = 3 * width
                q_image = QImage(frame.data, width, height, bytes_per_line, QImage.Format_RGB888)
                pixmap = QPixmap.fromImage(q_image)
                
                # Scale to fit label
                scaled_pixmap = pixmap.scaled(
                    self.camera_label.size(), 
                    Qt.KeepAspectRatio, 
                    Qt.SmoothTransformation
                )
                
                self.camera_label.setPixmap(scaled_pixmap)
                
        except Exception as e:
            print(f"Error updating camera display: {e}")

    def disconnect_camera(self):
        """Ngắt kết nối camera"""
        if self.processing_thread.running:
            self.stop_auto_processing()

        # CRITICAL FIX: Stop FrameCaptureThread
        if hasattr(self, 'frame_capture_thread') and self.frame_capture_thread is not None:
            if self.frame_capture_thread.isRunning():
                self.log_message("🛑 Stopping FrameCaptureThread")
                self.frame_capture_thread.stop()
                self.frame_capture_thread.wait(1000)  # Wait up to 1 second

        if self.camera:
            self.camera.close()
            self.camera = None

        self.camera_connect_btn.setEnabled(True)
        self.camera_disconnect_btn.setEnabled(False)
        self.camera_status_label.setText("🤖 Disconnected")
        self.camera_status_label.setStyleSheet("color: #ff4444; font-size: 10px;")
        self.main_frame_label.setText("📷 Camera disconnected")
        self.log_message ( "🤖 Camera disconnected")

    def connect_arduino(self):
        """Kết nối với Arduino với logic cải thiện"""
        port = self.com_port_combo.currentText()
        
        try:
            self.log_message(f"🔌 Attempting to connect to Arduino on {port}...")
            
            # Tạo đối tượng Arduino
            self.arduino = arduinoGT(port=port, baudrate=115200)
            
            # Mở kết nối serial
            if not self.arduino.open_serial():
                self.log_message("❌ Failed to open serial connection")
                self.arduino = None
                return
                
            self.log_message("🔌 Serial connection opened successfully")
            self.log_message("⏳ Waiting for Arduino initialization...")
            
            # Đợi Arduino khởi động - SỬA LỖI CHÍNH Ở ĐÂY
            start_time = time.time()
            arduino_initialized = False
            
            while time.time() - start_time < 15.0:  # Tăng timeout lên 15s
                if self.arduino.ser and self.arduino.ser.in_waiting > 0:
                    try:
                        message = self.arduino.ser.readline().decode('utf-8', errors='ignore').strip()
                        if message:
                            self.log_message(f"Arduino: {message}")
                            
                            # CHỈ CẦN 1 TRONG CÁC MESSAGE SAU LÀ ĐỦ
                            if ("READY_FOR_MODE_SELECTION" in message or 
                                "HE THONG DANG CHAY" in message):
                                arduino_initialized = True
                                self.log_message("✅ Arduino initialization confirmed!")
                                break
                                
                    except Exception as e:
                        self.log_message(f"Error reading Arduino message: {e}")
                
                time.sleep(0.1)
            
            # KIỂM TRA KẾT QUẢ - LOGIC MỚI ĐÚNG
            if arduino_initialized:
                # Cập nhật UI
                self.arduino_status_label.setText("● Connected")
                self.arduino_status_label.setStyleSheet("color: #4CAF50; font-size: 10px;")
                self.arduino_connect_btn.setEnabled(False)
                self.arduino_disconnect_btn.setEnabled(True)
                
                # Enable mode selection buttons
                self.auto_mode_btn.setEnabled(True)
                self.manual_mode_btn.setEnabled(True)
                
                # Cập nhật processing thread
                self.processing_thread.set_arduino(self.arduino)
                
                # CRITICAL: Khởi tạo và start ArduinoThread
                if hasattr(self, 'arduino_thread') and self.arduino_thread is not None:
                    # Stop old thread if running
                    if self.arduino_thread.isRunning():
                        self.arduino_thread.stop()
                        self.arduino_thread.wait()
                
                # Create new ArduinoThread
                self.arduino_thread = ArduinoThread(self.arduino, self.cmd_queue)
                # Connect signals
                self.arduino_thread.status_updated.connect(self.log_message)
                self.arduino_thread.error_occurred.connect(self.log_message)
                # START the thread
                self.arduino_thread.start()
                self.log_message("🤖 ArduinoThread started - ready to receive commands")
                
                self.log_message("✅ Arduino connected successfully!")
                self.log_message("🎯 Please select operation mode (AUTO or MANUAL)")
                
            else:
                # Kết nối thất bại
                self.log_message("❌ Arduino initialization timeout")
                self.log_message("⚠️  No valid response received within 15 seconds")
                if self.arduino:
                    self.arduino.close_serial()
                self.arduino = None
                
        except Exception as e:
            self.log_message(f"❌ Arduino connection error: {e}")
            if self.arduino:
                self.arduino.close_serial()
            self.arduino = None



    def disconnect_arduino(self):
        """Ngắt kết nối Arduino"""
        # Stop ArduinoThread first
        if hasattr(self, 'arduino_thread') and self.arduino_thread is not None:
            if self.arduino_thread.isRunning():
                self.arduino_thread.stop()
                self.arduino_thread.wait()
                self.log_message("🤖 ArduinoThread stopped")
        
        if self.arduino:
            self.arduino.close_serial()
            self.arduino = None

        self.arduino_connect_btn.setEnabled(True)
        self.arduino_disconnect_btn.setEnabled(False)
        self.arduino_status_label.setText("🤖 Disconnected")
        self.arduino_status_label.setStyleSheet("color: #ff4444; font-size: 10px;")
        self.log_message("Arduino disconnected")

    def select_manual_mode(self):
        """Chọn MANUAL mode - chỉ thay đổi UI, không gửi lệnh đến Arduino"""
        if not self.arduino or not self.arduino.ser or not self.arduino.ser.is_open:
            QMessageBox.warning(self, "Warning", "Please connect Arduino first!")
            return
        
        try:
            self.log_message("🕹️ Selecting MANUAL mode (UI only)...")
            
            # Chỉ gọi hàm switch_to_manual_mode để thay đổi UI
            self.switch_to_manual_mode()
            
            # Đảm bảo mode_stack hiển thị trang MANUAL
            self.mode_stack.setCurrentIndex(2)  # MANUAL page
            self.display_stack.setCurrentIndex(1)  # MANUAL display
            
            # Đảm bảo nút Start MANUAL được hiển thị và Stop MANUAL bị ẩn
            self.start_manual_btn.setEnabled(True)
            self.stop_manual_btn.setEnabled(False)
            
            # Cập nhật mode
            self.current_mode = "MANUAL"
            if self.arduino:
                self.arduino.current_mode = "MANUAL"
            
            # Update mode label
            self.current_mode_label.setText("● MANUAL MODE ACTIVE")
            self.current_mode_label.setStyleSheet(f"""
                QLabel {{
                    font-size: 11px;
                    font-weight: bold;
                    color: #FF9800;
                    padding: 5px;
                    background-color: {self.bg_color};
                    border: 1px solid #FF9800;
                    border-radius: 3px;
                }}
            """)
            
            # Initialize conveyor status for manual mode
            self.conveyor_status = "STOPPED"
            self.conveyor_speed = 0.0
            self.conveyor_stable = False
            
            # Update conveyor UI
            self.update_conveyor_ui_both_modes()
            self.update_conveyor_speed_ui()
            
            # Update button states
            self.update_mode_buttons()
            
            # Thông báo cho người dùng
            self.log_message("✅ MANUAL mode UI activated. Press START to begin manual control.")
                
        except Exception as e:
            self.log_message(f"❌ Error selecting MANUAL mode: {e}")
            QMessageBox.critical(self, "Error", f"Error selecting MANUAL mode: {e}")


    def switch_to_manual_mode(self):
        """Chuyển từ AUTO sang MANUAL mode - chỉ thay đổi UI"""
        if self.current_mode != "AUTO":
            return
        # Dừng xử lý AUTO nếu đang chạy
        if self.mode_running:
            self.stop_auto_processing()
        # Đặt lại trạng thái mode_running để đảm bảo nút Start MANUAL được hiển thị
        self.mode_running = False
        # Chuyển UI sang MANUAL mode ngay lập tức
        self.mode_stack.setCurrentIndex(2)  # MANUAL page
        self.display_stack.setCurrentIndex(1)  # MANUAL display
        # Đảm bảo nút Start MANUAL được hiển thị và Stop MANUAL bị ẩn ngay lập tức
        self.start_manual_btn.setEnabled(True)
        self.stop_manual_btn.setEnabled(False)
        # Cập nhật mode
        self.current_mode = "MANUAL"
        if self.arduino:
            self.arduino.current_mode = "MANUAL"
        # Update mode label
        self.current_mode_label.setText("● MANUAL MODE ACTIVE")
        self.current_mode_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: #FF9800;
                padding: 5px;
                background-color: {self.bg_color};
                border: 1px solid #FF9800;
                border-radius: 3px;
            }}
        """)
        # Update button states
        self.update_mode_buttons()
        self.log_message("🕹️ Switched to MANUAL mode (UI only)")

    def switch_to_auto_mode(self):
        """Chuyển từ MANUAL sang AUTO mode - chỉ thay đổi UI"""
        if self.current_mode != "MANUAL":
            return
        # Dừng các controls manual nếu đang bật
        if self.mode_running:
            self.stop_manual_control()
        # Đặt lại trạng thái mode_running để đảm bảo nút Start AUTO được hiển thị
        self.mode_running = False
        # Chuyển UI sang AUTO mode ngay lập tức
        self.mode_stack.setCurrentIndex(1)  # AUTO page
        self.display_stack.setCurrentIndex(0)  # AUTO display
        # Đảm bảo nút Start AUTO được hiển thị và Stop AUTO bị ẩn ngay lập tức
        self.start_auto_btn.setEnabled(True)
        self.stop_auto_btn.setEnabled(False)
        # Cập nhật mode
        self.current_mode = "AUTO"
        if self.arduino:
            self.arduino.current_mode = "AUTO"
        # Update mode label
        self.current_mode_label.setText("● AUTO MODE ACTIVE")
        self.current_mode_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: #4CAF50;
                padding: 5px;
                background-color: {self.bg_color};
                border: 1px solid #4CAF50;
                border-radius: 3px;
            }}
        """)
        # Update button states
        self.update_mode_buttons()
        self.log_message("🅰️ Switched to AUTO mode (UI only)")

    def select_auto_mode(self):
        """Chọn AUTO mode - chỉ thay đổi UI, không gửi lệnh đến Arduino"""
        if not self.arduino or not self.arduino.ser or not self.arduino.ser.is_open:
            QMessageBox.warning(self, "Warning", "Please connect Arduino first!")
            return
        
        try:
            self.log_message("🅰️ Selecting AUTO mode (UI only)...")
            
            # Chỉ gọi hàm switch_to_auto_mode để thay đổi UI
            self.switch_to_auto_mode()
            
            # Đảm bảo mode_stack hiển thị trang AUTO
            self.mode_stack.setCurrentIndex(1)  # AUTO page
            self.display_stack.setCurrentIndex(0)  # AUTO display
            
            # Đảm bảo nút Start AUTO được hiển thị và Stop AUTO bị ẩn
            self.start_auto_btn.setEnabled(True)
            self.stop_auto_btn.setEnabled(False)
            
            # Cập nhật mode
            self.current_mode = "AUTO"
            if self.arduino:
                self.arduino.current_mode = "AUTO"
            
            # Update mode label
            self.current_mode_label.setText("● AUTO MODE ACTIVE")
            self.current_mode_label.setStyleSheet(f"""
                QLabel {{
                    font-size: 11px;
                    font-weight: bold;
                    color: #4CAF50;
                    padding: 5px;
                    background-color: {self.bg_color};
                    border: 1px solid #4CAF50;
                    border-radius: 3px;
                }}
            """)
            
            # Update button states
            self.update_mode_buttons()
            
            # Thông báo cho người dùng
            self.log_message("✅ AUTO mode UI activated. Press START to begin processing.")
                
        except Exception as e:
            self.log_message(f"❌ Error selecting AUTO mode: {e}")
            QMessageBox.critical(self, "Error", f"Error selecting AUTO mode: {e}")




    def exit_auto_mode(self):
        """ThoÃ¡t cháº¿ Ä'á»™ AUTO"""
        if self.processing_thread.running:
            self.stop_auto_processing()
        
        # Đảm bảo mode_running được đặt về False
        self.mode_running = False

        self.current_mode = "NONE"
        self.mode_stack.setCurrentIndex(0)
        self.current_mode_label.setText("🤖 NO MODE SELECTED")
        self.current_mode_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: #ff4444;
                padding: 5px;
                background-color: {self.bg_color};
                border: 1px solid #ff4444;
                border-radius: 3px;
            }}
        """)
        
        # Reset button states
        self.start_auto_btn.setEnabled(False)
        self.stop_auto_btn.setEnabled(False)
        self.start_manual_btn.setEnabled(False)
        self.stop_manual_btn.setEnabled(False)
        
        # Update button states
        self.update_mode_buttons()
        
        self.log_message("🚪 Exited AUTO mode")

    def exit_manual_mode(self):
        """Thoát chế độ MANUAL"""
        if self.processing_thread.running:
            self.processing_thread.set_manual_mode(False)
            
        # Đảm bảo mode_running được đặt về False
        self.mode_running = False
            
        # Reset Arduino về NONE mode
        if self.arduino and self.arduino.ser:
            try:
                # Clear buffers
                self.arduino.ser.reset_input_buffer()
                self.arduino.ser.reset_output_buffer()
                
                # Send reset command
                self.arduino.ser.write(b"RESET_MODE\n")
                self.arduino.ser.flush()
                
                # Wait for reset confirmation
                start_time = time.time()
                while (time.time() - start_time) < 2.0:
                    if self.arduino.ser.in_waiting > 0:
                        response = self.arduino.ser.readline().decode().strip()
                        self.log_message(f"Arduino: {response}")
                        if "MODE_RESET" in response:
                            break
                    time.sleep(0.1)
                
            except Exception as e:
                self.log_message(f"❌ Error resetting mode: {e}")
            
        # Disable all controls
        for minus_btn, plus_btn in self.joint_buttons:
            minus_btn.setEnabled(False)
            plus_btn.setEnabled(False)
        
        for btn in [self.home_btn, self.ready_btn, self.gripper_on_btn, 
                    self.gripper_off_btn, self.conveyor_on_btn, self.conveyor_off_btn]:
            btn.setEnabled(False)

        # Reset button states
        self.start_auto_btn.setEnabled(False)
        self.stop_auto_btn.setEnabled(False)
        self.start_manual_btn.setEnabled(False)
        self.stop_manual_btn.setEnabled(False)
            
        self.current_mode = "NONE"
        self.mode_stack.setCurrentIndex(0)
        self.current_mode_label.setText("🤖 NO MODE SELECTED")
        self.current_mode_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: #ff4444;
                padding: 5px;
                background-color: {self.bg_color};
                border: 1px solid #ff4444;
                border-radius: 3px;
            }}
        """)
        
        # Update button states
        self.update_mode_buttons()
        
        self.log_message("🚪 Exited MANUAL mode")

    def exit_application(self):
        """Exit application with confirmation"""
        reply = QMessageBox.question(self, 'Confirm Exit', 
                                   'Are you sure you want to exit the application?',
                                   QMessageBox.Yes | QMessageBox.No, 
                                   QMessageBox.No)
        
        if reply == QMessageBox.Yes:
            self.log_message("🚪 Exiting application...")
            
            # Stop all processes
            if hasattr(self, 'processing_thread') and self.processing_thread.running:
                self.processing_thread.running = False
                self.processing_thread.wait(1000)
            
            # Close camera
            if hasattr(self, 'camera') and self.camera:
                self.camera.close()
            
            # Close Arduino connection
            if hasattr(self, 'arduino') and self.arduino and self.arduino.ser:
                try:
                    self.arduino.ser.close()
                except:
                    pass
            
            # Close application
            QApplication.quit()

    def start_auto_process(self):
        """Start quá trình AUTO"""
        # Chuyển hướng đến phương thức start_auto_processing đã được triển khai
        self.start_auto_processing()

    def stop_auto_processing(self):
        """Dừng xử lý AUTO"""
        # KHÔNG cập nhật trạng thái hệ thống ở đây, chỉ gửi lệnh STOP đến Arduino
        # và để Arduino phản hồi lại trạng thái thực tế
        
        # Disable status display on frame
        self.processing_thread.set_show_status_on_frame(False)
        
        # Dừng thread xử lý
        self.processing_thread.running = False
        if self.processing_thread.isRunning():
            self.processing_thread.wait(1000)  # Đợi tối đa 1 giây
        
        # REMOVED: Frame capture thread is already running from camera connection

        # Update UI - chỉ cập nhật trạng thái nút, không cập nhật trạng thái hệ thống
        self.mode_running = False
        self.update_mode_buttons()
        self.start_auto_btn.setEnabled(True)
        self.stop_auto_btn.setEnabled(False)
        
        # Gửi lệnh STOP đến Arduino
        if self.arduino and self.arduino.ser:
            try:
                self.arduino.ser.write(b"STOP\n")
                self.arduino.ser.flush()
                self.log_message("Đã gửi lệnh STOP đến Arduino")
                self.log_message("Đang chờ phản hồi từ Arduino...")
            except Exception as e:
                self.log_message(f"Lỗi khi gửi lệnh STOP: {e}")
        
        # Tạm thời hiển thị STOPPING
        self.conveyor_status = "STOPPING"
        self.conveyor_stable = False
        if hasattr(self, 'processing_thread'):
            self.processing_thread.conveyor_stable = False
            self.processing_thread.conveyor_status = "STOPPING"
        
        # Update UI conveyor
        self.update_conveyor_ui_both_modes()
        
        self.update_mode_buttons()  # Make sure buttons are updated after system state change
        
        self.log_message("🛑 Đã gửi lệnh dừng đến Arduino, đang chờ phản hồi...")

    def start_manual_control(self):
        """Bắt đầu MANUAL control"""
        # Kiểm tra nếu EMC đang hoạt động
        if hasattr(self, 'processing_thread') and self.processing_thread.emc_active:
            QMessageBox.warning(self, "⚠️ Cảnh báo EMC", 
                              "❌ Không thể khởi động hệ thống!\n\n"
                              "Hệ thống đang trong chế độ Dừng Khẩn Cấp (EMC).\n"
                              "Vui lòng kiểm tra và reset hệ thống trước khi tiếp tục.",
                              QMessageBox.Ok)
            self.log_message("❌ Không thể khởi động MANUAL - Hệ thống đang trong chế độ EMC")
            return
            
        if not self.arduino:
            QMessageBox.warning(self, "Warning", "Please connect Arduino first!")
            return

        if self.current_mode != "MANUAL":
            QMessageBox.warning(self, "Warning", "Please select MANUAL mode first!")
            return

        # Gửi lệnh SET_MANUAL và START đến Arduino
        if self.arduino and self.arduino.ser:
            try:
                # Gửi lệnh SET_MANUAL trước
                self.arduino.ser.write(b"SET_MANUAL\n")
                self.arduino.ser.flush()
                self.log_message("📤 Đã gửi lệnh SET_MANUAL đến Arduino")
                
                # Đợi một chút để Arduino xử lý
                time.sleep(0.5)
                
                # Sau đó gửi lệnh START
                self.arduino.ser.write(b"START\n")
                self.arduino.ser.flush()
                self.log_message("📤 Đã gửi lệnh START đến Arduino")
                self.log_message("⏳ Đang chờ phản hồi từ Arduino...")
                
            except Exception as e:
                self.log_message(f"❌ Error sending commands: {e}")

        # Enable JOG controls
        for minus_btn, plus_btn in self.joint_buttons:
            minus_btn.setEnabled(True)
            plus_btn.setEnabled(True)

        for btn in [self.home_btn, self.ready_btn, self.gripper_on_btn,
                    self.gripper_off_btn, self.conveyor_on_btn, self.conveyor_off_btn]:
            btn.setEnabled(True)

        # Update UI - chỉ cập nhật trạng thái nút, không cập nhật trạng thái hệ thống
        self.mode_running = True
        self.update_mode_buttons()
        self.start_manual_btn.setEnabled(False)
        self.stop_manual_btn.setEnabled(True)
        
        # Khởi tạo trạng thái conveyor cho manual mode
        self.conveyor_status = "STOPPED"  # Mặc định là STOPPED
        self.conveyor_speed = 0.0
        self.conveyor_stable = False
        
        # Cập nhật UI conveyor
        self.update_conveyor_ui_both_modes()
        self.update_conveyor_speed_ui()

        # Trạng thái hệ thống sẽ được cập nhật thông qua phản hồi từ Arduino
        # trong hàm process_serial_messages

        self.log_message("🕹️ MANUAL control started - Đang chờ phản hồi từ Arduino")

    def stop_manual_control(self):
        """Dừng MANUAL control - chỉ ẩn controls và gửi lệnh STOP đến Arduino"""
        # Disable JOG controls
        for minus_btn, plus_btn in self.joint_buttons:
            minus_btn.setEnabled(False)
            plus_btn.setEnabled(False)
        
        for btn in [self.home_btn, self.ready_btn, self.gripper_on_btn, 
                    self.gripper_off_btn, self.conveyor_on_btn, self.conveyor_off_btn]:
            btn.setEnabled(False)

        # Update UI - chỉ cập nhật trạng thái nút, không cập nhật trạng thái hệ thống
        self.mode_running = False
        self.update_mode_buttons()
        self.start_manual_btn.setEnabled(True)
        self.stop_manual_btn.setEnabled(False)
        
        # Gửi lệnh STOP đến Arduino
        if self.arduino and self.arduino.ser:
            try:
                self.arduino.ser.write(b"STOP\n")
                self.arduino.ser.flush()
                self.log_message("Đã gửi lệnh STOP đến Arduino")
                self.log_message("Đang chờ phản hồi từ Arduino...")
            except Exception as e:
                self.log_message(f"Lỗi khi gửi lệnh STOP: {e}")
        
        # KHÔNG cập nhật trạng thái hệ thống ở đây, chỉ gửi lệnh STOP đến Arduino
        # và để Arduino phản hồi lại trạng thái thực tế trong hàm process_serial_messages
        
        self.manual_log_message("⏸ Manual controls deactivated - Đã gửi lệnh STOP đến Arduino")

    def send_jog_command(self, command):
        """Gửi lệnh JOG"""
        if not self.arduino or not self.arduino.ser:
            return

        if self.current_mode != "MANUAL":
            self.manual_log_message("❌ Not in MANUAL mode")
            return

        self.manual_log_message(f"🕹️ {command}")
        try:
            self.arduino.ser.write(f"{command}\n".encode())
            self.arduino.ser.flush()
            
            # Wait for response
            start_time = time.time()
            while (time.time() - start_time) < 2.0:
                if self.arduino.ser.in_waiting > 0:
                    response = self.arduino.ser.readline().decode().strip()
                    if response:
                        self.manual_log_message(f"✅ {response}")
                        return
                time.sleep(0.01)
            
            self.manual_log_message("❌ No response from Arduino")
            
        except Exception as e:
            self.manual_log_message(f"❌ Error: {e}")

    def manual_log_message(self, message):
        """Log cho manual mode with improved display"""
        try:
            if hasattr(self, 'manual_log_text') and self.manual_log_text and not self.manual_log_text.parent() is None:
                # Format with timestamp and color coding based on message type
                timestamp = time.strftime("%H:%M:%S")  # Use standard time format
                
                # Color coding based on message content
                if "❌" in message or "error" in message.lower() or "lỗi" in message.lower():
                    formatted_message = f'<span style="color:#ff5555;">[{timestamp}] {message}</span>'
                elif "✅" in message or "success" in message.lower() or "thành công" in message.lower():
                    formatted_message = f'<span style="color:#55ff55;">[{timestamp}] {message}</span>'
                elif "🅰️" in message or "start" in message.lower() or "bắt đầu" in message.lower():
                    formatted_message = f'<span style="color:#5555ff;">[{timestamp}] {message}</span>'
                elif "🛑" in message or "stop" in message.lower() or "dừng" in message.lower():
                    formatted_message = f'<span style="color:#ff9955;">[{timestamp}] {message}</span>'
                elif "Arduino:" in message:
                    formatted_message = f'<span style="color:#ffff55;">[{timestamp}] {message}</span>'
                else:
                    formatted_message = f'<span style="color:#cccccc;">[{timestamp}] {message}</span>'
                
                # Append with HTML formatting
                self.manual_log_text.append(formatted_message)
                
                # Auto-scroll to bottom
                scrollbar = self.manual_log_text.verticalScrollBar()
                scrollbar.setValue(scrollbar.maximum())
                
                # Process events immediately to ensure UI updates
                QApplication.processEvents()
            else:
                timestamp = time.strftime("%H:%M:%S")
                print(f"[{timestamp}] {message}")
        except (RuntimeError, AttributeError) as e:
            timestamp = time.strftime("%H:%M:%S")
            print(f"[{timestamp}] {message}")
            print(f"Manual log error: {e}")

    def connect_camera(self):
        """Kết nối camera HIK"""
        try:
            self.camera = HIKCamera(zoom_factor=self.zoom_factor_spin.value() if hasattr(self, 'zoom_factor_spin') else 1.84)  # Updated default to match xulyanh_done.py
            
            if not self.camera.initialize():
                self.log_message("🤖 Cannot initialize HIK camera")
                return False
                
            if not self.camera.connect():
                self.log_message("🤖 Cannot connect to HIK camera")
                return False
                
            if not self.camera.start_grabbing():
                self.log_message("🤖 Cannot start grabbing from HIK camera")
                self.camera.close()
                return False
            
            # Đảm bảo mode_running là False khi kết nối camera
            self.mode_running = False
            
            # Update UI
            self.camera_connect_btn.setEnabled(False)
            self.camera_disconnect_btn.setEnabled(True)
            self.camera_status_label.setText("🤖 Connected")
            self.camera_status_label.setStyleSheet("color: #4CAF50; font-size: 10px;")
            
            # Set camera for processing thread
            self.processing_thread.set_camera(self.camera)
            
            # CRITICAL FIX: Initialize and START FrameCaptureThread
            if hasattr(self, 'frame_capture_thread') and self.frame_capture_thread is not None:
                # Stop old thread if running
                if self.frame_capture_thread.isRunning():
                    self.frame_capture_thread.stop()
                    self.frame_capture_thread.wait()
            
            # Create new FrameCaptureThread with camera and frame queue
            self.frame_capture_thread = FrameCaptureThread(self.camera, self.frame_queue)
            # START the thread immediately to begin capturing frames
            self.frame_capture_thread.start()
            self.log_message("🎥 FrameCaptureThread started - capturing frames")
            
            # Update main frame label
            self.main_frame_label.setText("📷 Camera Connected")
            
            # Update processing settings
            self.update_processing_settings()
            
            # Cập nhật trạng thái nút
            self.update_mode_buttons()
            
            self.log_message("✅ HIK camera connected successfully!")
            return True
            
        except Exception as e:
            self.log_message(f"🤖 Camera connection error: {e}")
            return False

    def update_processing_settings(self):
        """Cáº­p nháº­t settings"""
        if hasattr(self, 'processing_thread'):
            settings = {
                'display_width': self.display_width_spin.value() if hasattr(self, 'display_width_spin') else 702,  # Updated from 768 to 702
                'display_height': self.display_height_spin.value() if hasattr(self, 'display_height_spin') else 468,  # Updated from 512 to 468
                'threshold': self.threshold_spin.value() if hasattr(self, 'threshold_spin') else 100,  # Updated from 85 to 100
                'kernel_size': self.kernel_size_spin.value() if hasattr(self, 'kernel_size_spin') else 7,
                'min_area': self.min_area_spin.value() if hasattr(self, 'min_area_spin') else 7000,  # Updated from 43500 to 7000
                'max_area': self.max_area_spin.value() if hasattr(self, 'max_area_spin') else 92000,  # Updated from 60000 to 92000
                'show_opening': self.show_opening_check.isChecked() if hasattr(self, 'show_opening_check') else False,
                'arduino_enabled': self.arduino_enable_check.isChecked() if hasattr(self, 'arduino_enable_check') else True,
                'show_info_on_frame': self.show_info_on_frame_check.isChecked() if hasattr(self, 'show_info_on_frame_check') else True,
                'x_gr': self.x_gr_spin.value() if hasattr(self, 'x_gr_spin') else 108.5,  # Updated from 99.5 to 108.5
                'y_gr': self.y_gr_spin.value() if hasattr(self, 'y_gr_spin') else 72.33,  # Updated from 66.6 to 72.33
                'x_pixel': self.x_pixel_spin.value() if hasattr(self, 'x_pixel_spin') else 702,  # Updated from 716 to 702
                'y_pixel': self.y_pixel_spin.value() if hasattr(self, 'y_pixel_spin') else 468  # Updated from 477 to 468
            }
            self.processing_thread.set_settings(settings)

    def toggle_opening_frame(self, state):
        """Toggle opening frame"""
        if state == Qt.Checked:
            self.opening_frame_label.show()
        else:
            self.opening_frame_label.hide()
        self.update_processing_settings()
        
    def toggle_info_on_frame(self, state):
        """Toggle showing info on frame"""
        self.update_processing_settings()

    def update_count_display(self):
        """Cập nhật hiển thị số đếm - THREAD SAFE"""
        try:
            if hasattr(self, 'square_count_label'):
                self.square_count_label.setText(str(self.square_sent_count))
            if hasattr(self, 'circle_count_label'):
                self.circle_count_label.setText(str(self.circle_sent_count))
            if hasattr(self, 'hexagon_count_label'):
                self.hexagon_count_label.setText(str(self.hexagon_sent_count))
            if hasattr(self, 'total_count_label'):
                self.total_count_label.setText(str(self.total_sent_count))
            
            # Log để debug
            # self.log_message(f"📊 Count updated: ⬜{self.square_sent_count} ⚪{self.circle_sent_count} ⬢{self.hexagon_sent_count} Total:{self.total_sent_count}") 
            
            # Đảm bảo UI được cập nhật ngay lập tức
            QApplication.processEvents()
            
        except Exception as e:
            self.log_message(f"❌ Error updating count display: {e}")
    
    def reset_sent_status(self):
        """Reset sent status và object counters - ĐẢM BẢO ĐỒNG BỘ"""
        # Reset tất cả counters
        self.square_sent_count = 0
        self.circle_sent_count = 0  
        self.hexagon_sent_count = 0
        self.total_sent_count = 0
        
        # REMOVED sent_objects - no longer tracking sent objects
        # Reset flag in processing thread if needed
        if hasattr(self, 'processing_thread'):
            self.processing_thread.sent_coordinates = False
        
        # Cập nhật UI
        self.update_count_display()
        
        self.log_message("✅ Đã reset hoàn toàn bộ đếm và trạng thái gửi")

    def on_arduino_ready(self):
        """Arduino ready handler - FIXED: Không tự động set arduino_ready, chỉ xử lý UI"""
        if hasattr(self, 'processing_thread'):
            # QUAN TRỌNG: Reset vị trí về READY position mỗi khi Arduino sẵn sàng
            self.processing_thread.current_robot_position = [90.0, 72.679488, 155.69]  # READY position
            
            # ULTRA SMART LOGGING: Chỉ log khi Arduino state thay đổi từ False -> True
            was_ready = getattr(self.processing_thread, 'arduino_ready', False)
            
            # FIXED: KHÔNG tự động set arduino_ready = True ở đây
            # Việc set arduino_ready chỉ được thực hiện trong VisionThread._arduino_comm_worker()
            # sau khi kiểm tra điều kiện nghiêm ngặt
            
            # System idle detection: Chỉ log một lần khi không có object nào
            if (hasattr(self.processing_thread, 'object_tracker') and
                self.total_sent_count == 0 and not was_ready):
                
                history = self.processing_thread.object_tracker.get_all_history()
                if len(history) == 0:  # No objects detected
                    if self.smart_logger.should_log('system_idle', 'no_objects', force_change_check=True):
                        message = self.smart_logger.format_smart_message('system_idle', {})
                        self.log_message(message)
            
            # Cập nhật hiển thị số lượng vật đã gửi
            self.update_count_display()
    
    @pyqtSlot(int)
    def update_object_status(self, object_id: int):
        """TÁCH BIỆT: Cập nhật trạng thái object sau khi gửi thành công - Sử dụng object_id"""
        print(f"[STATUS_UPDATE] Received signal for object ID {object_id}")
        
        # Chỉ cần refresh bảng vì object_tracker đã được cập nhật trong VisionThread
        self.refresh_object_table()
        
        print(f"[STATUS_UPDATE] ✅ Object {object_id} status updated in UI")
    
    def force_refresh_table(self):
        """Cập nhật bảng và ghi log debug"""
        # self.log_message("Force refreshing object table...")
        self.refresh_object_table()

    def refresh_object_table(self):
        """CHỈ hiển thị, KHÔNG đếm - Refresh the object table to ensure sent status is correctly displayed"""
        # Rebuild the entire table with current object tracker data
        if not (hasattr(self, 'object_table') and hasattr(self, 'processing_thread')):
            return
            
        # Get current object history
        if not hasattr(self.processing_thread, 'object_tracker'):
            return
            
        history = self.processing_thread.object_tracker.get_all_history()
        
        # Clear existing rows
        self.object_table.setRowCount(0)
        
        # Rebuild table with fresh data and correct sent status
        for obj in reversed(history):
            row_position = self.object_table.rowCount()
            self.object_table.insertRow(row_position)
            
            # ID column (0)
            id_item = QTableWidgetItem(str(obj.id))
            id_item.setTextAlignment(Qt.AlignCenter)
            self.object_table.setItem(row_position, 0, id_item)
            
            # Position column (1) - using camera coordinates
            position_text = f"({obj.cam_x_mm:.0f},{obj.cam_y_mm:.0f})"
            position_item = QTableWidgetItem(position_text)
            position_item.setTextAlignment(Qt.AlignCenter)
            self.object_table.setItem(row_position, 1, position_item)
            
            # Shape column (2)
            shape_symbols = {1: "⬜", 2: "⚪", 3: "⬢", 0: "❓"}
            shape_symbol = shape_symbols.get(obj.shape_code, "❓")
            shape_item = QTableWidgetItem(shape_symbol)
            shape_item.setTextAlignment(Qt.AlignCenter)
            self.object_table.setItem(row_position, 2, shape_item)
            
            # Time column (3) - Hiển thị timestamp thực tế theo định dạng HH:MM:SS
            is_sent = (obj.status == "Sent")
            
            # Format thời gian hiển thị theo định dạng compact và tooltip
            date_str = time.strftime("%d/%m/%Y", time.localtime(obj.timestamp_last_seen))
            time_str = time.strftime("%H:%M:%S", time.localtime(obj.timestamp_last_seen))
            
            # Compact display - only show time for table
            time_text = time_str
            
            # Full tooltip text with detailed information
            tooltip_text = f"Detection time:\n{date_str} {time_str}\n\nID: {obj.id}\nCoordinates: ({obj.cam_x_mm:.0f},{obj.cam_y_mm:.0f})\nStatus: {'Sent' if is_sent else 'Not sent'}"
            
            # Set text colors based on object status - ELEGANT TEXT COLOR ONLY
            if obj.shape_code == 0:
                # RED TEXT for unidentified objects
                text_color = QColor(220, 50, 50)    # Bright red text
            elif is_sent:
                # GREEN TEXT for sent objects
                text_color = QColor(34, 139, 34)    # Forest green text
            else:
                # YELLOW TEXT for unsent objects
                text_color = QColor(255, 165, 0)    # Orange/yellow text
            
            # Create and set time item with tooltip
            time_item = QTableWidgetItem(time_text)
            time_item.setTextAlignment(Qt.AlignCenter)
            time_item.setForeground(text_color)
            time_item.setToolTip(tooltip_text)  # Add detailed tooltip
            self.object_table.setItem(row_position, 3, time_item)
            
            # Apply elegant text colors to all cells in the row
            for col in range(4):
                item = self.object_table.item(row_position, col)
                if item:
                    # Set only text color - no background color for elegant look
                    item.setForeground(text_color)
                    item.setData(Qt.ForegroundRole, text_color)
                    
                    # Add tooltips for all columns for better user experience
                    if col == 0:  # ID column
                        item.setToolTip(f"Object ID: {obj.id}\nDetection time: {date_str} {time_str}")
                    elif col == 1:  # Position column
                        item.setToolTip(f"Camera coordinates (pixel):\nX: {obj.cam_x_mm:.1f}\nY: {obj.cam_y_mm:.1f}\n\nRobot coordinates (mm):\nX: {obj.robot_x:.1f}\nY: {obj.robot_y:.1f}")
                    elif col == 2:  # Shape column
                        shape_names = {1: "Square", 2: "Circle", 3: "Hexagon", 0: "Unknown"}
                        shape_name = shape_names.get(obj.shape_code, "Unknown")
                        item.setToolTip(f"Shape: {shape_name}\nCode: {obj.shape_code}")
                    
            # Set the time item text color specifically
            time_item.setForeground(text_color)
            time_item.setData(Qt.ForegroundRole, text_color)
            
            # Smart logging: Removed spam debug print - too verbose for production
        
        # Smart logging: Only log table refresh when row count changes
        current_rows = len(history)
        if self.smart_logger.should_log('table_refresh', current_rows):
            data = {'rows': current_rows}
            message = self.smart_logger.format_smart_message('table_refresh', data)
            self.log_message(message)
        
        # Debug: Show sent coordinates status
        if hasattr(self.processing_thread, 'sent_coordinates_list'):
            sent_count = len(self.processing_thread.sent_coordinates_list)
            used_count = sum(1 for coord in self.processing_thread.sent_coordinates_list 
                           if len(coord) >= 5 and coord[4])  # Count used coordinates
            # Smart logging: Removed spam print - handled by smart logger above
        
        # Smart logging: Removed redundant log - handled by smart logger above

    @pyqtSlot(np.ndarray)
    def update_main_frame(self, frame):
        """Update main frame"""
        try:
            rgb_image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb_image.shape
            bytes_per_line = ch * w
            qt_image = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888)
            pixmap = QPixmap.fromImage(qt_image)
            
            self.main_frame_label.setPixmap(pixmap.scaled(
                self.main_frame_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
        except Exception as e:
            self.log_message(f"🤖 Frame update error: {e}")

    @pyqtSlot(np.ndarray)
    def update_opening_frame(self, frame):
        """Update opening frame"""
        try:
            h, w = frame.shape
            bytes_per_line = w
            qt_image = QImage(frame.data, w, h, bytes_per_line, QImage.Format_Grayscale8)
            pixmap = QPixmap.fromImage(qt_image)
            
            self.opening_frame_label.setPixmap(pixmap.scaled(
                self.opening_frame_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
        except:
            pass

    @pyqtSlot(dict)
    def add_detected_object(self, obj_info):
        """Add detected object to table và cập nhật UI"""
        try:
            # Cập nhật hiển thị số lượng vật đã gửi
            self.update_count_display()
            # Update object tracking table - use refresh_object_table for consistency
            self.refresh_object_table()
        except Exception as e:
            self.log_message(f"❌ Error in add_detected_object: {e}")

    @pyqtSlot(dict)
    def update_stats(self, stats):
        """Update statistics"""
        # Update manual mode stats if they exist
        if hasattr(self, 'fps_label_manual'):
            self.fps_label_manual.setText(f"{stats['fps']:.1f}")
        if hasattr(self, 'object_count_label_manual'):
            self.object_count_label_manual.setText(str(stats['object_count']))
        
        # Update auto mode stats if they exist
        if hasattr(self, 'fps_label_auto'):
            self.fps_label_auto.setText(f"{stats['fps']:.1f}")
        if hasattr(self, 'object_count_label_auto'):
            self.object_count_label_auto.setText(str(stats['object_count']))

    def clear_object_table(self):
        """Clear object table with confirmation dialog"""
        reply = QMessageBox.question(
            self, 
            'Confirm Clear', 
            '⚠️ Are you sure you want to clear the entire Object Tracker table?\n\n'
            'This action will:\n'
            '• Remove all objects in the tracker table\n'
            '• Clear object tracking history\n'
            '• Reset object send status\n'
            '• NOT affect Picked Objects statistics\n'
            '• Cannot be undone\n\n'
            'Continue?',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )

        if reply == QMessageBox.Yes:
            # Perform the clear operation
            if hasattr(self, 'object_table'):
                self.object_table.setRowCount(0)
                
            # Clear object tracker history
            if hasattr(self, 'processing_thread') and hasattr(self.processing_thread, 'object_tracker'):
                self.processing_thread.object_tracker.reset()
                
            # Clear sent commands list to reset sent status - IMPROVED RESET
            if hasattr(self, 'processing_thread'):
                if hasattr(self.processing_thread, 'sent_commands'):
                    self.processing_thread.sent_commands.clear()
                if hasattr(self.processing_thread, 'sent_coordinates_list'):
                    self.processing_thread.sent_coordinates_list.clear()
                    print("[TRACKER] Cleared sent coordinates list")
                if hasattr(self.processing_thread, 'sent_objects_tracker'):
                    self.processing_thread.sent_objects_tracker.clear()
                    print("[TRACKER] Cleared sent objects tracker")
            
            # THÊM: Xóa sent_objects - hệ thống đếm độc lập
            # Chỉ xóa sent_objects mà không reset bộ đếm
            if hasattr(self, 'sent_objects'):
                self.sent_objects.clear()
                # print("[COUNTER] Cleared independent sent_objects set")
                
            # Log message
            self.log_message("🗑️ Cleared Object Tracker table and reset send status")
            
            # Show success message
            QMessageBox.information(
                self, 
                'Clear Successful', 
                '✅ Successfully cleared Object Tracker table!\n\n'
                '📊 Note: Picked Objects statistics remain intact.'
            )
        else:
            self.log_message("❌ Clear Object Tracker table cancelled")
    


    def clear_log(self):
        """Clear the system log"""
        if hasattr(self, 'log_text') and self.log_text:
            self.log_text.clear()
            
    def clear_manual_log(self):
        """Clear the manual mode log"""
        if hasattr(self, 'manual_log_text') and self.manual_log_text:
            self.manual_log_text.clear()
    
    def log_message(self, message):
        """Add log message with crash-proof buffer management and rate limiting"""
        try:
            current_time = time.time()
            
            # CRASH-PROOF: Rate limiting to prevent log spam
            if current_time - self.last_log_time < 1.0:  # Same second
                self.log_message_count += 1
                if self.log_message_count > self.log_rate_limit:
                    # Skip this message to prevent overflow
                    return
            else:
                # Reset counter for new second
                self.last_log_time = current_time
                self.log_message_count = 1
            
            # Check if log_text exists and is valid
            if hasattr(self, 'log_text') and self.log_text and not self.log_text.parent() is None:
                # Format with timestamp and color coding based on message type
                timestamp = time.strftime("%H:%M:%S")
                
                # Color coding based on message content
                if "❌" in message or "error" in message.lower() or "lỗi" in message.lower():
                    formatted_message = f'<span style="color:#ff5555;">[{timestamp}] {message}</span>'
                elif "✅" in message or "success" in message.lower() or "thành công" in message.lower():
                    formatted_message = f'<span style="color:#55ff55;">[{timestamp}] {message}</span>'
                elif "🅰️" in message or "start" in message.lower() or "bắt đầu" in message.lower():
                    formatted_message = f'<span style="color:#5555ff;">[{timestamp}] {message}</span>'
                elif "🛑" in message or "stop" in message.lower() or "dừng" in message.lower():
                    formatted_message = f'<span style="color:#ff9955;">[{timestamp}] {message}</span>'
                elif "Arduino:" in message:
                    formatted_message = f'<span style="color:#ffff55;">[{timestamp}] {message}</span>'
                else:
                    formatted_message = f'<span style="color:#cccccc;">[{timestamp}] {message}</span>'
                
                # UNLIMITED LOG: Không giới hạn buffer - hiển thị tất cả log messages
                try:
                    # Add new message directly without buffer size check
                    self.log_text.append(formatted_message)
                    
                    # Auto-scroll to bottom if enabled
                    if hasattr(self, 'auto_scroll_check') and self.auto_scroll_check.isChecked():
                        scrollbar = self.log_text.verticalScrollBar()
                        scrollbar.setValue(scrollbar.maximum())
                        
                except Exception as cursor_error:
                    # If ANY cursor operation fails, clear everything and continue
                    try:
                        self.log_text.clear()
                        self.log_text.append(f'<span style="color:#ff5555;">[LOG] Cursor error fixed: {str(cursor_error)[:50]}</span>')
                        self.log_text.append(formatted_message)
                    except:
                        # Ultimate fallback - just print to console
                        print(f"[{timestamp}] LOG ERROR - {message}")
                
                # Process events less frequently to reduce overhead
                if self.log_message_count % 10 == 0:  # Only process events every 10th message
                    QApplication.processEvents()
            else:
                # Fallback: print to console if UI is deleted
                timestamp = time.strftime("%H:%M:%S")
                print(f"[{timestamp}] {message}")
        except (RuntimeError, AttributeError) as e:
            # Handle case where object has been deleted
            timestamp = time.strftime("%H:%M:%S")
            print(f"[{timestamp}] {message}")
            print(f"Log error: {e}")

    def save_settings(self):
        """Save settings"""
        try:
            settings = {
                'threshold': self.threshold_spin.value(),
                'kernel_size': self.kernel_size_spin.value(),
                'min_area': self.min_area_spin.value(),
                'max_area': self.max_area_spin.value(),
                'zoom_factor': self.zoom_factor_spin.value(),
                'display_width': self.display_width_spin.value(),
                'display_height': self.display_height_spin.value(),
                'x_gr': self.x_gr_spin.value(),
                'y_gr': self.y_gr_spin.value(),
                'x_pixel': self.x_pixel_spin.value(),
                'y_pixel': self.y_pixel_spin.value(),
                'com_port': self.com_port_combo.currentText(),
                'show_opening': self.show_opening_check.isChecked(),
                'show_info_on_frame': self.show_info_on_frame_check.isChecked(),
                'arduino_enabled': self.arduino_enable_check.isChecked()
            }

            with open(self.settings_file, 'w', encoding='utf-8') as f:
                json.dump(settings, f, indent=4)

            self.log_message("💾 Settings saved")
            QMessageBox.information(self, "Success", "Settings saved successfully!")

        except Exception as e:
            self.log_message(f"❌ Save error: {e}")
            QMessageBox.warning(self, "Error", f"Failed to save settings: {e}")

    def apply_saved_settings(self):
        """Apply saved settings"""
        try:
            if os.path.exists(self.settings_file):
                with open(self.settings_file, 'r', encoding='utf-8') as f:
                    settings = json.load(f)
                    
                # Apply settings to UI elements if they exist
                if hasattr(self, 'threshold_spin'):
                    self.threshold_spin.setValue(settings.get('threshold', 100))  # Updated from 85 to 100
                if hasattr(self, 'kernel_size_spin'):
                    self.kernel_size_spin.setValue(settings.get('kernel_size', 7))
                if hasattr(self, 'min_area_spin'):
                    self.min_area_spin.setValue(settings.get('min_area', 7000))  # Updated from 43500 to 7000
                if hasattr(self, 'max_area_spin'):
                    self.max_area_spin.setValue(settings.get('max_area', 92000))  # Updated from 60000 to 92000
                if hasattr(self, 'display_width_spin'):
                    self.display_width_spin.setValue(settings.get('display_width', 702))  # Updated from 768 to 702
                if hasattr(self, 'display_height_spin'):
                    self.display_height_spin.setValue(settings.get('display_height', 468))  # Updated from 512 to 468
                if hasattr(self, 'zoom_factor_spin'):
                    self.zoom_factor_spin.setValue(settings.get('zoom_factor', 1.84))  # Updated from 2.0 to 1.84
                if hasattr(self, 'x_gr_spin'):
                    self.x_gr_spin.setValue(settings.get('x_gr', 108.5))  # Updated from 99.5 to 108.5
                if hasattr(self, 'y_gr_spin'):
                    self.y_gr_spin.setValue(settings.get('y_gr', 72.33))  # Updated from 66.6 to 72.33
                if hasattr(self, 'x_pixel_spin'):
                    self.x_pixel_spin.setValue(settings.get('x_pixel', 702))  # Updated from 716 to 702
                if hasattr(self, 'y_pixel_spin'):
                    self.y_pixel_spin.setValue(settings.get('y_pixel', 468))  # Updated from 477 to 468
                if hasattr(self, 'com_port_combo'):
                    self.com_port_combo.setCurrentText(settings.get('com_port', 'COM6'))
                if hasattr(self, 'show_opening_check'):
                    self.show_opening_check.setChecked(settings.get('show_opening', False))
                if hasattr(self, 'show_info_on_frame_check'):
                    self.show_info_on_frame_check.setChecked(settings.get('show_info_on_frame', True))
                if hasattr(self, 'arduino_enable_check'):
                    self.arduino_enable_check.setChecked(settings.get('arduino_enabled', True))
                    
                self.log_message("💾 Settings loaded")
        except Exception as e:
            self.log_message(f"Error loading settings: {e}")
            pass

    def update_conveyor_ui_both_modes(self):
        """Cập nhật UI conveyor cho cả AUTO và MANUAL mode"""
        # QUAN TRỌNG: Force conveyor status khi system STOPPED hoặc EMERGENCY
        if hasattr(self, 'system_status'):
            if self.system_status == "STOPPED" or self.system_status == "EMERGENCY":
                # FORCE: Khi system STOPPED hoặc EMERGENCY → conveyor PHẢI là STOPPED
                self.conveyor_status = "STOPPED"  # Force the actual status
                self.conveyor_speed = 0.0  # Force speed to 0
                status_text = "STOPPED"
                color_style = "font-size: 10px; font-weight: bold; color: #ff4444;"
            elif self.system_status == "RUNNING":
                # Khi system RUNNING → hiển thị trạng thái thực tế của conveyor
                if self.conveyor_status == "INITIALIZING":
                    status_text = "INITIALIZING"
                    color_style = "font-size: 10px; font-weight: bold; color: #FFA500;"
                elif self.conveyor_status == "STABLE":
                    status_text = "STABLE"
                    color_style = "font-size: 10px; font-weight: bold; color: #4CAF50;"
                elif self.conveyor_status == "UNSTABLE":
                    status_text = "UNSTABLE"  
                    color_style = "font-size: 10px; font-weight: bold; color: #ff4444;"
                else:
                    status_text = "UNKNOWN"
                    color_style = "font-size: 10px; font-weight: bold; color: #888888;"
            else:
                # Trường hợp khác (UNKNOWN, etc)
                status_text = "UNKNOWN"
                color_style = "font-size: 10px; font-weight: bold; color: #888888;"
        else:
            # Nếu không có system_status
            status_text = "UNKNOWN"
            color_style = "font-size: 10px; font-weight: bold; color: #888888;"
        
        # Cập nhật label trong AUTO mode
        if hasattr(self, 'conveyor_state_label_auto'):
            self.conveyor_state_label_auto.setText(status_text)
            self.conveyor_state_label_auto.setStyleSheet(color_style)
        
        # Cập nhật label trong MANUAL mode  
        if hasattr(self, 'conveyor_state_label_manual'):
            self.conveyor_state_label_manual.setText(status_text)
            self.conveyor_state_label_manual.setStyleSheet(color_style)
        
        # Cập nhật speed label
        if hasattr(self, 'conveyor_speed_label'):
            speed_text = f"{self.conveyor_speed:.1f} mm/s"
            self.conveyor_speed_label.setText(speed_text)
            
        # Force UI update
        QApplication.processEvents()
            
        self.log_message(f"🔄 Conveyor status updated: {status_text} (Speed: {self.conveyor_speed:.1f} mm/s)")


    def update_conveyor_speed_ui(self):
        """Cập nhật hiển thị tốc độ conveyor trong MANUAL mode"""
        if hasattr(self, 'conveyor_speed_label'):
            speed_text = f"{self.conveyor_speed:.1f} mm/s"
            self.conveyor_speed_label.setText(speed_text)
            
            # Đổi màu dựa vào tốc độ
            if self.conveyor_speed > 0:
                color_style = f"""
                    color: #4CAF50;
                    font-size: 12px;
                    font-weight: bold;
                    background-color: {self.bg_color};
                    border: 1px solid {self.border_color};
                    border-radius: 3px;
                    padding: 5px;
                """
            else:
                color_style = f"""
                    color: #ff4444;
                    font-size: 12px;
                    font-weight: bold;
                    background-color: {self.bg_color};
                    border: 1px solid {self.border_color};
                    border-radius: 3px;
                    padding: 5px;
                """
                
            self.conveyor_speed_label.setStyleSheet(color_style)

    def resizeEvent(self, event):
        """Handle window resize để đảm bảo responsive behavior"""
        super().resizeEvent(event)
        
        # Cập nhật lại splitter sizes khi window resize
        if hasattr(self, 'main_splitter') and hasattr(self, 'settings_panel_visible'):
            total_width = self.main_splitter.width()
            
            if self.settings_panel_visible:
                # Settings Panel đang hiện
                remaining_width = total_width - 350 - 150
                if remaining_width < 400:  # Đảm bảo kích thước tối thiểu
                    remaining_width = 400
                self.main_splitter.setSizes([350, 150, remaining_width])
            else:
                # Settings Panel đang ẩn
                remaining_width = total_width - 350
                self.main_splitter.setSizes([350, 0, remaining_width])

    def closeEvent(self, event):
        """Handle close event"""
        reply = QMessageBox.question(self, 'Confirm Exit', 
                                   'Are you sure you want to exit?',
                                   QMessageBox.Yes | QMessageBox.No,
                                   QMessageBox.No)

        if reply == QMessageBox.Yes:
            if self.processing_thread.running:
                self.processing_thread.running = False
                self.processing_thread.wait()

            if self.camera:
                self.disconnect_camera()

            if self.arduino:
                self.disconnect_arduino()

            event.accept()
        else:
            event.ignore()

    def on_emc_detected(self):
        """Handle EMC detection"""
        # Update system status to emergency
        self.processing_thread.set_system_status("EMERGENCY")
        
        # Hiển thị hộp cảnh báo khẩn cấp
        warning_box = QMessageBox(self)
        warning_box.setIcon(QMessageBox.Warning)
        warning_box.setWindowTitle("CẢNH BÁO KHẨN CẤP")
        warning_box.setText("HỆ THỐNG DỪNG KHẨN CẤP!")
        warning_box.setInformativeText("Hãy kiểm tra hệ thống và reset để hoạt động trở lại.")
        warning_box.setStandardButtons(QMessageBox.Ok)
        warning_box.setStyleSheet("""
            QMessageBox {
                background-color: #2d2d2d;
                color: #ffffff;
            }
            QMessageBox QLabel {
                color: #ffffff;
                font-weight: bold;
                font-size: 14px;
            }
            QPushButton {
                background-color: #0d7377;
                color: white;
                border: none;
                padding: 8px 16px;
                border-radius: 5px;
                font-size: 12px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #0d7377dd;
            }
        """)
        warning_box.exec_()
        
        # Show EMC dialog (this will always show regardless of mode)
        dialog = EMCResetDialog(self)
        result = dialog.exec_()
        
        if result == QDialog.Accepted:
            # Reset EMC trong processing thread
            self.processing_thread.reset_emc()
            self.processing_thread.emc_active = False  # Đảm bảo emc_active được đặt về False
            self.processing_thread.set_system_status("STOPPED")
            
            # Gửi lệnh reset EMC đến Arduino
            if self.arduino and self.arduino.ser:
                try:
                    self.arduino.ser.write(b"RESET_EMC\n")
                    self.arduino.ser.flush()
                except Exception as e:
                    self.log_message(f"❌ Lỗi khi gửi lệnh RESET_EMC: {e}")
            
            # Update system state labels
            if hasattr(self, 'system_state_label_manual'):
                self.system_state_label_manual.setText("STOPPED")
                self.system_state_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444;")
                
            if hasattr(self, 'system_state_label_auto'):
                self.system_state_label_auto.setText("STOPPED")
                self.system_state_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444;")
            
            # Cập nhật trạng thái hệ thống
            self.system_status = "STOPPED"
            
            self.log_message("✅ EMC Reset hoàn tất - Hệ thống đã sẵn sàng hoạt động trở lại")
        else:
            # User cancelled - keep emergency state
            self.log_message("⚠️ EMC Reset cancelled - system remains in emergency state")

    def ensure_start_buttons_visible(self):
        """Đảm bảo nút Start được hiển thị đúng cách dựa trên chế độ hiện tại"""
        if self.current_mode == "AUTO":
            self.start_auto_btn.setEnabled(True)
            self.stop_auto_btn.setEnabled(False)
            self.start_manual_btn.setEnabled(False)
            self.stop_manual_btn.setEnabled(False)
        elif self.current_mode == "MANUAL":
            self.start_manual_btn.setEnabled(True)
            self.stop_manual_btn.setEnabled(False)
            self.start_auto_btn.setEnabled(False)
            self.stop_auto_btn.setEnabled(False)
        else:  # NONE
            self.start_auto_btn.setEnabled(False)
            self.stop_auto_btn.setEnabled(False)
            self.start_manual_btn.setEnabled(False)
            self.stop_manual_btn.setEnabled(False)
        
        # Cập nhật lại trạng thái các nút
        self.update_mode_buttons()
        
    def switch_to_auto_mode(self):
        """Chuyển từ MANUAL sang AUTO mode - chỉ thay đổi UI"""
        if self.current_mode != "MANUAL":
            return
        # Dừng các controls manual nếu đang bật
        if self.mode_running:
            self.stop_manual_control()
        # Đặt lại trạng thái mode_running để đảm bảo nút Start AUTO được hiển thị
        self.mode_running = False
        # Chuyển UI sang AUTO mode ngay lập tức
        self.mode_stack.setCurrentIndex(1)  # AUTO page
        self.display_stack.setCurrentIndex(0)  # AUTO display
        # Đảm bảo nút Start AUTO được hiển thị và Stop AUTO bị ẩn ngay lập tức
        self.start_auto_btn.setEnabled(True)
        self.stop_auto_btn.setEnabled(False)
        # Cập nhật mode
        self.current_mode = "AUTO"
        if self.arduino:
            self.arduino.current_mode = "AUTO"
        # Update mode label
        self.current_mode_label.setText("● AUTO MODE ACTIVE")
        self.current_mode_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: #4CAF50;
                padding: 5px;
                background-color: {self.bg_color};
                border: 1px solid #4CAF50;
                border-radius: 3px;
            }}
        """)
        # Update button states
        self.update_mode_buttons()
        self.log_message("🅰️ Đã chuyển sang chế độ AUTO (chỉ UI)")

    def switch_to_manual_mode(self):
        """Chuyển từ AUTO sang MANUAL mode - chỉ thay đổi UI"""
        if self.current_mode != "AUTO":
            return
        # Dừng xử lý AUTO nếu đang chạy
        if self.mode_running:
            self.stop_auto_processing()
        # Đặt lại trạng thái mode_running để đảm bảo nút Start MANUAL được hiển thị
        self.mode_running = False
        # Chuyển UI sang MANUAL mode ngay lập tức
        self.mode_stack.setCurrentIndex(2)  # MANUAL page
        self.display_stack.setCurrentIndex(1)  # MANUAL display
        # Đảm bảo nút Start MANUAL được hiển thị và Stop MANUAL bị ẩn ngay lập tức
        self.start_manual_btn.setEnabled(True)
        self.stop_manual_btn.setEnabled(False)
        # Cập nhật mode
        self.current_mode = "MANUAL"
        if self.arduino:
            self.arduino.current_mode = "MANUAL"
        # Update mode label
        self.current_mode_label.setText("● MANUAL MODE ACTIVE")
        self.current_mode_label.setStyleSheet(f"""
            QLabel {{
                font-size: 11px;
                font-weight: bold;
                color: #FF9800;
                padding: 5px;
                background-color: {self.bg_color};
                border: 1px solid #FF9800;
                border-radius: 3px;
            }}
        """)
        # Update button states
        self.update_mode_buttons()


        self.log_message("🕹️ Đã chuyển sang chế độ MANUAL (chỉ UI)")

    def monitor_connections(self):
        """Monitor camera and Arduino connections"""
        # Check camera connection
        camera_connected = self.camera is not None and getattr(self.camera, 'is_connected', lambda: False)()
        if camera_connected:
            self.camera_was_connected = True
            self.camera_disconnect_warned = False
        else:
            if self.camera_was_connected and not self.camera_disconnect_warned:
                self.camera_disconnect_warned = True
                self.camera_was_connected = False
                self.show_disconnect_warning("Camera")

        # Check arduino connection
        arduino_connected = self.arduino is not None and hasattr(self.arduino, 'ser') and self.arduino.ser is not None and self.arduino.ser.is_open
        if arduino_connected:
            self.arduino_was_connected = True
            self.arduino_disconnect_warned = False
        else:
            if self.arduino_was_connected and not self.arduino_disconnect_warned:
                self.arduino_disconnect_warned = True
                self.arduino_was_connected = False
                self.show_disconnect_warning("Arduino")

    def show_disconnect_warning(self, device_name):
        """Show warning dialog when device is disconnected"""
        warning_msg = QMessageBox(self)
        warning_msg.setIcon(QMessageBox.Warning)
        warning_msg.setWindowTitle(f"{device_name} Disconnected")
        warning_msg.setText(f"❌ {device_name} connection lost!")
        warning_msg.setInformativeText(f"Please check the {device_name} connection and reconnect.")
        warning_msg.setStandardButtons(QMessageBox.Ok)
        warning_msg.exec_()

    def process_serial_messages(self):
        """Xử lý serial messages từ Arduino - Hoạt động liên tục"""
        if not self.arduino or not self.arduino.ser or not self.arduino.ser.is_open:
            return
        
        try:
            while self.arduino.ser.in_waiting > 0:
                message = self.arduino.ser.readline().decode('utf-8', errors='ignore').strip()
                if not message:
                    continue
                    
                # Log tất cả messages để debug
                self.log_message(f"Arduino: {message}")
                
                # Cập nhật system status - CHỈ dựa vào phản hồi từ Arduino
                if "HE THONG DANG CHAY" in message:
                    # Cập nhật trạng thái hệ thống
                    self.system_status = "RUNNING"
                    
                    # QUAN TRỌNG: Set conveyor status mặc định là INITIALIZING khi chuyển sang RUNNING
                    self.conveyor_status = "INITIALIZING"
                    self.conveyor_stable = False  # Chưa xác định được stable hay không
                    
                    # Cập nhật UI conveyor status ngay lập tức
                    self.update_conveyor_ui_both_modes()
                    
                    # Cập nhật trạng thái trong processing thread
                    if hasattr(self, 'processing_thread'):
                        self.processing_thread.set_system_status("RUNNING")
                        self.processing_thread.set_show_status_on_frame(False)  # Không hiển thị khi đang chạy
                        # QUAN TRỌNG: Reset EMC flag khi hệ thống đang chạy bình thường
                        self.processing_thread.emc_active = False
                        self.processing_thread.reset_emc()
                    
                    # Cập nhật UI trong AUTO mode
                    if hasattr(self, 'system_state_label_auto'):
                        self.system_state_label_auto.setText("RUNNING")
                        self.system_state_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #4CAF50;")
                    
                    # Cập nhật UI trong MANUAL mode
                    if hasattr(self, 'system_state_label_manual'):
                        self.system_state_label_manual.setText("RUNNING")
                        self.system_state_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #4CAF50;")
                    
                    # Log thông báo
                    self.log_message("✅ Hệ thống đang CHẠY (theo phản hồi từ Arduino)")
                    # self.log_message("⏳ Conveyor status: INITIALIZING - Đang chờ cập nhật từ Arduino...")
                        
                elif "HE THONG DANG STOP" in message:
                    # Cập nhật trạng thái hệ thống
                    self.system_status = "STOPPED"
                    
                    # QUAN TRỌNG: Khi hệ thống STOPPED, FORCE conveyor status trực tiếp là STOPPED
                    self.conveyor_status = "STOPPED"
                    self.conveyor_stable = False
                    self.conveyor_speed = 0.0
                    
                    # Cập nhật lại UI conveyor ngay lập tức - gọi update_conveyor_ui_both_modes sẽ force status
                    self.update_conveyor_ui_both_modes()
                    
                    # Cập nhật trạng thái trong processing thread
                    if hasattr(self, 'processing_thread'):
                        self.processing_thread.set_system_status("STOPPED")
                        self.processing_thread.set_show_status_on_frame(True)  # Hiển thị khi dừng
                        # FORCE conveyor status trong processing thread
                        self.processing_thread.conveyor_status = "STOPPED"
                        self.processing_thread.conveyor_stable = False
                        self.processing_thread.conveyor_speed = 0.0
                        # Reset EMC flag khi hệ thống dừng bình thường (không phải EMC)
                        self.processing_thread.emc_active = False
                        self.processing_thread.reset_emc()
                    
                    # Cập nhật UI trong AUTO mode
                    if hasattr(self, 'system_state_label_auto'):
                        self.system_state_label_auto.setText("STOPPED")
                        self.system_state_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444;")
                    
                    # Cập nhật UI trong MANUAL mode
                    if hasattr(self, 'system_state_label_manual'):
                        self.system_state_label_manual.setText("STOPPED")
                        self.system_state_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444;")
                    
                    # Log thông báo
                    self.log_message("⚠️ Hệ thống đã DỪNG (theo phản hồi từ Arduino)")
                    self.log_message("⏹ Conveyor status: STOPPED")
                
                elif "HE THONG DUNG KHAN CAP" in message or "EMERGENCY" in message:
                    # Cập nhật trạng thái hệ thống
                    self.system_status = "EMERGENCY"
                    
                    # QUAN TRỌNG: Khi hệ thống EMERGENCY, conveyor status trực tiếp là STOPPED
                    self.conveyor_status = "STOPPED"
                    self.conveyor_stable = False
                    self.conveyor_speed = 0.0
                    
                    # Cập nhật lại UI conveyor ngay lập tức
                    self.update_conveyor_ui_both_modes()
                    
                    # Cập nhật trạng thái trong processing thread
                    if hasattr(self, 'processing_thread'):
                        self.processing_thread.set_system_status("EMERGENCY")
                        self.processing_thread.set_show_status_on_frame(True)  # Hiển thị khi khẩn cấp
                        # Phát tín hiệu EMC nếu chưa được phát hiện
                        if not self.processing_thread.emc_active:
                            self.processing_thread.emc_active = True
                            self.processing_thread.emc_detected.emit()
                    
                    # Cập nhật UI trong AUTO mode
                    if hasattr(self, 'system_state_label_auto'):
                        self.system_state_label_auto.setText("EMERGENCY")
                        self.system_state_label_auto.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444;")
                    
                    # Cập nhật UI trong MANUAL mode
                    if hasattr(self, 'system_state_label_manual'):
                        self.system_state_label_manual.setText("EMERGENCY")
                        self.system_state_label_manual.setStyleSheet("font-size: 10px; font-weight: bold; color: #ff4444;")
                    
                    # Log thông báo
                    self.log_message("🚨 Hệ thống DỪNG KHẨN CẤP (theo phản hồi từ Arduino)")
                    self.log_message("⏹ Conveyor status: STOPPED")
                
                # XỬ LÝ CONVEYOR STATUS TRỰC TIẾP TỪ ARDUINO MESSAGES
                elif "CONV_UNSTABLE" in message:
                    # QUAN TRỌNG: Chỉ cập nhật conveyor status nếu system đang RUNNING
                    if self.system_status == "RUNNING":
                        # Extract speed if available
                        speed = 0.0
                        if ":" in message:
                            try:
                                speed_str = message.split(":")[1].strip()
                                speed = float(speed_str)
                            except:
                                speed = 0.0
                        
                        self.conveyor_status = "UNSTABLE"
                        self.conveyor_speed = speed
                        self.conveyor_stable = False
                        
                        # Cập nhật processing thread
                        if hasattr(self, 'processing_thread'):
                            self.processing_thread.conveyor_stable = False
                            self.processing_thread.conveyor_speed = speed
                        
                        # Cập nhật UI
                        self.update_conveyor_ui_both_modes()
                        self.log_message(f"⚠️ Băng tải KHÔNG ỔN ĐỊNH! Vận tốc: {speed:.1f} mm/s")
                    # Skip if system not running
                    
                elif "CONV_STABLE" in message:
                    # QUAN TRỌNG: Chỉ cập nhật conveyor status nếu system đang RUNNING
                    if self.system_status == "RUNNING":
                        self.conveyor_status = "STABLE"
                        self.conveyor_stable = True
                        
                        # Cập nhật processing thread
                        if hasattr(self, 'processing_thread'):
                            self.processing_thread.conveyor_stable = True
                        
                        # Cập nhật UI
                        self.update_conveyor_ui_both_modes()
                        self.log_message("✅ Băng tải đã ỔN ĐỊNH trở lại")
                    # Skip if system not running
                    
                elif "Conveyor Speed:" in message:
                    # QUAN TRỌNG: Chỉ cập nhật speed, không thay đổi status nếu system không phải RUNNING
                    try:
                        speed_str = message.split("Conveyor Speed:")[1].split("mm/s")[0].strip()
                        speed = float(speed_str)
                        self.conveyor_speed = speed
                        
                        # Cập nhật processing thread
                        if hasattr(self, 'processing_thread'):
                            self.processing_thread.conveyor_speed = speed
                        
                        # Cập nhật UI speed
                        self.update_conveyor_speed_ui()
                        self.log_message(f"📊 Cập nhật vận tốc băng tải: {speed:.1f} mm/s")
                    except:
                        pass
                
                # Arduino ready signal cho AUTO mode - FIXED: Không tự động set arduino_ready
                if "san sang toa do tiep theo" in message and self.current_mode == "AUTO":
                    # FIXED: KHÔNG tự động set arduino_ready = True ở đây
                    # Việc xử lý ready signal đã được thực hiện trong VisionThread._arduino_comm_worker()
                    # với kiểm tra điều kiện nghiêm ngặt để tránh "gửi sớm"
                    pass  # Smart logging: Removed spam print - handled by smart logger
                    
        except Exception as e:
            self.log_message(f"❌ Error reading serial: {e}")

    def update_conveyor_status(self, status, speed):
        """Update conveyor status in UI"""
        # QUAN TRỌNG: Kiểm tra system status trước khi cập nhật
        if self.system_status == "STOPPED" or self.system_status == "EMERGENCY":
            # Nếu hệ thống STOPPED hoặc EMERGENCY, luôn hiển thị STOPPED
            actual_status = "STOPPED"
            self.conveyor_status = "STOPPED"
            self.conveyor_speed = 0.0
            self.conveyor_stable = False
            # Force conveyor to STOPPED when system not running
        else:
            # Nếu hệ thống RUNNING, sử dụng status từ parameter
            actual_status = status
            self.conveyor_status = status
            self.conveyor_speed = speed
            self.conveyor_stable = (status == "STABLE")
        
        # Cập nhật UI conveyor bằng hàm chung
        self.update_conveyor_ui_both_modes()
        
        # Cập nhật speed display nếu cần
        self.update_conveyor_speed_ui()
        
        # Log message for significant status changes
        if actual_status == "UNSTABLE":
            self.log_message(f"⚠️ Băng tải KHÔNG ỔN ĐỊNH! Vận tốc: {self.conveyor_speed:.1f} mm/s")
        elif actual_status == "STABLE":
            self.log_message(f"✅ Băng tải đã ỔN ĐỊNH trở lại")
        elif actual_status == "RUNNING":
            self.log_message(f"▶️ Băng tải đã BẬT")
        elif actual_status == "STOPPED":
            self.log_message(f"⏹️ Băng tải đã DỪNG")
            
        # Force UI update
        QApplication.processEvents()

    def handle_auto_scroll(self, state):
        """Enable or disable auto-scroll based on the checkbox state"""
        try:
            if hasattr(self, 'object_table') and self.object_table:
                scrollbar = self.object_table.verticalScrollBar()
                
                if state == Qt.Checked:
                    # Enable auto-scroll - connect signal
                    try:
                        scrollbar.rangeChanged.connect(self.auto_scroll_to_bottom)
                        self.log_message("✅ Auto-scroll enabled for object table")
                    except TypeError:
                        # Signal already connected, ignore
                        pass
                else:
                    # Disable auto-scroll - disconnect signal
                    try:
                        scrollbar.rangeChanged.disconnect(self.auto_scroll_to_bottom)
                        self.log_message("❌ Auto-scroll disabled for object table")
                    except TypeError:
                        # Signal not connected, ignore
                        pass
        except Exception as e:
            self.log_message(f"❌ Error in handle_auto_scroll: {e}")

    def auto_scroll_to_bottom(self):
        """Auto-scroll to the bottom of the object tracking table"""
        try:
            if hasattr(self, 'object_table') and self.object_table:
                self.object_table.scrollToBottom()
        except Exception as e:
            self.log_message(f"❌ Error in auto_scroll_to_bottom: {e}")
    
    def manual_conveyor_on(self):
        """Bật conveyor trong manual mode"""
        self.send_jog_command("CONVEYOR_ON")
        self.log_message("🔄 Conveyor ON command sent")
        # Cập nhật trạng thái ngay lập tức
        self.conveyor_status = "RUNNING"
        self.conveyor_speed = 5.0  # Set default speed when turning on
        self.update_conveyor_ui_both_modes()
        self.update_conveyor_speed_ui()

    def manual_conveyor_off(self):
        """Tắt conveyor trong manual mode"""  
        self.send_jog_command("CONVEYOR_OFF")
        self.log_message("⏹ Conveyor OFF command sent")
        # Cập nhật trạng thái ngay lập tức
        self.conveyor_status = "STOPPED"
        self.conveyor_speed = 0.0
        self.update_conveyor_ui_both_modes()
        self.update_conveyor_speed_ui()


    def switch_to_tracker_view(self):
        """Switch to Tracker Object view (detailed table)"""
        # Update button states
        self.tracker_btn.setChecked(True)
        self.list_btn.setChecked(False)
        
        # Switch to tracker view (index 0)
        self.tracker_stack.setCurrentIndex(0)
        
        # Show color guide notification
        self.show_tracker_color_guide()
        
        self.log_message("📋 Switched to Tracker Object view")
        
    def switch_to_list_view(self):
        """Switch to List Object view (statistics summary)"""
        # Update button states
        self.list_btn.setChecked(True)
        self.tracker_btn.setChecked(False)
        
        # Switch to list view (index 1)
        self.tracker_stack.setCurrentIndex(1)
        
        # Update statistics when switching to list view
        self.update_statistics_view()
        
        self.log_message("📊 Switched to Object Summary view")
        
    def update_statistics_view(self):
        """Update statistics in the List Object view with real-time data"""
        if not hasattr(self, 'processing_thread'):
            self.log_message("⚠️ Processing thread not found")
            return
            
        if not hasattr(self.processing_thread, 'object_tracker'):
            self.log_message("⚠️ Object tracker not found in processing thread")
            return
            
        try:
            # Get statistics from object tracker
            stats = self.processing_thread.object_tracker.get_statistics()
            
            # # Debug log to see what stats we get
            # self.log_message(f"🔍 Debug stats: {stats}")
            
            # Update statistics labels
            if hasattr(self, 'circle_stat_label'):
                circle_count = stats.get('circle', 0)
                self.circle_stat_label.setText(f"Circle: {circle_count}")
                # self.log_message(f"Updated circle: {circle_count}")
            
            if hasattr(self, 'square_stat_label'):
                square_count = stats.get('square', 0)
                self.square_stat_label.setText(f"Square: {square_count}")
                # self.log_message(f"Updated square: {square_count}")
            
            if hasattr(self, 'hexagon_stat_label'):
                hexagon_count = stats.get('hexagon', 0)
                self.hexagon_stat_label.setText(f"Hexagon: {hexagon_count}")
                # self.log_message(f"Updated hexagon: {hexagon_count}")
            
            if hasattr(self, 'unknown_stat_label'):
                unknown_count = stats.get('unknown', 0)
                self.unknown_stat_label.setText(f"Unknown: {unknown_count}")
                # self.log_message(f"Updated unknown: {unknown_count}")
                
            # Log successful update
            total_objects = stats.get('circle', 0) + stats.get('square', 0) + stats.get('hexagon', 0) + stats.get('unknown', 0)
            # self.log_message(f"📊 Statistics updated successfully - Total objects: {total_objects}")
            
            # Force UI update
            if hasattr(self, 'circle_stat_label'):
                self.circle_stat_label.repaint()
            if hasattr(self, 'square_stat_label'):
                self.square_stat_label.repaint()
            if hasattr(self, 'hexagon_stat_label'):
                self.hexagon_stat_label.repaint()
            if hasattr(self, 'unknown_stat_label'):
                self.unknown_stat_label.repaint()
            
        except Exception as e:
            self.log_message(f"❌ Error updating statistics view: {e}")
            import traceback
            self.log_message(f"❌ Traceback: {traceback.format_exc()}")

    def show_tracker_color_guide(self):
        """Display color guide notification for Tracker Object"""
        reply = QMessageBox.information(
            self, 
            'Color Guide', 
            '📋 Color guide for Tracker Object table:\n\n'
            '🟡 Yellow: Not sent\n'
            '🟢 Green: Sent\n'
            '🔴 Red: Unknown\n\n'
            '💡 Tip: Table auto-scrolls down.\n'
            'Disable with "Auto-scroll" checkbox.',
            QMessageBox.Ok
        )
        
        # Log notification display
        self.log_message("📋 Displayed color guide for Tracker Object")

    def force_update_count_display(self):
        """Cập nhật bắt buộc hiển thị số lượng vật đã gửi"""
        # Đảm bảo rằng hàm này được gọi từ thread chính
        if hasattr(self, 'square_count_label') and hasattr(self, 'circle_count_label') and hasattr(self, 'hexagon_count_label') and hasattr(self, 'total_count_label'):
            # Smart logging: Only log when counts actually change
            count_state = f"{self.square_sent_count}_{self.circle_sent_count}_{self.hexagon_sent_count}_{self.total_sent_count}"
            if self.smart_logger.should_log('count_display', count_state):
                data = {
                    'square': self.square_sent_count,
                    'circle': self.circle_sent_count, 
                    'hexagon': self.hexagon_sent_count,
                    'total': self.total_sent_count
                }
                message = self.smart_logger.format_smart_message('count_display', data)
                self.log_message(message)
            
            # Cập nhật text trực tiếp
            self.square_count_label.setText(str(self.square_sent_count))
            self.circle_count_label.setText(str(self.circle_sent_count))
            self.hexagon_count_label.setText(str(self.hexagon_sent_count))
            self.total_count_label.setText(str(self.total_sent_count))
            
            # Đảm bảo UI được cập nhật ngay lập tức
            QApplication.processEvents()
            
            # Cập nhật lại sau 100ms để đảm bảo hiển thị
            QTimer.singleShot(100, self.update_count_display)
            
            # Smart logging: Removed spam print - handled by smart logger in force_update_count_display()
        else:
            self.log_message("❌ Cannot update count display: UI elements not initialized")
            
        # Also update statistics view if currently active
        if hasattr(self, 'tracker_stack') and self.tracker_stack.currentIndex() == 1:
            self.update_statistics_view()


def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    
    # Set font
    font = QFont("Arial", 9)
    app.setFont(font)

    window = VisionSystemUI()
    window.show()

    sys.exit(app.exec_())

if __name__ == "__main__":
    import sys
    from pathlib import Path
    from PyQt5.QtWidgets import QApplication, QSplashScreen
    from PyQt5.QtGui import QPixmap
    from PyQt5.QtCore import Qt, QTimer

    app = QApplication(sys.argv)

    # Splash hiển thị 1,5 s
    splash = QSplashScreen(
        QPixmap(str(Path(__file__).parent / "splashh.png")),
        Qt.WindowStaysOnTopHint
    )
    splash.show()
    QTimer.singleShot(500, splash.close)     

    win = VisionSystemUI()                   
    win.show()

    sys.exit(app.exec_())



