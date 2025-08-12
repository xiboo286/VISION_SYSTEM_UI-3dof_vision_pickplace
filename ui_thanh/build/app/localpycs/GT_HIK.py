import sys
import threading
import serial
import time
import numpy as np
from ctypes import *
from queue import Queue, Empty
from PyQt5.QtCore import QThread, pyqtSignal
import os
import platform

# =====================================
# HIK Camera DLL Setup - PORTABLE VERSION
# =====================================
def setup_hik_environment():
    """Thiết lập môi trường HIK Camera để có thể chạy portable"""
    current_dir = os.path.dirname(os.path.abspath(__file__))
    
    # 1. Setup DLL path for HIK SDK
    mvs_runtime_path = os.path.join(current_dir, "MVS_Runtime")
    if os.path.exists(mvs_runtime_path) and platform.system() == "Windows":
        # Thêm DLL path vào PATH environment
        current_path = os.environ.get('PATH', '')
        if mvs_runtime_path not in current_path:
            os.environ['PATH'] = mvs_runtime_path + os.pathsep + current_path
        
        # Thêm vào sys.path
        if mvs_runtime_path not in sys.path:
            sys.path.insert(0, mvs_runtime_path)
    
    # 2. Setup MvImport path
    mvimport_path = os.path.join(current_dir, 'MvImport')
    if os.path.exists(mvimport_path) and mvimport_path not in sys.path:
        sys.path.append(mvimport_path)
    
    return True

# Tự động setup môi trường HIK khi import module này
setup_hik_environment()

# Import HIK camera control class
try:
    from MvCameraControl_class import *
    print("✅ HIK Camera SDK imported successfully (Portable Mode)")
except ImportError as e:
    print(f"❌ ERROR: Cannot import HIK Camera SDK: {e}")
    print("❌ Please ensure MvImport folder and MVS_Runtime folder exist in the same directory")
    raise

class ArduinoThread(QThread):
    """SMART TIMING CONTROLLED Arduino Thread"""
    status_updated = pyqtSignal(str)  # Emit trạng thái
    error_occurred = pyqtSignal(str)  # Emit lỗi
    
    def __init__(self, arduino_obj, cmd_queue):
        super().__init__()
        self.arduino = arduino_obj
        self.cmd_queue = cmd_queue
        self.running = False
        
        # SMART TIMING CONTROL - Enhanced command management
        self.last_command = None
        self.command_count = 0
        self.last_send_time = 0.0
        self.min_command_interval = 0.1  # Minimum 100ms between commands
        self.command_buffer = []  # Buffer for rate limiting
        self.max_buffer_size = 5  # Prevent buffer overflow
        
    def run(self):
        """SMART TIMING CONTROLLED Arduino communication loop"""
        self.running = True
        print("[ArduinoThread] Started - SMART TIMING MODE")
        
        while self.running:
            try:
                # Get command from queue with short timeout
                cmd_data = self.cmd_queue.get(timeout=0.01)  # Slightly longer for stability
                
                if cmd_data is None:  # Signal để dừng thread
                    break
                
                # SMART TIMING CONTROL - Check if we should send now
                current_time = time.time()
                time_since_last = current_time - self.last_send_time
                
                if time_since_last >= self.min_command_interval:
                    # Time to send - process immediately
                    self._send_command_immediately(cmd_data, current_time)
                else:
                    # Too soon - buffer the command
                    if len(self.command_buffer) < self.max_buffer_size:
                        self.command_buffer.append((cmd_data, current_time))
                        print(f"[ArduinoThread] Buffered command - wait {self.min_command_interval - time_since_last:.3f}s")
                    else:
                        # Buffer full - replace oldest command
                        self.command_buffer.pop(0)
                        self.command_buffer.append((cmd_data, current_time))
                        print(f"[ArduinoThread] Buffer full - replaced oldest command")
                    
            except Empty:
                # Queue empty - check if we have buffered commands to send
                current_time = time.time()
                if (self.command_buffer and 
                    current_time - self.last_send_time >= self.min_command_interval):
                    # Send oldest buffered command
                    cmd_data, _ = self.command_buffer.pop(0)
                    self._send_command_immediately(cmd_data, current_time)
                else:
                    # Nothing to do - short sleep
                    self.msleep(2)  # Slightly longer sleep when idle
                continue
            except Exception as e:
                self.error_occurred.emit(f"ArduinoThread error: {str(e)}")
                print(f"[ArduinoThread] Error: {e}")
                self.msleep(10)  # Longer sleep on error
                
        print("[ArduinoThread] Stopped")
    
    def _send_command_immediately(self, cmd_data, current_time):
        """Send command immediately with proper timing tracking"""
        self.last_command = cmd_data
        self.command_count += 1
        self.last_send_time = current_time
        
        # Unpack dữ liệu
        theta1, theta2, theta3, shape, predicted_time = cmd_data
        
        print(f"[ArduinoThread] TIMED SEND #{self.command_count}: θ1={theta1:.1f}, θ2={theta2:.1f}, θ3={theta3:.1f}, shape={shape}")
        
        # Direct serial write
        if self.arduino and self.arduino.ser and self.arduino.ser.is_open:
            try:
                # Format command string
                cmd_str = f"{theta1:.6f},{theta2:.6f},{theta3:.2f},{shape},{predicted_time:.6f}\n"
                
                # CONTROLLED write with timing
                self.arduino.ser.write(cmd_str.encode())
                self.arduino.ser.flush()  # Force immediate send
                
                self.status_updated.emit(f"TIMED: Shape {shape} → ({theta1:.1f}°, {theta2:.1f}°, {theta3:.1f}°)")
                
            except Exception as e:
                print(f"[ArduinoThread] Serial write error: {e}")
                self.error_occurred.emit(f"Serial error: {str(e)}")
        else:
            print("[ArduinoThread] Arduino not connected")
        
    def stop(self):
        """Dừng thread an toàn"""
        self.running = False
        # Clear queue để dừng nhanh
        try:
            while not self.cmd_queue.empty():
                self.cmd_queue.get_nowait()
        except:
            pass
        # Gửi None để báo hiệu dừng
        try:
            self.cmd_queue.put_nowait(None)
        except:
            pass

class arduinoGT:
    def __init__(self, port='COM5', baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.current_mode = "NONE"
        self.conveyor_status = "STOPPED"  # Can be "STOPPED", "RUNNING", "UNSTABLE", "STABLE"
        self.conveyor_speed = 0.0
        
    def set_mode(self, mode):
        """Set mode for Arduino"""
        if not self.ser or not self.ser.is_open:
            return False
            
        try:
            # Reset buffer
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            
            # Send mode command
            if mode == "AUTO":
                self.ser.write(b"SET_MODE_AUTO\n")
            elif mode == "MANUAL":
                self.ser.write(b"SET_MODE_MANUAL\n")
            elif mode == "NONE":
                self.ser.write(b"RESET_MODE\n")
            else:
                return False
                
            self.ser.flush()
            
            # Wait for response
            start_time = time.time()
            while (time.time() - start_time) < 2.0:
                if self.ser.in_waiting > 0:
                    response = self.ser.readline().decode().strip()
                    if "MODE_SET_OK" in response:
                        self.current_mode = mode
                        return True
                time.sleep(0.1)
                
            return False
            
        except Exception as e:
            print(f"Error setting mode: {e}")
            return False
            
    def get_current_mode(self):
        """Get current Arduino mode"""
        return self.current_mode
        
    def reset_mode(self):
        """Reset Arduino to NONE mode"""
        return self.set_mode("NONE")

    def get_conveyor_status(self):
        """Get current conveyor status"""
        return self.conveyor_status, self.conveyor_speed
        
    def update_conveyor_status(self, message):
        """Update conveyor status based on received message - ENHANCED VERSION"""
        original_status = self.conveyor_status
        original_speed = self.conveyor_speed
        
        if "CONV_UNSTABLE" in message:
            self.conveyor_status = "UNSTABLE"
            # Extract speed if available
            if ":" in message:
                try:
                    speed_part = message.split(":")[1].strip()
                    self.conveyor_speed = float(speed_part)
                except (ValueError, IndexError):
                    pass
            return True

        elif "CONV_STABLE" in message and "CONV_UNSTABLE" not in message:
            self.conveyor_status = "STABLE"
            return True

        elif "Conveyor Speed:" in message:
            # Extract speed
            try:
                speed_text = message.split("Conveyor Speed:")[1].strip()
                self.conveyor_speed = float(speed_text.split()[0])
            except (ValueError, IndexError):
                pass
            return True

        elif "Conveyor STARTED" in message or "CONVEYOR_ON" in message:
            self.conveyor_status = "RUNNING"
            return True

        elif "Conveyor STOPPED" in message or "CONVEYOR_OFF" in message:
            self.conveyor_status = "STOPPED"
            self.conveyor_speed = 0.0
            return True

        elif "STOPPING CONVEYOR" in message:
            self.conveyor_status = "STOPPING"
            return True
            
        # Check for speed updates in other formats
        elif "Speed:" in message:
            try:
                speed_part = message.split("Speed:")[1].strip()
                self.conveyor_speed = float(speed_part.split()[0])
                return True
            except (ValueError, IndexError):
                pass

        return False


    def send_jog_command(self, command):
        """
        Send JOG command for manual control
        command: JOG command string (J1+, J1-, J2+, J2-, etc.)
        """
        if not self.ser or not self.ser.is_open:
            return False, "Serial not open"
        
        if self.current_mode != "MANUAL":
            return False, "Not in MANUAL mode"
        
        try:
            # Clear input buffer
            self.ser.reset_input_buffer()
            
            # Send command
            data = f"{command}\n"
            self.ser.write(data.encode())
            self.ser.flush()
            
            # Wait for response
            start_time = time.time()
            while (time.time() - start_time) < 2.0:  # 2 second timeout
                if self.ser.in_waiting > 0:
                    response = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if response:
                        return True, response
                time.sleep(0.01)
            
            return False, "Timeout waiting for response"
            
        except Exception as e:
            return False, f"Error: {e}"

    def open_serial(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            time.sleep(2)  # Đợi Arduino khởi động
            # Clear buffer
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            return True
        except serial.SerialException as e:
            print(f"Không thể mở cổng COM: {e}")
            return False

    def close_serial(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def flush_input(self):
        if self.ser and self.ser.is_open:
            self.ser.reset_input_buffer()
            # REMOVED: time.sleep(0.2) - không cần sleep

    def flush_output(self):
        if self.ser and self.ser.is_open:
            self.ser.reset_output_buffer()
            # REMOVED: time.sleep(0.2) - không cần sleep

    def send_theta_data(self, theta1, theta2, theta3, shape=0, predicted_time=0):
        """
        ULTRA FAST Send theta angles - NO BLOCKING WAIT
        theta1, theta2, theta3: angles in degrees
        shape: 0 - không xác định, 1 - vuông, 2 - tròn, 3 - lục giác
        predicted_time: predicted movement time in seconds
        """
        if not self.ser or not self.ser.is_open:
            return False
        
        try:
            # Format data with theta values, shape and predicted time
            data = f"{theta1:.6f},{theta2:.6f},{theta3:.2f},{shape},{predicted_time:.6f}\n"
            
            # IMMEDIATE SEND - NO WAIT, NO FLUSH_INPUT
            self.ser.write(data.encode())
            self.ser.flush()  # Force immediate send
            
            print(f"Đã gửi đến Arduino: {data.strip()}")
            
            # ULTRA SHORT timeout check - chỉ 5ms
            if self.ser.in_waiting > 0:
                try:
                    received_data = self.ser.readline().decode().strip()
                    if received_data and "san sang toa do tiep theo" in received_data:
                        print("Arduino đã nhận: " + received_data)
                        return True
                except:
                    pass
            
            # Không chờ phản hồi - trả về True ngay để không block frame
            print("Không nhận được phản hồi từ Arduino trong thời gian chờ")
            print("Vẫn cập nhật bảng thống kê để đảm bảo UI được cập nhật")
            return True
            
        except Exception as e:
            print(f"Lỗi khi gửi dữ liệu: {e}")
            return False


    def send_data(self, a, b, shape=0):
        """
        Send coordinates and shape to Arduino
        a, b: coordinates
        shape: 0 - không xác định, 1 - vuông, 2 - tròn, 3 - tam giác
        """
        if not self.ser:
            print("Cổng serial chưa được mở.")
            return False

        try:
            # Clear input buffer before sending
            self.flush_input()
            
            # Format data with shape parameter
            data = f"{a:.2f},{b:.2f},{shape}\n"
            self.ser.write(data.encode())
            print(f"Đã gửi đến Arduino: {data.strip()}")
            
            # Ensure data is sent immediately
            self.ser.flush()
            
            # Wait for acknowledgment with timeout
            start_time = time.time()
            while (time.time() - start_time) < 1.0:  # 1 second timeout
                if self.ser.in_waiting > 0:
                    received_data = self.ser.readline().decode().strip()
                    if received_data:
                        print("Arduino đã nhận: " + received_data)
                        if "san sang toa do tiep theo" in received_data:
                            return True
                time.sleep(0.01)  # Short sleep to prevent CPU hogging
                
            print("Không nhận được phản hồi từ Arduino trong thời gian chờ")
            return False
            
        except Exception as e:
            print(f"Lỗi khi gửi dữ liệu: {e}")
            return False

    def set_mode(self, mode):
        """
        Set Arduino mode: AUTO or MANUAL
        mode: "AUTO" hoặc "MANUAL"
        """
        if not self.ser:
            print("Cổng serial chưa được mở.")
            return False
        
        try:
            # Clear input buffer
            self.flush_input()
            
            if mode.upper() == "AUTO":
                command = "SET_AUTO\n"
            elif mode.upper() == "MANUAL":
                command = "SET_MANUAL\n"
            else:
                print(f"Mode không hợp lệ: {mode}")
                return False
            
            # Send mode command
            self.ser.write(command.encode())
            self.ser.flush()
            print(f"Đã gửi lệnh chuyển chế độ: {mode}")
            
            # Wait for acknowledgment
            start_time = time.time()
            while (time.time() - start_time) < 5.0:  # 5 second timeout
                if self.ser.in_waiting > 0:
                    response = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if response:
                        print(f"Arduino: {response}")
                        if "MODE_ACTIVE" in response:
                            return True
                time.sleep(0.1)
            
            print("Không nhận được phản hồi từ Arduino trong thời gian chờ")
            return False
            
        except Exception as e:
            print(f"Lỗi khi chuyển chế độ: {e}")
            return False

    def send_jog_command(self, command):
        """
        Send JOG command for manual control
        command: JOG command string (J1+, J1-, J2+, J2-, etc.)
        """
        if not self.ser:
            print("Cổng serial chưa được mở.")
            return False, "Serial not open"
        
        try:
            # Clear input buffer
            self.flush_input()
            
            # Send command
            data = f"{command}\n"
            self.ser.write(data.encode())
            self.ser.flush()
            print(f"Đã gửi lệnh JOG: {command}")
            
            # Wait for response
            start_time = time.time()
            while (time.time() - start_time) < 2.0:  # 2 second timeout
                if self.ser.in_waiting > 0:
                    response = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if response:
                        return True, response
                time.sleep(0.01)
            
            return False, "Timeout waiting for response"
            
        except Exception as e:
            return False, f"Error: {e}"


class HIKCamera:
    def __init__(self, zoom_factor=2):
        self.g_bExit = False
        self.ZOOM_FACTOR = zoom_factor
        self.cam = None
        self.device_list = None
        self.stDevice = None

    def initialize(self):
        # Khởi tạo SDK
        MvCamera.MV_CC_Initialize()
        
        # Liệt kê thiết bị camera
        self.device_list = MV_CC_DEVICE_INFO_LIST()
        tlayerType = MV_GIGE_DEVICE | MV_USB_DEVICE  # Hỗ trợ cả GigE và USB
        ret = MvCamera.MV_CC_EnumDevices(tlayerType, self.device_list)
        
        # Kiểm tra nếu không tìm thấy thiết bị
        if self.device_list.nDeviceNum == 0:
            print("Không tìm thấy thiết bị camera HIK!")
            return False
        else:
            print(f"Tìm thấy {self.device_list.nDeviceNum} thiết bị camera HIK.")
            return True

    def connect(self, device_index=0):
        # Tạo đối tượng camera và kết nối thiết bị
        self.cam = MvCamera()
        self.stDevice = cast(self.device_list.pDeviceInfo[device_index], POINTER(MV_CC_DEVICE_INFO)).contents
        
        # Tạo handle cho camera
        ret = self.cam.MV_CC_CreateHandle(self.stDevice)
        if ret != 0:
            print(f"Tạo handle thất bại! Mã lỗi: 0x{ret:x}")
            return False
        
        # Mở thiết bị camera
        ret = self.cam.MV_CC_OpenDevice(MV_ACCESS_Exclusive, 0)
        if ret != 0:
            print(f"Mở thiết bị thất bại! Mã lỗi: 0x{ret:x}")
            self.cam.MV_CC_DestroyHandle()
            return False
        
        self.cam.MV_CC_SetFloatValue("ExposureTime", 5000.0)

        # Thiết lập ROI nếu cần
        if self.ZOOM_FACTOR > 1.0:
            if not self.set_zoom():
                return False
        
        # Tối ưu kích thước gói tin cho GigE camera
        if self.stDevice.nTLayerType == MV_GIGE_DEVICE:
            nPacketSize = self.cam.MV_CC_GetOptimalPacketSize()
            if int(nPacketSize) > 0:
                self.cam.MV_CC_SetIntValue("GevSCPSPacketSize", nPacketSize)
                print(f"Đã thiết lập kích thước gói tin tối ưu: {nPacketSize}")
        
        # Đặt chế độ trigger
        ret = self.cam.MV_CC_SetEnumValue("TriggerMode", MV_TRIGGER_MODE_OFF)
        if ret != 0:
            print(f"Đặt chế độ trigger thất bại! Mã lỗi: 0x{ret:x}")
            self.cam.MV_CC_CloseDevice()
            self.cam.MV_CC_DestroyHandle()
            return False
        
        return True

    def set_zoom(self):
        # Lấy kích thước tối đa của cảm biến
        stWidthMax = MVCC_INTVALUE()
        memset(byref(stWidthMax), 0, sizeof(MVCC_INTVALUE))
        ret = self.cam.MV_CC_GetIntValue("WidthMax", stWidthMax)
        if ret != 0:
            print(f"Lấy WidthMax thất bại! Mã lỗi: 0x{ret:x}")
            return False
        
        stHeightMax = MVCC_INTVALUE()
        memset(byref(stHeightMax), 0, sizeof(MVCC_INTVALUE))
        ret = self.cam.MV_CC_GetIntValue("HeightMax", stHeightMax)
        if ret != 0:
            print(f"Lấy HeightMax thất bại! Mã lỗi: 0x{ret:x}")
            return False
        
        # Tính toán kích thước ROI và offset dựa trên mức zoom
        new_width = int(stWidthMax.nCurValue / self.ZOOM_FACTOR)
        new_height = int(stHeightMax.nCurValue / self.ZOOM_FACTOR)
        
        # Đảm bảo kích thước chia hết cho 4/2 (yêu cầu của một số camera)
        new_width = new_width - (new_width % 4)
        new_height = new_height - (new_height % 2)
        
        # Tính toán offset để giữ trung tâm hình ảnh
        offset_x = int((stWidthMax.nCurValue - new_width) / 2)
        offset_y = int((stHeightMax.nCurValue - new_height) / 2)
        
        # Thiết lập ROI
        ret = self.cam.MV_CC_SetIntValue("Width", new_width)
        if ret != 0:
            print(f"Thiết lập Width thất bại: 0x{ret:x}")
        
        ret = self.cam.MV_CC_SetIntValue("Height", new_height)
        if ret != 0:
            print(f"Thiết lập Height thất bại: 0x{ret:x}")
        
        ret = self.cam.MV_CC_SetIntValue("OffsetX", offset_x)
        if ret != 0:
            print(f"Thiết lập OffsetX thất bại: 0x{ret:x}")
        
        ret = self.cam.MV_CC_SetIntValue("OffsetY", offset_y)
        if ret != 0:
            print(f"Thiết lập OffsetY thất bại: 0x{ret:x}")
        
        print(f"Đã thiết lập ROI: {new_width}x{new_height} tại ({offset_x},{offset_y})")
        return True

    def start_grabbing(self):
        self.cam.MV_CC_SetBoolValue("AcquisitionFrameRateEnable", True)
        self.cam.MV_CC_SetFloatValue("AcquisitionFrameRate", 60.0)  # ví dụ 60 fps
        # Bắt đầu thu nhận hình ảnh
        ret = self.cam.MV_CC_StartGrabbing()
        if ret != 0:
            print(f"Bắt đầu thu nhận hình ảnh thất bại! Mã lỗi: 0x{ret:x}")
            return False
        print("Bắt đầu thu nhận hình ảnh từ camera HIK.")
        return True

    def get_frame(self):
        # Lấy một frame từ camera
        stOutFrame = MV_FRAME_OUT()
        memset(byref(stOutFrame), 0, sizeof(stOutFrame))
        
        ret = self.cam.MV_CC_GetImageBuffer(stOutFrame, 15000)
        if None != stOutFrame.pBufAddr and 0 == ret:
            nWidth = stOutFrame.stFrameInfo.nWidth
            nHeight = stOutFrame.stFrameInfo.nHeight
            
            data = (c_ubyte * (nWidth * nHeight))()
            cdll.msvcrt.memcpy(byref(data), stOutFrame.pBufAddr, nWidth * nHeight)
            
            numpyArray = np.frombuffer(data, dtype=np.uint8)
            numpyArray = numpyArray.reshape(nHeight, nWidth)
            
            # Giải phóng buffer hình ảnh
            self.cam.MV_CC_FreeImageBuffer(stOutFrame)
            
            return True, numpyArray
        else:
            if stOutFrame.pBufAddr is not None:
                self.cam.MV_CC_FreeImageBuffer(stOutFrame)
            return False, None

    def stop_grabbing(self):
        # Dừng thu nhận hình ảnh
        if self.cam:
            ret = self.cam.MV_CC_StopGrabbing()
            if ret != 0:
                print(f"Dừng thu nhận hình ảnh thất bại! Mã lỗi: 0x{ret:x}")
            else:
                print("Đã dừng thu nhận hình ảnh.")

    def close(self):
        # Dọn dẹp tài nguyên
        if self.cam:
            self.stop_grabbing()
            self.cam.MV_CC_CloseDevice()
            self.cam.MV_CC_DestroyHandle()
            MvCamera.MV_CC_Finalize()
            print("Đã đóng camera HIK và giải phóng tài nguyên.")
