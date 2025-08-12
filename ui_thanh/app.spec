# -*- mode: python ; coding: utf-8 -*-

import os

# Đường dẫn hiện tại
current_path = os.path.abspath('.')

a = Analysis(
    ['ui2.py'],
    pathex=[current_path],
    binaries=[
        # Thêm tất cả DLL từ MVS_Runtime
        (os.path.join(current_path, 'MVS_Runtime', '*.dll'), 'MVS_Runtime'),
    ],
    datas=[
        # Thêm thư mục MvImport
        (os.path.join(current_path, 'MvImport'), 'MvImport'),
        # Thêm thư mục MVS_Runtime
        (os.path.join(current_path, 'MVS_Runtime'), 'MVS_Runtime'),
        # Thêm các file hình ảnh
        (os.path.join(current_path, '*.png'), '.'),
        # Thêm các file JSON
        (os.path.join(current_path, '*.json'), '.'),
    ],
    hiddenimports=[
        # HIK Camera imports
        'MvCameraControl_class',
        'CameraParams_const',
        'CameraParams_header', 
        'MvErrorDefine_const',
        'PixelType_header',
        # OpenCV imports
        'cv2',
        'cv2.cv2',
        # PyQt5 imports
        'PyQt5.sip',
        'PyQt5.QtCore',
        'PyQt5.QtGui',
        'PyQt5.QtWidgets',
        # Numpy imports
        'numpy',
        'numpy.core',
        'numpy.core._methods',
        'numpy.lib.format',
        # Serial imports
        'serial',
        'serial.tools.list_ports',
        # Standard library
        'threading',
        'queue',
        'collections',
        'json',
        'os',
        'sys',
        'time',
        'math',
    ],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[
        # Loại bỏ các modules không cần thiết để giảm kích thước
        'tkinter',
        'matplotlib',
        'scipy',
        'pandas',
        'PIL',
    ],
    win_no_prefer_redirects=False,
    win_private_assemblies=False,
    cipher=None,
    noarchive=False,
)

pyz = PYZ(a.pure, a.zipped_data, cipher=None)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.zipfiles,
    a.datas,
    [],
    name='Robot_Vision',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,  # Ẩn console window
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon='logo.ico',  # Sử dụng logo.ico làm icon
    version=None,
    uac_admin=False,
    uac_uiaccess=False,
)
