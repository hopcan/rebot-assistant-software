# -*- mode: python ; coding: utf-8 -*-
from PyInstaller.utils.hooks import collect_data_files
from PyInstaller.utils.hooks import collect_dynamic_libs
from PyInstaller.utils.hooks import collect_submodules

datas = [
    ('ico/robotic_arm.ico', 'ico'),
    ('config', 'config'),
    ('description', 'description'),
    ('urdf', 'urdf'),
    ('core/id_results', 'core/id_results'),
]
binaries = collect_dynamic_libs('motorbridge')
hiddenimports = ['serial.tools.list_ports']
datas += collect_data_files('fluentpy')
datas += collect_data_files('motorbridge', excludes=['**/*.dll', '**/*.so', '**/*.dylib'])
hiddenimports += collect_submodules('OpenGL')
hiddenimports += collect_submodules('can.interfaces.pcan')

excludes = [
    'pybullet_data',
    'PySide6.QtMultimedia',
    'PySide6.QtMultimediaWidgets',
    'PySide6.QtWebEngineCore',
    'PySide6.QtWebEngineWidgets',
    'PySide6.QtWebChannel',
    'PySide6.Qt3DCore',
    'PySide6.Qt3DRender',
    'PySide6.Qt3DInput',
    'PySide6.Qt3DLogic',
    'PySide6.Qt3DExtras',
    'PySide6.QtCharts',
    'PySide6.QtDataVisualization',
    'PySide6.QtQml',
    'PySide6.QtQuick',
    'PySide6.QtQuickWidgets',
    'PySide6.QtSql',
    'PySide6.QtTest',
    'PySide6.QtPdf',
    'PySide6.QtPdfWidgets',
    'PySide6.QtPositioning',
    'PySide6.QtSensors',
    'PySide6.QtBluetooth',
    'PySide6.QtNfc',
    'tkinter',
    'matplotlib',
    'IPython',
    'pytest',
]


a = Analysis(
    ['main.py'],
    pathex=[],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=excludes,
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name='reBot Assistant',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon=['ico/robotic_arm.ico'],
)
coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=True,
    upx_exclude=[],
    name='reBot Assistant',
)
