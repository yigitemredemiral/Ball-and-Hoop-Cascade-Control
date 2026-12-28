a = Analysis(['cascade_lab.py'], datas=[('icon.ico', '.')], hiddenimports=['selftest', 'export'],
             excludes=['PyQt5', 'PyQt6', 'tkinter', 'IPython', 'matplotlib', 'scipy', 'pandas', 'PIL', 'OpenGL', 'pytest', 'notebook', 'PySide6.QtWebEngineCore', 'PySide6.QtQml', 'PySide6.QtQuick', 'PySide6.QtPdf'])
pyz = PYZ(a.pure)
exe = EXE(pyz, a.scripts, a.binaries, a.datas, name='CascadeLab', icon='icon.ico', console=False, upx=False)
