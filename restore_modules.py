import os
import shutil

src_dir = r'c:\Projects_PlatformIO\Emulator_OBD_II-s3-zero-cleanup\src'

# Список файлів з розширенням .bak, які мають бути скопійовані без .bak
bak_files = [
    'can_driver.cpp.bak',
    'ecu_manager.cpp.bak',
    'isotp.cpp.bak',
    'obd_j1979.cpp.bak',
    'uds_iso14229.cpp.bak',
    'uds_services.cpp.bak',
    'web_server.cpp.bak'
]

for bak_file in bak_files:
    bak_path = os.path.join(src_dir, bak_file)
    new_path = os.path.join(src_dir, bak_file.replace('.bak', ''))
    
    if os.path.exists(bak_path) and not os.path.exists(new_path):
        shutil.copy(bak_path, new_path)
        print(f'Скопійовано: {bak_file} -> {os.path.basename(new_path)}')
    elif os.path.exists(new_path):
        print(f'Файл вже існує: {os.path.basename(new_path)}')
    else:
        print(f'Резервна копія не знайдена: {bak_file}')
