import os
import shutil

archive_dir = r'c:\Projects_PlatformIO\Emulator_OBD_II-s3-zero-cleanup'
for item in os.listdir(archive_dir):
    if 'архі' in item.lower():
        source = os.path.join(archive_dir, item, 'main.cpp')
        dest = os.path.join(archive_dir, 'src', 'main.cpp')
        if os.path.exists(source):
            shutil.copy(source, dest)
            print(f'Скопійовано з {source} до {dest}')
            print(f'Розмір: {os.path.getsize(dest)} байт')
        else:
            print(f'Файл не знайдено: {source}')
