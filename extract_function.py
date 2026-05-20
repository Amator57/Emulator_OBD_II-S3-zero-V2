import os

# Читаємо архівний файл
archive_path = r'c:\Projects_PlatformIO\Emulator_OBD_II-s3-zero-cleanup\Архив\main.cpp'
with open(archive_path, 'r', encoding='utf-8') as f:
    lines = f.readlines()

# Знаходимо функцію updateDisplay() починаючи з лінії 294
start_idx = 293  # лінія 294 - 1
brace_count = 0
in_function = False
func_lines = []

for i in range(start_idx, len(lines)):
    line = lines[i]
    func_lines.append(line)
    
    # Рахуємо фігурні дужки
    brace_count += line.count('{')
    brace_count -= line.count('}')
    
    # Якщо функція завершилася
    if in_function and brace_count == 0 and '{' in lines[start_idx]:
        break
    
    if '{' in line:
        in_function = True

# Виводимо функцію
print(''.join(func_lines[:50]))
