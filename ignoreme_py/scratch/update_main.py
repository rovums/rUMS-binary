with open("ROV-STM32F/Core/Src/main.c", "r", encoding="utf-8") as f:
    text = f.read()

text = text.replace('#include "App/app_main.h"', '#include "../App/app_main.h"')

with open("ROV-STM32F/Core/Src/main.c", "w", encoding="utf-8", newline="\r\n") as f:
    f.write(text)

print("Updated main.c include to ../App/app_main.h")
