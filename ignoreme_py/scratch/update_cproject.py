with open("ROV-STM32F/.cproject", "r", encoding="utf-8") as f:
    text = f.read()

target = '<listOptionValue builtIn="false" value="../Core/Inc"/>'
replacement = '<listOptionValue builtIn="false" value="../Core/Inc"/>\n\t\t\t\t\t\t\t\t\t<listOptionValue builtIn="false" value="../Core/App"/>'

if target in text:
    text = text.replace(target, replacement)
    with open("ROV-STM32F/.cproject", "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print("Updated .cproject include paths successfully!")
else:
    print("Target not found in .cproject")
