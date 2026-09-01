import re
import os

def replace_file(filepath, replacements):
    with open(filepath, 'r') as f:
        content = f.read()
    for old, new in replacements:
        content = content.replace(old, new)
    with open(filepath, 'w') as f:
        f.write(content)

# Fix Map.jsx
replace_file('src/pages/Map.jsx', [
    ("hover:text-white", "hover:text-theme-text"),
    ("text-white text-sm relative z-10", "text-brand-blue text-sm relative z-10"),
    ("text-[10px] text-white font-bold", "text-[10px] text-brand-blue font-bold"),
    ("text-white\">1.2 M/S", "text-theme-text\">1.2 M/S")
])

# Fix Comms.jsx
replace_file('src/pages/Comms.jsx', [
    ("text-white\">78%", "text-theme-text font-bold\">78%"),
    ("text-white\">24ms", "text-theme-text font-bold\">24ms"),
    ("text-white\">E-STOP, Gas Alarms", "text-theme-text\">E-STOP, Gas Alarms"),
    ("text-white\">Telemetry, Nav", "text-theme-text\">Telemetry, Nav")
])

# Fix Log.jsx
replace_file('src/pages/Log.jsx', [
    ("hover:text-white", "hover:text-theme-text")
])

# Fix index.css
replace_file('src/index.css', [
    ("--color-bg: 248 250 252;", "--color-bg: 226 232 240;"),
    ("--color-border: 226 232 240;", "--color-border: 148 163 184;"),
    ("--color-muted: 100 116 139;", "--color-muted: 71 85 105;")
])

print("Fixes applied successfully.")
