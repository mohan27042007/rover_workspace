with open('src/pages/Control.jsx', 'r') as f:
    content = f.read()

# Make camera HUD overlays always dark for visibility over the image
content = content.replace("bg-theme-bg/60", "bg-black/70")
content = content.replace("border-brand-blue/30", "border-brand-blue/50")

# The large HUD overlay
content = content.replace("bg-theme-bg/80", "bg-black/80")

with open('src/pages/Control.jsx', 'w') as f:
    f.write(content)
print("Control.jsx fixed")
