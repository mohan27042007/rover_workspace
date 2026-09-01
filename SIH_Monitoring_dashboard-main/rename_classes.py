import glob

files = glob.glob('src/**/*.jsx', recursive=True) + ['src/index.css']
for f in files:
    with open(f, 'r') as file:
        content = file.read()
    content = content.replace('dark-bg', 'theme-bg')
    content = content.replace('dark-surface', 'theme-surface')
    content = content.replace('dark-border', 'theme-border')
    content = content.replace('dark-text', 'theme-text')
    content = content.replace('dark-muted', 'theme-muted')
    with open(f, 'w') as file:
        file.write(content)
print("Renamed successfully.")
