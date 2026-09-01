import os
import re

dirs = [
    ('mission_control_dashboard', 'Control'),
    ('advanced_mine_map', 'Map'),
    ('event_log', 'Log'),
    ('communication_status', 'Comms'),
    ('alert_thresholds', 'Alerts'),
    ('system_diagnostics', 'Diagnostics'),
    ('mission_management', 'Mission'),
    ('system_architecture', 'Architecture')
]

os.makedirs('src/pages', exist_ok=True)
os.makedirs('src/components', exist_ok=True)

def style_replace(match):
    # style="width: 15%" -> style={{ width: '15%' }}
    # style="background-image: url('...')" -> style={{ backgroundImage: "url('...')" }}
    inner = match.group(1)
    # very rudimentary conversion
    styles = []
    for part in inner.split(';'):
        part = part.strip()
        if not part: continue
        if ':' in part:
            k, v = part.split(':', 1)
            k = k.strip()
            v = v.strip().replace("'", "\\'")
            # camelCase key
            k = re.sub(r'-([a-z])', lambda m: m.group(1).upper(), k)
            styles.append(f"{k}: '{v}'")
    return "style={{" + ", ".join(styles) + "}}"

for folder, comp_name in dirs:
    path = f"stitch_mine_rescue_mission_control/{folder}/code.html"
    if not os.path.exists(path):
        continue
    
    with open(path, 'r', encoding='utf-8') as f:
        html = f.read()
    
    # Extract body content
    body_match = re.search(r'<body[^>]*>(.*?)</body>', html, re.DOTALL | re.IGNORECASE)
    if not body_match:
        continue
    
    content = body_match.group(1)
    
    # class to className
    content = re.sub(r'\bclass=', 'className=', content)
    
    # for to htmlFor
    content = re.sub(r'\bfor=', 'htmlFor=', content)
    
    # fix styles
    content = re.sub(r'style="([^"]*)"', style_replace, content)
    
    # fix self-closing tags
    content = re.sub(r'<(img|input|hr|br)([^>]*?)(?<!/)>', r'<\1\2 />', content)
    
    # fix disabled attribute
    content = re.sub(r'\bdisabled=""', 'disabled', content)
    
    # fix HTML comments
    content = re.sub(r'<!--(.*?)-->', r'{/*\1*/}', content, flags=re.DOTALL)
    
    # remove <style> tags entirely
    content = re.sub(r'<style>.*?</style>', '', content, flags=re.DOTALL | re.IGNORECASE)
    
    # SVG attributes to camelCase - just a few common ones
    content = re.sub(r'stroke-width=', 'strokeWidth=', content)
    content = re.sub(r'stroke-linecap=', 'strokeLinecap=', content)
    content = re.sub(r'stroke-linejoin=', 'strokeLinejoin=', content)
    content = re.sub(r'fill-rule=', 'fillRule=', content)
    content = re.sub(r'clip-rule=', 'clipRule=', content)
    
    # Wrap in component
    jsx = f"""import React from 'react';

export default function {comp_name}() {{
  return (
    <>
      {content}
    </>
  );
}}
"""
    with open(f"src/pages/{comp_name}.jsx", 'w', encoding='utf-8') as f:
        f.write(jsx)

print("Conversion complete.")
