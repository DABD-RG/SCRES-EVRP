with open('optimizer.py', encoding='utf-8') as f:
    content = f.read()

replacements = {
    '\u2713': '*',       # Checkmark
    '\u2211': 'Sum',     # Sigma
    '\u26a1': '[Power]', # Lightning
    '\u2022': '-',       # Bullet
    '\u00b0': 'deg',     # Degree
    '\u2010': '-',       # Hyphen
    '\u2011': '-',       # Non-breaking hyphen
    '\u2012': '-',       # Figure dash
    '\u2013': '-',       # En dash
    '\u2014': '--',      # Em dash
    '\u2018': "'",       # Left single quote
    '\u2019': "'",       # Right single quote
    '\u201c': '"',       # Left double quote
    '\u201d': '"',       # Right double quote
}

for k, v in replacements.items():
    content = content.replace(k, v)

# Fallback for any other non-ascii character
content = ''.join(c if ord(c) < 128 else ' ' for c in content)

with open('optimizer.py', 'w', encoding='utf-8') as f:
    f.write(content)
