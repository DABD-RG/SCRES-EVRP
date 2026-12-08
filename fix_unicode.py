with open('optimizer.py', encoding='utf-8') as f:
    content = f.read()

content = content.replace('\u2713', '*')

with open('optimizer.py', 'w', encoding='utf-8') as f:
    f.write(content)
