from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXTS = {'.c', '.txt', '.yml', '.h', '.py', '.html', '.css', '.js', '.defaults'}
SKIP_FILES = {'_pack_project.py', '_apply_update.py'}
SKIP_DIRS = {'__pycache__', '.venv', '.git', 'build', 'managed_components',
             # 'controller_ble',
             # 'controller_ble_mouse_test',
             # 'controller_ble_web',
             'controller_uart_device', 'controller_uart_host'}
MAX_CHUNK_BYTES = 78_000


def make_blocks(rel: str, content: str, max_bytes: int) -> list[tuple[str, str]]:
    full_block = f"===== FILE: {rel} =====\n{content}\n===== END FILE: {rel} ====="
    if len(full_block.encode('utf-8')) <= max_bytes:
        return [(rel, full_block)]

    # หากไฟล์เดียวใหญ่เกินเพดาน ให้หั่นแบ่งตามบรรทัดเป็น PART ย่อย
    body_budget = max_bytes - 250
    lines = content.split('\n')
    parts_body: list[str] = []
    cur_lines: list[str] = []
    cur_len = 0

    for line in lines:
        line_bytes = len(line.encode('utf-8')) + 1
        if cur_lines and (cur_len + line_bytes > body_budget):
            parts_body.append('\n'.join(cur_lines))
            cur_lines = []
            cur_len = 0
        cur_lines.append(line)
        cur_len += line_bytes

    if cur_lines:
        parts_body.append('\n'.join(cur_lines))

    total = len(parts_body)
    result: list[tuple[str, str]] = []
    for idx, body in enumerate(parts_body, start=1):
        label = f"{rel} (PART {idx}/{total})"
        blk = f"===== FILE: {label} =====\n{body}\n===== END FILE: {label} ====="
        result.append((label, blk))
    return result


# 1. ลบไฟล์ bundle เก่าทั้งหมดออกก่อน
for old in ROOT.glob('_*bundle*.txt'):
    old.unlink(missing_ok=True)

# 2. อ่านและเตรียมบล็อกโค้ดทั้งหมด
items: list[tuple[str, str]] = []
for p in sorted(ROOT.rglob('*')):
    if any(part in SKIP_DIRS or part.endswith('_detections') for part in p.parts):
        continue
    if (
            p.is_file()
            and p.suffix.lower() in EXTS
            and p.name not in SKIP_FILES
            and not p.name.startswith('_bundle_')
    ):
        rel = p.relative_to(ROOT).as_posix()
        content = p.read_text(encoding='utf-8', errors='replace').replace('\r\n', '\n')
        while '\n\n\n\n' in content:
            content = content.replace('\n\n\n\n', '\n\n\n')
        items.extend(make_blocks(rel, content, MAX_CHUNK_BYTES))

# 3. จัดกลุ่มลงไฟล์ _bundle_1.txt, _bundle_2.txt, ... โดยรวมขนาดตัวคั่นจริง
chunks: list[list[tuple[str, str]]] = []
cur_chunk: list[tuple[str, str]] = []
cur_bytes = 0

for label, block in items:
    size = len(block.encode('utf-8'))
    sep_bytes = 2 if cur_chunk else 0
    if cur_chunk and (cur_bytes + sep_bytes + size > MAX_CHUNK_BYTES):
        chunks.append(cur_chunk)
        cur_chunk = []
        cur_bytes = 0
        sep_bytes = 0
    cur_chunk.append((label, block))
    cur_bytes += sep_bytes + size

if cur_chunk:
    chunks.append(cur_chunk)

# 4. บันทึกไฟล์แบบบังคับ newline='\n' เพื่อคุมขนาดไบต์ให้เป๊ะบน Windows
for i, chunk in enumerate(chunks, start=1):
    out_file = ROOT / f"_bundle_{i}.txt"
    text = '\n\n'.join(b for _, b in chunk)
    out_file.write_text(text, encoding='utf-8', newline='\n')
    names = ', '.join(r for r, _ in chunk)
    print(f"{out_file.name} ({out_file.stat().st_size:,} bytes)")
    for name in names.split(', '):
        print(f"  - {name}")
