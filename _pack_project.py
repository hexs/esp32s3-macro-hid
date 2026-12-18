import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent

# นามสกุลไฟล์ซอร์สโค้ดที่อนุญาตให้แพ็ก (เพิ่ม .h, .hpp, .json, .cmake, .md ครบถ้วน)
EXTS = {
    '.c', '.h', '.cpp', '.hpp',
    '.py', '.html', '.css', '.js', '.ts',
    '.txt', '.yml', '.yaml', '.json', '.toml', '.ini',
    '.cmake', '.defaults', '.csv', '.md',
}

# ชื่อไฟล์เฉพาะที่ไม่มีนามสกุลแต่สำคัญมาก
EXACT_FILENAMES = {'CMakeLists.txt', 'Makefile', 'Kconfig', 'Kconfig.projbuild'}

# ไฟล์ที่ห้ามแพ็กเด็ดขาด (ป้องกันไฟล์ขยะ, ไฟล์ระบบแพ็กเอง, และไฟล์ lock/minified)
SKIP_FILES = {
    '_pack_project.py',
    '_apply_update.py',
    'package-lock.json',
    'yarn.lock',
    'pnpm-lock.yaml',
    'poetry.lock',
    'uv.lock',
    'dependencies.lock',
    'sdkconfig',
    'sdkconfig.old',
    'sdkconfig.ci',
}

SKIP_SUFFIXES = ('.min.js', '.min.css', '.map', '.lock')

# โฟลเดอร์ที่ข้ามเสมอ (เช็กเทียบกับ Path ภายใน ROOT เท่านั้น)
SKIP_DIRS = {
    '__pycache__', '.venv', 'venv', 'env', '.git', '.idea', '.vscode',
    'build', 'managed_components', 'node_modules', 'dist', '.pytest_cache',
    'controller_ble',
    'controller_ble_mouse_test',
    'controller_ble_web',
    'controller_uart_device',
    'controller_uart_host',
    'controller_ble_uart/pc_ui/'
}

MAX_CHUNK_BYTES = 78_000
MAX_SINGLE_FILE_BYTES = 300_000


def should_include_file(p: Path, include_filters: list[str]) -> bool:
    rel_path = p.relative_to(ROOT)
    rel_posix = rel_path.as_posix()
    rel_parts = rel_path.parts

    # 1. กรองโฟลเดอร์ต้องห้าม (เช็กเฉพาะภายในโปรเจกต์ ไม่เช็กโฟลเดอร์แม่ของ Windows)
    if any(part in SKIP_DIRS or part.startswith('.') and part != '.github' or part.endswith('_detections')
           for part in rel_parts[:-1]):
        return False

    # 2. ถ้าระบุโฟลเดอร์/ไฟล์เป้าหมายผ่าน CLI ให้คัดเฉพาะที่ตรงเงื่อนไข
    if include_filters:
        if not any(rel_posix == f or rel_posix.startswith(f.rstrip('/') + '/') for f in include_filters):
            return False

    name = p.name
    if name in SKIP_FILES or name.startswith('_bundle_') or name.startswith('_project_bundle'):
        return False
    if name.lower().endswith(SKIP_SUFFIXES):
        return False

    if name not in EXACT_FILENAMES and p.suffix.lower() not in EXTS:
        return False

    # 3. ข้ามไฟล์ข้อมูลขนาดใหญ่ผิดปกติ (เช่น CSV/JSON dataset)
    if p.stat().st_size > MAX_SINGLE_FILE_BYTES:
        print(f"  [SKIP LARGE FILE] {rel_posix} ({p.stat().st_size:,} bytes > {MAX_SINGLE_FILE_BYTES:,})")
        return False

    return True


def make_blocks(rel: str, content: str, max_bytes: int) -> list[tuple[str, str]]:
    full_block = f"===== FILE: {rel} =====\n{content}\n===== END FILE: {rel} ====="
    if len(full_block.encode('utf-8')) <= max_bytes:
        return [(rel, full_block)]

    # หากไฟล์เดียวใหญ่เกินเพดาน ให้หั่นแบ่งตามบรรทัดเป็น PART ย่อย (โดยไม่ดัดแปลงเนื้อหาแม้แต่ตัวอักษรเดียว)
    body_budget = max_bytes - 250
    lines = content.split('\n')
    parts_body: list[str] = []
    cur_lines: list[str] = []
    cur_len = 0

    for line in lines:
        line_bytes = len(line.encode('utf-8')) + 1
        # กรณีเจอ 1 บรรทัดที่ยาวเกินงบเดี่ยวๆ ให้ตัดแบ่งตาม UTF-8 อย่างปลอดภัย
        if line_bytes > body_budget:
            if cur_lines:
                parts_body.append('\n'.join(cur_lines))
                cur_lines, cur_len = [], 0
            encoded = line.encode('utf-8')
            step = body_budget - 50
            for start in range(0, len(encoded), step):
                chunk_str = encoded[start:start + step].decode('utf-8', errors='ignore')
                parts_body.append(chunk_str)
            continue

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


def main() -> None:
    include_filters = [arg.replace('\\', '/') for arg in sys.argv[1:]]

    # 1. ลบไฟล์ bundle เก่าทั้งหมดออกก่อน
    for old in ROOT.glob('_*bundle*.txt'):
        old.unlink(missing_ok=True)

    # 2. รวบรวมไฟล์ทั้งหมดตามลำดับชื่อ (ห้ามดัดแปลงบรรทัดว่าง เพื่อให้ Anchor ตรงกับไฟล์บนดิสก์ 100%)
    collected_files: list[tuple[str, str, int]] = []
    for p in sorted(ROOT.rglob('*')):
        if p.is_file() and should_include_file(p, include_filters):
            rel = p.relative_to(ROOT).as_posix()
            # แปลงเฉพาะ CRLF -> LF อย่างเดียว ห้ามลบ \n\n\n\n เด็ดขาด!
            content = p.read_text(encoding='utf-8', errors='replace').replace('\r\n', '\n')
            line_count = content.count('\n') + 1
            collected_files.append((rel, content, line_count))

    if not collected_files:
        print("No matching files found to pack.")
        return

    # 3. สร้างบล็อก PROJECT MANIFEST ปะหัว _bundle_1.txt เพื่อให้ AI เห็นแผนผังทั้งโปรเจกต์ทันที
    manifest_lines = [
        f"# Total packed files: {len(collected_files)}",
        "# Exact CRLF->LF preserved (safe for deterministic anchor patching):",
    ]
    for rel, content, line_count in collected_files:
        byte_len = len(content.encode('utf-8'))
        manifest_lines.append(f"  {rel} ({line_count} lines, {byte_len:,} bytes)")
    manifest_text = '\n'.join(manifest_lines)

    items: list[tuple[str, str]] = make_blocks("__PROJECT_MANIFEST__", manifest_text, MAX_CHUNK_BYTES)
    for rel, content, _ in collected_files:
        items.extend(make_blocks(rel, content, MAX_CHUNK_BYTES))

    # 4. จัดกลุ่มลงไฟล์ _bundle_1.txt, _bundle_2.txt, ... โดยไม่ให้เกิน MAX_CHUNK_BYTES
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

    # 5. บันทึกไฟล์ด้วย newline='\n'
    print(f"Packed {len(collected_files)} files into {len(chunks)} bundle(s):")
    for i, chunk in enumerate(chunks, start=1):
        out_file = ROOT / f"_bundle_{i}.txt"
        text = '\n\n'.join(b for _, b in chunk)
        out_file.write_text(text, encoding='utf-8', newline='\n')
        print(f"\n📦 {out_file.name} ({out_file.stat().st_size:,} bytes)")
        for r, _ in chunk:
            print(f"   - {r}")


if __name__ == '__main__':
    main()
