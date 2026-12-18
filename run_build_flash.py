import os
import subprocess
import sys

PORT = "COM12"
# PROJECT_DIR = "controller_ble"
# PROJECT_DIR = "controller_ble_mouse_test"
# PROJECT_DIR = "controller_ble_web"
PROJECT_DIR = "controller_ble_uart"
IDF_EXPORT_BAT = r"C:\esp\v6.1.1\esp-idf\export.bat"
IDF_PY313_SCRIPTS = os.path.expanduser(
    r"~\.espressif\python_env\idf6.1_py3.13_env\Scripts"
)


def get_clean_env():
    """ตัด Environment ของ .venv ออก เพื่อให้ export.bat เรียกใช้ Python 3.13 ของ ESP-IDF"""
    env = os.environ.copy()
    env.pop("VIRTUAL_ENV", None)
    env.pop("PYTHONHOME", None)

    venv_prefix = os.path.normcase(sys.prefix)
    paths = env.get("PATH", "").split(os.pathsep)
    clean_paths = [
        p for p in paths
        if ".venv" not in p.lower() and venv_prefix not in os.path.normcase(p)
    ]

    if os.path.isdir(IDF_PY313_SCRIPTS):
        clean_paths.insert(0, IDF_PY313_SCRIPTS)

    env["PATH"] = os.pathsep.join(clean_paths)
    return env


def ensure_fresh_sdkconfig(project_path):
    """หาก sdkconfig.defaults ใหม่กว่า sdkconfig ให้รีเซ็ต sdkconfig เพื่อโหลดค่าใหม่เสมอ"""
    defaults_path = os.path.join(project_path, "sdkconfig.defaults")
    sdkconfig_path = os.path.join(project_path, "sdkconfig")
    if os.path.isfile(defaults_path) and os.path.isfile(sdkconfig_path):
        if os.path.getmtime(defaults_path) > os.path.getmtime(sdkconfig_path):
            old_path = os.path.join(project_path, "sdkconfig.old")
            if os.path.exists(old_path):
                os.remove(old_path)
            os.replace(sdkconfig_path, old_path)
            print("🔄 ตรวจพบการอัปเดต sdkconfig.defaults -> รีเฟรชไฟล์ sdkconfig อัตโนมัติ")


def run_idf_cmd(idf_args, cwd=None, env=None):
    """รัน export.bat และ idf.py ด้วย String ตรงๆ คู่กับ shell=True เพื่อไม่ให้เกิด \\" เกินมา"""
    command = f'call "{IDF_EXPORT_BAT}" && idf.py {idf_args}'
    result = subprocess.run(command, shell=True, cwd=cwd, env=env)
    if result.returncode != 0:
        print(f"\n❌ คำสั่งล้มเหลว: idf.py {idf_args}")
        sys.exit(result.returncode)


def main():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    project_path = os.path.join(current_dir, PROJECT_DIR)

    print("==================================================")
    print(f"🚀 เริ่มระบบรันโปรเจกต์อัตโนมัติ: {PROJECT_DIR}")
    print("==================================================")

    if not os.path.exists(IDF_EXPORT_BAT):
        print(f"❌ ไม่พบไฟล์ export.bat ที่: {IDF_EXPORT_BAT}")
        sys.exit(1)

    ensure_fresh_sdkconfig(project_path)
    clean_env = get_clean_env()

    # 1. Build
    print("\n📦 Step 1: กำลังคอมไพล์โค้ด (Build)...")
    run_idf_cmd("build", cwd=project_path, env=clean_env)

    # 2. Flash
    print(f"\n⚡ Step 2: กำลังอัปโหลดลงบอร์ด (Flash) ที่พอร์ต {PORT}...")
    run_idf_cmd(f"-p {PORT} flash", cwd=project_path, env=clean_env)

    # 3. Monitor
    print("\n🖥️ Step 3: เปิดหน้าจอมอนิเตอร์ Log")
    run_idf_cmd(f"-p {PORT} -b 921600 monitor", cwd=project_path, env=clean_env)


if __name__ == "__main__":
    main()
