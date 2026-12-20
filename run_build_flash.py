import glob
import os
import shutil
import subprocess
import sys
from hexss.serial import get_comport

PORT = get_comport("USB Serial Port")

# PROJECT_DIR = "controller_ble"
PROJECT_DIR = "controller_ble_mouse_test"
# PROJECT_DIR = "controller_ble_web"
# PROJECT_DIR = "controller_ble_uart"

# ตั้งค่าเวอร์ชันและตำแหน่งติดตั้ง ESP-IDF
IDF_VERSION = "v6.1.1"
IDF_BASE_DIR = rf"C:\esp\{IDF_VERSION}"
IDF_PATH = os.path.join(IDF_BASE_DIR, "esp-idf")
IDF_EXPORT_BAT = os.path.join(IDF_PATH, "export.bat")
IDF_INSTALL_BAT = os.path.join(IDF_PATH, "install.bat")
IDF_REPO_URL = "https://github.com/espressif/esp-idf.git"
IDF_TARGET = "esp32s3"


def find_idf_python_scripts():
    """ค้นหาโฟลเดอร์ Scripts ของ Python Environment ที่ ESP-IDF สร้างขึ้นแบบไดนามิก"""
    espressif_py_root = os.path.expanduser(r"~\.espressif\python_env")
    if not os.path.isdir(espressif_py_root):
        return None

    # ดึง prefix เวอร์ชัน เช่น "v6.1.1" -> "idf6.1"
    ver_clean = IDF_VERSION.lstrip("v")
    parts = ver_clean.split(".")
    major_minor = f"{parts[0]}.{parts[1]}" if len(parts) >= 2 else ver_clean

    # ลองหาที่ตรงกับเวอร์ชันก่อน
    pattern_specific = os.path.join(espressif_py_root, f"idf{major_minor}*_env", "Scripts")
    matches = sorted(glob.glob(pattern_specific), reverse=True)
    if matches:
        return matches[0]

    # หากไม่พบ ให้หา idf*_env ล่าสุดที่มีอยู่
    pattern_any = os.path.join(espressif_py_root, "idf*_env", "Scripts")
    matches = sorted(glob.glob(pattern_any), reverse=True)
    return matches[0] if matches else None


def get_clean_env():
    """ตัด Environment ของ .venv ออก เพื่อให้ install.bat / export.bat ใช้ Python ระบบหรือของ ESP-IDF"""
    env = os.environ.copy()
    env.pop("VIRTUAL_ENV", None)
    env.pop("PYTHONHOME", None)

    venv_prefix = os.path.normcase(sys.prefix)
    paths = env.get("PATH", "").split(os.pathsep)
    clean_paths = [
        p for p in paths
        if ".venv" not in p.lower() and venv_prefix not in os.path.normcase(p)
    ]

    idf_py_scripts = find_idf_python_scripts()
    if idf_py_scripts and os.path.isdir(idf_py_scripts):
        clean_paths.insert(0, idf_py_scripts)

    env["PATH"] = os.pathsep.join(clean_paths)
    return env


def ensure_esp_idf_installed():
    """ตรวจสอบว่ามี ESP-IDF หรือยัง ถ้าไม่มีให้ git clone และรัน install.bat อัตโนมัติ"""
    clean_env = get_clean_env()

    if not os.path.exists(IDF_EXPORT_BAT):
        print(f"⚠️ ไม่พบไฟล์ export.bat ที่: {IDF_EXPORT_BAT}")
        print(f"📥 เริ่มดาวน์โหลด ESP-IDF ({IDF_VERSION}) อัตโนมัติ...")

        if shutil.which("git", path=clean_env.get("PATH")) is None:
            print("❌ ไม่พบคำสั่ง 'git' ในระบบ กรุณาติดตั้ง Git for Windows ก่อนรันสคริปต์นี้")
            sys.exit(1)

        os.makedirs(IDF_BASE_DIR, exist_ok=True)

        # กรณีโฟลเดอร์ esp-idf มีอยู่แล้วแต่ไฟล์ไม่ครบ (ไม่มี .git)
        if os.path.exists(IDF_PATH) and not os.path.exists(os.path.join(IDF_PATH, ".git")):
            print(f"🧹 พบโฟลเดอร์ {IDF_PATH} ที่ไม่สมบูรณ์ กำลังล้างโฟลเดอร์เดิม...")
            shutil.rmtree(IDF_PATH)

        if not os.path.exists(IDF_PATH):
            clone_cmd = [
                "git", "clone",
                "-b", IDF_VERSION,
                "--recursive",
                "--shallow-submodules",
                IDF_REPO_URL,
                IDF_PATH,
            ]
            print(f"🔄 กำลังรันคำสั่ง: {' '.join(clone_cmd)}")
            res = subprocess.run(clone_cmd, env=clean_env)

            # Fallback: หากระบุ Tag ไม่พบใน GitHub
            if res.returncode != 0:
                print(f"\n⚠️ ไม่พบ Branch/Tag '{IDF_VERSION}' บน GitHub!")
                fallback_branch = "master"
                print(f"🔄 กำลังสลับไปดาวน์โหลดจาก Branch '{fallback_branch}' แทน...")
                clone_fallback_cmd = [
                    "git", "clone",
                    "-b", fallback_branch,
                    "--recursive",
                    "--shallow-submodules",
                    IDF_REPO_URL,
                    IDF_PATH,
                ]
                res2 = subprocess.run(clone_fallback_cmd, env=clean_env)
                if res2.returncode != 0:
                    print("❌ ดาวน์โหลด ESP-IDF ล้มเหลว กรุณาตรวจสอบอินเทอร์เน็ตหรือค่า IDF_VERSION")
                    sys.exit(res2.returncode)
        else:
            print("🔄 พบ Git Repository เดิม กำลังอัปเดต Submodules ให้ครบ...")
            subprocess.run(
                ["git", "submodule", "update", "--init", "--recursive", "--depth", "1"],
                cwd=IDF_PATH,
                env=clean_env,
                check=True,
            )

        # รัน install.bat เพื่อติดตั้ง Toolchain และ Python Environment สำหรับ esp32s3
        print(f"\n🛠️ กำลังติดตั้ง ESP-IDF Toolchain สำหรับ {IDF_TARGET} (อาจใช้เวลาหลายนาที)...")
        install_cmd = f'call "{IDF_INSTALL_BAT}" {IDF_TARGET}'
        res_install = subprocess.run(install_cmd, shell=True, cwd=IDF_PATH, env=clean_env)
        if res_install.returncode != 0:
            print("❌ การติดตั้ง ESP-IDF Toolchain (install.bat) ล้มเหลว")
            sys.exit(res_install.returncode)

        print("✅ ดาวน์โหลดและติดตั้ง ESP-IDF เสร็จสมบูรณ์!")

    # กรณีมีไฟล์ export.bat อยู่แล้ว แต่ยังไม่ได้รัน install.bat (ยังไม่มี Python env ใน ~/.espressif)
    elif find_idf_python_scripts() is None:
        print(f"⚠️ พบ ESP-IDF ที่ {IDF_PATH} แต่ยังไม่พบ Python Environment ของ ESP-IDF")
        print(f"🛠️ กำลังรัน install.bat {IDF_TARGET} อัตโนมัติ...")
        install_cmd = f'call "{IDF_INSTALL_BAT}" {IDF_TARGET}'
        res_install = subprocess.run(install_cmd, shell=True, cwd=IDF_PATH, env=clean_env)
        if res_install.returncode != 0:
            print("❌ การติดตั้ง ESP-IDF Toolchain (install.bat) ล้มเหลว")
            sys.exit(res_install.returncode)
        print("✅ ติดตั้ง ESP-IDF Toolchain เสร็จสมบูรณ์!")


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

    # 0. ตรวจสอบและดาวน์โหลด/ติดตั้ง ESP-IDF อัตโนมัติหากยังไม่มี
    ensure_esp_idf_installed()

    if not os.path.isdir(project_path):
        print(f"❌ ไม่พบโฟลเดอร์โปรเจกต์ที่: {project_path}")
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
