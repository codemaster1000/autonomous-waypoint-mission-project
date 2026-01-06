#!/usr/bin/env python3
"""
Setup verification script
Checks if all dependencies and components are properly installed
"""

import sys
import importlib
from pathlib import Path

def check_python_version():
    """Check Python version"""
    version = sys.version_info
    if version.major >= 3 and version.minor >= 8:
        print(f"✓ Python {version.major}.{version.minor}.{version.micro}")
        return True
    else:
        print(f"✗ Python {version.major}.{version.minor}.{version.micro} (need 3.8+)")
        return False

def check_module(module_name, optional=False):
    """Check if a Python module is installed"""
    try:
        importlib.import_module(module_name)
        print(f"✓ {module_name}")
        return True
    except ImportError:
        if optional:
            print(f"⚠ {module_name} (optional - RViz features disabled)")
        else:
            print(f"✗ {module_name} (required)")
        return not optional

def check_project_structure():
    """Check if project structure is correct"""
    required_dirs = [
        "src/core",
        "src/missions",
        "src/safety",
        "src/visualization",
        "src/utils",
        "config",
        "missions",
        "logs"
    ]
    
    required_files = [
        "main.py",
        "requirements.txt",
        "README.md",
        "config/drone_config.json",
        "config/safety_params.json",
        "missions/simple_square.json"
    ]
    
    all_good = True
    
    for dir_path in required_dirs:
        if Path(dir_path).exists():
            print(f"✓ {dir_path}/")
        else:
            print(f"✗ {dir_path}/ (missing)")
            all_good = False
    
    for file_path in required_files:
        if Path(file_path).exists():
            print(f"✓ {file_path}")
        else:
            print(f"✗ {file_path} (missing)")
            all_good = False
    
    return all_good

def main():
    """Run all checks"""
    print("="*60)
    print("AUTONOMOUS WAYPOINT MISSION - SETUP VERIFICATION")
    print("="*60)
    
    print("\n1. Python Version:")
    python_ok = check_python_version()
    
    print("\n2. Required Python Modules:")
    modules_required = [
        "mavsdk",
        "loguru",
        "numpy",
        "yaml",
        "colorama",
        "aiofiles",
        "aioconsole"
    ]
    
    modules_ok = all(check_module(mod) for mod in modules_required)
    
    print("\n3. Optional Python Modules (RViz):")
    modules_optional = [
        "rclpy",
        "geometry_msgs",
        "nav_msgs",
        "visualization_msgs"
    ]
    
    for mod in modules_optional:
        check_module(mod, optional=True)
    
    print("\n4. Project Structure:")
    structure_ok = check_project_structure()
    
    print("\n" + "="*60)
    if python_ok and modules_ok and structure_ok:
        print("✓ ALL CHECKS PASSED")
        print("\nYou're ready to fly!")
        print("Next steps:")
        print("  1. Start PX4 SITL: cd ~/PX4-Autopilot && HEADLESS=1 make px4_sitl gazebo")
        print("  2. Run demo: python demo_simple_flight.py")
        print("  3. See QUICKSTART.md for more")
        return 0
    else:
        print("✗ SOME CHECKS FAILED")
        print("\nPlease fix the issues above.")
        print("Run: pip install -r requirements.txt")
        return 1

if __name__ == "__main__":
    sys.exit(main())
