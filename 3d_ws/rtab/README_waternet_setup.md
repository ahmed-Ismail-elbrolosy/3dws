# WaterNet in this workspace

WaterNet repo is at:
- `rtab/waternet`

## 1) Create/use a compatible Python env
The repo pins `torch==1.11.0`, which is usually incompatible with Python 3.12.
Use a Python 3.10 or 3.11 virtual environment for best compatibility.

Example:
```bash
cd /home/som3a-station/prjs/ROV/3d_ws/rtab/waternet
python3.10 -m venv .venv
source .venv/bin/activate
```

## 2) Install dependencies
Install modern equivalents (recommended):
```bash
pip install torch torchvision numpy opencv-python
```

## 3) Enhance pictures
From `rtab/`:
```bash
./enhance_with_waternet.sh StereoCamTest
```

The helper script automatically uses `waternet/.venv/bin/python` (if present)
and forces CPU execution for compatibility.

Or provide custom output folder name:
```bash
./enhance_with_waternet.sh StereoCamTest my_enhanced_batch
```

Outputs are saved under:
- `rtab/waternet/output/<name>/`
