set -eu
d=$1
isaac=/home/rokey/isaacsim
usd=$(find "$isaac/extscache" -maxdepth 1 -name 'omni.usd.libs-*' -print -quit)
export PYTHONPATH="$usd"
export LD_LIBRARY_PATH="$usd/bin:${LD_LIBRARY_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1
rs=isaacpjt/repair_shop
"$isaac/python.sh" -c 'from pxr import Usd; print(Usd.GetVersion())'
"$isaac/python.sh" "$rs/tools/make_gripper_gain_usd.py" --profile official --dst "$d/official.usd"
"$isaac/python.sh" "$rs/tools/make_robot_layout_usd.py" --src "$d/official.usd" --dst "$d/front.usd"
