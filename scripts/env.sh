# Source this in every terminal:   source scripts/env.sh
# Sets up ROS 2 Humble, this workspace, and the isolated MediaPipe/PyBullet venv.
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="${POSE_VENV:-$HOME/pose_venv}"

source /opt/ros/humble/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
else
  echo "warehouse_ws not built yet: cd $WS_DIR && colcon build --symlink-install"
fi

# Keep ~/.local packages (e.g. TensorFlow) from breaking MediaPipe's protobuf,
# and put the venv's MediaPipe / PyBullet / NumPy<2 in front of the system ones.
export PYTHONNOUSERSITE=1
SITE="$VENV/lib/python3.10/site-packages"
if [ -d "$SITE" ]; then
  export PYTHONPATH="$SITE:$PYTHONPATH"
else
  echo "venv not found at $VENV (set POSE_VENV=...)"
fi
python3 -c "import mediapipe, pybullet" 2>/dev/null \
  && echo "env ok: ROS 2 Humble + warehouse_ws + MediaPipe/PyBullet" \
  || echo "warning: mediapipe or pybullet not importable - see README section 1"
