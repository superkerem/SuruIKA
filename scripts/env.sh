SWARM_PROFILE="${1:-sim}"
SWARM_WS="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/.." && pwd)"

case "$SWARM_PROFILE" in
  sim) export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ;;
  field) export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ;;
  *)
    echo "usage: source scripts/env.sh [sim|field]" >&2
    return 1
    ;;
esac

export SWARM_PROFILE
export ROS_DOMAIN_ID="${SWARM_DOMAIN_ID:-37}"
export WEBOTS_HOME="${WEBOTS_HOME:-/mnt/c/Users/kerem/AppData/Local/Programs/Webots}"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
fi
if [ -f "$SWARM_WS/install/local_setup.bash" ]; then
  source "$SWARM_WS/install/local_setup.bash"
fi

echo "profile=$SWARM_PROFILE domain=$ROS_DOMAIN_ID discovery=$ROS_AUTOMATIC_DISCOVERY_RANGE"
