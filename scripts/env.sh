SWARM_PROFILE="${1:-sim}"
SWARM_WS="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/.." && pwd)"
SWARM_WEBOTS_VERSION=R2025a

case "$SWARM_PROFILE" in
  sim | field) export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ;;
  *)
    echo "usage: source scripts/env.sh [sim|field]" >&2
    return 1
    ;;
esac

find_webots() {
  local candidate
  for candidate in "$WEBOTS_HOME" \
    /mnt/c/Users/*/AppData/Local/Programs/Webots \
    "/mnt/c/Program Files/Webots" \
    /usr/local/webots; do
    if grep -qs "$SWARM_WEBOTS_VERSION" "$candidate/resources/version.txt"; then
      echo "$candidate"
      return
    fi
  done
}

SWARM_WEBOTS_FOUND="$(find_webots)"
if [ -n "$SWARM_WEBOTS_FOUND" ]; then
  export WEBOTS_HOME="$SWARM_WEBOTS_FOUND"
else
  echo "Webots $SWARM_WEBOTS_VERSION bulunamadi. Kurulu oldugu klasoru WEBOTS_HOME ile verin." >&2
fi
unset -f find_webots
unset SWARM_WEBOTS_FOUND

export SWARM_PROFILE
export ROS_DOMAIN_ID="${SWARM_DOMAIN_ID:-37}"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
fi
if [ -f "$SWARM_WS/install/local_setup.bash" ]; then
  source "$SWARM_WS/install/local_setup.bash"
fi

echo "profile=$SWARM_PROFILE domain=$ROS_DOMAIN_ID discovery=$ROS_AUTOMATIC_DISCOVERY_RANGE webots=${WEBOTS_HOME:-yok}"
